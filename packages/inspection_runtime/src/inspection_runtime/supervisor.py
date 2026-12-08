#!/usr/bin/env python3
"""Single foreground owner of hardware, operations, bridge and local console."""
import fcntl
import functools
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
from inspection_runtime.paths import project_root, config_path, runtime_root, load_system_config
import signal
import socket
import subprocess
import sys
import threading
import time

import yaml

ROOT = project_root()


class QuietHandler(SimpleHTTPRequestHandler):
    def do_GET(self):
        if self.path.split("?", 1)[0].startswith("/stream/"):
            preview = getattr(self.server, "d405_preview", None)
            if preview is None:
                self.send_error(503)
            else:
                preview.serve(self)
            return
        super().do_GET()

    def log_message(self, *_):
        pass

    def handle(self):
        try:
            super().handle()
        except (BrokenPipeError, ConnectionResetError):
            pass  # A browser can close a request while refreshing or leaving.


def stop_process(process, timeout=15):
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=timeout)
    except ProcessLookupError:
        return
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=10)


def configure_bridge(params, config):
    params.update({"local_server_port": int(config["websocket_port"]),
                   "tank_inspection.operations_topic": "/inspection/operations",
                   "tank_inspection.emat_topic": "/inspection/ultrasound/raw" if config.get("emat", {}).get("enabled", True) else ""})
    if "/duct_robot/telemetry/chassis" in config.get("required_topics", []):
        params["tank_inspection.chassis_status_topic"] = "/inspection/chassis/health"
        params["tank_inspection.chassis_status_type"] = "std_msgs/msg/String"
    # Do not present deliberately disabled devices as expected live inputs.
    for flag, names in {
        "start_mindvision": ("mindvision_topic",),
        "start_fisheye": ("fisheye_topic",),
        "start_mid360": ("lidar_topic", "lidar_pose_topic"),
        "start_eddy": ("eddy_raw_topic", "eddy_mean_topic"),
    }.items():
        if not config["hardware"].get(flag, True):
            for name in names:
                params["tank_inspection." + name] = ""


def main():
    import argparse
    parser = argparse.ArgumentParser(description="Start the existing hardware, operations, bridge and console supervisor.")
    parser.add_argument("--config", help="Explicit system YAML; default INSPECTION_SYSTEM_CONFIG or config/communication/system.yaml")
    args = parser.parse_args()
    if args.config:
        os.environ["INSPECTION_SYSTEM_CONFIG"] = str(Path(args.config).resolve())
    config = load_system_config()
    os.environ["ROS_DOMAIN_ID"] = str(config["ros_domain_id"])
    # Preserve the former console launcher's transport settings. Full camera
    # frames exceed Fast DDS's default shared-memory segment size.
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", str(config_path("communication/fastdds.xml")))
    runtime = runtime_root() / "web_console"
    runtime.mkdir(parents=True, exist_ok=True)
    owner = (runtime / "owner.lock").open("a")
    try:
        fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print("系统已经运行，请直接打开上位机页面。", file=sys.stderr)
        return 2
    # Preflight both listening ports before starting any hardware.
    with socket.socket() as test:
        test.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            test.bind(("0.0.0.0", int(config["websocket_port"])))
        except OSError:
            print("WebSocket 端口已被占用，请先关闭已有桥接实例。", file=sys.stderr)
            return 2
    server = ThreadingHTTPServer(("0.0.0.0", int(config["http_port"])),
                                functools.partial(QuietHandler, directory=str(ROOT / "apps/web_console")))
    server.daemon_threads = True
    # Never create a second device owner in the selected DDS domain.
    existing = subprocess.run(["ros2", "node", "list", "--no-daemon"], capture_output=True, text=True, timeout=12)
    if existing.returncode != 0:
        server.server_close()
        raise RuntimeError("无法检查 ROS 设备占用：" + existing.stderr.strip())
    names = existing.stdout.splitlines()
    owned_names = {"/camera/front", "/camera/fisheye", "/d405/camera", "/eddy_driver_node", "/livox_lidar_publisher", "/inspection_operations", "/websocket_bridge_node"}
    conflicts = sorted(owned_names.intersection(names))
    if conflicts:
        server.server_close()
        raise RuntimeError("已有设备进程正在运行，请关闭原启动终端后重试：" + "、".join(conflicts))
    bridge_config = yaml.safe_load((ROOT / "ros2_ws/src/functions/communication/agv_bridge/config/tank_inspection.yaml").read_text())
    params = bridge_config["websocket_bridge_node"]["ros__parameters"]
    configure_bridge(params, config)
    (runtime / "bridge.yaml").write_text(yaml.safe_dump(bridge_config), encoding="utf-8")
    processes, logs = {}, []
    server_started = False
    def launch(name, command):
        log = (runtime / (name + ".log")).open("wb")
        logs.append(log)
        processes[name] = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    stop = threading.Event()
    def request_stop(*_):
        stop.set()
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        hardware = ["ros2", "launch", "inspection_bringup", "hardware_pipeline.launch.py", "record:=false"]
        hardware += [key + ":=" + (str(value).lower() if isinstance(value, bool) else str(value)) for key, value in config["hardware"].items()]
        launch("hardware", hardware)
        launch("operations", ["ros2", "run", "inspection_operations", "operations_node"])
        launch("bridge", ["ros2", "launch", "agv_bridge", "tank_inspection.launch.py", "config:=" + str(runtime / "bridge.yaml")])
        if config["hardware"].get("start_d405", True):
            from inspection_runtime.d405_preview import D405Preview
            server.d405_preview = D405Preview()
        threading.Thread(target=server.serve_forever, daemon=True).start()
        server_started = True
        addresses = subprocess.run(["ip", "-j", "-4", "address", "show"], capture_output=True, text=True, check=True)
        import json
        interfaces = json.loads(addresses.stdout)
        ips = [a["local"] for interface in interfaces if interface.get("operstate") == "UP"
               for a in interface.get("addr_info", []) if a.get("scope") == "global"]
        for address in ips or ["127.0.0.1"]:
            print(f"上位机：http://{address}:{config['http_port']}", flush=True)
        print("点击“一键启动采集 / 一键停止 / 一键测厚 / 一键回放”。Ctrl+C 关闭整套系统。", flush=True)
        while not stop.wait(.5):
            for name, process in processes.items():
                if process.poll() is not None:
                    raise RuntimeError(f"{name} 进程退出，详情：{runtime / (name + '.log')}")
    finally:
        # Operations flushes its recorder before camera streams are stopped.
        errors = []
        if getattr(server, "d405_preview", None) is not None:
            server.d405_preview.close()
        for name in ("operations", "bridge", "hardware"):
            if name in processes:
                try:
                    stop_process(processes[name], 45 if name == "operations" else 20)
                except (OSError, subprocess.TimeoutExpired) as error:
                    errors.append(f"{name} 关闭失败：{error}")
        if server_started:
            server.shutdown()
        server.server_close()
        for log in logs:
            log.close()
        owner.close()
        if errors:
            raise RuntimeError("；".join(errors))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(2)
