"""Fail-closed Linux offline runner guard; no new packages or privileged changes."""
import ctypes
import errno
import os
from pathlib import Path
import sys


def isolate():
    """Deny network and exec syscalls; reject device opens/imported ROS adapters.

    Seccomp is process-local and inherited by children. Audit checks complement
    it for Python file access. This is an accidental hardware-access guard for
    reviewed offline code, not a sandbox for adversarial native extensions.
    """
    # ctypes.util.find_library may spawn ldconfig; use the already observed SONAME.
    lib = ctypes.CDLL("libseccomp.so.2", use_errno=True)
    lib.seccomp_init.argtypes = [ctypes.c_uint32]; lib.seccomp_init.restype = ctypes.c_void_p
    lib.seccomp_syscall_resolve_name.argtypes = [ctypes.c_char_p]; lib.seccomp_syscall_resolve_name.restype = ctypes.c_int
    lib.seccomp_rule_add.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int, ctypes.c_uint]
    lib.seccomp_load.argtypes = [ctypes.c_void_p]; lib.seccomp_release.argtypes = [ctypes.c_void_p]
    context = lib.seccomp_init(0x7fff0000)
    if not context: raise RuntimeError("seccomp_init_failed")
    denied = ["socket", "connect", "bind", "listen", "accept", "accept4", "socketpair", "sendto", "sendmsg",
              "sendmmsg", "recvfrom", "recvmsg", "recvmmsg", "execve", "execveat", "ioctl", "io_uring_setup"]
    try:
        for name in denied:
            number = lib.seccomp_syscall_resolve_name(name.encode())
            if number >= 0 and lib.seccomp_rule_add(context, 0x50000 | errno.EPERM, number, 0) != 0:
                raise RuntimeError("seccomp_rule_failed:"+name)
        if lib.seccomp_load(context) != 0: raise RuntimeError("seccomp_load_failed")
    finally: lib.seccomp_release(context)

    def audit(event, args):
        if event == "open" and isinstance(args[0], (str, bytes, os.PathLike)):
            p = Path(os.fsdecode(args[0])).resolve()
            if p.is_relative_to("/dev") and str(p) not in ("/dev/null", "/dev/urandom", "/dev/random"):
                raise PermissionError("offline_device_access_denied:"+str(p))
        if event.startswith(("socket.", "subprocess.")) or event in ("os.system", "os.posix_spawn", "os.posix_spawnp", "os.fork"):
            raise PermissionError("offline_transport_or_process_denied:"+event)
        if event == "import" and str(args[0]).split('.')[0] in ("rclpy", "serial", "duct_robot_web_bridge", "duct_robot_tracking"):
            raise PermissionError("offline_hardware_adapter_import_denied:"+str(args[0]))
    sys.addaudithook(audit)
    os.environ.update(ROS_DOMAIN_ID="197", ROS_LOCALHOST_ONLY="1", MISSION_NAMESPACE="/tank_mission_c_offline")
    return dict(network="seccomp_denied", exec="seccomp_denied", ioctl="seccomp_denied",
                devices="python_audit_denied", ros_adapter="not_constructed", domain=197,
                namespace="/tank_mission_c_offline", hardware_publishers=0)
