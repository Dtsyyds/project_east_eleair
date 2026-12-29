#!/usr/bin/env python3
"""EDDY (AD9910/AD7606) control and mV acquisition example. Python >= 3.10.

UDP uses the standard library. Serial additionally needs: python -m pip install pyserial
See ../通讯协议.md. This module never filters, rescales, or clips sample values.
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import socket
import struct
import sys
import time

SAMPLE_RATE = 10_000
SAMPLE_SIZE = 324
SAMPLE_HEAD = b"\x55\xaa"
SAMPLE_TAIL = b"\x7e\xfe"
COMMAND_RESPONSE = {0x01: 0x81, 0x02: 0x82, 0x11: 0x11, 0x12: 0x12, 0x13: 0x93}
RESPONSE_COMMANDS = frozenset(COMMAND_RESPONSE.values()) | {0xE0}
CSV_ORDER = (0, 2, 4, 6, 1, 3, 5, 7)


def make_command(cmd: int, value: int = 0) -> bytes:
    """Validate host inputs, rather than relying on device truncation/clamping."""
    if cmd not in COMMAND_RESPONSE or not isinstance(value, int):
        raise ValueError("Unsupported command or non-integer value")
    if cmd == 0x01 and not 1 <= value <= 800:
        raise ValueError("Amplitude control value must be 1..800 (not volts)")
    if cmd == 0x02 and not 0 <= value <= 216_000_000:
        raise ValueError("Frequency must be 0..216000000 Hz")
    if cmd in (0x11, 0x12, 0x13) and value != 0:
        raise ValueError("Query/self-test data must be zero")
    return struct.pack("<BBIB", 0xAA, cmd, value, 0x55)


def decode_frame(frame: bytes) -> dict:
    """Decode one complete frame. Samples are [20 groups][8 channels], in mV."""
    if len(frame) == SAMPLE_SIZE and frame[:2] == SAMPLE_HEAD and frame[-2:] == SAMPLE_TAIL:
        values = struct.unpack_from("<160h", frame, 2)
        return {"kind": "samples", "samples_mv": [values[i:i + 8] for i in range(0, 160, 8)]}
    if len(frame) == 7 and frame[0] == 0xAA and frame[-1] == 0x55 and frame[1] in RESPONSE_COMMANDS:
        if frame[1] == 0xE0:
            return dict(kind="error", cmd=0xE0, request=frame[2], stage=frame[3],
                        status=frame[4], detail=frame[5])
        return dict(kind="control", cmd=frame[1], value=struct.unpack_from("<I", frame, 2)[0])
    raise ValueError("Invalid EDDY frame length, header, tail, or response command")


class StreamParser:
    """Serial framing: preserve partial frames; consume fixed lengths, not delimiters."""
    def __init__(self):
        self.buffer = bytearray()
        self.discarded_bytes = 0

    def feed(self, data: bytes) -> list[dict]:
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            if self.buffer[0] == 0x55:
                if len(self.buffer) < 2:
                    break
                if self.buffer[1] == 0xAA:
                    if len(self.buffer) < SAMPLE_SIZE:
                        break
                    if self.buffer[322:324] == SAMPLE_TAIL:
                        frames.append(decode_frame(bytes(self.buffer[:SAMPLE_SIZE])))
                        del self.buffer[:SAMPLE_SIZE]
                        continue
            elif self.buffer[0] == 0xAA:
                if len(self.buffer) < 2:
                    break
                if self.buffer[1] in RESPONSE_COMMANDS:
                    if len(self.buffer) < 7:
                        break
                    if self.buffer[6] == 0x55:
                        frames.append(decode_frame(bytes(self.buffer[:7])))
                        del self.buffer[:7]
                        continue
            del self.buffer[0]
            self.discarded_bytes += 1
        return frames


class UDPLink:
    datagram = True

    def __init__(self, local_ip="192.168.31.100", local_port=8080,
                 device_ip="192.168.31.222", device_port=8080):
        self.device = (socket.gethostbyname(device_ip), device_port)
        self.ignored_peers = 0
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
            self.socket.bind((local_ip, local_port))
        except BaseException:
            self.socket.close()
            raise
        # Do not connect(): device uplink source port is not necessarily 8080.

    def send(self, data):
        if self.socket.sendto(data, self.device) != len(data):
            raise OSError("Incomplete UDP command send")

    def receive(self, timeout):
        self.socket.settimeout(timeout)
        try:
            data, peer = self.socket.recvfrom(65535)
        except socket.timeout:
            return b""
        if peer[0] != self.device[0]:
            self.ignored_peers += 1
            return b""
        return data

    def close(self):
        self.socket.close()


class SerialLink:
    datagram = False

    def __init__(self, port, baud=4_000_000):
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("Serial needs pyserial: python -m pip install pyserial") from exc
        self.serial = serial.Serial(port=port, baudrate=baud, bytesize=serial.EIGHTBITS,
                                    parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                                    timeout=0.1, write_timeout=1.0,
                                    xonxoff=False, rtscts=False, dsrdtr=False)

    def send(self, data):
        if self.serial.write(data) != len(data):
            raise OSError("Incomplete serial command send")

    def receive(self, timeout):
        self.serial.timeout = timeout
        return self.serial.read(max(1, min(self.serial.in_waiting, 16384)))

    def close(self):
        self.serial.close()


class DeviceError(RuntimeError):
    def __init__(self, response):
        self.response = response
        super().__init__(f"Device E0: request=0x{response['request']:02X}, "
                         f"stage={response['stage']}, status={response['status']}, detail={response['detail']}")


class EddyClient:
    """Single reader/single outstanding command; sample callback runs in the reader."""
    def __init__(self, link, on_samples=None):
        self.link = link
        self.on_samples = on_samples
        self.parser = StreamParser()
        self.sample_frames = 0
        self.sample_groups = 0
        self.invalid_datagrams = 0
        self.last_samples_mv = None

    def pump(self, timeout=0.1):
        """Process samples and return control replies from one receive operation."""
        data = self.link.receive(timeout)
        if not data:
            return []
        if self.link.datagram:
            try:
                frames = [decode_frame(data)]
            except ValueError:
                self.invalid_datagrams += 1
                return []
        else:
            frames = self.parser.feed(data)
        replies = []
        for frame in frames:
            if frame["kind"] == "samples":
                groups = frame["samples_mv"]
                start_index = self.sample_groups
                self.sample_frames += 1
                self.sample_groups += len(groups)
                self.last_samples_mv = groups[-1]
                if self.on_samples is not None:
                    self.on_samples(groups, start_index)
            else:
                replies.append(frame)
        return replies

    def request(self, cmd, value=0, timeout=2.0):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Command timeout must be positive and finite")
        command = make_command(cmd, value)
        self.link.send(command)
        deadline = time.monotonic() + timeout
        while (remaining := deadline - time.monotonic()) > 0:
            for reply in self.pump(min(0.1, remaining)):
                if reply["kind"] == "error" and reply["request"] == cmd:
                    raise DeviceError(reply)
                if reply["kind"] == "control" and reply["cmd"] == COMMAND_RESPONSE[cmd]:
                    return reply["value"]
        raise TimeoutError(f"No reply to 0x{cmd:02X}; a write may already have taken effect. Query to confirm.")

    def set_amplitude(self, value, timeout=2.0):
        return self.request(0x01, value, timeout)

    def set_frequency(self, hz, timeout=2.0):
        return self.request(0x02, hz, timeout)

    def get_amplitude(self, timeout=2.0):
        return self.request(0x11, timeout=timeout)

    def get_frequency(self, timeout=2.0):
        return self.request(0x12, timeout=timeout)

    def self_test(self, timeout=2.0):
        return self.request(0x13, timeout=timeout)

    def close(self):
        self.link.close()


class CSVRecorder:
    """Record received device mV; times count received groups, not device timestamps."""
    def __init__(self, path):
        self.file = Path(path).open("x", encoding="utf-8-sig", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(["Time(s)"] + [f"raw_CH{ch + 1}(mV)" for ch in CSV_ORDER])

    def write(self, groups, start_index):
        self.writer.writerows([f"{(start_index + n) / SAMPLE_RATE:.4f}"] +
                              [group[ch] for ch in CSV_ORDER] for n, group in enumerate(groups))

    def close(self):
        self.file.close()


def main(argv=None):
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--set-amplitude", type=int, metavar="1..800")
    common.add_argument("--set-frequency", type=int, metavar="HZ")
    common.add_argument("--get-amplitude", action="store_true")
    common.add_argument("--get-frequency", action="store_true")
    common.add_argument("--self-test", action="store_true", help="rewrite and verify current DDS settings")
    common.add_argument("--receive-only", action="store_true", help="send no command")
    common.add_argument("--timeout", type=float, default=2.0, help="command timeout in seconds")
    common.add_argument("--seconds", type=float, default=10.0, help="receive duration after commands; 0=commands only")
    common.add_argument("--csv", type=Path, help="new UTF-8 CSV file; existing file is not overwritten")
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="transport", required=True)
    udp = sub.add_parser("udp", parents=[common])
    udp.add_argument("--local-ip", default="192.168.31.100")
    udp.add_argument("--local-port", type=int, default=8080)
    udp.add_argument("--device-ip", default="192.168.31.222")
    udp.add_argument("--device-port", type=int, default=8080)
    uart = sub.add_parser("serial", parents=[common])
    uart.add_argument("--port", required=True, help="e.g. COM3")
    uart.add_argument("--baud", type=int, default=4_000_000)
    args = parser.parse_args(argv)
    if not math.isfinite(args.seconds) or args.seconds < 0 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--seconds must be finite and >=0; --timeout must be finite and >0")
    actions = []
    for cmd, value in [(0x01, args.set_amplitude), (0x02, args.set_frequency)]:
        if value is not None:
            actions.append((cmd, value))
    actions += [(cmd, 0) for cmd, enabled in [(0x11, args.get_amplitude),
                (0x12, args.get_frequency), (0x13, args.self_test)] if enabled]
    if args.receive_only and actions:
        parser.error("--receive-only cannot be combined with control actions")
    if not actions and not args.receive_only:
        actions = [(0x11, 0), (0x12, 0)]
    try:
        for cmd, value in actions:
            make_command(cmd, value)
    except ValueError as exc:
        parser.error(str(exc))
    recorder = client = None
    try:
        if args.csv:
            recorder = CSVRecorder(args.csv)
        link = (UDPLink(args.local_ip, args.local_port, args.device_ip, args.device_port)
                if args.transport == "udp" else SerialLink(args.port, args.baud))
        client = EddyClient(link, recorder.write if recorder else None)
        for cmd, value in actions:
            actual = client.request(cmd, value, args.timeout)
            print(f"TX {make_command(cmd, value).hex(' ').upper()} -> RX cmd=0x{COMMAND_RESPONSE[cmd]:02X}, value={actual}")
        deadline = time.monotonic() + args.seconds
        next_report = time.monotonic()
        while (remaining := deadline - time.monotonic()) > 0:
            for reply in client.pump(min(0.1, remaining)):
                print("Unmatched control response:", reply)
            if time.monotonic() >= next_report:
                print(f"Received frames={client.sample_frames}, groups={client.sample_groups}, "
                      f"last CH1..CH8 (mV)={client.last_samples_mv}")
                next_report = time.monotonic() + 1.0
    except KeyboardInterrupt:
        print("Stopped by user; already recorded samples are retained.")
        return 130
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    finally:
        if client is not None:
            client.close()
            print(f"Total: {client.sample_groups} groups, invalid UDP={client.invalid_datagrams}, "
                  f"serial discarded bytes={client.parser.discarded_bytes}")
        if recorder is not None:
            recorder.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
