#!/usr/bin/env python3
"""Passively record robotd's FT-SCS commands and feedback; never open the serial port.

Linux, Python 3.9+ and strace are required. Snapshots default to 20 Hz; register
ages expose the real bus sampling rate. All writes are *observed host commands*,
not assertions that a servo accepted them. No angle wrapping is performed.
"""
from __future__ import annotations

import argparse
from collections import deque
import gzip
import json
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time


IDS = (20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14)
# Address, byte width, sign-magnitude direction bit (None means unsigned).
REGISTERS = {
    "min9": (9, 2, None), "max11": (11, 2, None),
    "phase18": (18, 1, None), "p21": (21, 1, None),
    "d22": (22, 1, None), "i23": (23, 1, None),
    "resolution30": (30, 1, None), "offset31": (31, 2, 15),
    "mode33": (33, 1, None), "torque40": (40, 1, None),
    "acc41": (41, 1, None), "goal42": (42, 2, 15),
    "current_limit44": (44, 2, 15), "speed_limit46": (46, 2, 15),
    "cap48": (48, 2, None), "kp50": (50, 1, None),
    "kd51": (51, 1, None), "lock55": (55, 1, None),
    "position56": (56, 2, 15), "speed58": (58, 2, 15),
    "load60": (60, 2, 10), "voltage62": (62, 1, None),
    "temperature63": (63, 1, None), "status65": (65, 1, None),
    "moving66": (66, 1, None), "goal67": (67, 2, 15),
    "current69": (69, 2, 15),
}


def decoded(raw: bytes, sign_bit: int | None) -> int:
    value = int.from_bytes(raw, "little")
    if sign_bit is not None and value & (1 << sign_bit):
        return -(value & ((1 << sign_bit) - 1))
    return value


class BusRecorder:
    def __init__(self, emit):
        self.emit = emit
        self.buffers = {"tx": bytearray(), "rx": bytearray()}
        self.pending = {}
        self.recent_tx = deque(maxlen=32)
        self.observed = {device: {} for device in IDS}
        self.commanded = {device: {} for device in IDS}
        self.status = {device: None for device in IDS}
        self.packet_count = 0

    def feed(self, direction: str, data: bytes, at: float) -> None:
        buffer = self.buffers[direction]
        buffer.extend(data)
        while len(buffer) >= 4:
            start = buffer.find(b"\xff\xff")
            if start < 0:
                del buffer[:-1]
                return
            del buffer[:start]
            if len(buffer) < 4:
                return
            if buffer[2] == 255 or buffer[3] < 2:
                del buffer[0]
                continue
            size = buffer[3] + 4
            if len(buffer) < size:
                return
            packet = bytes(buffer[:size])
            if sum(packet[2:]) & 255 != 255:
                del buffer[0]
                continue
            del buffer[:size]
            self.packet_count += 1
            if direction == "tx":
                self.recent_tx.append(packet)
                self.transmit(packet, at)
            elif packet in self.recent_tx:
                # //Compatible: retain possible TX/RX echo as ambiguous evidence.
                self.emit({"kind": "possible_echo", "at": at, "raw_hex": packet.hex()})
            else:
                self.receive(packet, at)

    def write(self, device: int, address: int, data: bytes, at: float,
              kind: str = "write") -> None:
        targets = IDS if device == 254 else (device,)
        for target in targets:
            if target in self.commanded and kind == "write":
                self.update(self.commanded[target], address, data, at)
            self.emit({"kind": kind, "at": at, "id": target,
                       "address": address, "raw_hex": data.hex(),
                       "fields": self.fields(address, data)})

    def transmit(self, packet: bytes, at: float) -> None:
        device, instruction, params = packet[2], packet[4], packet[5:-1]
        if instruction == 2 and len(params) == 2:
            self.pending[device] = (params[0], params[1], at)
        elif instruction in (3, 4) and params:
            self.write(device, params[0], params[1:], at,
                       "write" if instruction == 3 else "queued_write")
        elif instruction == 0x83 and len(params) >= 2:
            address, width = params[:2]
            stride = width + 1
            if not width or (len(params) - 2) % stride:
                self.emit({"kind": "malformed_sync_write", "at": at,
                           "raw_hex": packet.hex()})
                return
            for start in range(2, len(params), stride):
                self.write(params[start], address, params[start + 1:start + stride], at)
        elif instruction == 0x82 and len(params) >= 3:
            for target in params[2:]:
                self.pending[target] = (params[0], params[1], at)
        else:
            self.emit({"kind": "instruction", "at": at, "id": device,
                       "instruction": instruction, "raw_hex": params.hex()})

    def receive(self, packet: bytes, at: float) -> None:
        device, status, data = packet[2], packet[4], packet[5:-1]
        request = self.pending.pop(device, None)
        if device in self.status:
            self.status[device] = status
        event = {"kind": "reply", "at": at, "id": device,
                 "status": status, "raw_hex": data.hex()}
        if request:
            address, width, sent_at = request
            event.update(address=address, request_at=sent_at,
                         response_ms=(at - sent_at) * 1000)
            if len(data) == width:
                if device in IDS:
                    event["fields"] = self.fields(address, data)
                    if status == 0:
                        self.update(self.observed[device], address, data, at)
            else:
                event["length_mismatch"] = True
        self.emit(event)

    @staticmethod
    def update(memory, address: int, data: bytes, at: float) -> None:
        for index, byte in enumerate(data, address):
            memory[index] = (byte, at)

    @staticmethod
    def fields(address: int, data: bytes) -> dict:
        result = {}
        for name, (start, size, sign_bit) in REGISTERS.items():
            if address <= start and start + size <= address + len(data):
                result[name] = decoded(data[start - address:start - address + size], sign_bit)
        return result

    def snapshot(self, at: float) -> dict:
        result = {}
        for device in IDS:
            row = {"observed": {}, "commanded": {}, "age_ms": {},
                   "command_age_ms": {}, "status": self.status[device]}
            for source, ages, memory in (
                ("observed", "age_ms", self.observed[device]),
                ("commanded", "command_age_ms", self.commanded[device]),
            ):
                for name, (start, size, sign_bit) in REGISTERS.items():
                    if all(index in memory for index in range(start, start + size)):
                        values = [memory[index] for index in range(start, start + size)]
                        row[source][name] = decoded(bytes(x[0] for x in values), sign_bit)
                        row[ages][name] = round((at - min(x[1] for x in values)) * 1000, 3)
            ticks = row["observed"].get("position56")
            row["encoder_degrees"] = None if ticks is None else ticks * 360 / 4096
            result[device] = row
        return result


class TraceParser:
    prefix = re.compile(r"^(?:(?:\[pid\s+)?(\d+)\]?\s+)?(\d+\.\d+)\s+(.*)$")
    call = re.compile(r'(read|write)\((\d+),\s*"((?:\\x[0-9a-fA-F]{2})*)",\s*\d+\)\s*=\s*(-?\d+)')

    def __init__(self):
        self.pending = {}

    def parse(self, line: str):
        match = self.prefix.match(line.strip())
        if not match:
            return None
        thread, at, body = match.groups()
        if "<unfinished ...>" in body:
            self.pending[thread] = body.split("<unfinished ...>")[0]
            return None
        if body.startswith("<... "):
            prefix = self.pending.pop(thread, None)
            if prefix is None or "resumed>" not in body:
                return None
            body = prefix + body.split("resumed>", 1)[1]
        match = self.call.match(body)
        if not match:
            return None
        operation, _fd, escaped, count = match.groups()
        count = int(count)
        if count <= 0:
            return None
        data = bytes.fromhex(escaped.replace("\\x", ""))
        if len(data) < count:
            raise ValueError("strace truncated serial data; increase -s")
        return ("rx" if operation == "read" else "tx", data[:count], float(at))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyS0")
    parser.add_argument("--pid", type=int, help="robotd PID; default: systemd MainPID")
    parser.add_argument("--rate", type=float, default=20, help="snapshot Hz, not forced bus read rate")
    parser.add_argument("--duration", type=float, default=300)
    parser.add_argument("--wait", type=float, default=120, help="seconds to wait for robotd")
    parser.add_argument("--out", type=Path, default=Path("/tmp") / time.strftime("microduck-trace-%Y%m%d-%H%M%S"))
    args = parser.parse_args()
    if not 0 < args.rate <= 200 or args.duration <= 0 or args.wait < 0:
        parser.error("rate must be 0..200 Hz; duration positive; wait nonnegative")
    if sys.platform != "linux" or not shutil.which("strace"):
        parser.error("run on the Linux board with strace installed")
    deadline = time.monotonic() + args.wait
    pid = args.pid or 0
    while not pid:
        answer = subprocess.run(["systemctl", "show", "robotd", "--property=MainPID", "--value"],
                                capture_output=True, text=True, check=True)
        pid = int(answer.stdout.strip() or "0")
        if not pid:
            if time.monotonic() >= deadline:
                parser.error("robotd is stopped; recorder never starts or restarts it")
            print("Waiting for robotd (no motor commands)...", flush=True)
            time.sleep(1)
    port = str(Path(args.port).resolve(strict=True))
    args.out.mkdir(parents=True, exist_ok=False)
    trace_path = args.out / "serial.strace"
    command = ["strace", "-f", "-q", "-ttt", "-xx", "-s", "4096",
               "-e", "trace=read,write", "-P", port, "-o", str(trace_path), "-p", str(pid)]
    metadata = {"schema": "microduck.servo-trace.v1", "pid": pid, "port": port,
                "snapshot_hz": args.rate, "duration_s": args.duration, "command": command,
                "note": "Passive ptrace may add latency. No serial open, register writes, or service control. "
                        "commanded means sent, not confirmed. Angles are unwrapped encoder degrees, not joint zeros."}
    (args.out / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    stop = False

    def interrupted(_signum, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    with (args.out / "strace-stderr.txt").open("w") as errors, \
            gzip.open(args.out / "events.jsonl.gz", "wt") as events, \
            gzip.open(args.out / "snapshots.jsonl.gz", "wt") as snapshots:
        def emit(event):
            events.write(json.dumps(event, separators=(",", ":")) + "\n")

        bus, lines = BusRecorder(emit), TraceParser()
        tracer = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=errors)
        started = next_sample = time.monotonic()
        ready = False
        count = 0
        print("Attaching serial trace; output:", args.out, flush=True)
        try:
            while not trace_path.exists() and tracer.poll() is None and not stop:
                time.sleep(.01)
            if not trace_path.exists():
                raise RuntimeError("strace did not attach; inspect strace-stderr.txt")
            with trace_path.open() as raw:
                partial = ""
                while not stop and time.monotonic() - started < args.duration:
                    # Bound work per turn so a busy port cannot starve 20 Hz snapshots.
                    for _ in range(500):
                        fragment = raw.readline()
                        if not fragment:
                            break
                        partial += fragment
                        if not partial.endswith("\n"):
                            break
                        parsed = lines.parse(partial)
                        partial = ""
                        if parsed:
                            direction, data, at = parsed
                            bus.feed(direction, data, at)
                    now = time.monotonic()
                    if now >= next_sample:
                        at = time.time()
                        snapshots.write(json.dumps({"at": at, "monotonic": now,
                            "late_ms": round((now - next_sample) * 1000, 3),
                            "joints": bus.snapshot(at)}, separators=(",", ":")) + "\n")
                        count += 1
                        next_sample += 1 / args.rate
                        if next_sample < now:
                            next_sample = now + 1 / args.rate
                    if not ready and any(bus.observed.values()):
                        ready = True
                        print("READY: recording actual commands + feedback. You may operate Studio now.", flush=True)
                    if tracer.poll() is not None:
                        raise RuntimeError("strace exited; robotd may have stopped. Inspect strace-stderr.txt")
                    time.sleep(.002)
        finally:
            if tracer.poll() is None:
                tracer.send_signal(signal.SIGINT)
                try:
                    tracer.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    tracer.kill()
                    tracer.wait()
            elapsed = time.monotonic() - started
            print(f"Stopped: {count} snapshots, {count / max(elapsed, .001):.2f} Hz; "
                  f"{bus.packet_count} packets. robotd was not stopped or restarted.", flush=True)
    if not ready:
        raise RuntimeError("no servo register feedback captured; do not use this recording as evidence")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f"record-feetech: {exc}", file=sys.stderr)
        raise SystemExit(1)
