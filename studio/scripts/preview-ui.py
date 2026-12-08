#!/usr/bin/env python3
"""Local UI-only commissioning fixture. No robotd, serial, EEPROM or system files.

Build frontend first, then: python3 studio/scripts/preview-ui.py --port 18088
Visit /preview/reset?driver=xl330 to reset with the other driver.
All state is in memory; restarting the process discards it.
"""
import argparse
import base64
import hashlib
import json
import math
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[1]
IDS = [20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14]
NAMES = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
         "neck_pitch", "head_pitch", "head_yaw", "head_roll", "mouth",
         "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
HOME = [0, -.0873, -.4579, -.0049, .4530, .3491, .3491, 0, 0, 0,
        0, .0873, .4579, .0049, -.4530]
LOCK = threading.RLock()


class Device:
    def reset(self, driver="feetech1910"):
        self.driver = driver
        self.port = "/dev/ttyS0"
        self.state = dict(
            active=False, simulated=True, calibration_required=True, calibration_error=None,
            calibration_checkpoint=False, reference_prepared=False, zero_offset_editor=None,
            calibration_temporary=False, mode="off", p=20, debug_output_limit=800,
            joint_states=[dict(id=id_, mode="off", target_ticks=None, output_ceiling=1000) for id_ in IDS],
            reference_ticks=None, joint_calibrated=[False]*15,
            mirrored=[False]*15, names=NAMES, reference=HOME, settings=[dict(
                id=id_, direction=None, min_ticks=None, max_ticks=None,
                zero_ticks=2048, offset_ticks=0 if driver == "feetech1910" else None
            ) for id_ in IDS], readings=[dict(
                id=id_, ticks=round(2048+HOME[i]*4096/math.tau),
                offset_ticks=0 if driver == "feetech1910" else None,
                p=20, output_limit=1000, torque=False, voltage=7.4,
                temperature=30, current_raw=0, load_raw=0, error=None,
            ) for i, id_ in enumerate(IDS)],
            candidate=None, sampled_ms=0, error=None, saved=None, moving=False,
            imu_calibration=dict(upright=False, forward=False, left=False, complete=False),
            imu=dict(gyro=[0, 0, 0]), imu_error=None, imu_mount=None, imu_candidate=None,
            speed_rad_s_per_unit=.01, current_ma_per_unit=1.0,
        )

    def hardware(self):
        return dict(active_driver=self.driver, configured_driver=self.driver,
                    restart_required=False, configured_port=self.port, effective_port=self.port,
                    port_override=False, ports=[dict(path=self.port, accessible=True)],
                    normal_p=180, limp_p=40, bus_status="ready", bus_error=None,
                    calibration_required=self.state["calibration_required"], calibration_error=None)

    def debug(self, body):
        op = body.get("op", "status")
        s = self.state
        if op == "enter":
            s.update(active=True, mode="off")
            if self.driver == "xl330" and s["reference_ticks"] is None:
                s["reference_ticks"] = [round(2048+a*4096/math.tau) for a in HOME]
                s["calibration_temporary"] = True
        elif op == "exit":
            s.update(active=False, mode="off")
        elif op == "zero_offsets_prepare":
            if not s["active"]:
                raise ValueError("请先开启调试模式")
            if self.driver == "xl330":
                raise ValueError("XL330 使用固定零位")
            editor = []
            for reading, joint, setting in zip(s["readings"],s["joint_states"],s["settings"]):
                initial = (reading["offset_ticks"]+reading["ticks"]) % 4096-2048
                editor.append(dict(id=reading["id"],start_ticks=reading["ticks"],
                    hardware_offset=reading["offset_ticks"],initial_offset=initial,
                    candidate_offset=initial,target_ticks=reading["ticks"]))
                joint.update(mode="hold",target_ticks=reading["ticks"])
                setting.update(direction=None,min_ticks=None,max_ticks=None)
            s.update(reference_prepared=True,calibration_checkpoint=True,calibration_temporary=True,
                     reference_ticks=None,reference=[0.0]*15,zero_offset_editor=editor,
                     joint_calibrated=[False]*15,mirrored=[False]*15,mode="hold")
        elif op == "zero_offset_preview":
            if not s["zero_offset_editor"] or not s["reference_prepared"]:
                raise ValueError("请先开始零位调节")
            i = IDS.index(body["id"])
            joint = s["zero_offset_editor"][i]
            offset = body["offset"]
            target = joint["start_ticks"]+offset-joint["initial_offset"]
            if not isinstance(offset,int) or not -4095 <= offset <= 4095 or not 0 <= target <= 4095:
                raise ValueError("零位预览超出编码器范围")
            joint.update(candidate_offset=offset,target_ticks=target)
            if s["joint_states"][i]["mode"] != "off":
                s["joint_states"][i].update(mode="hold",target_ticks=target)
                s["readings"][i]["ticks"] = target
        elif op == "zero_offsets_save":
            editor = s["zero_offset_editor"]
            if not editor:
                raise ValueError("请先开始零位调节")
            for reading, joint, setting, candidate in zip(s["readings"],s["joint_states"],s["settings"],editor):
                shift = candidate["hardware_offset"]-candidate["candidate_offset"]
                reading["ticks"] += shift
                reading["offset_ticks"] = candidate["candidate_offset"]
                if joint["target_ticks"] is not None:
                    joint["target_ticks"] += shift
                setting.update(zero_ticks=2048,offset_ticks=candidate["candidate_offset"])
            s.update(zero_offset_editor=None,reference_ticks=[2048]*15,reference=[0.0]*15,
                     calibration_checkpoint=True,calibration_temporary=True)
        elif op == "reference_prepare" and self.driver != "xl330":
            s.update(reference_prepared=True, calibration_checkpoint=True, calibration_temporary=True, reference_ticks=None,
                     joint_calibrated=[False]*15, mirrored=[False]*15)
            for r in s["readings"]:
                r["ticks"] = 2048
        elif op in ("reference_capture", "zero_reference_capture"):
            s["reference"] = [0.0]*15 if op == "zero_reference_capture" else HOME
            s["reference_ticks"] = [r["ticks"] for r in s["readings"]]
        elif op == "simulate_position":
            s["readings"][IDS.index(body["id"])]["ticks"] = body["ticks"]
        elif op == "mode":
            mode = body["mode"]
            if mode not in ("off", "hold"):
                raise ValueError("无效的关节模式")
            s.update(mode=mode, p=body.get("p", s["p"]))
            for joint, reading in zip(s["joint_states"], s["readings"]):
                joint.update(mode=mode, target_ticks=None)
                reading["p"] = s["p"]
        elif op == "gain":
            if not s["active"]:
                raise ValueError("请先开启调试模式")
            p = body["p"]
            if not isinstance(p, int) or isinstance(p, bool) or not 0 <= p <= 254:
                raise ValueError("P 必须是 0～254 的整数")
            id_ = body.get("id")
            if id_ is None:
                s["p"] = p
            for reading in s["readings"]:
                if id_ is None or reading["id"] == id_:
                    reading["p"] = p
        elif op == "joint_mode":
            if not s["active"]:
                raise ValueError("请先开启调试模式")
            mode = body["mode"]
            if mode not in ("off", "hold"):
                raise ValueError("无效的关节模式")
            i = IDS.index(body["id"])
            s["joint_states"][i].update(mode=mode, target_ticks=None)
            if "p" in body:
                s["readings"][i]["p"] = body["p"]
        elif op in ("move_to_limit", "position"):
            i = IDS.index(body["id"])
            joint, reading = s["joint_states"][i], s["readings"][i]
            if not s["active"] or joint["mode"] not in ("hold",):
                raise ValueError("当前关节未准备好移动")
            ticks = body["ticks"]
            settings = s["settings"][i]
            lo = body.get("min_ticks") if op == "move_to_limit" else settings["min_ticks"]
            hi = body.get("max_ticks") if op == "move_to_limit" else settings["max_ticks"]
            if not all(isinstance(value, int) and not isinstance(value, bool) for value in (ticks, lo, hi)) or not 0 <= lo < hi <= 4095:
                raise ValueError("移动限位必须在 0～4095 范围内")
            if reading["error"] or not lo <= reading["ticks"] <= hi or not lo <= ticks <= hi:
                raise ValueError("当前位置或目标位置不在限位区间内")
            # Complete this fake target immediately; every other joint keeps its own state.
            reading["ticks"] = ticks
            joint.update(mode="hold", target_ticks=None)
        elif op == "return_zero":
            captured = s["reference_ticks"] if all(abs(a) < 1e-9 for a in s["reference"]) else None
            goals = [setting["zero_ticks"] if setting["zero_ticks"] is not None else captured[i] if captured else None
                     for i, setting in enumerate(s["settings"])]
            if any(goal is None for goal in goals) or any(j["mode"] == "off" for j in s["joint_states"]):
                raise ValueError("先采集模型零位并启用保持或跟随")
            for joint, reading, target in zip(s["joint_states"], s["readings"], goals):
                reading["ticks"] = target
                joint["target_ticks"] = target
        elif op == "home":
            for i, (joint, reading, setting) in enumerate(zip(s["joint_states"], s["readings"], s["settings"])):
                if joint["mode"] != "off" and setting["zero_ticks"] is not None and setting["direction"]:
                    target = round(setting["zero_ticks"] + HOME[i]*setting["direction"]*4096/math.tau)
                    if not setting["min_ticks"] <= target <= setting["max_ticks"]:
                        raise ValueError("标准站姿超出此关节限位")
                    reading["ticks"] = target
                    joint["target_ticks"] = target
        elif op == "joint_adjustment":
            i = IDS.index(body["id"])
            reading, joint = s["readings"][i], s["joint_states"][i]
            setting = s["settings"][i]
            offset = body.get("offset")
            if offset is not None:
                if reading["offset_ticks"] != body.get("expected_offset"):
                    raise ValueError("hardware offset changed; refresh before saving")
                shift = reading["offset_ticks"]-offset
                reading["ticks"] += shift
                if joint["target_ticks"] is not None:
                    joint["target_ticks"] += shift
                reading["offset_ticks"] = offset
                setting["offset_ticks"] = offset
            setting.update(direction=body["direction"], min_ticks=body["min_ticks"], max_ticks=body["max_ticks"])
            s["joint_calibrated"][i] = True
            if body.get("output_limit") is not None:
                joint["output_ceiling"] = body["output_limit"]
                reading["output_limit"] = min(body["output_limit"],s["debug_output_limit"])
        elif op == "joint_calibration":
            i = IDS.index(body["id"])
            direction = body.get("direction", 1)
            original_base = s["reference_ticks"][i]
            for j in [i] + ([i+10] if i < 5 and body.get("mirror") else []):
                ref = s["reference_ticks"][j]
                if j == i:
                    lo, hi = body["min_ticks"], body["max_ticks"]
                else:
                    base = original_base
                    lo, hi = ref-(body["max_ticks"]-base), ref-(body["min_ticks"]-base)
                zero = round(ref-s["reference"][j]*direction*4096/math.tau)
                # Match the proposed fixed-center coordinate, without touching hardware.
                shift = 2048-zero if self.driver == "feetech1910" else 0
                s["settings"][j].update(direction=direction, zero_ticks=zero+shift,
                                         min_ticks=lo+shift, max_ticks=hi+shift)
                s["reference_ticks"][j] += shift
                s["readings"][j]["ticks"] += shift
                s["joint_calibrated"][j] = True
                s["mirrored"][j] = j != i
        elif op == "imu_pose_capture":
            pose = body["pose"]
            order = ["upright", "forward", "left"]
            index = order.index(pose)
            if not all(s["imu_calibration"][p] for p in order[:index]):
                raise ValueError("请先完成前面的姿态校准")
            for following in order[index + 1:]:
                s["imu_calibration"][following] = False
            s["imu_calibration"][pose] = True
            s["imu_calibration"]["complete"] = pose == "left"
            s["calibration_checkpoint"] = True
            if pose == "left":
                s["imu_mount"] = [1, 0, 0, 0]
        elif op == "imu_capture":
            s["imu_candidate"] = body.get("mount", [1, 0, 0, 0])
        elif op == "imu_save":
            s.update(imu_mount=s["imu_candidate"], imu_candidate=None)
            s["imu_calibration"]["complete"] = True
        elif op == "units":
            for key in ["speed_rad_s_per_unit", "current_ma_per_unit"]:
                s[key] = body[key]
        elif op == "finish":
            s.update(active=False, mode="off", calibration_required=False,
                     calibration_temporary=False, saved="UI preview only")
        if op in ("enter", "exit", "finish"):
            for joint in s["joint_states"]:
                joint.update(mode="off", target_ticks=None)
        s["sampled_ms"] = int(time.monotonic()*1000)
        s["moving"] = any(joint["mode"] == "moving" for joint in s["joint_states"])
        for i, (joint, reading) in enumerate(zip(s["joint_states"], s["readings"])):
            reading["torque"] = s["active"] and joint["mode"] != "off"
        return s


DEVICE = Device()
DEVICE.reset()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *_args):
        pass

    def respond(self, data, content_type="application/json", status=200):
        raw = data if isinstance(data, bytes) else json.dumps(data).encode()
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        path = urlparse(self.path)
        if path.path == "/api/session":
            return self.websocket()
        if path.path == "/preview/reset":
            driver = parse_qs(path.query).get("driver", ["feetech1910"])[0]
            with LOCK:
                DEVICE.reset(driver if driver == "xl330" else "feetech1910")
            self.send_response(302)
            self.send_header("Location", "/#commissioning")
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        if path.path.startswith("/api/"):
            return self.respond([])
        file = ROOT/"assets/duck.bin" if path.path == "/duck.bin" else ROOT/"web-dist"/path.path.lstrip("/")
        if path.path in ("/", "/mouth-axis"):
            file = ROOT/"web-dist/index.html"
        if not file.resolve().is_relative_to(ROOT) or not file.is_file():
            return self.respond(dict(error="not found"), status=404)
        types = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css", ".bin": "application/octet-stream", ".json": "application/json"}
        self.respond(file.read_bytes(), types.get(file.suffix, "application/octet-stream"))

    def do_POST(self):
        if self.path != "/api/debug":
            return self.respond(dict(error="UI fixture only"), status=404)
        body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
        with LOCK:
            self.respond(DEVICE.debug(body))

    def ws_send(self, data):
        raw = json.dumps(data).encode()
        header = bytes([0x81, len(raw)]) if len(raw) < 126 else b"\x81\x7e"+struct.pack("!H", len(raw))
        self.wfile.write(header+raw)
        self.wfile.flush()

    def websocket(self):
        key = self.headers.get("Sec-WebSocket-Key", "")
        digest = base64.b64encode(hashlib.sha1((key+"258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
        self.send_response(101)
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", digest)
        self.end_headers()
        self.close_connection = True
        try:
            while True:
                header = self.rfile.read(2)
                if len(header) != 2 or header[0] & 15 == 8:
                    return
                length = header[1] & 127
                if length == 126:
                    length = struct.unpack("!H", self.rfile.read(2))[0]
                elif length == 127:
                    length = struct.unpack("!Q", self.rfile.read(8))[0]
                if length > 65536:
                    return
                mask = self.rfile.read(4) if header[1] & 128 else b""
                raw = self.rfile.read(length)
                if mask:
                    raw = bytes(v ^ mask[i % 4] for i, v in enumerate(raw))
                if header[0] & 15 != 1:
                    continue
                request = json.loads(raw)
                method, params = request.get("method"), request.get("params", {})
                with LOCK:
                    result = dict(accepted=True)
                    if method == "robot.hardware":
                        result = DEVICE.hardware()
                    elif method == "robot.setHardware":
                        driver = params.get("servo_driver", DEVICE.driver)
                        if driver != DEVICE.driver:
                            DEVICE.reset(driver)
                        DEVICE.port = params.get("port", DEVICE.port)
                        result = DEVICE.hardware()
                    elif method == "robot.health":
                        result = dict(healthy=True)
                    elif method == "robot.policies":
                        result = dict(enabled=False, slots=[])
                    elif method == "robot.skills":
                        result = dict(skills=[])
                    if "id" in request:
                        self.ws_send(dict(jsonrpc="2.0", id=request["id"], result=result))
                    self.ws_send(dict(jsonrpc="2.0", method="robot.state", params=dict(
                        joints=HOME, imu=dict(quat=[1, 0, 0, 0]), policy="UI preview",
                        move=dict(source=None, limited_by=[]),
                        safety=dict(fallen=False, picked_up=False, limp=True))))
        except (ConnectionError, OSError, ValueError):
            return


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=18088)
    args = parser.parse_args()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print(f"UI-only preview: http://127.0.0.1:{args.port}/#commissioning", flush=True)
    print("In-memory fixture; no serial connection or hardware writes.", flush=True)
    server.serve_forever()
