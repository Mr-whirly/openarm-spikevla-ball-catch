"""Bounded read-only DaMiao/OpenArm status queries using Python SocketCAN.

Default is dry-run. --read sends only status refresh (0xCC) and selected
parameter reads (0x33), always to 0x7FF. There is no motor-control path.
Protocol source: enactic/openarm_can 26b266ae90c36ead9f84dcba2d747c4762a94c18.
"""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import socket
import struct
import subprocess
import time
from zoneinfo import ZoneInfo

ROOT = Path(__file__).resolve().parents[1]
SOURCE_COMMIT = "26b266ae90c36ead9f84dcba2d747c4762a94c18"
RIDS = {7: "MST_ID", 8: "ESC_ID", 13: "hw_ver", 14: "sw_ver",
        21: "PMAX", 22: "VMAX", 23: "TMAX", 35: "can_br"}
STATUSES = {0: "DISABLED", 1: "ENABLED", 8: "OVERVOLTAGE", 9: "UNDERVOLTAGE",
            10: "OVERCURRENT", 11: "MOS_OVERHEAT", 12: "COIL_OVERHEAT",
            13: "COMMUNICATION_LOST", 14: "OVERLOAD"}
BAUD_CODES = {0: 125000, 1: 200000, 2: 250000, 3: 500000, 4: 1000000,
              5: 2000000, 6: 2500000, 7: 3200000, 8: 4000000, 9: 5000000,
              10: 8000000, 11: 10000000}


def payload(motor_id, rid=None):
    if type(motor_id) is not int or not 1 <= motor_id <= 8:
        raise ValueError("Read-only probe is limited to motor IDs 1..8")
    if rid is not None and rid not in RIDS:
        raise ValueError("Parameter is outside the read-only allowlist")
    return bytes((motor_id, 0, 0xCC if rid is None else 0x33,
                  0 if rid is None else rid, 0, 0, 0, 0))


def packet(data, fd):
    # Revalidate the exact wire format before every transmission.
    if len(data) != 8 or data != payload(data[0], None if data[2] == 0xCC else data[3]):
        raise ValueError("Rejected non-allowlisted packet")
    if fd:
        return struct.pack("=IBBBB64s", 0x7FF, 8, 1, 0, 0, data)  # CANFD_BRS
    return struct.pack("=IB3x8s", 0x7FF, 8, data)


def interface_state(name):
    return json.loads(subprocess.check_output(
        ["/usr/sbin/ip", "-j", "-details", "-statistics", "link", "show", "dev", name], text=True))[0]


def check_interface(name):
    info = interface_state(name)
    if "UP" not in info.get("flags", []):
        raise RuntimeError(f"{name} is down; administrator must configure it first")
    can = info["linkinfo"]["info_data"]
    if info["mtu"] != 72 or can.get("bittiming", {}).get("bitrate") != 1000000 or can.get("data_bittiming", {}).get("bitrate") != 5000000:
        raise RuntimeError(f"{name} does not match reviewed 1 Mbps / 5 Mbps FD configuration")
    if can.get("state") == "BUS-OFF":
        raise RuntimeError(f"{name} is BUS-OFF")
    return info


def receive(sock, seconds, records):
    received = []
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        sock.settimeout(max(0.001, deadline - time.monotonic()))
        try:
            raw = sock.recv(72)
        except socket.timeout:
            break
        if len(raw) not in (16, 72):
            continue
        can_id, length = struct.unpack_from("=IB", raw)
        if length > (8 if len(raw) == 16 else 64):
            continue
        data = raw[8:8 + length]
        row = {"monotonic_ns": time.monotonic_ns(), "direction": "rx",
               "can_id": can_id & socket.CAN_EFF_MASK,
               "can_id_hex": hex(can_id & socket.CAN_EFF_MASK),
               "error_frame": bool(can_id & socket.CAN_ERR_FLAG),
               "extended": bool(can_id & socket.CAN_EFF_FLAG),
               "remote": bool(can_id & socket.CAN_RTR_FLAG),
               "fd": len(raw) == 72, "data_hex": data.hex()}
        records.append(row)
        received.append(row)
        if row["error_frame"] and row["can_id"] & 0x40:
            raise RuntimeError("CAN BUS-OFF reported; stopped transmitting queries")
    return received


def read_control_mode(sock, motor_id):
    """Independent, read-only RID 10 query used by actuator preflight."""
    if type(motor_id) is not int or not 1 <= motor_id <= 8:
        raise ValueError("Expected OpenArm motor ID 1..8")
    request = bytes((motor_id, 0, 0x33, 10, 0, 0, 0, 0))
    sock.send(struct.pack("=IB3x8s", 0x7ff, 8, request))
    for frame in receive(sock, .1, []):
        data = bytes.fromhex(frame["data_hex"])
        if (frame["can_id"] == 0x10 + motor_id and not frame["error_frame"] and not frame["extended"]
                and not frame["remote"] and len(data) == 8 and data[:4] == request[:4]):
            return int.from_bytes(data[4:], "little")
    raise RuntimeError(f"读取 ID{motor_id} 控制模式超时")


def decode_state(data):
    return {"status_code": data[0] >> 4, "status": STATUSES.get(data[0] >> 4, "UNKNOWN"),
            "position_raw": (data[1] << 8) | data[2],
            "velocity_raw": (data[3] << 4) | (data[4] >> 4),
            "torque_raw": ((data[4] & 15) << 8) | data[5],
            "temperature_mos_c": data[6], "temperature_rotor_c": data[7]}


def transact(sock, motor_id, records, rid=None, fd=False, expected_response_id=None):
    data = payload(motor_id, rid)
    sock.send(packet(data, fd))
    records.append({"monotonic_ns": time.monotonic_ns(), "direction": "tx",
                    "can_id": 0x7FF, "can_id_hex": "0x7ff", "fd": fd,
                    "fd_brs": fd, "data_hex": data.hex(), "motor_id": motor_id,
                    "operation": "refresh_state" if rid is None else "read_parameter", "rid": rid})
    for row in receive(sock, 0.1, records):
        if row["error_frame"] or row["extended"] or row["remote"]:
            continue
        if expected_response_id is not None and row["can_id"] != expected_response_id:
            continue
        data = bytes.fromhex(row["data_hex"])
        if len(data) != 8:
            continue
        if rid is not None:
            if data[:4] == payload(motor_id, rid)[:4]:
                value = struct.unpack("<f" if rid in (21, 22, 23) else "<I", data[4:])[0]
                if isinstance(value, float) and not math.isfinite(value):
                    value = None
                return {"rid": rid, "value": value, "response_can_id": row["can_id"], "frame": row}
        elif (data[0] & 15) == motor_id and data[0] >> 4 in STATUSES and row["can_id"] != 0x7FF:
            return dict(decode_state(data), response_can_id=row["can_id"], frame=row)
    return None


def probe(name):
    result = {"before": check_interface(name), "frames": [], "motors": []}
    try:
        with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
            sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
            sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
            sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, struct.pack("=I", 0x1FFFFFFF))
            sock.bind((name,))
            receive(sock, 0.3, result["frames"])
            for motor_id in range(1, 9):
                state = transact(sock, motor_id, result["frames"], fd=True)
                if state is None:
                    state = transact(sock, motor_id, result["frames"], fd=False)
                params = {}
                # Parameter reads use Classic CAN frames, matching official param_io.cpp.
                for rid in (35, 7, 8, 21, 22, 23, 13, 14):
                    reply = transact(sock, motor_id, result["frames"], rid=rid)
                    if reply is not None:
                        params[RIDS[rid]] = reply
                    if rid == 7 and not params and state is None:
                        break
                motor = {"motor_id": motor_id, "state": state, "parameters": params,
                         "routing_verified": False}
                if state and "MST_ID" in params and "ESC_ID" in params:
                    motor["routing_verified"] = params["MST_ID"]["value"] == state["response_can_id"] and params["ESC_ID"]["value"] == motor_id
                if "can_br" in params:
                    code = params["can_br"]["value"]
                    motor["motor_reported_bitrate_code"] = code
                    motor["motor_reported_data_or_classic_bitrate"] = BAUD_CODES.get(code)
                scales = [params.get(key, {}).get("value") for key in ("PMAX", "VMAX", "TMAX")]
                if state and motor["routing_verified"] and all(isinstance(v, (int, float)) and math.isfinite(v) and v > 0 for v in scales):
                    state["position_rad"] = (state["position_raw"] / 65535 * 2 - 1) * scales[0]
                    state["velocity_rad_s"] = (state["velocity_raw"] / 4095 * 2 - 1) * scales[1]
                    state["torque_nm"] = (state["torque_raw"] / 4095 * 2 - 1) * scales[2]
                result["motors"].append(motor)
                print(f"{name} ID {motor_id}: {state['status'] if state else 'NO_STATE_REPLY'}; "
                      f"can_br={motor.get('motor_reported_bitrate_code', 'unread')} "
                      f"routing_verified={motor['routing_verified']}", flush=True)
    except (OSError, RuntimeError) as error:
        result["error"] = repr(error)
    result["after"] = interface_state(name)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--read", action="store_true", help="send only the reviewed read-only queries")
    parser.add_argument("--interfaces", nargs="+", choices=("can0", "can1"), default=["can0", "can1"])
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    now = datetime.now(ZoneInfo("Asia/Shanghai"))
    if not args.read:
        print(json.dumps({"dry_run": True, "interfaces": args.interfaces, "can_id": "0x7ff",
                          "state_payload_id1": payload(1).hex(), "allowed_read_parameters": RIDS,
                          "no_enable_disable_zero_or_motion": True}, indent=2))
        return
    result = {"checked_at": now.isoformat(), "source_commit": SOURCE_COMMIT,
              "scope": "read-only motor refresh and parameter reads; no enable/disable/zero/control/parameter-write",
              "left_right_arm_mapping": "not physically verified", "interfaces": {}}
    destination = args.out or ROOT / f"reports/motor_status_{now:%Y%m%d_%H%M%S}.json"
    try:
        for name in dict.fromkeys(args.interfaces):
            result["interfaces"][name] = probe(name)
    finally:
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
        print(destination, flush=True)


if __name__ == "__main__":
    main()
