"""Decode LR chassis ST01 and ST02 streams from SEGGER RTT channel 3."""
import csv
import struct
import time

FRAME = struct.Struct("<4s4I8B2h41f")
FRAME2 = struct.Struct("<4s4I8B2h47f2H3Bx")
EXTRA = ("filtered_speed approach_cmd left_mps right_mps left_forward_nm right_forward_nm "
         "stall_ms impact_ms hit_kind stall_mask stall_candidate").split()
GATES = ("stall_ready stall_cmd_ok stall_left_slow stall_right_slow stall_body_slow "
         "stall_left_load stall_right_load").split()
FIELDS = (
    "seq ms dropped stage_ms stage fault flags source owner last_gate step_cm rl_phase "
    "wheel_left_counts wheel_right_counts vx_cmd height_cmd confidence speed ax az "
    "pitch_down roll wy kf_dx wheel_dx wheel_gap length_l length_r angle_l angle_r "
    "length_ref angle_ref forward wheel_x clearance load_l load_r q3 q4 q2 q1 "
    "dq3 dq4 dq2 dq1 wheel_left_rad_s wheel_right_rad_s cmd1 cmd2 cmd3 cmd4 "
    "torque1 torque2 torque3 torque4"
).split()
BITS = "drive armed moving detecting contact support landed local_test".split()


def capture(rtt, path, timeout):
    if len(rtt.up_channels) < 4 or rtt.up_channels[3].size < FRAME.size:
        raise SystemExit("STAIR channel unavailable. Check firmware and task startup.")
    channel = rtt.up_channels[3]
    pending = bytearray()
    previous = status = None
    count = 0
    with open(path, "x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow([*FIELDS, *BITS, "missing", "version", *EXTRA, *GATES])
        stream.flush()
        channel.read()
        print("Listening for ST01/ST02 on RTT 3", flush=True)
        end = time.monotonic() + timeout
        try:
            while time.monotonic() < end:
                data = channel.read()
                if not data:
                    time.sleep(0.002)
                    continue
                pending.extend(data)
                offset = 0
                while len(pending) - offset >= 4:
                    magic = pending[offset:offset+4]
                    if magic not in (b"ST01", b"ST02"):
                        raise SystemExit("Unexpected stair frame. Check firmware version and RTT readers.")
                    frame = FRAME2 if magic == b"ST02" else FRAME
                    if len(pending) - offset < frame.size:
                        break
                    _, *row = frame.unpack_from(pending, offset)
                    offset += frame.size
                    extra = row[len(FIELDS):] or [None] * len(EXTRA)
                    kind, mask, candidate = extra[-3:]
                    gates = [None if mask is None else (mask >> i) & 1 for i in range(len(GATES))]
                    seq, ms, dropped, _, stage, fault, flags = row[:7]
                    bits = [(flags >> i) & 1 for i in range(len(BITS))]
                    missing = 0 if previous is None else (seq - previous - 1) & 0xffffffff
                    writer.writerow([*row[:len(FIELDS)], *bits, missing, magic.decode(), *extra, *gates])
                    previous = seq
                    count += 1
                    state = (stage, fault, flags & 7, kind)
                    if status != state:
                        status = state
                        print(f"{ms} stage={stage} fault={fault} drive={bits[0]} "
                              f"armed={bits[1]} moving={bits[2]} hit={kind} "
                              f"stall_ms={extra[6]} mask={mask} dropped={dropped}", flush=True)
                        stream.flush()
                    elif count % 250 == 0:
                        stream.flush()
                del pending[:offset]
        except KeyboardInterrupt:
            pass
    print(f"Saved {count} stair frames to {path}")
