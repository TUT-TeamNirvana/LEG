"""Decode continuous MN01 chassis observations from RTT up-channel 4."""
import csv
import math
import struct
import time

FRAME = struct.Struct("<4s4I12B29f")
META = "seq ms dropped state_tick mode state source owner model_mask online_mask imu_finite period_ms output_gate stair_stage stair_fault".split()
FLOATS = ("q_la q_lb q_ra q_rb dq_la dq_lb dq_ra dq_rb "
          "torque_la torque_lb torque_ra torque_rb cmd_la cmd_lb cmd_ra cmd_rb "
          "length_l length_r local_angle_l local_angle_r length_rate_l length_rate_r "
          "pitch_down roll wy left_mps right_mps ax az").split()
DERIVED = "world_angle_l world_angle_r support_proxy_l support_proxy_r".split()


def capture(rtt, path, timeout):
    if len(rtt.up_channels) < 5 or rtt.up_channels[4].size < FRAME.size:
        raise SystemExit("Manual RTT channel 4 unavailable. Check flashed firmware.")
    channel = rtt.up_channels[4]
    pending = bytearray()
    previous = None
    count = 0
    with open(path, "x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow([*META, *FLOATS, "missing", "version", *DERIVED])
        stream.flush()
        channel.read()  # discard observations buffered before capture
        print("Listening for MN01 on RTT channel 4", flush=True)
        end = time.monotonic() + timeout
        try:
            while time.monotonic() < end:
                data = channel.read()
                if not data:
                    time.sleep(.002)
                    continue
                pending.extend(data)
                offset = 0
                while len(pending)-offset >= FRAME.size:
                    if pending[offset:offset+4] != b"MN01":
                        raise SystemExit("Unexpected manual frame. Check firmware and RTT readers.")
                    frame = FRAME.unpack_from(pending, offset)
                    offset += FRAME.size
                    meta = frame[1:16]
                    values = frame[17:]  # skip the reserved metadata byte
                    seq, model, online, imu = meta[0], meta[8], meta[9], meta[10]
                    missing = 0 if previous is None else (seq-previous-1) & 0xffffffff
                    # Models and motor feedback can be invalid independently.
                    valid_l = bool(model & 1) and (online & 3) == 3
                    valid_r = bool(model & 2) and (online & 12) == 12
                    p, left, right = values[22], values[18], values[19]
                    a_l = math.remainder(p+left+math.pi/2,2*math.pi) if valid_l and imu else None
                    a_r = math.remainder(p-right-math.pi/2,2*math.pi) if valid_r and imu else None
                    support_l = (values[9]-values[8])/2 if valid_l else None
                    support_r = (values[10]-values[11])/2 if valid_r else None
                    writer.writerow([*meta, *values, missing, "MN01", a_l, a_r, support_l, support_r])
                    if count == 0:
                        print(f"First MN01 sample ms={meta[1]}", flush=True)
                    previous = seq
                    count += 1
                    if count % 100 == 0:
                        stream.flush()
                del pending[:offset]
        except KeyboardInterrupt:
            pass
    print(f"Saved {count} manual frames to {path}", flush=True)
