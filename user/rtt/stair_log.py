"""Decode LR chassis ST01 through ST09 streams from SEGGER RTT channel 3."""
import csv
import struct
import time

FRAME = struct.Struct("<4s4I8B2h41f")
# The last byte was reserved (zero) in earlier ST02 recordings.
FRAME2 = struct.Struct("<4s4I8B2h47f2H4B")
FRAME3 = struct.Struct(FRAME2.format + "fhBx")
FRAME4 = struct.Struct(FRAME3.format + "8h4B")
FRAME5 = struct.Struct(FRAME4.format + "11h2B")
FRAME6 = struct.Struct(FRAME5.format + "12hB3x")
FRAME7 = struct.Struct(FRAME6.format + "4h2B2x")
FRAME8 = struct.Struct(FRAME7.format + "4h2B2x")
FRAME9 = struct.Struct(FRAME8.format + "4h4B")
FRAMES = {b"ST01": FRAME, b"ST02": FRAME2, b"ST03": FRAME3, b"ST04": FRAME4, b"ST05": FRAME5, b"ST06": FRAME6, b"ST07": FRAME7, b"ST08": FRAME8, b"ST09": FRAME9}
SWING = ("swing_path swing_tuck transition_stable_ms entry_vx_mps entry_flags "
         "transfer_checks swing_checks swing_tuck_allowed").split()
CAPTURE2 = ("position_uncertainty_m wheel_skew_mps reference_progress capture_drive motion_reason capture_reason").split()
MOTION = ("raw_forward_m speed_disagreement_mps motion_speed_mps geometry_residual_m motion_valid geometry_state").split()
ALLOC = ("leg_rate_l_mps leg_rate_r_mps leg_pred_l_m leg_pred_r_m brake_l brake_r "
         "support_req_l_nm support_req_r_nm support_out_l_nm support_out_r_nm "
         "swing_out_l_nm swing_out_r_nm hold_ref").split()
LEVEL = ("stance_l_nm stance_r_nm down_l_nm down_r_nm transfer_margin_m ba_gap_m hip_x_m "
         "world_error_rad relative_error_rad push_nm leg_lead_rad gate_mask transferred").split()
CAPTURE = ("pitch_ref pitch_rate_ref pitch_pred pitch_used preload_ratio_l preload_ratio_r "
           "preload_left_nm preload_right_nm capture_phase limit_mask period_ms free_kib").split()
DERIVED = ("wheel_saturated swing_tau_left_nm swing_tau_right_nm "
           "support_tau_left_nm support_tau_right_nm").split()
SUPPORT = ("com_margin_m", "contact_wheel_mNm", "retract_allowed")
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
        writer.writerow([*FIELDS, *BITS, "missing", "version", *EXTRA, *GATES, "fast_stall_ms",
                         *SUPPORT, *CAPTURE, *DERIVED, *LEVEL, *ALLOC, *MOTION, *CAPTURE2, *SWING])
        stream.flush()
        channel.read()
        print("Listening for ST01 through ST09 on RTT 3", flush=True)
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
                    magic = bytes(pending[offset:offset+4])
                    frame = FRAMES.get(magic)
                    if frame is None:
                        raise SystemExit("Unexpected stair frame. Check firmware version and RTT readers.")
                    if len(pending) - offset < frame.size:
                        break
                    _, *row = frame.unpack_from(pending, offset)
                    offset += frame.size
                    if frame is FRAME9:
                        swing = row[-len(SWING):]
                        del row[-len(SWING):]
                        swing[0] /= 1000
                        swing[1] /= 1000
                        swing[3] /= 1000
                    else:
                        swing = [None] * len(SWING)
                    if frame in (FRAME8, FRAME9):
                        capture2 = row[-len(CAPTURE2):]
                        del row[-len(CAPTURE2):]
                        capture2[:4] = [v / 1000 for v in capture2[:4]]
                    else:
                        capture2 = [None] * len(CAPTURE2)
                    if frame in (FRAME7, FRAME8, FRAME9):
                        motion = row[-len(MOTION):]
                        del row[-len(MOTION):]
                        motion[:4] = [v / 1000 for v in motion[:4]]
                    else:
                        motion = [None] * len(MOTION)
                    if frame in (FRAME6, FRAME7, FRAME8, FRAME9):
                        alloc = row[-len(ALLOC):]
                        del row[-len(ALLOC):]
                        alloc[:6] = [v / 1000 for v in alloc[:6]]
                        alloc[6:12] = [v / 100 for v in alloc[6:12]]
                    else:
                        alloc = [None] * len(ALLOC)
                    if frame in (FRAME5, FRAME6, FRAME7, FRAME8, FRAME9):
                        level = row[-len(LEVEL):]
                        del row[-len(LEVEL):]
                        level[:4] = [v / 100 for v in level[:4]]
                        level[4:11] = [v / 1000 for v in level[4:11]]
                    else:
                        level = [None] * len(LEVEL)
                    if frame in (FRAME4, FRAME5, FRAME6, FRAME7, FRAME8, FRAME9):
                        control = row[-len(CAPTURE):]
                        del row[-len(CAPTURE):]
                        control[:8] = [v / 1000 for v in control[:8]]
                    else:
                        control = [None] * len(CAPTURE)
                    if frame in (FRAME3, FRAME4, FRAME5, FRAME6, FRAME7, FRAME8, FRAME9):
                        support = row[-len(SUPPORT):]
                        del row[-len(SUPPORT):]
                    else:
                        support = [None] * len(SUPPORT)
                    fast_ms = row.pop() if frame is not FRAME else None
                    extra = row[len(FIELDS):] or [None] * len(EXTRA)
                    kind, mask, candidate = extra[-3:]
                    gates = [None if mask is None else (mask >> i) & 1 for i in range(len(GATES))]
                    seq, ms, dropped, _, stage, fault, flags = row[:7]
                    bits = [(flags >> i) & 1 for i in range(len(BITS))]
                    missing = 0 if previous is None else (seq - previous - 1) & 0xffffffff
                    # Joint feedback in raw CAN order RB, RA, LA, LB. Use
                    # mirrored half sums and differences, not ground forces.
                    rb, ra, la, lb = row[len(FIELDS)-4:len(FIELDS)]
                    saturated = None if support[1] is None else int(abs(support[1]) >= 500)
                    writer.writerow([*row[:len(FIELDS)], *bits, missing, magic.decode(), *extra, *gates,
                                     fast_ms, *support, *control, saturated, (la+lb)/2, -(ra+rb)/2,
                                     (lb-la)/2, (ra-rb)/2, *level, *alloc, *motion, *capture2, *swing])
                    previous = seq
                    count += 1
                    state = (stage, fault, flags & 7, kind, support[2], level[-1])
                    if status != state:
                        status = state
                        print(f"{ms} stage={stage} fault={fault} drive={bits[0]} "
                              f"armed={bits[1]} moving={bits[2]} hit={kind} "
                              f"stall_ms={extra[6]} fast_ms={fast_ms} mask={mask} "
                              f"step_cm={row[10]} retract={support[2]} limit={control[9]} "
                              f"dropped={dropped}", flush=True)
                        stream.flush()
                    elif count % 250 == 0:
                        stream.flush()
                del pending[:offset]
        except KeyboardInterrupt:
            pass
    print(f"Saved {count} stair frames to {path}")
