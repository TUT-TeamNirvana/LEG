"""Save RG self-righting telemetry from the shared RTT text channel."""
import csv
import time


FIELDS = {
    "t": ("ms",), "stg": ("stage",), "bl": ("blending",),
    "stb": ("stable_ms",), "stl": ("stalled_ms",), "trv": ("travel_mrad",),
    "g": ("gx_milli", "gy_milli", "gz_milli"), "w": ("wx_mrad_s", "wy_mrad_s"),
    "quiet": ("quiet_ms",), "retries": ("assist_count",), "assist": ("assist_active",),
    "mixPermil": ("wheel_mix_permil",), "rb_mNm": ("rollback_mNm",),
    "dir": ("assist_dir",), "sweep": ("sweeping",), "pf_mrad": ("pitch_filtered_mrad",),
    "push_mNm": ("assist_push_mNm",), "q_mrad": ("left_mrad", "right_mrad"),
    "ref_mrad": ("left_ref_mrad", "right_ref_mrad"),
    "goal_mrad": ("left_goal_mrad", "right_goal_mrad"),
    "cmd_mNm": ("cmd_LB_mNm", "cmd_LA_mNm", "cmd_RB_mNm", "cmd_RA_mNm"),
    "fb_mNm": ("fb_LB_mNm", "fb_LA_mNm", "fb_RB_mNm", "fb_RA_mNm"),
    "drops": ("rg_drops",),
}


def parse_record(line):
    fields = dict(pair.split("=", 1) for pair in line.decode("ascii").split()[1:])
    row = []
    for key, columns in FIELDS.items():
        values = fields[key].split(",")
        if len(values) != len(columns):
            raise ValueError(key)
        row.extend(value if key == "stg" else int(value) for value in values)
    return row


def capture(channel, path, timeout):
    channel.read()  # Skip frames from before the capture window.
    pending = b""
    count = invalid = 0
    end = time.monotonic() + timeout
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow([name for names in FIELDS.values() for name in names])
        print(f"Recording RG to {path} for {timeout:g} s", flush=True)
        while time.monotonic() < end:
            data = channel.read()
            if not data:
                time.sleep(0.004)
                continue
            lines = (pending + bytes(data)).split(b"\n")
            pending = lines.pop()
            for line in lines:
                if not line.startswith(b"RG "):
                    continue
                try:
                    row = parse_record(line)
                except (KeyError, ValueError):
                    invalid += 1
                    continue
                writer.writerow(row)
                count += 1
    if not count:
        raise SystemExit(f"No valid RG samples ({invalid} malformed). Check firmware and righting mode.")
    print(f"Saved {count} RG samples to {path}, {invalid} malformed")
