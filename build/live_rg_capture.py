import csv, runpy, sys, time
from pathlib import Path
sys.path.insert(0, str(Path("user/rtt").resolve()))
import righting_log

def record(ch, path, timeout):
    path = Path(path)
    path.parent.mkdir(exist_ok=True)
    stop = Path("righting_records/rg_180537_end.flag")
    count = bad = 0
    pending = b""
    prev = None
    with path.open("x", newline="", encoding="utf8") as f, path.with_suffix(".log").open("xb") as log:
        writer = csv.writer(f)
        writer.writerow([v for group in righting_log.FIELDS.values() for v in group])
        f.flush()
        print("Listening",path)
        live = False
        check = time.monotonic()
        while True:
            data = ch.read()
            if data:
                log.write(data)
                log.flush()
                lines = (pending + bytes(data)).split(b"\n")
                pending = lines.pop()
                for line in lines:
                    if not live and line.startswith((b"LR ", b"RG ", b"RUN ")):
                        print(line.decode("ascii","replace"))
                        live = True
                    if not line.startswith(b"RG "):
                        continue
                    try:
                        row = righting_log.parse_record(line)
                    except (KeyError, ValueError):
                        bad += 1
                        if bad == 1: print("Malformed",line)
                        continue
                    writer.writerow(row)
                    f.flush()
                    count += 1
                    state = row[1],row[2],row[13],row[16],row[17]
                    if state != prev:
                        print(count,row[0],state,"pitch",row[18],"drops",row[-1])
                        prev = state
            else:
                time.sleep(.002)
            if time.monotonic() >= check:
                if stop.exists(): break
                check = time.monotonic()+.1
    print("Saved",count,"malformed",bad)

righting_log.capture = record
from pyocd.core.helpers import ConnectHelper
connect = ConnectHelper.session_with_chosen_probe
def attach(**kw):
    kw.update(frequency=1000000, blocking=False, options={"cmsis_dap.prefer_v1": True})
    return connect(**kw)
ConnectHelper.session_with_chosen_probe = staticmethod(attach)
runpy.run_path("user/rtt/read_rtt.py",run_name="__main__")
