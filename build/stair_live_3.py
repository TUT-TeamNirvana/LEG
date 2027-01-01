import sys, runpy, time
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0, str(Path("user/rtt").resolve()))
import stair_log
original = stair_log.capture
stop = Path(sys.argv[sys.argv.index("--stair")+1]).with_suffix(".stop")

def capture(rtt, path, timeout):
    ch = rtt.up_channels[3]
    print("Channel 3", ch.name, ch.size, path, flush=True)
    check = 0
    def read():
        nonlocal check
        if time.monotonic() >= check:
            if stop.exists():
                raise KeyboardInterrupt
            check = time.monotonic()+0.1
        return ch.read()
    wrapped = SimpleNamespace(size=ch.size, read=read)
    original(SimpleNamespace(up_channels=[None,None,None,wrapped]),path,timeout)

stair_log.capture = capture
runpy.run_path("user/rtt/read_rtt.py",run_name="__main__")
