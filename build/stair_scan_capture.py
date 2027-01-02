import sys
from pathlib import Path
sys.path.insert(0,str(Path('user/rtt').resolve()))
from pyocd.core.helpers import ConnectHelper
from pyocd.debug.rtt import RTTControlBlock
import stair_log
s=ConnectHelper.session_with_chosen_probe(target_override='stm32h723xx',connect_mode='attach',frequency=4000000,auto_unlock=False,resume_on_disconnect=False)
if s is None: raise SystemExit('No probe')
with s:
 t=s.target
 print('target',t.get_state(),flush=True)
 r=RTTControlBlock.from_target(t,address=0x20000000,size=0x20000);r.start()
 print('channels',[(c.name,c.size) for c in r.up_channels],flush=True)
 if r.up_channels[3].name!='STAIR': raise SystemExit('Unexpected channel')
 stair_log.capture(r,sys.argv[1],3600)
