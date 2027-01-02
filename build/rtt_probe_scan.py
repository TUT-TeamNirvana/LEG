import time
from pyocd.core.helpers import ConnectHelper
from pyocd.debug.rtt import RTTControlBlock
s=ConnectHelper.session_with_chosen_probe(target_override='stm32h723xx',connect_mode='attach',frequency=4000000,auto_unlock=False,resume_on_disconnect=False)
with s:
 t=s.target
 for addr,size in [(0x20000000,0x20000),(0x24000000,0x50000),(0x30000000,0x20000)]:
  try:
   r=RTTControlBlock.from_target(t,address=addr,size=size); r.start(); print('RTT',hex(addr),[(c.name,c.size) for c in r.up_channels],flush=True); break
  except Exception as e: print('scan',hex(addr),str(e),flush=True)
 else: raise SystemExit('RTT not found')
 end=time.monotonic()+8
 while time.monotonic()<end:
  d=r.up_channels[0].read()
  if d: print(d.decode('ascii',errors='replace'),end='',flush=True)
  time.sleep(.05)
