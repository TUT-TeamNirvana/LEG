import time,struct
from pyocd.core.helpers import ConnectHelper
from pyocd.debug.rtt import RTTControlBlock
s=ConnectHelper.session_with_chosen_probe(target_override='stm32h723xx',connect_mode='attach',frequency=4000000,auto_unlock=False,resume_on_disconnect=False)
with s:
 t=s.target; print('target state',t.get_state(),flush=True)
 r=RTTControlBlock.from_target(t,address=0x20000000,size=0x20000);r.start()
 for ch in (r.up_channels[0],r.up_channels[4]): ch.read()
 b=bytearray(); frame=struct.Struct('<4s4I12B29f'); end=time.monotonic()+8; n=0
 while time.monotonic()<end:
  d=r.up_channels[0].read()
  if d: print(d.decode('ascii',errors='replace'),end='',flush=True)
  b.extend(r.up_channels[4].read())
  while len(b)>=frame.size:
   if b[:4]!=b'MN01': del b[0]; continue
   x=frame.unpack_from(b);del b[:frame.size];n+=1
   if n%100==1: print('MANUAL ms',x[2],'model_mask',hex(x[9]),'online_mask',hex(x[10]),'stair_stage',x[14],'fault',x[15],flush=True)
  time.sleep(.02)
 print('fresh manual frames',n,'target state',t.get_state(),flush=True)
