import hashlib
from pathlib import Path
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
paths=['build/cmake/Debug/Balanced-infantry.elf','build/codex-task-check2/Balanced-infantry.elf','MDK-ARM/Balanced-infantry/Balanced-infantry.axf']
s=ConnectHelper.session_with_chosen_probe(target_override='stm32h723xx',connect_mode='attach',frequency=4000000,auto_unlock=False,resume_on_disconnect=False)
with s:
 t=s.target;print('state',t.get_state())
 for p in paths:
  try:
   with open(p,'rb') as f:
    e=ELFFile(f);segs=[(x['p_paddr'],x.data()) for x in e.iter_segments() if x['p_type']=='PT_LOAD' and x['p_filesz'] and 0x08000000<=x['p_paddr']<0x08100000]
    h1=hashlib.sha256();h2=hashlib.sha256();same=total=0;first=None
    for addr,data in segs:
     for i in range(0,len(data),4096):
      want=data[i:i+4096];got=bytes(t.read_memory_block8(addr+i,len(want)));h1.update(want);h2.update(got);total+=len(want);same+=sum(a==b for a,b in zip(want,got))
      if first is None and want!=got:first=hex(addr+i+next(j for j,(a,b) in enumerate(zip(want,got)) if a!=b))
    print(p,'bytes',total,'same',same,'first_diff',first,'elf_sha256',h1.hexdigest(),'flash_sha256',h2.hexdigest(),flush=True)
  except Exception as e:print(p,'ERROR',repr(e),flush=True)
