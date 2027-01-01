import sys,time
from pathlib import Path
from types import SimpleNamespace
from contextlib import ExitStack
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.debug.rtt import RTTControlBlock
sys.path.insert(0,str(Path('user/rtt').resolve()))
import stair_log
path=Path(sys.argv[1])
stop=path.with_suffix('.stop')
with open('build/cmake/Debug/Balanced-infantry.elf','rb') as f:
    elf=ELFFile(f)
    address=elf.get_section_by_name('.symtab').get_symbol_by_name('_SEGGER_RTT')[0]['st_value']
    segments=[(s['p_paddr'],s.data()) for s in elf.iter_segments() if s['p_type']=='PT_LOAD' and s['p_filesz'] and 0x08000000<=s['p_paddr']<0x08100000]
stack=ExitStack()
ch=None
first=True
verified=False
def read():
    global ch,first,verified
    if first:
        first=False
        return b''
    while not stop.exists():
        try:
            if ch is None:
                session=ConnectHelper.session_with_chosen_probe(unique_id='7afc8f2e',blocking=False,target_override='stm32h723xx',connect_mode='attach',frequency=2000000,auto_unlock=False,resume_on_disconnect=False)
                if session is None:raise RuntimeError('CMSIS-DAP disconnected')
                stack.enter_context(session)
                if not verified:
                    if not segments:raise SystemExit('ELF contains no flash segments')
                    for base,data in segments:
                        for i in range(0,len(data),4096):
                            if bytes(session.target.read_memory_block8(base+i,len(data[i:i+4096])))!=data[i:i+4096]:
                                raise SystemExit(f'Flash mismatch at {base+i:#x}')
                    verified=True
                    print('Flash verified against ELF',flush=True)
                rtt=RTTControlBlock.from_target(session.target,address=address,size=0)
                rtt.start()
                channel=rtt.up_channels[3]
                if channel.size!=32768 or channel.name!='STAIR':raise RuntimeError('waiting for STAIR')
                ch=channel
                print('RTT 3 reconnected at 2 MHz',flush=True)
            return ch.read()
        except Exception as exc:
            print('retry:',str(exc)[:140],flush=True)
            ch=None
            try:stack.close()
            except Exception:pass
            time.sleep(1)
    raise KeyboardInterrupt
with stack:
    stair_log.capture(SimpleNamespace(up_channels=[None]*3+[SimpleNamespace(size=32768,read=read)]),path,float('inf'))
