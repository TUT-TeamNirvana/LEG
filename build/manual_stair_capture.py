import sys,time,csv,struct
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
imu=None
imu_first=True
imu_buf=bytearray()
imu_packet=struct.Struct('<4s4I26f')
imu_file=path.with_name(path.stem+'_imu.csv').open('x',newline='',encoding='utf8')
imu_writer=csv.writer(imu_file)
imu_writer.writerow(('ms updates stable converged tempC gx gy gz ax ay az qw qx qy qz bx by bz cx cy cz yaw pitch roll wx wy wz lax lay laz imu_version').split())
imu_file.flush()
imu_count=0
ch=None
first=True
verified=False
def read():
    global ch,first,verified,imu,imu_first,imu_count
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
                imu=rtt.up_channels[2]
                imu_first=True
                print('RTT 3 reconnected at 2 MHz',flush=True)
            data=ch.read()
            if imu.size>=imu_packet.size:
                b=imu.read()
                if imu_first:imu_first=False
                else:
                    imu_buf.extend(b)
                    while len(imu_buf)>=imu_packet.size:
                        if imu_buf[:4] not in (b'IMU1',b'IMU2'):
                            raise SystemExit('Unexpected IMU frame header')
                        version=int(imu_buf[3:4])
                        row=imu_packet.unpack_from(imu_buf)[1:]
                        del imu_buf[:imu_packet.size]
                        imu_writer.writerow((*row,version))
                        imu_count+=1
                        if imu_count==1:print('IMU channel 2 first sample',flush=True)
                        if imu_count%50==0:imu_file.flush()
            return data
        except Exception as exc:
            print('retry:',str(exc)[:140],flush=True)
            ch=None
            try:stack.close()
            except Exception:pass
            time.sleep(1)
    raise KeyboardInterrupt
try:
  with stack:
    stair_log.capture(SimpleNamespace(up_channels=[None]*3+[SimpleNamespace(size=32768,read=read)]),path,float('inf'))


finally:
    imu_file.close()
    print(f'Saved {imu_count} IMU frames to {imu_file.name}',flush=True)
