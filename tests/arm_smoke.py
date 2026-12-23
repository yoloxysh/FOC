from unicorn import *
from unicorn.arm_const import *
from elftools.elf.elffile import ELFFile
import struct
u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
for a,n in [(0x8000000,0x40000),(0x20000000,0x20000),(0xe0000000,65536),(0x40000000,0x30000)]:u.mem_map(a,n)
with open('project/MDK_V5/objects/FOC.axf','rb') as f:
 e=ELFFile(f)
 s={x.name:x['st_value'] for x in e.get_section_by_name('.symtab').iter_symbols()}
 for p in e.iter_segments():
  if p['p_type']=='PT_LOAD':u.mem_write(p['p_paddr'],p.data())
def rd(a):return int.from_bytes(u.mem_read(a,4),'little')
for k in ['SystemInit','wk_system_clock_config','wk_periph_clock_config','wk_debug_config','wk_nvic_config','wk_timebase_init','wk_gpio_config','wk_delay_ms']:
 u.mem_write(s[k]&~1,bytes.fromhex('7047'))
u.reg_write(UC_ARM_REG_SP,rd(0x8000000))
for k in ['adc_calibration_init_status_get','adc_calibration_status_get']:
 u.mem_write(s[k]&~1,bytes.fromhex('00207047'))
u.emu_start(rd(0x8000004),s['board_start']&~1,count=500000)
assert u.reg_read(UC_ARM_REG_PC)==s['board_start']&~1
def wr(a,v): u.mem_write(a,struct.pack('<I',v))
wr(s['system_core_clock'],240000000)
dest=s['xPortStartScheduler']&~1
u.emu_start(s['board_start'],dest,count=500000)
print(hex(u.reg_read(UC_ARM_REG_PC)),hex(dest))
assert u.reg_read(UC_ARM_REG_PC)==dest
t=rd(s['my_task01_handle'])
assert t and rd(rd(t)+15*4)==s['my_task01_func']&~1
print('PASS task created, entry valid, scheduler reached')

stats=s['board_stats']
assert rd(stats+20)==0
def call(name):
 u.reg_write(UC_ARM_REG_LR,0x8030001)
 u.emu_start(s[name],0x8030000,count=100000)
 assert u.reg_read(UC_ARM_REG_PC)==0x8030000
wr(0x40011008,0x1c00)
for k in range(3100):
 wr(0xe0001004,k*12000)
 for adc in (0x40012400,0x40012800):
  wr(adc,4)
  for j in range(3): wr(adc+0x3c+4*j,2048+j)
 wr(0x40010c08,0x38 if 3<=k<6 or 3097<=k else 0)
 call('ADC1_2_IRQHandler')
 if k<6 or 3097<=k:
  assert rd(0x4000380c)&255==(0x16 if k<3 else 0x46)
  for b in ([0,128] if k<3 else [0,129,128,0,144,0]):
   wr(0x4000380c,b)
   call('SPI2_I2S2EXT_IRQHandler')
assert rd(stats)==3100
print('ADC ticks',rd(stats),'offsets', [rd(s['axis_io']+i*76+48) for i in range(3)])
for t in (0x40012c00,0x40000000,0x40013400):
 assert all(rd(t+0x34+j*4)==0 for j in range(3))
print('PASS: zero PWM compares')

assert all(rd(s['axis_io']+i*76+48)==1 for i in range(3))
def uart(ms):
 wr(s['timebase_ticks'],ms)
 packet=bytearray()
 call('board_service')
 for i in range(64):
  wr(0x40004800,128)
  call('USART3_IRQHandler')
  packet.append(rd(0x40004804)&255)
 assert packet[-4:]==bytes.fromhex('0000807f')
 return list(struct.iter_unpack('<5f',packet[:-4]))
for i,(a,b,r,flags,faults) in enumerate(uart(160)):
 assert a==b==2048+i and abs(r-1.570796)<0.001 and flags==3 and faults==0
wr(stats,rd(stats)+102)
wr(stats+12,rd(stats+12)+5100)
assert all(row[2:]==(0,2,0) for row in uart(180))
assert all(row[2:]==(0,32,0) for row in uart(200))
print('PASS: XY frames, offset calibration, JustFloat, stale feedback')
