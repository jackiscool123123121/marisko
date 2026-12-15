"""Run the linked SP-1 mixer on Cortex-M4 (pip install unicorn capstone pyelftools).
Usage: python tests/transport_sim.py build/app/zephyr/zephyr.elf [8-channel.adpcm output.wav]
Storage and the cycle counter are stubbed. Timing estimates are not cycle accurate.
"""
import sys, struct, wave, random, os
from array import array
from collections import Counter
from elftools.elf.elffile import ELFFile
from capstone import Cs, CS_ARCH_ARM, CS_MODE_THUMB, CS_MODE_MCLASS
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_BLOCK, UC_HOOK_CODE
from unicorn.arm_const import *

ram = 0x20000000
cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
cpu.mem_map(0, 1024*1024)
cpu.mem_map(ram, 256*1024)
elf = ELFFile(open(sys.argv[1], 'rb'))
sym = {s.name: s for s in elf.get_section_by_name('.symtab').iter_symbols()}
addr = {name: s['st_value'] for name, s in sym.items()}
end = ram
for seg in elf.iter_segments():
    if seg['p_type'] == 'PT_LOAD':
        base = seg['p_vaddr']
        cpu.mem_write(base, seg.data())
        if base >= ram:
            end = max(end, base + seg['p_memsz'])
print('RAM bytes', end-ram, 'free', ram+262144-end)
for name in ['s_audio_buf','_k_mem_slab_buf_s_tx_slab','s_history','s_before','s_pcm','s_ring','s_feed_stack']:
    print(name, sym[name]['st_size'])

def put(name, val):
    cpu.mem_write(addr[name], struct.pack('<i',val)[:sym[name]['st_size']])

def get(name):
    return struct.unpack('<i', cpu.mem_read(addr[name],4))[0]

pitch_test = bool(os.getenv("PITCH_TEST"))
if pitch_test:
    # IMA codes 3 and 11 keep the index at zero while stepping +/-4.
    # One triangle per 128 frames on L, two on R, replicated per stem.
    left = bytes([0x33]*16 + [0xbb]*32 + [0x33]*16)
    right = bytes([0x33]*8 + [0xbb]*16 + [0x33]*8)*2
    data = (left + right)*4*14000
elif len(sys.argv) > 2:
    data = open(sys.argv[2],'rb').read()
else:
    data = random.Random(11).randbytes(512*14000)

def check_pitch(label, start):
    # Skip the first 100 blocks (267 ms) to exclude speed sweeps.
    samples = array('h',pcm[start + 100*512:])
    if sys.byteorder != 'little':
        samples.byteswap()
    for channel, hz in enumerate((375,750)):
        signal = samples[channel::2]
        edges = [i for i in range(1,len(signal)) if signal[i-1] < 0 <= signal[i]]
        assert len(edges) > 2
        measured = (len(edges)-1)*48000 / (edges[-1]-edges[0])
        expected = hz * (2**(4/12) if label == 'fast' else 1)
        print(label, 'pitch Hz', round(measured,2), 'expected', round(expected,2))
        assert abs(measured/expected - 1) < 0.003

put('s_source',2)
put('s_lvl_present',1)
put('s_lvl_blocks',48)
put('s_song_block_count',len(data)//512)
stack = addr['s_feed_stack'] + sym['s_feed_stack']['st_size']
cpu.mem_write(stack-2048,b'\xa5'*2048)
cpu.reg_write(UC_ARM_REG_SP,stack)
buf = addr['_k_mem_slab_buf_s_tx_slab']
# Select the real digital level setter in the linked firmware. The
# transmitter takes these PCM frames before either analog volume control.
if 'BT_LEVEL' in os.environ:
    level = int(os.environ['BT_LEVEL'])
    assert 0 <= level <= 7
    cpu.reg_write(UC_ARM_REG_R0, 1)
    cpu.reg_write(UC_ARM_REG_R1, level)
    cpu.reg_write(UC_ARM_REG_LR, 0x80001)
    cpu.emu_start(addr['audio_output_level'] | 1, 0x80000)
    assert get('s_output_target') == [0,8,15,24,38,60,96,152][level]
    print('Bluetooth level', level, 'gain', get('s_output_target')/256)
slow = bool(os.getenv('SLOW_CARD'))
clock_us = 0
def io(uc, pc, size, name):
    global clock_us
    if name == 'emmc_read_audio':
        i, dest, count = [uc.reg_read(r) for r in (UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2)]
        assert i+count <= len(data)//512
        uc.mem_write(dest,data[i*512:(i+count)*512])
        reads.append(count)
        clock_us += count*(1048 if slow else 400)+300
        uc.reg_write(UC_ARM_REG_R0,1)
    else:
        uc.reg_write(UC_ARM_REG_R0,clock_us*32768//1000000)
    uc.reg_write(UC_ARM_REG_PC,uc.reg_read(UC_ARM_REG_LR))

for name in ['emmc_read_audio','sys_clock_cycle_get_32']:
    pc = addr[name] & ~1
    cpu.hook_add(UC_HOOK_CODE,io,name,pc,pc)

md = Cs(CS_ARCH_ARM,CS_MODE_THUMB | CS_MODE_MCLASS)
cost = {}
def block(uc, pc, size, _):
    global cycles
    if pc not in cost:
        # One cycle per instruction plus load/store, branch refill and divide costs.
        total = 0
        for _,_,op,args in md.disasm_lite(bytes(uc.mem_read(pc,size)),pc):
            total += 1
            if op.startswith(('ldr','str')): total += 1
            if op.startswith(('ldm','stm','pop','push')): total += args.count(',')+1
            if op.startswith(('b','cb')) and not op.startswith(('bic','bfi')): total += 2
            if op.endswith('div'): total += 10
        cost[pc] = total
    cycles += cost[pc]
cpu.hook_add(UC_HOOK_BLOCK,block)

# I2S has 48 slabs. Leave two for DMA and one for the producer.
period = 128/48000
capacity = 45*period
cases = [1046,1048,1051,1063] if slow else [300,350,400,500,530,550]
queue = dict.fromkeys(cases,capacity)
low = queue.copy()
miss = Counter()
pcm = bytearray()
for label,playing,dir,n in [('start',1,0,375),('pause',0,0,150),('resume',1,0,375),
                            ('fast',1,1,750 if len(sys.argv)>2 else 3750),('release',1,0,188),('reverse',1,-1,563),
                            ('return',1,0,375),('stop',0,0,150)]:
    put('s_playing',playing)
    put('s_shuttle',dir)
    start = get('s_cur_block')
    audio_start = len(pcm)
    ticks = 0
    total_read = 0
    for k in range(n):
        reads = []
        cycles = 0
        cpu.reg_write(UC_ARM_REG_R0,buf)
        cpu.reg_write(UC_ARM_REG_LR,0x80001)
        cpu.emu_start(addr['fill_block'] | 1,0x80000)
        assert cpu.reg_read(UC_ARM_REG_SP)==stack
        samples = struct.unpack('<256i',cpu.mem_read(buf,1024))
        assert all(-8388608 <= x < 8388608 for x in samples)
        if not playing and k>=32: assert not any(samples)
        if os.getenv('BT_LEVEL') == '0' and k >= 2: assert not any(samples)
        pcm.extend(struct.pack('<256h',*(x>>8 for x in samples)))
        ticks += cycles
        total_read += sum(reads)
        for us in cases:
            # Reserve 10% of CPU time for interrupts, UI and RTOS work.
            elapsed = (cycles/64e6 + (sum(reads)*us + len(reads)*300)/1e6)/.90
            queue[us] -= elapsed
            low[us] = min(low[us],queue[us])
            if queue[us] < 0:
                miss[us] += 1
                queue[us] = capacity
            queue[us] = min(capacity,queue[us]+period)
    speed = get('s_transport')/65536
    assert speed == (0 if not playing else {-1:-1,0:1,1:2.5}[dir])
    if pitch_test and playing: check_pitch(label, audio_start)
    if label == 'reverse': assert get('s_cur_block') - start == -499
    if label == 'fast' and not slow: assert get('s_cur_block') - start == n*2.5 - 36
    print(label, 'rate',speed,'delta',get('s_cur_block')-start,'CPU %',round(100*ticks/64e6/n/period,1),'reads',total_read, flush=True)
used = len(bytes(cpu.mem_read(stack-2048,2048)).lstrip(b'\xa5'))
print('Stack touched in mixer',used,'of 2048')
assert used < 2048
for us in cases:
    print(us,'us/block, queue min ms',round(low[us]*1000,1),'modeled underruns',miss[us])
if len(sys.argv)>3:
    with wave.open(sys.argv[3],'wb') as wav:
        wav.setparams((2,2,48000,0,'NONE','NONE'))
        wav.writeframes(pcm)
if slow:
    assert miss[1048]  # GPIO-only negative control
else:
    assert not miss
