"""Exercise the linked SP-1 app in Unicorn. No USB or physical flash access.

Run with python tests/bluetooth_sim.py path/to/zephyr.elf.
Requires unicorn and pyelftools. The kernel clock, drivers and GPIO inputs
are simulated. The application, UART callback, ring buffer and NVS run on ARM.
"""
import struct
import sys
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M4, UC_ARM_REG_R0, UC_ARM_REG_R1,
    UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_PC, UC_ARM_REG_SP, UC_ARM_REG_LR)

elf = ELFFile(open(sys.argv[1], "rb"))
syms = {s.name: s for s in elf.get_section_by_name(".symtab").iter_symbols()}
addr = {n: s["st_value"] for n, s in syms.items()}
size = {n: s["st_size"] for n, s in syms.items()}
RAM, END, GPIO, RETURN = 0x20000000, 0x20040000, 0x50000000, 0x90000
BASE, LIMIT = 0xdd000, 0xdf000
SCRATCH = END - 1024
ARGS = (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3)
def word(i):
    return struct.pack("<I", i)

def packet(code, data=b""):
    return struct.pack("<BHH", 25, code, len(data)) + data

OFF, BOOT, RESTORE, SCAN, CHOOSE, CONNECT, PREROLL, START, LIVE, FAILED = range(10)
READY = packet(5)
DONE = packet(7)
BUDS = bytes([11,22,33,44,55,66])
SECOND = bytes([9,8,7,6,5,4])
RECORD = b"\1\0" + bytes(range(80))   # synthetic test payload
HANDLE = b"\x11\x02"

def result(peer, signal):
    return packet(6, peer + bytes([0x18,4,0x24,signal & 255,5,9]) + b"Buds")

class Board:
    def __init__(self, saved=None):
        self.ms = 0
        self.cpu = u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        u.mem_map(0, 1024*1024)
        u.mem_map(RAM, END-RAM)
        u.mem_map(GPIO, 4096)
        u.mem_map(0x10000000, 4096)
        u.mem_write(0x10000010, word(4096)+word(256))
        self.write = u.mem_write
        for seg in elf.iter_segments():
            if seg["p_type"] == "PT_LOAD":
                base = seg["p_vaddr"]
                self.write(base, seg.data())
                if base >= RAM:
                    assert base + seg["p_memsz"] <= SCRATCH
                else:
                    assert seg["p_paddr"] + seg["p_filesz"] < BASE
        self.write(BASE, saved if saved is not None else b"\xff" * (LIMIT - BASE))
        self.stacks = {"z_main_stack":4096, "s_ui_stack":1024}
        for name, n in self.stacks.items():
            self.write(self.top(name)-n, b"\xa5"*n)
        self.mutations = []
        self.tx = bytearray()
        self.analog = [0,0]
        self.context = None
        self.driver = None
        self.uart = None
        self.gpio = []
        self.out = {}
        self.rx_enabled = self.disable = False
        self.jack = False
        self.clock_running = True
        self.rts = self.reset_released = False
        u.hook_add(UC_HOOK_MEM_WRITE, self.pins, None, GPIO, GPIO + 4095)
        for sym in (
            "z_impl_device_is_ready", "z_impl_k_uptime_ticks", "z_impl_k_mutex_init",
            "z_impl_k_mutex_lock", "z_impl_k_mutex_unlock", "nrfx_nvmc_flash_page_size_get",
            "flash_nrf_read", "flash_nrf_write", "flash_nrf_erase",
            "uarte_nrfx_callback_set", "uarte_nrfx_rx_enable", "uarte_nrfx_rx_disable",
            "uarte_nrfx_rx_buf_rsp", "uarte_nrfx_poll_out", "saadc_read",
            "codec_speaker_mute", "codec_speaker_volume", "codec_headphone_mute",
            "codec_headphone_volume", "pwm0_set_duty", "pwm1_set_duty", "k_msleep.isra.0",
        ):
            pc = addr[sym] & ~1
            u.hook_add(UC_HOOK_CODE, self.mock, sym, pc, pc)
        self.call("nrf_flash_init", 0)
        self.call("bluetooth_init")
        assert self.uart and self.driver == addr["uart_event"] | 1
        self.set("s_running", 1)
        self.call("apply_output", 0)

    def top(self, name):
        return addr[name] + size[name]

    def set(self, name, i):
        self.write(addr[name], word(i)[:size[name]])

    def read(self, name):
        return int.from_bytes(self.cpu.mem_read(addr[name], size[name]), "little")

    def room(self):
        for name, n in self.stacks.items():
            d = bytes(self.cpu.mem_read(self.top(name)-n, n))
            used = n-len(d.lstrip(b"\xa5"))
            assert used > 0, name
            print(name, "high water for simulated calls", n-used, "of", n)

    def pins(self, u, access, address, size, value, _):
        offset = address - GPIO
        if offset == 0x508:
            assert value == 1<<10 and self.rts and self.rx_enabled
            self.reset_released = True
            self.released_at = self.ms
        elif offset == 0x50c:
            assert value == 1<<10
            self.reset_released = False
        elif offset == 0x808:
            assert value == 2 and not self.reset_released
            self.rts = True
        elif offset == 0x80c:
            assert value == 2
            if self.reset_released:
                assert self.ms - self.released_at >= 50
            self.rts = False
        else:
            assert offset in (0x728, 0xa04), hex(offset)
        self.gpio.append((self.ms, offset))

    def mock(self, u, pc, size, name):
        a,b,c,d = [u.reg_read(r) for r in ARGS]
        value = 0
        if name == "z_impl_device_is_ready":
            value = 1
        elif name == "z_impl_k_uptime_ticks":
            value = (self.ms*32768 + 999)//1000
            u.reg_write(UC_ARM_REG_R1, value >> 32)
        elif name == "nrfx_nvmc_flash_page_size_get":
            value = 4096
        elif name.startswith("flash_nrf_"):
            n = c if name.endswith("erase") else d
            assert BASE <= b and b+n <= LIMIT, (name, hex(b), n)
            if name.endswith("read"):
                self.write(c, bytes(u.mem_read(b,n)))
            else:
                assert not self.read("s_playing")
                self.mutations.append((name, b, n))
                if name.endswith("erase"):
                    assert b % 4096 == 0 and n % 4096 == 0
                    self.write(b, b"\xff"*n)
                else:
                    assert b % 4 == 0 and d % 4 == 0
                    old, new = u.mem_read(b,n), u.mem_read(c,n)
                    assert all(x & y == y for x,y in zip(old,new))
                    self.write(b, bytes(new))
        elif name == "uarte_nrfx_callback_set":
            self.uart, self.driver = a, b
        elif name == "uarte_nrfx_rx_enable":
            assert not self.reset_released and self.rts
            assert a == self.uart and b == addr["dma"] and c == 256
            self.rx_enabled = True
        elif name == "uarte_nrfx_rx_disable":
            self.disable = True
            self.rx_enabled = False
        elif name == "uarte_nrfx_poll_out":
            assert self.reset_released and not self.rts and a == self.uart
            self.tx.append(b)
        elif name.startswith("codec_"):
            self.out[name[6:]] = a
            value = 1
        elif name == "saadc_read":
            value = self.analog[a-1] if a in (1,2) else 3000
        elif name.startswith("k_msleep"):
            assert a == 8
            u.emu_stop()
            return
        u.reg_write(UC_ARM_REG_R0, value)
        u.reg_write(UC_ARM_REG_PC, u.reg_read(UC_ARM_REG_LR))

    def call(self, name, *args):
        u = self.cpu
        for reg, arg in zip(ARGS, args):
            u.reg_write(reg, arg)
        u.reg_write(UC_ARM_REG_LR, RETURN | 1)
        u.reg_write(UC_ARM_REG_SP, self.top("z_main_stack"))
        u.emu_start(addr[name] | 1, RETURN, count=5000000)
        assert u.reg_read(UC_ARM_REG_PC) == RETURN, name
        assert u.reg_read(UC_ARM_REG_SP) == self.top("z_main_stack")
        return u.reg_read(UC_ARM_REG_R0)

    def ui(self, fn=False, ain0=0, ain1=0):
        self.analog = [ain0,ain1]
        self.write(GPIO+0x510, word(0 if fn else 1 << 27))
        u = self.cpu
        if self.context is None:
            u.reg_write(UC_ARM_REG_SP, self.top("s_ui_stack"))
            pc = addr["ui_main"]
        else:
            u.context_restore(self.context)
            pc = u.reg_read(UC_ARM_REG_LR)
        u.emu_start(pc | 1, RETURN, count=50000)
        assert u.reg_read(UC_ARM_REG_PC) == addr["k_msleep.isra.0"] & ~1
        self.context = u.context_save()
        self.ms += 8

    def status(self):
        self.call("bluetooth_diag", SCRATCH)
        data = bytes(self.cpu.mem_read(SCRATCH,120))
        assert data[0] == 1 and RECORD not in data and BUDS not in data
        return data

    def event(self, kind, buf=0, offset=0, length=0):
        self.write(SCRATCH, struct.pack("<4I",kind,buf,offset,length))
        self.call("uart_event", self.uart, SCRATCH, 0)

    def poll(self, delay=0, uploading=False):
        self.ms += delay
        if self.clock_running:
            self.set("s_blocks_fed", (self.ms * 375 // 1000) & 0xffffffff)
        self.call("bluetooth_poll", uploading)
        if self.disable:
            self.disable = False
            self.event(5)
        self.call("apply_output", self.jack)
        return self.status()[1]

    def rx(self, data, step=23):
        assert self.rx_enabled
        for i in range(0,len(data),step):
            p = data[i:i+step]
            self.write(addr["dma"]+3,p)
            self.event(2,addr["dma"],3,len(p))
        return self.poll(15)

    def expect(self, op, data=b""):
        assert self.tx == packet(op,data), (op, len(self.tx))
        self.tx.clear()

    def triple(self, hold=80):
        for duration in (80,80,hold):
            for t in range(duration//8):
                self.ui(True)
                if t%3 == 0: self.poll()
            for _ in range(8):
                self.ui()
            self.poll()

    def boot(self, fresh=False):
        self.triple(1200 if fresh else 80)
        assert self.status()[1] == BOOT
        self.poll(110)
        self.poll(65)
        assert self.reset_released and self.rx_enabled and not self.rts
        self.event(3)

    def pair(self, two=False, fresh=False):
        self.boot(fresh)
        assert self.rx(READY,1) == SCAN
        self.expect(7,b"\1")
        results = result(BUDS,-50)
        if two: results += result(SECOND,-65)
        state = self.rx(results+DONE,3)
        if two:
            assert state == CHOOSE and self.status()[3] == 2
            assert self.status()[24:29] == b"Buds\0"
            for _ in range(12): self.ui(ain0=401)
            assert self.poll() == CONNECT
            for _ in range(10): self.ui()
            assert self.read("s_stem_muted") == 0
        else:
            assert state == CONNECT
        peer = SECOND if two else BUDS
        self.expect(0x501, peer + b"\0")
        return peer

    def connect(self, peer, bond=RECORD):
        self.set("s_playing",1)
        success = packet(0x502, peer+HANDLE+b"\0")
        if bond: success = packet(4, bond) + success
        assert self.rx(success) == PREROLL
        assert self.read("s_output_target") == 24
        assert self.poll(180) == PREROLL and not self.tx
        assert self.poll(50) == START
        self.expect(0x503, HANDLE+b"\3\1")
        assert self.out["speaker_mute"] == 0
        assert self.rx(packet(0x507,b"\1\0")) == START
        assert self.rx(packet(0x507,HANDLE)) == LIVE
        assert self.out["speaker_mute"] == self.out["headphone_mute"] == 1
        self.jack = True
        self.set("s_vol_level",0)
        assert self.poll() == LIVE and self.read("s_output_target") == 0
        self.set("s_vol_level",7)
        assert self.poll() == LIVE and self.read("s_output_target") == 152
        assert self.out["speaker_mute"] == self.out["headphone_mute"] == 1
        self.set("s_vol_level",3)

    def image(self):
        return bytes(self.cpu.mem_read(BASE,LIMIT-BASE))

if __name__ == "__main__":
    test = Board()
    test.connect(test.pair(two=True))
    assert not test.mutations and test.status()[5]
    test.set("s_playing",0)
    test.poll()
    assert test.mutations and not test.status()[5]
    print("PASS  triple tap, pin sequence, UART, selection, 48 kHz handoff, volume, deferred NVS")
    test.triple()
    assert not test.reset_released and test.status()[1] == OFF
    assert test.out["headphone_mute"] == 0 and test.out["speaker_mute"] == 1
    assert test.read("s_output_target") == 256
    test.room()
    next_boot = Board(test.image())
    assert next_boot.status()[4]
    next_boot.boot()
    assert next_boot.rx(READY) == RESTORE
    next_boot.expect(5,RECORD)
    assert next_boot.poll(160) == CONNECT
    next_boot.expect(0x501, SECOND+b"\0")
    next_boot.connect(SECOND, None)
    assert next_boot.rx(packet(0x505,HANDLE)) == FAILED
    assert not next_boot.read("s_playing") and not next_boot.reset_released
    assert next_boot.out["headphone_mute"] == next_boot.out["speaker_mute"] == 1
    next_boot.set("s_coasting", 1)
    next_boot.poll(160)
    next_boot.set("s_coasting", 0)
    next_boot.poll(120)
    assert next_boot.out["headphone_mute"] == next_boot.out["speaker_mute"] == 1
    next_boot.poll(40)
    assert next_boot.out["headphone_mute"] == 0
    print("PASS  radio off, wired fallback, reboot, saved reconnect and unexpected link loss")
    next_boot.jack = False
    next_boot.poll(400)
    assert next_boot.pair(fresh=True) == BUDS
    next_boot.event(6)
    assert next_boot.poll() == FAILED and not next_boot.reset_released
    print("PASS  third-press hold forces a new search, UART faults release the radio")
    missing = Board()
    missing.boot()
    assert missing.poll(1300) == BOOT
    missing.expect(0xff02)
    assert missing.poll(3000) == FAILED
    assert not missing.reset_released and not missing.mutations
    assert missing.read("s_output_target") == 256 and not missing.out["speaker_mute"]
    print("PASS  absent radio never mutes the speaker or writes a pairing record")

    stalled = Board()
    stalled.pair()
    stalled.clock_running = False
    assert stalled.rx(packet(0x502, BUDS+HANDLE+b"\0")) == PREROLL
    assert stalled.poll(250) == PREROLL and not stalled.tx
    assert stalled.poll(1900) == FAILED and not stalled.tx
    assert stalled.status()[2] == 8
    print("PASS  stalled I2S cannot start a full-volume wireless stream")
    noise = Board()
    noise.boot()
    assert noise.rx(packet(2, READY+bytes(252))) == BOOT and not noise.tx
    assert noise.rx(READY) == SCAN
    assert noise.poll(1, uploading=True) == OFF and not noise.reset_released
    print("PASS  oversized trace ignored, upload cancels unfinished pairing")
    foreign = Board(b"\xff"*2048+b"foreign!"+b"\xff"*(8192-2056))
    foreign.connect(foreign.pair())
    foreign.set("s_playing",0)
    foreign.poll()
    assert not foreign.status()[6] and not foreign.mutations
    print("PASS  foreign flash data preserved, temporary pairing still works")

    ui = Board()
    for rocker, direction in ((1207,1),(399,0xffffffff)):
        for _ in range(20): ui.ui(True, ain1=rocker)
        assert ui.read("s_shuttle") == direction and ui.read("s_fn_hold_tainted")
        for _ in range(8): ui.ui()
        assert not ui.read("s_shuttle") and not ui.read("s_fn_hold_tainted")
        assert ui.poll() == OFF and not ui.read("s_skip_req")
    for _ in range(15): ui.ui(True, ain0=207)
    assert ui.read("s_gate_mask") == 1 and ui.poll() == OFF
    for _ in range(12): ui.ui(True)
    assert not ui.read("s_gate_mask") and ui.read("s_fn_hold_tainted")
    for _ in range(6): ui.ui()
    assert not ui.read("s_fn_hold_tainted") and ui.poll() == OFF
    ui.triple(3200)
    assert ui.status()[1] == OFF and not ui.reset_released
    print("PASS  FN+rocker, FN+track and 3 s radio-off do not trigger a stray command")

    levels = [0,8,15,24,38,60,96,152]
    gain = 256
    source = [-8388608,8388607]*128
    for level in list(range(8)) + [0,7,None]:
        ui.call("audio_output_level", level is not None, level or 0)
        target = levels[level] if level is not None else 256
        for block in range(3):
            ui.write(SCRATCH,struct.pack("<256i", *source))
            ui.call("output_gain", SCRATCH)
            pcm = struct.unpack("<256i",ui.cpu.mem_read(SCRATCH,1024))
            for i in range(0,256,2):
                gain += (target > gain) - (target < gain)
                assert pcm[i] == (source[i]*gain) >> 8
                assert pcm[i+1] == (source[i+1]*gain) >> 8
        assert gain == target
    print("PASS  all eight volume levels, linked stereo ramps and exact local unity")

    saved, erases = None, 0
    for i in range(40):
        player = Board(saved)
        assert bool(player.status()[4]) == bool(i)
        player.connect(player.pair(fresh=bool(i)), RECORD+word(i))
        player.set("s_playing",0)
        player.poll()
        assert player.status()[6] and not player.status()[5]
        saved = player.image()
        erases += sum(name.endswith("erase") for name,_,_ in player.mutations)
    assert erases >= 2
    verify = Board(saved)
    verify.boot()
    assert verify.rx(READY) == RESTORE
    verify.expect(5,RECORD+word(39))
    print("PASS  40 synthetic pairing records, remounts, both NVS pages and final restore")
