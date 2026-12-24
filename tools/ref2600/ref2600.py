#!/usr/bin/env python3
"""ref2600.py - reference Atari 2600 emulator (timing and pictures) for debugging the GBA player.

Usage:
  python -I ref2600.py "<rom.a26>" [--frames 301] [--out DIR] [--pic-frame 300] [--full-frames 10,300]
         [--log-frames 296-300] [--first N] [--trace-instr FRAME:LINE0-LINE1]
         [--reset player|hw] [--timer stella|player] [--branch-page-offset 0x90]

Design (see README.txt): a bus-cycle exact NMOS 6502 (every opcode, every read/write on its own bus
cycle), the 2600 memory map, a RIOT timer modelled on Stella's M6532, and a TIA that works at
colour-clock resolution: writes take effect at the colour clock after their bus cycle (with Stella's
per-register delays), objects are counter + render-state machines (Stella's design), but whole runs
of colour clocks between two events are worked out at once with 160-bit masks.
"""
import sys, os, argparse, bisect

# ------------------------------------------------------------------------------------------------
# palette: main.c ntsc[] (RGB888), indexed by colour register value >> 1
NTSC = [
    0x000000,0x404040,0x6C6C6C,0x909090,0xB0B0B0,0xC8C8C8,0xDCDCDC,0xECECEC,
    0x444400,0x646410,0x848424,0xA0A034,0xB8B840,0xD0D050,0xE8E85C,0xFCFC68,
    0x702800,0x844414,0x985C28,0xAC783C,0xBC8C4C,0xCCA05C,0xDCB468,0xECC878,
    0x841800,0x983418,0xAC5030,0xC06848,0xD0805C,0xE09470,0xECA880,0xFCBC94,
    0x880000,0x9C2020,0xB03C3C,0xC05858,0xD07070,0xE08888,0xECA0A0,0xFCB4B4,
    0x78005C,0x8C2074,0xA03C88,0xB0589C,0xC070B0,0xD084C0,0xDC9CD0,0xECB0E0,
    0x480078,0x602090,0x783CA4,0x8C58B8,0xA070CC,0xB484DC,0xC49CEC,0xD4B0FC,
    0x140084,0x302098,0x4C3CAC,0x6858C0,0x7C70D0,0x9488E0,0xA8A0EC,0xBCB4FC,
    0x000088,0x1C209C,0x3840B0,0x505CC0,0x6874D0,0x7C8CE0,0x90A4EC,0xA4B8FC,
    0x00187C,0x1C3890,0x3854A8,0x5070BC,0x6888CC,0x7C9CDC,0x90B4EC,0xA4C8FC,
    0x002C5C,0x1C4C78,0x386890,0x5084AC,0x689CC0,0x7CB4D4,0x90CCE8,0xA4E0FC,
    0x003C2C,0x1C5C48,0x387C64,0x509C80,0x68B494,0x7CD0AC,0x90E4C0,0xA4FCD4,
    0x003C00,0x205C20,0x407C40,0x5C9C5C,0x74B474,0x8CD08C,0xA4E4A4,0xB8FCB8,
    0x143800,0x345C1C,0x507C38,0x6C9850,0x84B468,0x9CCC7C,0xB4E490,0xC8FCA4,
    0x2C3000,0x4C501C,0x687034,0x848C4C,0x9CA864,0xB4C078,0xCCD488,0xE0EC9C,
    0x442800,0x644818,0x846830,0xA08444,0xB89C58,0xD0B46C,0xE8CC7C,0xFCE08C]

# ------------------------------------------------------------------------------------------------
# machine state. Module globals: the CPU handlers are plain functions (fastest in CPython).
RAM = bytearray(128)            # $80-$FF (all mirrors, page 1 included)
WIN = bytearray(4096)           # the 4K cartridge window the CPU sees (Super Chip RAM in its first 256 bytes)
ROM = b''
NBANKS = 1; HOTBASE = 0x1000; HOTLO = 0x1000; HASSC = False; CURBANK = -1

A = X = Y = 0
S = 0xFD
PC = 0
N = V = 0                       # N: 0/0x80, V: 0/0x40
D = I = Z = C = 0               # 0/1 (Z may be a bool)
T0 = 0                          # absolute CPU cycle at which the current instruction started
ILB = 0                         # absolute cycle of the start of the line the current instruction started on
HALT = False                    # KIL executed
WSYNC_RES = 0                   # WSYNC: cycle at which the CPU may run again (0: none)
BOFF = -1                       # --branch-page-offset (player quirk emulation), -1 = real 6502

INPT_FIRE = 0x80                # INPT4 (not pressed)
SWCHA = 0xFF; SWCHB = 0x0B

TIA = None                      # the TIA object
AUDIO = None                    # the TIA's sound generator (TIAAudio)
MACH = None                     # trace/frame bookkeeping

# ------------------------------------------------------------------------------------------------
# cartridge
# The window WIN is what the CPU sees at $1000-$1FFF. Plain 4K banks (F8/F6/F4/FA) are copied in
# whole; E0 (1K slices), E7 (2K slice + RAM) and CV (RAM + 2K ROM) build it from pieces. vcs.c
# (vcsInit, hotspot, vcsWrite) does exactly the same. 3F (Tigervision): any write to $00-$3F also
# puts bank (value mod 4) of the 8K image at $1000-$17FF; $1800-$1FFF is always the last 2K.
CART = '4K'                     # cartridge type (detect_cart, Stella's CartDetector rules for the types we run)
SCSIZE = 0                      # extra RAM in the first bytes of a 4K bank: Super Chip 128, FA 256
                                # (write port at 0, read port at SCSIZE)
SLICE = [-1, -1, -1, -1]        # E0: bank in each 1K slice; E7: [ROM bank or 7 = RAM, RAM bank]
XRAM = bytearray(2048)          # E7: 1K + 4 x 256 bytes of RAM; CV: 1K
E7BASE = 0                      # E7: banks of an 8K/12K image are the top of a 16K one (hotspot - E7BASE)
CARTW = False                   # cartridge writes below the hotspots matter (RAM)

def _search(img, sig, minhits=1):
    """Stella's searchForBytes: the signature occurs at least minhits times"""
    n, start = 0, 0
    while True:
        i = img.find(bytes(sig), start)
        if i < 0:
            return False
        n += 1
        if n >= minhits:
            return True
        start = i + 1

def _any(img, sigs, minhits=1):
    return any(_search(img, s, minhits) for s in sigs)

def detect_cart(rom):
    """the cartridge type, as vcs.c detectCart decides it (Stella's CartDetector order for these sizes;
    types the player cannot run fall back to the plain scheme of their size)"""
    size = len(rom)
    if size == 2048:
        return 'CV' if _any(rom, [[0x9D, 0xFF, 0xF3], [0x99, 0x00, 0xF4]]) else '2K'
    if size == 4096:
        return '4K'
    if size == 12288:
        return 'FA'
    sc = rom[0:128] == rom[128:256]          # the player's Super Chip test (first bank only)
    if size == 8192 and not sc and rom[:4096] != rom[4096:]:
        if _any(rom, [[0x8D, 0xE0, 0x1F], [0x8D, 0xE0, 0x5F], [0x8D, 0xE9, 0xFF], [0x0C, 0xE0, 0x1F],
                      [0xAD, 0xE0, 0x1F], [0xAD, 0xE9, 0xFF], [0xAD, 0xED, 0xFF], [0xAD, 0xF3, 0xBF]]):
            return 'E0'
        if _search(rom, [0x85, 0x3E, 0xA9, 0x00]):
            return 'F8'                      # 3E: not run
        if _search(rom, [0x85, 0x3F], 2):
            return '3F'
        if _any(rom, [[0x8D, 0x40, 0x02], [0xAD, 0x40, 0x02], [0xBD, 0x1F, 0x02], [0x2C, 0xC0, 0x02],
                      [0x8D, 0xC0, 0x02], [0xAD, 0xC0, 0x02], [0xBD, 0x9F, 0x02]]):
            return 'F8'                      # UA: not run
        f8 = _search(rom, [0x8D, 0xF9, 0x1F], 2) or _search(rom, [0x8D, 0xF9, 0xFF], 2)
        if not f8 and _any(rom, [[0x20, 0x00, 0xD0, 0xC6, 0xC5], [0x20, 0xC3, 0xF8, 0xA5, 0x82],
                                 [0xD0, 0xFB, 0x20, 0x73, 0xFE], [0x20, 0x00, 0xF0, 0x84, 0xD6]]):
            return 'FE'
        if _any(rom, [[0xAD, 0x00, 0x08], [0xAD, 0x40, 0x08], [0x2C, 0x00, 0x08],
                      [0x0C, 0x00, 0x08, 0x4C], [0x0C, 0xFF, 0x0F, 0x4C]], 2):
            return 'F8'                      # 0840: not run
        if _any(rom, [[0xAD, 0xE4, 0xFF], [0xAD, 0xE5, 0xFF], [0xAD, 0xE6, 0xFF]]):
            return 'E7'
        return 'F8'
    if size == 16384 and not sc:
        if _any(rom, [[0xAD, 0xE2, 0xFF], [0xAD, 0xE5, 0xFF], [0xAD, 0xE5, 0x1F], [0xAD, 0xE7, 0x1F],
                      [0x0C, 0xE7, 0x1F], [0x8D, 0xE7, 0xFF], [0x8D, 0xE7, 0x1F]]):
            return 'E7'
    return {8192: 'F8', 16384: 'F6', 32768: 'F4'}.get(size, '?')

def setbank(b):
    global CURBANK
    if b == CURBANK:
        return
    CURBANK = b
    skip = 2 * SCSIZE
    WIN[skip:4096] = ROM[b * 4096 + skip:(b + 1) * 4096]

def e0_slice(s, b):
    if SLICE[s] != b:
        SLICE[s] = b
        WIN[s * 1024:(s + 1) * 1024] = ROM[b * 1024:(b + 1) * 1024]

def e7_slice(b):
    """E7 $1000-$17FF: ROM bank b, or (b = 7) 1K of RAM: write port $1000-$13FF, read port $1400-$17FF"""
    if SLICE[0] != b:
        SLICE[0] = b
        if b == 7:
            WIN[0:1024] = XRAM[0:1024]       # (the write port reads as the RAM too)
            WIN[1024:2048] = XRAM[0:1024]
        else:
            b = b - E7BASE if b >= E7BASE else b % (8 - E7BASE)
            WIN[0:2048] = ROM[b * 2048:(b + 1) * 2048]

def e7_ram(r):
    """E7 $1800-$18FF write / $1900-$19FF read: 256-byte RAM bank r"""
    if SLICE[1] != r:
        SLICE[1] = r
        o = 1024 + r * 256
        WIN[0x800:0x900] = XRAM[o:o + 256]
        WIN[0x900:0xA00] = XRAM[o:o + 256]

def f3_bank(v):
    """3F: a write to $00-$3F"""
    b = v % (len(ROM) // 2048)
    if SLICE[0] != b:
        SLICE[0] = b
        WIN[0:2048] = ROM[b * 2048:(b + 1) * 2048]

# FE (Activision 8K): the cartridge watches every bus access; after an access to $01FE, bit 5 of the next byte
# picks the 4K bank (set = 0, clear = 1), as in Stella's CartFE. In practice that is a JSR with S=$FF (its target's
# high byte) or an RTS with S=$FD (the return address's high byte), which is all the player (M6502.s feJSR /
# feRTS) does. Only FE cartridges get these wrapped bus functions (fe_enable), so other games run at full speed.
FE_LAST = False

def fe_hook(a, v):
    global FE_LAST
    if FE_LAST:
        if (a & 0x1FFF) != 0x1FF and not a & 0x1000:
            aud('FE bank picked by an access the player does not watch (only JSR S=$FF / RTS S=$FD)', '$%04X' % a)
        setbank(0 if v & 0x20 else 1)
    FE_LAST = (a & 0x1FFF) == 0x1FE
    return v

def fe_enable():
    global rd, wr, fb
    r0, w0, f0 = rd, wr, fb
    def rd(a, c): return fe_hook(a, r0(a, c))
    def wr(a, v, c):
        fe_hook(a, v); w0(a, v, c)
    def fb(a): return fe_hook(a, f0(a))

def hotspot(o):
    if CART == 'E0':
        if o < 0xFF8:
            e0_slice((o - 0xFE0) >> 3, o & 7)
    elif CART == 'E7':
        if o < 0xFE8:
            e7_slice(o & 7)
        elif o < 0xFEC:
            e7_ram(o & 3)
    elif HOTBASE <= o < HOTBASE + NBANKS:
        setbank(o - HOTBASE)

def is_hot(o):
    """o (cartridge offset) is a hotspot of this cartridge"""
    if CART == 'E0':
        return 0xFE0 <= o < 0xFF8
    if CART == 'E7':
        return 0xFE0 <= o < 0xFEC
    return HOTBASE <= o < HOTBASE + NBANKS

def cart_write(o, v):
    """a write to the cartridge area below the hotspots: RAM write ports"""
    if o < SCSIZE:
        WIN[SCSIZE + o] = v
    elif CART == 'E7':
        if o < 0x400 and SLICE[0] == 7:
            XRAM[o] = v; WIN[o] = v; WIN[0x400 + o] = v
        elif 0x800 <= o < 0x900:
            XRAM[1024 + SLICE[1] * 256 + o - 0x800] = v; WIN[o] = v; WIN[o + 0x100] = v
    elif CART == 'CV':
        if 0x400 <= o < 0x800:
            XRAM[o - 0x400] = v; WIN[o - 0x400] = v; WIN[o] = v

def cart_init(rom):
    """vcsInit() in vcs.c"""
    global ROM, NBANKS, HOTBASE, HOTLO, HASSC, CURBANK, CART, SCSIZE, E7BASE, CARTW
    ROM = bytes(rom)
    size = len(rom)
    CART = detect_cart(ROM)
    HASSC = False
    SCSIZE = 0
    CURBANK = -1
    SLICE[:] = [-1, -1, -1, -1]
    XRAM[:] = bytes(2048)
    if size in (2048, 4096):
        NBANKS, HOTBASE = 1, 0x1000
    elif size == 8192 and CART == 'F8':
        NBANKS, HOTBASE = 2, 0xFF8
    elif size == 12288:
        NBANKS, HOTBASE = 3, 0xFF8
    elif size == 16384 and CART == 'F6':
        NBANKS, HOTBASE = 4, 0xFF6
    elif size == 32768:
        NBANKS, HOTBASE = 8, 0xFF4
    elif CART in ('E0', 'E7'):
        NBANKS, HOTBASE = 0, 0xFE0
    elif CART in ('3F', 'FE'):
        NBANKS, HOTBASE = 0, 0x1000
    else:
        raise SystemExit('unsupported cartridge size %d' % size)
    if CART in ('F8', 'F6', 'F4'):
        HASSC = ROM[0:128] == ROM[128:256]
        SCSIZE = 128 if HASSC else 0
    elif CART == 'FA':
        SCSIZE = 256
    HOTLO = HOTBASE
    CARTW = SCSIZE > 0 or CART in ('E7', 'CV')
    if CART == '2K':
        WIN[:] = ROM + ROM
        CURBANK = 0
    elif CART == 'CV':                  # $1000-$13FF RAM (read), $1400-$17FF RAM (write), $1800-$1FFF ROM
        WIN[:] = bytes(2048) + ROM
        CURBANK = 0
    elif size == 4096:
        WIN[:] = ROM
        CURBANK = 0
    elif CART == 'E0':                  # Stella's start: slices 0-2 = banks 4, 5, 6; slice 3 = bank 7
        for s, b in enumerate((4, 5, 6, 7)):
            e0_slice(s, b)
        CURBANK = 0
    elif CART == 'FE':
        setbank(0)                      # (Stella's start bank)
        fe_enable()
    elif CART == '3F':
        WIN[2048:4096] = ROM[-2048:]
        f3_bank(0)
    elif CART == 'E7':
        E7BASE = 8 - size // 2048
        last = (size // 2048 - 1) * 2048
        WIN[0xA00:0x1000] = ROM[last + 0x200:last + 0x800]   # $1A00-$1FFF: the last bank's top 1.5K
        e7_ram(0)
        e7_slice(E7BASE)
        CURBANK = 0
    else:
        setbank({2: 1, 3: 2}.get(NBANKS, 0))     # F8: bank 1, FA: bank 2, F6/F4: bank 0
    if SCSIZE:
        WIN[0:2 * SCSIZE] = bytes(2 * SCSIZE)

# ------------------------------------------------------------------------------------------------
# RIOT timer (Stella's M6532 model: decremented on the cycle after the write, then every interval;
# after it passes 0 it shows $FF and counts every cycle with TIMINT set; reading INTIM clears TIMINT
# and the timer goes back to its interval)
TIM = 0xFF; TDIV = 1024; TSUB = 0; TFLAG = 0; TLAST = 0; TWRAP = False
TIMER_MODE = 'stella'
SQUEEZE = 'smart'                # --squeeze: main.c's smart squeeze, or 'even' (the old k % 6 == 5)
PT_START = 0; PT_VAL = 0xFF; PT_SHIFT = 10      # --timer player

def tupdate(now):
    global TIM, TSUB, TFLAG, TLAST, TWRAP
    cycles = now - TLAST
    if cycles <= 0:
        return
    TWRAP = False
    sub = TSUB
    TSUB = (cycles + sub) % TDIV
    if not TFLAG:
        ticks = (cycles + sub) // TDIV
        if ticks > TIM:
            cycles -= (TIM + 1) * TDIV - sub
            TWRAP = cycles == 0
            TIM = 0xFF
            TFLAG = 0x80
        else:
            TIM -= ticks
            cycles = 0
    if TFLAG:
        TIM = (TIM - cycles) & 0xFF
        TWRAP = TIM == 0xFF
    TLAST = now

def player_timer(r):
    """the player's timer (vcs.c vcsRead): now = instruction start + 3, start = write's instruction start + 4"""
    e = T0 + 3 - PT_START
    lim = (PT_VAL + 1) << PT_SHIFT
    if r & 1:
        return 0x80 if e >= lim else 0
    return ((PT_VAL - (e >> PT_SHIFT)) & 0xFF) if e < lim else ((0xFF - (e - lim)) & 0xFF)

def riot_read(a, c):
    global TFLAG
    r = a & 7
    if r == 0:
        return SWCHA
    if r == 2:
        return SWCHB
    if r == 1 or r == 3:
        return 0
    if TIMER_MODE == 'player':
        return player_timer(r)
    tupdate(c + 1)
    if r & 1:                       # TIMINT
        return TFLAG
    if not TWRAP:                   # INTIM: clears the timer flag
        TFLAG = 0
    return TIM

def riot_write(a, v, c):
    global TIM, TDIV, TSUB, TFLAG, TWRAP, PT_START, PT_VAL, PT_SHIFT
    if (a & 0x294) != 0x294:
        return                      # port/DDR/edge-control writes: inputs are fixed
    PT_START = T0 + 4               # the player's model (glue.s/vcs.c), kept for --timer player and --audit
    PT_VAL = v
    PT_SHIFT = (0, 3, 6, 10)[a & 3]
    if TIMER_MODE == 'player':
        return
    tupdate(c + 1)
    TDIV = (1, 8, 64, 1024)[a & 3]
    TIM = v
    TSUB = TDIV - 1                 # so the first decrement comes on the next cycle
    TFLAG = 0
    TWRAP = False

# ------------------------------------------------------------------------------------------------
# bus. c = absolute bus cycle (0-based) of the access.
def rd(a, c):
    if a & 0x1000:
        o = a & 0xFFF
        if o >= HOTLO:
            hotspot(o)
        return WIN[o]
    if a & 0x80:
        if a & 0x200:
            return riot_read(a, c)
        return RAM[a & 0x7F]
    return TIA.read(a, 3 * (c + 1))

def dmy(a, c):
    """a dummy read: only cartridge hotspots and the RIOT have side effects"""
    if a & 0x1000:
        o = a & 0xFFF
        if o >= HOTLO:
            hotspot(o)
    elif a & 0x280 == 0x280:
        riot_read(a, c)

def wr(a, v, c):
    global WSYNC_RES
    if a & 0x1000:
        o = a & 0xFFF
        if o >= HOTLO:
            hotspot(o)
        elif CARTW:
            cart_write(o, v)
        return
    if a & 0x80:
        if a & 0x200:
            riot_write(a, v, c)
        else:
            RAM[a & 0x7F] = v
        return
    if CART == '3F' and not a & 0xF40:            # (A12 and A7 are 0 here) $00-$3F: 3F bank switch
        f3_bank(v)
    reg = a & 0x3F
    if reg == 2:                                    # WSYNC: halt until the line after the write's cycle
        WSYNC_RES = (c // 76 + 1) * 76
        TIA.run_to(3 * (c + 1))
        return
    MACH.log_write(reg, v, c + 1 - ILB)
    if 0x15 <= reg <= 0x1A:
        AUDIO.write(reg, v, 3 * (c + 1))
    TIA.write(reg, v, 3 * (c + 1))

def fb(a):
    """opcode/operand fetch"""
    if a & 0x1000:
        o = a & 0xFFF
        if o < HOTLO:
            return WIN[o]
    return rd(a & 0xFFFF, T0)

# ------------------------------------------------------------------------------------------------
# 6502 helpers
def getP():
    return N | V | 0x20 | (D << 3) | (I << 2) | ((1 if Z else 0) << 1) | C

def setP(p):
    global N, V, D, I, Z, C
    N = p & 0x80; V = p & 0x40; D = (p >> 3) & 1; I = (p >> 2) & 1; Z = (p >> 1) & 1; C = p & 1

def adc(v):
    global A, N, V, Z, C
    if D:
        lo = (A & 0x0F) + (v & 0x0F) + C
        hi = (A >> 4) + (v >> 4)
        if lo > 9:
            lo += 6
        if lo > 0x0F:
            hi += 1
        Z = ((A + v + C) & 0xFF) == 0
        N = (hi << 4) & 0x80
        V = 0x40 if (~(A ^ v) & (A ^ (hi << 4)) & 0x80) else 0
        if hi > 9:
            hi += 6
        C = 1 if hi > 0x0F else 0
        A = ((hi << 4) | (lo & 0x0F)) & 0xFF
    else:
        s = A + v + C
        V = (~(A ^ v) & (A ^ s) & 0x80) >> 1
        C = s >> 8
        A = s & 0xFF
        N = A & 0x80
        Z = A == 0

def sbc(v):
    global A, N, V, Z, C
    b = 1 - C
    s = A - v - b
    V = ((A ^ v) & (A ^ s) & 0x80) >> 1
    if D:
        lo = (A & 0x0F) - (v & 0x0F) - b
        hi = (A >> 4) - (v >> 4)
        if lo < 0:
            lo -= 6
            hi -= 1
        if hi < 0:
            hi -= 6
        r = ((hi << 4) | (lo & 0x0F)) & 0xFF
    else:
        r = s & 0xFF
    C = 1 if s >= 0 else 0
    N = s & 0x80
    Z = (s & 0xFF) == 0
    A = r

def arr(v):
    global A, N, V, Z, C
    t = A & v
    r = (t >> 1) | (C << 7)
    N = r & 0x80
    Z = r == 0
    if D:
        V = 0x40 if ((t ^ r) & 0x40) else 0
        if (t & 0x0F) + (t & 0x01) > 5:
            r = (r & 0xF0) | ((r + 6) & 0x0F)
        if (t & 0xF0) + (t & 0x10) > 0x50:
            r = (r + 0x60) & 0xFF
            C = 1
        else:
            C = 0
    else:
        C = (r >> 6) & 1
        V = 0x40 if (((r >> 6) ^ (r >> 5)) & 1) else 0
    A = r

# ------------------------------------------------------------------------------------------------
# opcode table (NMOS 6502 incl. illegal opcodes); handlers are generated as Python source
OPTABLE = {}
def _d(mn, kind, mode, *ops):
    for o in ops:
        assert o not in OPTABLE, hex(o)
        OPTABLE[o] = (mn, kind, mode)

# reads
for mn, codes in [('ORA', (0x09, 0x05, 0x15, 0x0D, 0x1D, 0x19, 0x01, 0x11)),
                  ('AND', (0x29, 0x25, 0x35, 0x2D, 0x3D, 0x39, 0x21, 0x31)),
                  ('EOR', (0x49, 0x45, 0x55, 0x4D, 0x5D, 0x59, 0x41, 0x51)),
                  ('ADC', (0x69, 0x65, 0x75, 0x6D, 0x7D, 0x79, 0x61, 0x71)),
                  ('SBC', (0xE9, 0xE5, 0xF5, 0xED, 0xFD, 0xF9, 0xE1, 0xF1)),
                  ('CMP', (0xC9, 0xC5, 0xD5, 0xCD, 0xDD, 0xD9, 0xC1, 0xD1)),
                  ('LDA', (0xA9, 0xA5, 0xB5, 0xAD, 0xBD, 0xB9, 0xA1, 0xB1))]:
    for c, m in zip(codes, ('imm', 'zp', 'zpx', 'abs', 'absx', 'absy', 'izx', 'izy')):
        _d(mn, 'R', m, c)
_d('SBC', 'R', 'imm', 0xEB)
_d('CPX', 'R', 'imm', 0xE0); _d('CPX', 'R', 'zp', 0xE4); _d('CPX', 'R', 'abs', 0xEC)
_d('CPY', 'R', 'imm', 0xC0); _d('CPY', 'R', 'zp', 0xC4); _d('CPY', 'R', 'abs', 0xCC)
_d('BIT', 'R', 'zp', 0x24); _d('BIT', 'R', 'abs', 0x2C)
_d('LDX', 'R', 'imm', 0xA2); _d('LDX', 'R', 'zp', 0xA6); _d('LDX', 'R', 'zpy', 0xB6); _d('LDX', 'R', 'abs', 0xAE); _d('LDX', 'R', 'absy', 0xBE)
_d('LDY', 'R', 'imm', 0xA0); _d('LDY', 'R', 'zp', 0xA4); _d('LDY', 'R', 'zpx', 0xB4); _d('LDY', 'R', 'abs', 0xAC); _d('LDY', 'R', 'absx', 0xBC)
_d('LAX', 'R', 'zp', 0xA7); _d('LAX', 'R', 'zpy', 0xB7); _d('LAX', 'R', 'abs', 0xAF); _d('LAX', 'R', 'absy', 0xBF); _d('LAX', 'R', 'izx', 0xA3); _d('LAX', 'R', 'izy', 0xB3)
_d('LAS', 'R', 'absy', 0xBB)
_d('NOP', 'R', 'imm', 0x80, 0x82, 0x89, 0xC2, 0xE2)
_d('NOP', 'R', 'zp', 0x04, 0x44, 0x64)
_d('NOP', 'R', 'zpx', 0x14, 0x34, 0x54, 0x74, 0xD4, 0xF4)
_d('NOP', 'R', 'abs', 0x0C)
_d('NOP', 'R', 'absx', 0x1C, 0x3C, 0x5C, 0x7C, 0xDC, 0xFC)
_d('ANC', 'R', 'imm', 0x0B, 0x2B); _d('ALR', 'R', 'imm', 0x4B); _d('ARR', 'R', 'imm', 0x6B)
_d('SBX', 'R', 'imm', 0xCB); _d('ANE', 'R', 'imm', 0x8B); _d('LXA', 'R', 'imm', 0xAB)
# stores
for mn, lst in [('STA', ((0x85, 'zp'), (0x95, 'zpx'), (0x8D, 'abs'), (0x9D, 'absx'), (0x99, 'absy'), (0x81, 'izx'), (0x91, 'izy'))),
                ('STX', ((0x86, 'zp'), (0x96, 'zpy'), (0x8E, 'abs'))),
                ('STY', ((0x84, 'zp'), (0x94, 'zpx'), (0x8C, 'abs'))),
                ('SAX', ((0x87, 'zp'), (0x97, 'zpy'), (0x8F, 'abs'), (0x83, 'izx')))]:
    for c, m in lst:
        _d(mn, 'W', m, c)
_d('SHA', 'SH', 'absy', 0x9F); _d('SHA', 'SH', 'izy', 0x93); _d('SHX', 'SH', 'absy', 0x9E)
_d('SHY', 'SH', 'absx', 0x9C); _d('TAS', 'SH', 'absy', 0x9B)
# read-modify-write
for mn, lst in [('ASL', ((0x06, 'zp'), (0x16, 'zpx'), (0x0E, 'abs'), (0x1E, 'absx'))),
                ('LSR', ((0x46, 'zp'), (0x56, 'zpx'), (0x4E, 'abs'), (0x5E, 'absx'))),
                ('ROL', ((0x26, 'zp'), (0x36, 'zpx'), (0x2E, 'abs'), (0x3E, 'absx'))),
                ('ROR', ((0x66, 'zp'), (0x76, 'zpx'), (0x6E, 'abs'), (0x7E, 'absx'))),
                ('INC', ((0xE6, 'zp'), (0xF6, 'zpx'), (0xEE, 'abs'), (0xFE, 'absx'))),
                ('DEC', ((0xC6, 'zp'), (0xD6, 'zpx'), (0xCE, 'abs'), (0xDE, 'absx')))]:
    for c, m in lst:
        _d(mn, 'M', m, c)
for mn, base in [('SLO', 0x00), ('RLA', 0x20), ('SRE', 0x40), ('RRA', 0x60), ('DCP', 0xC0), ('ISB', 0xE0)]:
    for off, m in ((0x07, 'zp'), (0x17, 'zpx'), (0x0F, 'abs'), (0x1F, 'absx'), (0x1B, 'absy'), (0x03, 'izx'), (0x13, 'izy')):
        _d(mn, 'M', m, base + off)
for mn, c in (('ASL', 0x0A), ('LSR', 0x4A), ('ROL', 0x2A), ('ROR', 0x6A)):
    _d(mn, 'ACC', 'acc', c)
# implied
for mn, c in (('TAX', 0xAA), ('TXA', 0x8A), ('TAY', 0xA8), ('TYA', 0x98), ('TSX', 0xBA), ('TXS', 0x9A),
              ('INX', 0xE8), ('INY', 0xC8), ('DEX', 0xCA), ('DEY', 0x88), ('CLC', 0x18), ('SEC', 0x38),
              ('CLI', 0x58), ('SEI', 0x78), ('CLV', 0xB8), ('CLD', 0xD8), ('SED', 0xF8), ('NOP', 0xEA)):
    _d(mn, 'IMP', 'imp', c)
_d('NOP', 'IMP', 'imp', 0x1A, 0x3A, 0x5A, 0x7A, 0xDA, 0xFA)
for mn, c in (('BPL', 0x10), ('BMI', 0x30), ('BVC', 0x50), ('BVS', 0x70), ('BCC', 0x90), ('BCS', 0xB0), ('BNE', 0xD0), ('BEQ', 0xF0)):
    _d(mn, 'BR', 'rel', c)
_d('PHA', 'PHA', 'imp', 0x48); _d('PHP', 'PHP', 'imp', 0x08); _d('PLA', 'PLA', 'imp', 0x68); _d('PLP', 'PLP', 'imp', 0x28)
_d('JSR', 'JSR', 'abs', 0x20); _d('RTS', 'RTS', 'imp', 0x60); _d('RTI', 'RTI', 'imp', 0x40); _d('BRK', 'BRK', 'imp', 0x00)
_d('JMP', 'JMP', 'abs', 0x4C); _d('JMP', 'JMPI', 'ind', 0x6C)
_d('KIL', 'KIL', 'imp', 0x02, 0x12, 0x22, 0x32, 0x42, 0x52, 0x62, 0x72, 0x92, 0xB2, 0xD2, 0xF2)
assert len(OPTABLE) == 256, len(OPTABLE)

NZ = '    N = {r} & 0x80; Z = {r} == 0\n'
READ_OPS = {
    'ORA': '    A |= v\n' + NZ.format(r='A'),
    'AND': '    A &= v\n' + NZ.format(r='A'),
    'EOR': '    A ^= v\n' + NZ.format(r='A'),
    'ADC': '    adc(v)\n',
    'SBC': '    sbc(v)\n',
    'CMP': '    r = A - v; C = 1 if r >= 0 else 0; r &= 0xFF\n' + NZ.format(r='r'),
    'CPX': '    r = X - v; C = 1 if r >= 0 else 0; r &= 0xFF\n' + NZ.format(r='r'),
    'CPY': '    r = Y - v; C = 1 if r >= 0 else 0; r &= 0xFF\n' + NZ.format(r='r'),
    'BIT': '    N = v & 0x80; V = v & 0x40; Z = (A & v) == 0\n',
    'LDA': '    A = v\n' + NZ.format(r='v'),
    'LDX': '    X = v\n' + NZ.format(r='v'),
    'LDY': '    Y = v\n' + NZ.format(r='v'),
    'LAX': '    A = X = v\n' + NZ.format(r='v'),
    'LAS': '    A = X = S = v & S\n' + NZ.format(r='A'),
    'NOP': '',
    'ANC': '    A &= v\n' + NZ.format(r='A') + '    C = A >> 7\n',
    'ALR': '    A &= v; C = A & 1; A >>= 1\n' + NZ.format(r='A'),
    'ARR': '    arr(v)\n',
    'SBX': '    r = (A & X) - v; C = 1 if r >= 0 else 0; X = r & 0xFF\n' + NZ.format(r='X'),
    'ANE': '    A = (A | 0xEE) & X & v\n' + NZ.format(r='A'),
    'LXA': '    A = X = (A | 0xEE) & v\n' + NZ.format(r='A'),
}
RMW_OPS = {
    'ASL': '    C = v >> 7; r = (v << 1) & 0xFF\n' + NZ.format(r='r'),
    'LSR': '    C = v & 1; r = v >> 1\n' + NZ.format(r='r'),
    'ROL': '    r = ((v << 1) | C) & 0xFF; C = v >> 7\n' + NZ.format(r='r'),
    'ROR': '    r = (v >> 1) | (C << 7); C = v & 1\n' + NZ.format(r='r'),
    'INC': '    r = (v + 1) & 0xFF\n' + NZ.format(r='r'),
    'DEC': '    r = (v - 1) & 0xFF\n' + NZ.format(r='r'),
    'SLO': '    C = v >> 7; r = (v << 1) & 0xFF; A |= r\n' + NZ.format(r='A'),
    'RLA': '    r = ((v << 1) | C) & 0xFF; C = v >> 7; A &= r\n' + NZ.format(r='A'),
    'SRE': '    C = v & 1; r = v >> 1; A ^= r\n' + NZ.format(r='A'),
    'RRA': '    r = (v >> 1) | (C << 7); C = v & 1; adc(r)\n',
    'DCP': '    r = (v - 1) & 0xFF; q = A - r; C = 1 if q >= 0 else 0; q &= 0xFF\n' + NZ.format(r='q'),
    'ISB': '    r = (v + 1) & 0xFF; sbc(r)\n',
}
STORE_VAL = {'STA': 'A', 'STX': 'X', 'STY': 'Y', 'SAX': '(A & X)'}
IMP_OPS = {
    'TAX': '    X = A\n' + NZ.format(r='X'), 'TXA': '    A = X\n' + NZ.format(r='A'),
    'TAY': '    Y = A\n' + NZ.format(r='Y'), 'TYA': '    A = Y\n' + NZ.format(r='A'),
    'TSX': '    X = S\n' + NZ.format(r='X'), 'TXS': '    S = X\n',
    'INX': '    X = (X + 1) & 0xFF\n' + NZ.format(r='X'), 'INY': '    Y = (Y + 1) & 0xFF\n' + NZ.format(r='Y'),
    'DEX': '    X = (X - 1) & 0xFF\n' + NZ.format(r='X'), 'DEY': '    Y = (Y - 1) & 0xFF\n' + NZ.format(r='Y'),
    'CLC': '    C = 0\n', 'SEC': '    C = 1\n', 'CLI': '    I = 0\n', 'SEI': '    I = 1\n',
    'CLV': '    V = 0\n', 'CLD': '    D = 0\n', 'SED': '    D = 1\n', 'NOP': '',
}
BR_COND = {'BPL': 'not N', 'BMI': 'N', 'BVC': 'not V', 'BVS': 'V', 'BCC': 'not C', 'BCS': 'C', 'BNE': 'not Z', 'BEQ': 'Z'}

HDR = 'def op_{op:02X}():\n    global A, X, Y, S, PC, N, V, D, I, Z, C, HALT\n    t = T0\n'
# effective address code for each mode; {i} = index register
def _ea(mode):
    if mode == 'zp':
        return '    ea = fb(PC + 1); PC = (PC + 2) & 0xFFFF\n'
    if mode in ('zpx', 'zpy'):
        return '    ea = (fb(PC + 1) + %s) & 0xFF; PC = (PC + 2) & 0xFFFF\n' % ('X' if mode == 'zpx' else 'Y')
    if mode == 'abs':
        return '    ea = fb(PC + 1) | (fb(PC + 2) << 8); PC = (PC + 3) & 0xFFFF\n'
    if mode in ('absx', 'absy'):
        return ('    b = fb(PC + 1) | (fb(PC + 2) << 8); PC = (PC + 3) & 0xFFFF\n'
                '    ea = (b + %s) & 0xFFFF\n' % ('X' if mode == 'absx' else 'Y'))
    if mode == 'izx':
        return ('    z = (fb(PC + 1) + X) & 0xFF; PC = (PC + 2) & 0xFFFF\n'
                '    ea = rd(z, t + 3) | (rd((z + 1) & 0xFF, t + 4) << 8)\n')
    if mode == 'izy':
        return ('    z = fb(PC + 1); PC = (PC + 2) & 0xFFFF\n'
                '    b = rd(z, t + 2) | (rd((z + 1) & 0xFF, t + 3) << 8)\n'
                '    ea = (b + Y) & 0xFFFF\n')
    raise ValueError(mode)

def gen_op(op):
    mn, kind, mode = OPTABLE[op]
    s = HDR.format(op=op)
    if kind == 'R':
        body = READ_OPS[mn]
        if mode == 'imm':
            s += '    v = fb(PC + 1); PC = (PC + 2) & 0xFFFF\n' + body + '    return 2\n'
        elif mode == 'zp':
            s += _ea(mode) + '    v = rd(ea, t + 2)\n' + body + '    return 3\n'
        elif mode in ('zpx', 'zpy', 'abs'):
            s += _ea(mode) + '    v = rd(ea, t + 3)\n' + body + '    return 4\n'
        elif mode in ('absx', 'absy'):
            s += _ea(mode) + ('    if (b ^ ea) & 0xFF00:\n        dmy((b & 0xFF00) | (ea & 0xFF), t + 3)\n'
                              '        v = rd(ea, t + 4); cy = 5\n    else:\n        v = rd(ea, t + 3); cy = 4\n') + body + '    return cy\n'
        elif mode == 'izx':
            s += _ea(mode) + '    v = rd(ea, t + 5)\n' + body + '    return 6\n'
        elif mode == 'izy':
            s += _ea(mode) + ('    if (b ^ ea) & 0xFF00:\n        dmy((b & 0xFF00) | (ea & 0xFF), t + 4)\n'
                              '        v = rd(ea, t + 5); cy = 6\n    else:\n        v = rd(ea, t + 4); cy = 5\n') + body + '    return cy\n'
    elif kind == 'W':
        val = STORE_VAL[mn]
        if mode == 'zp':
            s += _ea(mode) + '    wr(ea, %s, t + 2)\n    return 3\n' % val
        elif mode in ('zpx', 'zpy', 'abs'):
            s += _ea(mode) + '    wr(ea, %s, t + 3)\n    return 4\n' % val
        elif mode in ('absx', 'absy'):
            s += _ea(mode) + '    dmy((b & 0xFF00) | (ea & 0xFF), t + 3)\n    wr(ea, %s, t + 4)\n    return 5\n' % val
        elif mode == 'izx':
            s += _ea(mode) + '    wr(ea, %s, t + 5)\n    return 6\n' % val
        elif mode == 'izy':
            s += _ea(mode) + '    dmy((b & 0xFF00) | (ea & 0xFF), t + 4)\n    wr(ea, %s, t + 5)\n    return 6\n' % val
    elif kind == 'SH':                      # SHA/SHX/SHY/TAS: value AND (high byte + 1); a page cross puts the value in the high byte
        reg = {'SHA': '(A & X)', 'SHX': 'X', 'SHY': 'Y', 'TAS': 'S'}[mn]
        pre = '    S = A & X\n' if mn == 'TAS' else ''
        s += _ea(mode) + pre + '    v = %s & (((b >> 8) + 1) & 0xFF)\n' % reg
        s += '    if (b ^ ea) & 0xFF00:\n        ea = (v << 8) | (ea & 0xFF)\n'
        if mode == 'izy':
            s += '    dmy((b & 0xFF00) | (ea & 0xFF), t + 4)\n    wr(ea, v, t + 5)\n    return 6\n'
        else:
            s += '    dmy((b & 0xFF00) | (ea & 0xFF), t + 3)\n    wr(ea, v, t + 4)\n    return 5\n'
    elif kind == 'M':
        body = RMW_OPS[mn]
        if mode == 'zp':
            s += _ea(mode) + '    v = rd(ea, t + 2)\n    wr(ea, v, t + 3)\n' + body + '    wr(ea, r, t + 4)\n    return 5\n'
        elif mode in ('zpx', 'abs'):
            s += _ea(mode) + '    v = rd(ea, t + 3)\n    wr(ea, v, t + 4)\n' + body + '    wr(ea, r, t + 5)\n    return 6\n'
        elif mode in ('absx', 'absy'):
            s += _ea(mode) + ('    dmy((b & 0xFF00) | (ea & 0xFF), t + 3)\n    v = rd(ea, t + 4)\n    wr(ea, v, t + 5)\n'
                              + body + '    wr(ea, r, t + 6)\n    return 7\n')
        elif mode == 'izx':
            s += _ea(mode) + '    v = rd(ea, t + 5)\n    wr(ea, v, t + 6)\n' + body + '    wr(ea, r, t + 7)\n    return 8\n'
        elif mode == 'izy':
            s += _ea(mode) + ('    dmy((b & 0xFF00) | (ea & 0xFF), t + 4)\n    v = rd(ea, t + 5)\n    wr(ea, v, t + 6)\n'
                              + body + '    wr(ea, r, t + 7)\n    return 8\n')
    elif kind == 'ACC':
        s += '    v = A; PC = (PC + 1) & 0xFFFF\n' + RMW_OPS[mn] + '    A = r\n    return 2\n'
    elif kind == 'IMP':
        s += '    PC = (PC + 1) & 0xFFFF\n' + IMP_OPS[mn] + '    return 2\n'
    elif kind == 'BR':
        s += ('    o = fb(PC + 1); PC = (PC + 2) & 0xFFFF\n'
              '    if %s:\n'
              '        tg = (PC + o - ((o & 0x80) << 1)) & 0xFFFF\n'
              '        if BOFF < 0:\n            cy = 4 if (tg ^ PC) & 0xFF00 else 3\n'
              '        else:\n            cy = 4 if (((tg & 0xFFF) + BOFF) ^ ((PC & 0xFFF) + BOFF)) & 0x100 else 3\n'
              '        PC = tg\n        return cy\n'
              '    return 2\n') % BR_COND[mn]
    elif kind == 'PHA':
        s += '    PC = (PC + 1) & 0xFFFF\n    wr(0x100 | S, A, t + 2); S = (S - 1) & 0xFF\n    return 3\n'
    elif kind == 'PHP':
        s += '    PC = (PC + 1) & 0xFFFF\n    wr(0x100 | S, getP() | 0x30, t + 2); S = (S - 1) & 0xFF\n    return 3\n'
    elif kind == 'PLA':
        s += '    PC = (PC + 1) & 0xFFFF\n    S = (S + 1) & 0xFF; A = rd(0x100 | S, t + 3)\n' + NZ.format(r='A') + '    return 4\n'
    elif kind == 'PLP':
        s += '    PC = (PC + 1) & 0xFFFF\n    S = (S + 1) & 0xFF; setP(rd(0x100 | S, t + 3))\n    return 4\n'
    elif kind == 'JSR':
        s += ('    lo = fb(PC + 1); ret = (PC + 2) & 0xFFFF\n'
              '    wr(0x100 | S, ret >> 8, t + 3); S = (S - 1) & 0xFF\n'
              '    wr(0x100 | S, ret & 0xFF, t + 4); S = (S - 1) & 0xFF\n'
              '    PC = lo | (fb(ret) << 8)\n    return 6\n')
    elif kind == 'RTS':
        s += ('    S = (S + 1) & 0xFF; lo = rd(0x100 | S, t + 3)\n'
              '    S = (S + 1) & 0xFF; hi = rd(0x100 | S, t + 4)\n'
              '    PC = ((lo | (hi << 8)) + 1) & 0xFFFF\n    return 6\n')
    elif kind == 'RTI':
        s += ('    S = (S + 1) & 0xFF; setP(rd(0x100 | S, t + 3))\n'
              '    S = (S + 1) & 0xFF; lo = rd(0x100 | S, t + 4)\n'
              '    S = (S + 1) & 0xFF; hi = rd(0x100 | S, t + 5)\n'
              '    PC = lo | (hi << 8)\n    return 6\n')
    elif kind == 'BRK':
        s += ('    ret = (PC + 2) & 0xFFFF\n'
              '    wr(0x100 | S, ret >> 8, t + 2); S = (S - 1) & 0xFF\n'
              '    wr(0x100 | S, ret & 0xFF, t + 3); S = (S - 1) & 0xFF\n'
              '    wr(0x100 | S, getP() | 0x30, t + 4); S = (S - 1) & 0xFF\n'
              '    I = 1\n    PC = rd(0xFFFE, t + 5) | (rd(0xFFFF, t + 6) << 8)\n    return 7\n')
    elif kind == 'JMP':
        s += '    PC = fb(PC + 1) | (fb(PC + 2) << 8)\n    return 3\n'
    elif kind == 'JMPI':
        s += ('    p = fb(PC + 1) | (fb(PC + 2) << 8)\n'
              '    PC = rd(p, t + 3) | (rd((p & 0xFF00) | ((p + 1) & 0xFF), t + 4) << 8)\n    return 5\n')
    elif kind == 'KIL':
        s += '    HALT = True\n    return 2\n'
    else:
        raise ValueError(kind)
    return s

OPS = [None] * 256
def build_ops():
    src = ''.join(gen_op(op) for op in range(256))
    code = compile(src, '<ops>', 'exec')
    exec(code, globals())
    for op in range(256):
        OPS[op] = globals()['op_%02X' % op]
build_ops()

MODE_LEN = {'imm': 2, 'zp': 2, 'zpx': 2, 'zpy': 2, 'abs': 3, 'absx': 3, 'absy': 3, 'izx': 2, 'izy': 2,
            'acc': 1, 'imp': 1, 'rel': 2, 'ind': 3}
def disasm(pc, b):
    mn, kind, mode = OPTABLE[b[0]]
    n = MODE_LEN[mode]
    lo = b[1] if n > 1 else 0
    w = lo | (b[2] << 8) if n > 2 else lo
    f = {'imm': '#$%02X' % lo, 'zp': '$%02X' % lo, 'zpx': '$%02X,X' % lo, 'zpy': '$%02X,Y' % lo,
         'abs': '$%04X' % w, 'absx': '$%04X,X' % w, 'absy': '$%04X,Y' % w, 'izx': '($%02X,X)' % lo,
         'izy': '($%02X),Y' % lo, 'acc': 'A', 'imp': '', 'ind': '($%04X)' % w,
         'rel': '$%04X' % ((pc + 2 + lo - ((lo & 0x80) << 1)) & 0xFFFF)}[mode]
    return n, (mn + ' ' + f).strip()

# ------------------------------------------------------------------------------------------------
# TIA
REV = [int('{:08b}'.format(i)[::-1], 2) for i in range(256)]
EXP = {w: [sum(((1 << w) - 1) << (w * i) for i in range(8) if (g >> i) & 1) for g in range(256)] for w in (1, 2, 4)}
def _decnext(vals):
    return [min((v - c) % 160 for v in vals) for c in range(160)]
DECN = [_decnext(s) for s in ({156}, {156, 12}, {156, 28}, {156, 12, 28}, {156, 60}, {156}, {156, 28, 60}, {156})]
NODEC = [1 << 20] * 160
BLDEC = DECN[0]
WDIV = [1, 1, 1, 1, 1, 2, 1, 4]
RESMP_K = {1: 5, 2: 9, 4: 12}                       # Stella Player::getRespClock
# Stella's write delays (colour clocks)
DELAY = {0x01: 1, 0x0B: 1, 0x0C: 1, 0x0D: 2, 0x0E: 2, 0x0F: 2, 0x1B: 1, 0x1C: 1, 0x1D: 1, 0x1E: 1, 0x1F: 1,
         0x20: 2, 0x21: 2, 0x22: 2, 0x23: 2, 0x24: 2, 0x2A: 6, 0x2B: 2}

class Obj:
    __slots__ = ('ctr', 'rend', 'p', 'w')
    def __init__(self, ctr):
        self.ctr = ctr; self.rend = False; self.p = 0; self.w = 1

def _prend(o, x, m, pat):
    w = o.w
    if w == 1:
        D_ = 6; L = 8
    else:
        D_ = 7; L = 8 * w
    k0 = o.p + 1
    res = 0
    if pat:
        lo = k0 if k0 > D_ else D_
        k1 = k0 + m
        hi = k1 if k1 < D_ + L else D_ + L
        if hi > lo:
            res = ((EXP[w][pat] >> (lo - D_)) & ((1 << (hi - lo)) - 1)) << (x + lo - k0)
    p = o.p + m
    o.p = p
    if p >= D_ + L - 1:
        o.rend = False
    return res

def run_player(o, x0, n, dn, pat, curw):
    """n object clocks (pixels x0.. when drawing); returns the pixel mask"""
    ctr = o.ctr
    if not o.rend:
        d = dn[ctr]
        if d >= n:
            o.ctr = (ctr + n) % 160
            return 0
    mask = 0
    j = 0
    while j < n:
        jd = j + dn[ctr]
        if jd > n:
            jd = n
        m = jd - j
        if m:
            if o.rend:
                mask |= _prend(o, x0 + j, m, pat)
            ctr = (ctr + m) % 160
            j = jd
            if j >= n:
                break
        if o.rend:                                  # the decode clock still shows the old copy's pixel
            mask |= _prend(o, x0 + j, 1, pat)
        o.rend = True; o.p = 0; o.w = curw
        ctr = ctr + 1 if ctr < 159 else 0
        j += 1
    o.ctr = ctr
    return mask

def _mrend(o, x, m, width, en):
    k0 = o.p + 1
    res = 0
    if en:
        lo = k0 if k0 > 5 else 5
        k1 = k0 + m
        hi = k1 if k1 < 5 + width else 5 + width
        if hi > lo:
            res = ((1 << (hi - lo)) - 1) << (x + lo - k0)
    p = o.p + m
    o.p = p
    if p >= 4 + width:
        o.rend = False
    return res

def run_mb(o, x0, n, dn, width, en):
    ctr = o.ctr
    if not o.rend:
        d = dn[ctr]
        if d >= n:
            o.ctr = (ctr + n) % 160
            return 0
    mask = 0
    j = 0
    while j < n:
        jd = j + dn[ctr]
        if jd > n:
            jd = n
        m = jd - j
        if m:
            if o.rend:
                mask |= _mrend(o, x0 + j, m, width, en)
            ctr = (ctr + m) % 160
            j = jd
            if j >= n:
                break
        if o.rend:
            mask |= _mrend(o, x0 + j, 1, width, en)
        o.rend = True; o.p = 0
        ctr = ctr + 1 if ctr < 159 else 0
        j += 1
    o.ctr = ctr
    return mask

_PFCACHE = {}
def pfmask(pat, refl):
    key = (pat << 1) | refl
    m = _PFCACHE.get(key)
    if m is None:
        m = 0
        for g in range(20):
            if (pat >> g) & 1:
                m |= 0xF << (4 * g)
            if (pat >> ((19 - g) if refl else g)) & 1:
                m |= 0xF << (80 + 4 * g)
        _PFCACHE[key] = m
    return m

class TIAChip:
    def __init__(self, capture):
        self.capture = capture          # capture(abs_line) -> keep this line's pixels?
        self.clk = 0                    # next colour clock to work out (absolute)
        self.lbase = 0                  # absolute clock of the current line's start
        self.line = 0                   # absolute line number
        self.ext = False                # HMOVE extended HBLANK on this line
        self.pend = []                  # delayed writes: [clock, seq, reg, value]
        self.seq = 0
        self.vsync = 0; self.vblank = 0
        self.nus = [0, 0]
        self.cp0 = self.cp1 = self.cpf = self.cbk = 0
        self.ctrlpf = 0; self.pf0 = self.pf1 = self.pf2 = 0; self.pfpat = 0
        self.ref = [0, 0]; self.gn = [0, 0]; self.go = [0, 0]; self.vd = [0, 0]
        self.enam = [0, 0]; self.resmp = [0, 0]; self.bln = 0; self.blo = 0; self.vdbl = 0
        self.P = [Obj(2), Obj(2)]; self.M = [Obj(1), Obj(1)]; self.B = Obj(1)
        self.hmm = [8] * 5; self.moving = [False] * 5; self.mv = False; self.mvclk = 0
        self.cx = 0; self.cx0 = 0
        self.pf_cur = 0; self.refp_l = 0
        self.lines = {}                 # abs line -> 160 palette indices (captured lines only)
        self.hmove_lines = set()
        self.out = [0] * 160 if capture(0) else None

    # -- time ------------------------------------------------------------------------------------
    def run_to(self, T):
        pend = self.pend
        while pend and pend[0][0] <= T:
            ev = pend.pop(0)
            if ev[0] > self.clk:
                self._adv(ev[0])
            self._apply(ev[2], ev[3])
        if T > self.clk:
            self._adv(T)

    def _adv(self, T):
        while self.clk < T:
            lend = self.lbase + 228
            e = T if T < lend else lend
            self._range(self.clk - self.lbase, e - self.lbase)
            self.clk = e
            if e == lend:
                self._newline()

    def _newline(self):
        if self.out is not None:
            self.lines[self.line] = self.out
        self.line += 1
        self.lbase += 228
        self.ext = False
        self.cx0 = self.cx
        self.out = [0] * 160 if self.capture(self.line) else None

    def _range(self, h0, h1):
        hb = 76 if self.ext else 68
        if h0 < hb:
            e = h1 if h1 < hb else hb
            if self.mv:
                self._motion(h0, e, True)
            h0 = e
            if h0 >= h1:
                return
        if self.mv:
            self._motion(h0, h1, False)
        self._draw(h0 - 68, h1 - 68)

    def _motion(self, h0, h1, hblank):
        h = (h0 + 3) & ~3
        mov = self.moving; hmm = self.hmm
        while h < h1 and self.mv:
            cnt = self.mvclk if self.mvclk <= 15 else 0
            any_ = False
            for i in range(5):
                if mov[i]:
                    if cnt == hmm[i]:
                        mov[i] = False
                    else:
                        any_ = True
                        if hblank:
                            self._tick1(i)
            self.mvclk += 1
            self.mv = any_
            h += 4

    def _tick1(self, i):
        if i < 2:
            nu = self.nus[i]
            run_player(self.P[i], 0, 1, DECN[nu & 7], 0, WDIV[nu & 7])
        elif i < 4:
            nu = self.nus[i - 2]
            run_mb(self.M[i - 2], 0, 1, NODEC if self.resmp[i - 2] & 2 else DECN[nu & 7], 1 << ((nu >> 4) & 3), 0)
        else:
            run_mb(self.B, 0, 1, BLDEC, 1 << ((self.ctrlpf >> 4) & 3), 0)

    # -- drawing a run of pixels [x0, x1) with constant registers ------------------------------------
    def _draw(self, x0, x1):
        n = x1 - x0
        nus0 = self.nus[0]; nus1 = self.nus[1]
        g = self.go[0] if self.vd[0] & 1 else self.gn[0]
        p0 = run_player(self.P[0], x0, n, DECN[nus0 & 7], g if self.ref[0] & 8 else REV[g], WDIV[nus0 & 7])
        g = self.go[1] if self.vd[1] & 1 else self.gn[1]
        p1 = run_player(self.P[1], x0, n, DECN[nus1 & 7], g if self.ref[1] & 8 else REV[g], WDIV[nus1 & 7])
        r = self.resmp[0] & 2
        m0 = run_mb(self.M[0], x0, n, NODEC if r else DECN[nus0 & 7], 1 << ((nus0 >> 4) & 3), (self.enam[0] & 2) and not r)
        r = self.resmp[1] & 2
        m1 = run_mb(self.M[1], x0, n, NODEC if r else DECN[nus1 & 7], 1 << ((nus1 >> 4) & 3), (self.enam[1] & 2) and not r)
        bl = run_mb(self.B, x0, n, BLDEC, 1 << ((self.ctrlpf >> 4) & 3), (self.blo if self.vdbl & 1 else self.bln) & 2)
        pf = self._pf(x0, x1)
        if self.vblank & 2:
            return                                          # black, and no collisions
        c = 0
        if m0:
            if m0 & p1: c |= 1
            if m0 & p0: c |= 2
            if m0 & pf: c |= 1 << 8
            if m0 & bl: c |= 1 << 9
            if m0 & m1: c |= 1 << 15
        if m1:
            if m1 & p0: c |= 4
            if m1 & p1: c |= 8
            if m1 & pf: c |= 1 << 10
            if m1 & bl: c |= 1 << 11
        if p0:
            if p0 & pf: c |= 16
            if p0 & bl: c |= 32
            if p0 & p1: c |= 1 << 14
        if p1:
            if p1 & pf: c |= 64
            if p1 & bl: c |= 128
        if bl & pf: c |= 1 << 12
        self.cx |= c
        if self.out is not None:
            self._compose(x0, x1, p0 | m0, p1 | m1, pf, bl)

    def _pf(self, x0, x1):
        g0 = (x0 + 3) >> 2                                  # groups latched in [x0, x1): g0 .. g1-1
        g1 = (x1 + 3) >> 2
        res = 0
        if x0 & 3 and self.pf_cur:
            e = g0 << 2
            if e > x1:
                e = x1
            res = ((1 << (e - x0)) - 1) << x0
        if g1 > g0:
            if x0 <= 80 < x1:
                self.refp_l = self.ctrlpf & 1               # reflection is latched at the centre
            full = pfmask(self.pfpat, self.refp_l) if self.pfpat else 0
            res |= full & ((1 << x1) - (1 << (g0 << 2)))
            self.pf_cur = (full >> ((g1 - 1) << 2)) & 1
        return res

    def _compose(self, x0, x1, s0, s1, pf, bl):
        out = self.out
        cbk = self.cbk; cpf = self.cpf; cp0 = self.cp0; cp1 = self.cp1
        ctl = self.ctrlpf
        if ctl & 4:                                         # PF/BL > P0/M0 > P1/M1 > BK
            pb = pf | bl
            for x in range(x0, x1):
                b = 1 << x
                out[x] = cpf if pb & b else cp0 if s0 & b else cp1 if s1 & b else cbk
        elif ctl & 2:                                       # score mode
            for x in range(x0, x1):
                b = 1 << x
                if x < 80:
                    out[x] = cp0 if (s0 | pf) & b else cp1 if s1 & b else cpf if bl & b else cbk
                else:
                    out[x] = cp1 if (s1 | pf) & b else cp0 if s0 & b else cpf if bl & b else cbk
        else:                                               # P0/M0 > P1/M1 > BL/PF > BK
            pb = pf | bl
            for x in range(x0, x1):
                b = 1 << x
                out[x] = cp0 if s0 & b else cp1 if s1 & b else cpf if pb & b else cbk

    # -- registers ---------------------------------------------------------------------------------
    def write(self, reg, v, T):
        self.run_to(T)
        d = DELAY.get(reg)
        if d:
            self.seq += 1
            bisect.insort(self.pend, [T + d, self.seq, reg, v])
        else:
            self._apply(reg, v)

    def _resx(self):
        h = self.clk - self.lbase
        if h < 68 or (self.ext and h < 76):
            return 158 if (self.ext and h >= 73) else 159
        return 157

    def _apply(self, reg, v):
        if reg == 0x00:
            self.vsync = v
        elif reg == 0x01:
            self.vblank = v
        elif reg == 0x04 or reg == 0x05:
            self.nus[reg - 4] = v
        elif reg == 0x06:
            self.cp0 = v >> 1
        elif reg == 0x07:
            self.cp1 = v >> 1
        elif reg == 0x08:
            self.cpf = v >> 1
        elif reg == 0x09:
            self.cbk = v >> 1
        elif reg == 0x0A:
            self.ctrlpf = v
        elif reg == 0x0B or reg == 0x0C:
            self.ref[reg - 0x0B] = v
        elif 0x0D <= reg <= 0x0F:
            if reg == 0x0D: self.pf0 = v
            elif reg == 0x0E: self.pf1 = v
            else: self.pf2 = v
            self.pfpat = (self.pf0 >> 4) | (REV[self.pf1] << 4) | (self.pf2 << 12)
        elif reg == 0x10 or reg == 0x11:                    # RESPx
            o = self.P[reg - 0x10]
            c = self._resx()
            o.ctr = c
            if o.rend and o.p < 4:
                o.p = c - 157
        elif reg == 0x12 or reg == 0x13:                    # RESMx
            o = self.M[reg - 0x12]
            c = self._resx()
            o.ctr = c
            if o.rend and o.p < 4:
                o.p = c - 157
        elif reg == 0x14:                                   # RESBL: the ball starts drawing at once
            o = self.B
            c = self._resx()
            o.ctr = c; o.rend = True; o.p = c - 157
        elif reg == 0x1B:                                   # GRP0 (+ GRP1 to its delayed copy)
            self.gn[0] = v; self.go[1] = self.gn[1]
        elif reg == 0x1C:                                   # GRP1 (+ GRP0 and ENABL to delayed copies)
            self.gn[1] = v; self.go[0] = self.gn[0]; self.blo = self.bln
        elif reg == 0x1D or reg == 0x1E:
            self.enam[reg - 0x1D] = v
        elif reg == 0x1F:
            self.bln = v
        elif 0x20 <= reg <= 0x24:
            self.hmm[reg - 0x20] = (v >> 4) ^ 8
        elif reg == 0x25 or reg == 0x26:
            self.vd[reg - 0x25] = v
        elif reg == 0x27:
            self.vdbl = v
        elif reg == 0x28 or reg == 0x29:                    # RESMPx
            i = reg - 0x28
            if (v & 2) != (self.resmp[i] & 2):
                if not (v & 2):                             # released: the missile sits on the player
                    k = RESMP_K[WDIV[self.nus[i] & 7]]
                    self.M[i].ctr = (self.P[i].ctr + 160 - k) % 160
            self.resmp[i] = v
        elif reg == 0x2A:                                   # HMOVE (applied 6 clocks after the write)
            h = self.clk - self.lbase
            self.mvclk = 0; self.mv = True
            self.moving = [True] * 5
            if not self.ext and 0 < h < 68:
                self.ext = True
                self.hmove_lines.add(self.line)
        elif reg == 0x2B:
            self.hmm = [8] * 5
        elif reg == 0x2C:
            self.cx = 0
        # 0x02 WSYNC (bus), 0x03 RSYNC (not emulated), 0x15-0x1A audio, 0x2D-0x3F nothing

    def read(self, a, T):
        """TIA read: collision latches / INPT, low 6 bits as the player returns them (address & $3F)"""
        self.run_to(T)
        lo = a & 0x3F
        if a & 0x08:
            k = a & 0x0F
            if k == 0x0C:
                return lo | INPT_FIRE
            if k == 0x0D:
                return lo | 0x80
            return lo
        r = (a & 7) << 1
        cx = self.cx
        return lo | (((cx >> r) & 1) << 7) | (((cx >> (r + 1)) & 1) << 6)

# ------------------------------------------------------------------------------------------------
# TIA sound (--audio-frames, --wav, --press). The model is Stella 6's (Audio.cxx / AudioChannel.cxx,
# after Chris Brenner's analysis of the TIA schematics), as remembered; see README.txt "SOUND".
#  - Two audio clocks a line. Each has two phases at fixed colour clocks of the line (hctr 0 = the
#    start of HBLANK = CPU cycle 0): phase 0 at 9 and 81, phase 1 at 37 and 149. Each phase 1 gives
#    one output sample per channel, so there are two samples a line (31,400 a second).
#  - Phase 0: if the channel was clocked at the last phase 0, latch the noise counter's bit 0 and
#    work out the pulse-counter hold and the noise feedback from the counters and AUDC; then
#    clock = (divider == AUDF); divider = 0 if it equals AUDF or 31, else divider + 1.
#  - Phase 1: if clocked, shift the 5-bit noise counter (feedback from phase 0) and, unless held,
#    the 4-bit pulse counter (feedback from AUDC bits 2-3); output = pulse bit 0 * AUDV.
#  - A register write takes effect at colour clock 3*(bus cycle + 1), like the graphics registers
#    without a delay: an audio phase on that colour clock or later sees the new value.
#  - Power-on: every register and counter 0, not clocked (Stella's reset).
AEV = (9, 37, 81, 149)          # colour clocks of a line: phase 0, phase 1, phase 0, phase 1

class AudioChannel:
    __slots__ = ('audc', 'audf', 'audv', 'en', 'nf', 'b4', 'hold', 'div', 'pulse', 'noise')

    def __init__(self):
        self.audc = self.audf = self.audv = 0
        self.en = self.nf = self.b4 = self.hold = False
        self.div = self.pulse = self.noise = 0

    def phase0(self):
        if self.en:
            nz = self.noise; pu = self.pulse; c = self.audc
            self.b4 = bool(nz & 1)
            c3 = c & 3
            if c3 < 2:
                self.hold = False
            elif c3 == 2:
                self.hold = (nz & 0x1E) != 0x02
            else:
                self.hold = not self.b4
            if c3 == 0:
                self.nf = bool((pu ^ nz) & 1) or not (nz or pu != 0x0A) or not (c & 0x0C)
            else:
                self.nf = bool(((nz >> 2) ^ nz) & 1) or nz == 0
        self.en = self.div == self.audf
        if self.div == self.audf or self.div == 0x1F:
            self.div = 0
        else:
            self.div += 1

    def phase1(self):
        if self.en:
            pu = self.pulse; c = self.audc; k = c >> 2
            if k == 0:
                pf = bool(((pu >> 1) ^ pu) & 1) and pu != 0x0A and bool(c & 3)
            elif k == 1:
                pf = not (pu & 8)
            elif k == 2:
                pf = not self.b4
            else:
                pf = not ((pu & 2) or not (pu & 0x0E))
            self.noise = (self.noise >> 1) | (0x10 if self.nf else 0)
            if not self.hold:
                self.pulse = (~(pu >> 1) & 7) | (8 if pf else 0)
        return self.pulse & 1

class TIAAudio:
    def __init__(self):
        self.ch = [AudioChannel(), AudioChannel()]
        self.n = 0                      # next audio phase (absolute): line n >> 2, colour clock AEV[n & 3]
        self.out = bytearray()          # one byte per sample (two a line, absolute): ch0 | ch1 << 4
        self.bits = bytearray()         # pulse bits: ch0 | ch1 << 1

    def run_to(self, T):
        """work out the audio phases before colour clock T (absolute)"""
        n = self.n
        c0, c1 = self.ch
        while 228 * (n >> 2) + AEV[n & 3] < T:
            if n & 1:
                b0 = c0.phase1(); b1 = c1.phase1()
                self.out.append(b0 * c0.audv | (b1 * c1.audv) << 4)
                self.bits.append(b0 | b1 << 1)
            else:
                c0.phase0(); c1.phase0()
            n += 1
        self.n = n

    def write(self, reg, v, T):
        self.run_to(T)
        c = self.ch[(reg - 0x15) & 1]
        if reg <= 0x16:
            c.audc = v & 0x0F
        elif reg <= 0x18:
            c.audf = v & 0x1F
        else:
            c.audv = v & 0x0F

def audio_hash(out, a, b, mixed=False):
    """FNV-1 style hash of samples a..b-1, one byte each: ch0 | ch1 << 4, or with mixed=True the sample
    as the GBA player plays it, (ch0 + ch1) * 4 (its AUDCHECK build stores this hash per frame)"""
    h = 2166136261
    for i in range(a, b):
        o = out[i]
        h = ((h ^ ((((o & 15) + (o >> 4)) << 2) if mixed else o)) * 16777619) & 0xFFFFFFFF
    return h

# --press: joystick/console input by frame (the GBA player's AUDPRESS test build uses the same
# 'generic' schedule): RESET held on frames 10-19; from frame 40 on, fire held 8 frames out of 16
# and the joystick in a 320-frame cycle: right 80 frames, up 40, left 80, down 40, centre 80.
PRESS = None

def press_generic(f):
    swa = 0xFF; swb = 0x0B; fire = 0x80
    if 10 <= f <= 19:
        swb &= ~0x01
    if f >= 40:
        if (f >> 3) & 1:
            fire = 0x00
        ph = (f - 40) % 320
        if ph < 80: swa &= ~0x80
        elif ph < 120: swa &= ~0x10
        elif ph < 200: swa &= ~0x40
        elif ph < 240: swa &= ~0x20
    return swa, swb, fire

def set_inputs(f):
    global SWCHA, SWCHB, INPT_FIRE
    SWCHA, SWCHB, INPT_FIRE = PRESS(f)

def write_wav(path, out, a, b, rate=31400):
    """16-bit mono WAV of samples a..b-1: both channels added (0-30), with the gentle DC-blocking
    high-pass a TV's sound circuit has (otherwise a held volume is a step)"""
    import struct
    y = 0.0; xp = 0.0
    pcm = bytearray()
    for i in range(a, b):
        o = out[i]
        x = ((o & 15) + (o >> 4)) * 700.0
        y = x - xp + 0.9985 * y
        xp = x
        v = int(round(y))
        pcm += struct.pack('<h', max(-32768, min(32767, v)))
    with open(path, 'wb') as fo:
        fo.write(b'RIFF' + struct.pack('<I', 36 + len(pcm)) + b'WAVE')
        fo.write(b'fmt ' + struct.pack('<IHHIIHH', 16, 1, 1, rate, rate * 2, 2, 16))
        fo.write(b'data' + struct.pack('<I', len(pcm)) + pcm)
# main.c's smart squeeze (sqXxx there, same rules and numbers): the view shows 160 of the 192 lines
# first..first+191. Which 32 are left out is learned from the pictures: on "sample frames" the player
# also draws some left-out lines into spare rows past the screen and compares every line with the
# one above. One round (4 sample frames) compares each line k = 1..191 once; the last SQ_ROUNDS rounds
# give cost[k] = in how many rounds line k differed from the line above. The lines left out are the
# 32 that lose the least (cost), at most SQ_B rows from the even spread (k % 6 == 5), as even as
# possible among equals. Learning (sample frames every 4th frame) ends after SQ_LEARN rounds with
# the first choice; then every SQ_WATCH-th frame is a sample frame and the choice changes only when the
# current one loses clearly more than the best over the last SQ_ROUNDS rounds (SQ_T + cost/4). A
# change of "first" starts learning again (the lines left out stay where they were in the view).
# (main.c also skips sqBest when even the 32 cheapest lines could not win: same results.)
SQ_ROUNDS, SQ_LEARN, SQ_B, SQ_T, SQ_WATCH = 8, 4, 3, 16, 32

def sq_best(cost):
    """the 32 lines to leave out (ascending k): least total cost, then least distance from the even
    spread; ties keep a line rather than drop it (main.c sqBest, the same order of work)"""
    B = SQ_B; NS = 2 * B + 1; INF = 0x7FFFFFFF
    cur = [INF] * NS; cur[B] = 0                    # before line 0: 0 dropped, even spread 0
    tprev = 0; pick = [0] * 192
    for k in range(192):
        t = (k + 1) // 6                            # lines the even spread has dropped up to k
        nxt = [INF] * NS; pk = 0
        for st in range(NS):
            d = t + st - B
            if d < 0 or d > 32:
                continue
            sp = d - tprev + B
            keep = cur[sp] if 0 <= sp < NS else INF
            dropc = INF
            if k > 0:
                sp1 = sp - 1
                if 0 <= sp1 < NS and cur[sp1] != INF:
                    dropc = cur[sp1] + cost[k] * 1024
            if keep <= dropc:
                v = keep
            else:
                v = dropc; pk |= 1 << st
            if v != INF:
                v += d - t if d >= t else t - d
            nxt[st] = v
        pick[k] = pk; cur = nxt; tprev = t
    d = 32; out = []
    for k in range(191, -1, -1):
        st = d - (k + 1) // 6 + B
        if pick[k] >> st & 1:
            out.append(k); d -= 1
    return out[::-1]

class Squeeze:
    def __init__(self):
        self.drop = [6 * i + 5 for i in range(32)]
        self.events = []
        self.reset()

    def reset(self):
        self.bits = [0] * SQ_ROUNDS                 # per round: bit k = line k differed from the line above
        self.new = 0
        self.cost = [0] * 192
        self.round = self.filled = self.part = 0
        self.learn = True

    def sample(self, f):
        return f % (4 if self.learn else SQ_WATCH) == 0

    def group(self):
        """the left-out lines drawn into spare rows on this sample frame (k values)"""
        p = self.part
        return self.drop[(p * 8 - 1 if p else 0):p * 8 + 8]

    def after_sample(self, line_of, f):
        p = self.part
        lo = self.drop[p * 8] if p else 1
        hi = self.drop[p * 8 + 8] if p < 3 else 192
        for k in range(lo, hi):
            if line_of(k) != line_of(k - 1):
                self.new |= 1 << k
        self.part = p + 1
        if self.part == 4:
            self.part = 0
            self.round_done(f)

    def cost_of(self, drop):
        return sum(self.cost[k] for k in drop)

    def round_done(self, f):
        old = self.bits[self.round] if self.filled == SQ_ROUNDS else 0
        for k in range(192):
            self.cost[k] += (self.new >> k & 1) - (old >> k & 1)
        self.bits[self.round] = self.new
        self.new = 0
        self.round = (self.round + 1) % SQ_ROUNDS
        if self.filled < SQ_ROUNDS:
            self.filled += 1
        if self.filled < (SQ_LEARN if self.learn else SQ_ROUNDS):
            return
        c = self.cost_of(self.drop)
        if self.learn:
            self.learn = False
            b = sq_best(self.cost)
            self.events.append((f, 'learned', c, self.cost_of(b), b != self.drop))
            self.drop = b
        elif c >= SQ_T:
            b = sq_best(self.cost)
            cb = self.cost_of(b)
            if c - cb >= SQ_T + (c >> 2):
                self.events.append((f, 'switch', c, cb, True))
                self.drop = b

# ------------------------------------------------------------------------------------------------
# trace / frame bookkeeping (shared trace format)
class Machine:
    def __init__(self, log_frames, trace_spec, want_pics):
        self.frame = 0
        self.fstart = 0                 # absolute line where the current frame started
        self.frame_lines = 0            # player's frameLines counter
        self.newframe = False
        self.tvsync = 0; self.tvblank = 0
        self.vboff = -1
        self.writes = 0
        self.h = 2166136261
        self.log_frames = log_frames
        self.logs = {}                  # frame -> list of (line, cycle, reg, value)
        self.curlog = [] if 0 in log_frames else None
        self.summary = []               # (frame, lines, writes, hash, vboff, fstart)
        self.first = 40; self.guess = 0
        self.first_used = [40]
        self.sq = Squeeze() if SQUEEZE == 'smart' else None
        self.sq_dump = None
        self.sq_now = self.sq is not None and self.sq.sample(0)   # this frame is a sample frame
        self.drop_used = [list(self.sq.drop) if self.sq else [6 * i + 5 for i in range(32)]]
        self.trace_spec = trace_spec    # (frame, l0, l1) or None
        self.trace = []
        self.want_pics = want_pics
        self.awrites = []               # every sound register write: (frame, line, cycle, reg, value)

    def capture(self, absline):
        f = self.frame
        if self.sq is not None and (f % 4 == 0 or (f + 1) % 4 == 0):
            return True                     # sample frames are always multiples of 4
        return f in self.want_pics or (f + 1) in self.want_pics

    def log_write(self, reg, v, cyc):
        line = ILB // 76 - self.fstart
        w = reg | (v << 8) | (cyc << 16)
        self.h = ((self.h ^ w) * 16777619) & 0xFFFFFFFF
        self.writes += 1
        if self.curlog is not None:
            self.curlog.append((line, cyc, reg, v))
        if 0x15 <= reg <= 0x1A:
            self.awrites.append((self.frame, line, cyc, reg, v))
        if reg == 0:
            if (v & 2) and not (self.tvsync & 2):
                self.newframe = True
            self.tvsync = v
        elif reg == 1:
            if (self.tvblank & 2) and not (v & 2) and self.vboff < 0:
                self.vboff = line
            self.tvblank = v

    def close_line(self, l):
        """line l (absolute) is complete; returns True when it ended a frame"""
        TIA.run_to((l + 1) * 228)
        AUDIO.run_to((l + 1) * 228)
        done = self.newframe or self.frame_lines > 330
        if not self.newframe:
            self.frame_lines += 1
        if not done:
            return False
        f = self.frame
        self.summary.append((f, l + 1 - self.fstart, self.writes, self.h, self.vboff, self.fstart))
        if self.curlog is not None:
            self.logs[f] = self.curlog
        nl = l + 1 - self.fstart
        if self.sq_now:
            # main.c sqAfter: compare each line with the one above (lines not drawn: black)
            fs, first = self.fstart, self.first
            zero = bytes(160)
            def line_of(k):
                ln = first + k
                if ln >= nl or ln >= 320:
                    return zero
                return bytes(c & 127 for c in TIA.lines[fs + ln])
            self.sq.after_sample(line_of, f)
        if self.sq_dump is not None and f % 4 == 0:
            # (--sq-dump: every line's comparison on every 4th frame, to try other squeeze rules offline)
            fs, first = self.fstart, self.first
            zero = bytes(160)
            def lo(k):
                ln = first + k
                return zero if ln >= nl or ln >= 320 else bytes(c & 127 for c in TIA.lines[fs + ln])
            bits = 0
            prev = lo(0)
            for k in range(1, 192):
                cur = lo(k)
                if cur != prev:
                    bits |= 1 << k
                prev = cur
            self.sq_dump.write('%d %d %x\n' % (f, first, bits))
        if self.sq is not None and f not in self.want_pics:
            for ln in range(self.fstart, l + 1):
                TIA.lines.pop(ln, None)
        # main.c: centre the picture on where the game starts drawing
        vb = self.vboff
        if 0 < vb < 120 and vb != self.first:
            self.guess += 1
            if self.guess > 10:
                self.first = vb
                self.guess = 0
                if self.sq is not None:
                    self.sq.reset()         # learn again (the lines left out stay as they are)
        else:
            self.guess = 0
        self.first_used.append(self.first)
        self.drop_used.append(list(self.sq.drop) if self.sq else self.drop_used[-1])
        if self.sq is not None:
            self.sq_now = self.sq.sample(f + 1)
        self.frame = f + 1
        if PRESS:
            set_inputs(self.frame)
        self.fstart = l + 1
        self.frame_lines = 0
        self.newframe = False
        self.vboff = -1
        self.writes = 0
        self.h = 2166136261
        self.curlog = [] if self.frame in self.log_frames else None
        return True

# ------------------------------------------------------------------------------------------------
def power_on(rom, reset_mode):
    global A, X, Y, S, PC, N, V, D, I, Z, C, T0, ILB, HALT, WSYNC_RES
    global TIM, TDIV, TSUB, TFLAG, TLAST, TWRAP, PT_START, PT_VAL, PT_SHIFT
    cart_init(rom)
    RAM[:] = bytes(128)
    A = X = Y = 0
    N = V = D = C = 0
    I = 1
    if reset_mode == 'player':
        # m6502Reset + the reset sequence of the GBA core: S=0, PC=$5B77 (cpu.regPc trick), P=I|Z.
        # push16 writes $5B to the zero-page array at $00 (not the TIA: push16 bypasses tiaPushWrite)
        # and $77 to RAM $FF; push8 writes P ($26) to RAM $FE; S ends at $FD. 7 cycles.
        Z = 1
        RAM[0x7F] = 0x77
        RAM[0x7E] = 0x26
    else:
        Z = 0                           # real 6502: the reset's three stack accesses are reads
    S = 0xFD
    PC = WIN[0xFFC] | (WIN[0xFFD] << 8)
    T0 = 7; ILB = 0; HALT = False; WSYNC_RES = 0
    # RIOT: the player's power-on timer reads $FF for the first 1024 cycles, then counts down
    TIM = 0xFF; TDIV = 1024; TSUB = 0; TFLAG = 0; TLAST = 0; TWRAP = False
    PT_START = 0; PT_VAL = 0xFF; PT_SHIFT = 10

def run(nframes):
    global T0, ILB, WSYNC_RES
    ops = OPS
    M = MACH
    cur = 0                                     # absolute line of the instruction being started
    tr = M.trace_spec
    tron = False
    while True:
        t = T0
        L = t // 76
        if L != cur:
            while cur < L:
                if M.close_line(cur) and M.frame >= nframes:
                    return
                cur += 1
            if tr:
                tron = M.frame == tr[0] and tr[1] <= cur - M.fstart <= tr[2]
        ILB = L * 76
        if HALT:
            T0 = ILB + 76
            continue
        pc = PC
        if pc & 0x1000 and (pc & 0xFFF) < HOTLO:
            op = WIN[pc & 0xFFF]
        else:
            op = rd(pc, t)
        if tron:
            b = [op, WIN[(pc + 1) & 0xFFF], WIN[(pc + 2) & 0xFFF]]
            n, txt = disasm(pc, b)
            M.trace.append((M.frame, L - M.fstart, t - ILB, pc, ' '.join('%02X' % x for x in b[:n]), txt,
                            A, X, Y, S, getP()))
        if AUD_ON:
            audit_before(op, pc)
            n = ops[op]()
            audit_after(op, pc, t, n)
        else:
            n = ops[op]()
        T0 = t + n
        if WSYNC_RES:
            if WSYNC_RES > T0:
                T0 = WSYNC_RES
            WSYNC_RES = 0


# ------------------------------------------------------------------------------------------------
# --audit: count the places where this game relies on behaviour the GBA player does differently
# (found by reading its source: M6502mac.h, M6502.s, glue.s, vcs.c). Each entry: count + examples.
AUD_ON = False
AUDIT = {}
CUR_OP = 0; CUR_PC = 0
LAST_CX_READ_FRAME = -10
_rd0 = _wr0 = _dmy0 = _fb0 = None

def aud(cat, msg):
    """counts per category and per instruction address; keeps the first example of each address"""
    e = AUDIT.get(cat)
    if e is None:
        e = AUDIT[cat] = [0, {}]
    e[0] += 1
    d = e[1].get(CUR_PC)
    if d is None:
        mn, kind, mode = OPTABLE[CUR_OP]
        e[1][CUR_PC] = [1, 'first: frame %d line %d cycle %d  %s(%s)  %s' % (
            MACH.frame, ILB // 76 - MACH.fstart, T0 - ILB, mn, mode, msg)]
    else:
        d[0] += 1

def audit_before(op, pc):
    global CUR_OP, CUR_PC
    CUR_OP = op; CUR_PC = pc
    if not pc & 0x1000:
        aud('code runs outside the cartridge (player: PC maps into IWRAM before romWin, not to RAM)', '$%04X' % pc)

def audit_after(op, pc, t, n):
    mn, kind, mode = OPTABLE[op]
    if kind == 'BR' and n > 2 and pc & 0x1000:
        nxt = (pc + 2) & 0xFFFF
        real = n == 4
        host = bool((((PC & 0xFFF) + 0x90) ^ ((nxt & 0xFFF) + 0x90)) & 0x100)
        if real != host:
            aud('taken branch: page-cross cycle differs with the player\'s romWin+0x90 host address',
                'to $%04X, real %d cycles, player %d' % (PC, n, 3 + host))

def rd_a(a, c):
    mn, kind, mode = OPTABLE[CUR_OP]
    k = c - T0 + 1
    if not a & 0x1000 and not a & 0x80:                      # TIA
        if kind in ('PLA', 'PLP', 'RTS', 'RTI'):
            aud('stack pull from the TIA area (player reads its zero-page shadow array)', '$%04X' % a)
        elif (mode == 'izx' and k in (4, 5)) or (mode == 'izy' and k in (3, 4)):
            aud('(zp) pointer byte read from the TIA area (player reads its zero-page shadow array)', '$%02X' % a)
        v = _rd0(a, c)
        if not a & 8:
            global LAST_CX_READ_FRAME
            r = (a & 7) << 1
            now = (TIA.cx >> r) & 3; old = (TIA.cx0 >> r) & 3
            if now != old:
                aud('collision read: bits changed earlier on this line (player returns the value from the end of the previous line)',
                    'reg %d: real %d%d, player %d%d' % (a & 7, now & 1, now >> 1, old & 1, old >> 1))
            if MACH.frame - LAST_CX_READ_FRAME > 1 and old:
                aud('collision read after a frame without collision reads (player returns 0 then)', 'reg %d' % (a & 7))
            LAST_CX_READ_FRAME = MACH.frame
        return v
    if not a & 0x1000 and a & 0x280 == 0x280 and a & 4:     # timer
        v = _rd0(a, c)
        pv = player_timer(a & 7)
        if v != pv:
            aud('INTIM/TIMINT value differs from the player\'s timer model', '%s real $%02X, player $%02X' % (
                'TIMINT' if a & 1 else 'INTIM', v, pv))
        return v
    return _rd0(a, c)

def wr_a(a, v, c):
    mn, kind, mode = OPTABLE[CUR_OP]
    k = c - T0 + 1
    if not a & 0x1000 and not a & 0x80:
        reg = a & 0x3F
        if kind in ('W', 'SH') and mode in ('absx', 'absy', 'izx', 'izy'):
            aud('indexed/indirect store to the TIA: real write on cycle +%d, player logs +4' % k, 'reg $%02X' % reg)
        elif kind == 'M':
            first = {'zp': 4, 'zpx': 5, 'abs': 5, 'absx': 6, 'absy': 6, 'izx': 7, 'izy': 7}[mode]
            if k == first and mode in ('zp', 'zpx'):
                aud('zero-page read-modify-write on the TIA: real writes old then new value (+%d, +%d); player one write at +%d (LSR/SRE-type: none)'
                    % (k, k + 1, k - 1), '%s reg $%02X' % (mn, reg))
            elif k == first:
                aud('absolute read-modify-write on the TIA: player logs the old value at +4 and sends the new one to $1800',
                    '%s reg $%02X' % (mn, reg))
        elif kind in ('JSR', 'BRK'):
            aud('JSR/BRK push into the TIA area (player push16 writes its shadow array: no TIA write)', 'reg $%02X' % reg)
        if reg == 2 and c // 76 != ILB // 76:
            aud('WSYNC write lands on the next line (real: halt to the end of that line; player: next line starts at 0)',
                'write cycle %d' % k)
        if reg == 3:
            aud('RSYNC write (not emulated here nor in the player)', '')
    _wr0(a, v, c)

def dmy_a(a, c):
    if a & 0x1000 and is_hot(a & 0xFFF) and (CART in ('E0', 'E7') or (a & 0xFFF) - HOTBASE != CURBANK):
        aud('bank switch caused by a dummy read (the player does no dummy reads)', '$%04X' % a)
    _dmy0(a, c)

def fb_a(a):
    if a & 0x1000 and is_hot(a & 0xFFF):
        aud('opcode/operand fetch from a hotspot (switches banks; the player does not)', '$%04X' % a)
    return _fb0(a)

def audit_enable():
    global AUD_ON, _rd0, _wr0, _dmy0, _fb0, rd, wr, dmy, fb
    AUD_ON = True
    _rd0, _wr0, _dmy0, _fb0 = rd, wr, dmy, fb
    rd, wr, dmy, fb = rd_a, wr_a, dmy_a, fb_a

# ------------------------------------------------------------------------------------------------
def parse_range(s):
    out = set()
    if not s:
        return out
    for part in s.split(','):
        part = part.strip()
        if '-' in part:
            a, b = part.split('-')
            out.update(range(int(a), int(b) + 1))
        elif part:
            out.add(int(part))
    return out

def save_png(path, rows, scale=2):
    from PIL import Image
    h = len(rows)
    w = 160
    img = Image.new('RGB', (w * scale, max(1, h) * scale))
    px = []
    for row in rows:
        line = []
        for c in row:
            rgb = NTSC[c & 127]
            line.extend([(rgb >> 16, (rgb >> 8) & 0xFF, rgb & 0xFF)] * scale)
        for _ in range(scale):
            px.extend(line)
    img.putdata(px)
    img.save(path)

def main(argv=None):
    global TIA, MACH, TIMER_MODE, BOFF, AUDIO, PRESS, SQUEEZE
    ap = argparse.ArgumentParser(description='Reference Atari 2600 emulator (timing + pictures)')
    ap.add_argument('rom')
    ap.add_argument('--frames', type=int, default=301)
    ap.add_argument('--out', default=None)
    ap.add_argument('--pic-frame', type=int, default=None, help='frame for full_/view_ pictures (default: last)')
    ap.add_argument('--full-frames', default='', help='more frames for full_<f>.png, e.g. 10,20-22')
    ap.add_argument('--log-frames', default=None, help='frames for log_<f>.csv, e.g. 296-300 (default: last 5)')
    ap.add_argument('--first', type=int, default=None, help='first 2600 line of the view (default: main.c rule)')
    ap.add_argument('--trace-instr', default=None, help='FRAME:LINE0-LINE1 instruction trace')
    ap.add_argument('--dump-npz', default=None, help='write all lines of the --full-frames (and the picture frame) to this .npz '
                    '(f<frame>: lines x 160 palette indices, first<frame>: the view\'s first line)')
    ap.add_argument('--reset', choices=('player', 'hw'), default='player')
    ap.add_argument('--view-drop', default=None, help='left-out lines (k list, e.g. a bench leftOut) for the view picture instead of the squeeze\'s')
    ap.add_argument('--sq-dump', default=None, help='write every line comparison of every 4th frame to this file (squeeze tuning)')
    ap.add_argument('--squeeze', choices=('smart', 'even'), default='smart',
                    help="the view's 32 left-out lines: main.c's smart squeeze (default) or the old k%%6==5")
    ap.add_argument('--timer', choices=('stella', 'player'), default='stella')
    ap.add_argument('--branch-page-offset', default=None,
                    help="emulate the player's branch timing: page bits of (address & $FFF) + this (e.g. 0x90)")
    ap.add_argument('--audit', action='store_true', help='write audit.txt: places that rely on behaviour the player does differently')
    ap.add_argument('--audio-frames', default='', help='frames for audio_<f>.raw/.csv (sound samples), e.g. 296-300')
    ap.add_argument('--wav', default='', help='frames for audio.wav (both channels mixed), e.g. 0-300')
    ap.add_argument('--press', default='', help="input by frame: 'generic' (see press_generic)")
    a = ap.parse_args(argv)
    rom = open(a.rom, 'rb').read()
    out = a.out or os.path.join(os.getcwd(), 'out_' + os.path.splitext(os.path.basename(a.rom))[0].replace(' ', '_'))
    os.makedirs(out, exist_ok=True)
    nf = a.frames
    pic = nf - 1 if a.pic_frame is None else a.pic_frame
    fulls = parse_range(a.full_frames) | {pic}
    logs = parse_range(a.log_frames) if a.log_frames is not None else set(range(max(0, nf - 5), nf))
    trace = None
    if a.trace_instr:
        f, r = a.trace_instr.split(':')
        l0, l1 = (r.split('-') + [r])[:2]
        trace = (int(f), int(l0), int(l1))
    TIMER_MODE = a.timer
    SQUEEZE = a.squeeze
    BOFF = int(a.branch_page_offset, 0) if a.branch_page_offset else -1
    MACH = Machine(logs, trace, fulls)
    if a.sq_dump:
        MACH.sq_dump = open(a.sq_dump, 'w')
    TIA = TIAChip(MACH.capture)
    AUDIO = TIAAudio()
    power_on(rom, a.reset)
    if a.press:
        if a.press != 'generic':
            raise SystemExit('--press: only generic is known')
        PRESS = press_generic
        set_inputs(0)
    if a.audit:
        audit_enable()
    import time
    t0 = time.time()
    run(nf)
    dt = time.time() - t0
    if MACH.sq_dump is not None:
        MACH.sq_dump.close()
    M = MACH
    with open(os.path.join(out, 'summary.csv'), 'w', newline='') as fo:
        fo.write('frame,lines,writes,hash\n')
        for f, lines, w, h, vb, fs in M.summary:
            fo.write('%d,%d,%d,%d\n' % (f, lines, w, h))
    for f, rows in M.logs.items():
        with open(os.path.join(out, 'log_%d.csv' % f), 'w', newline='') as fo:
            fo.write('frame,line,cycle,reg,value\n')
            for line, cyc, reg, v in rows:
                fo.write('%d,%d,%d,%d,%d\n' % (f, line, cyc, reg, v))
    info = {}
    for f in sorted(fulls):
        if f >= len(M.summary):
            continue
        _, lines, _, _, _, fs = M.summary[f]
        rows = [TIA.lines.get(fs + k, [0] * 160) for k in range(lines)]
        save_png(os.path.join(out, 'full_%d.png' % f), rows)
        if f == pic:
            first = a.first if a.first is not None else M.first_used[f]
            info['first'] = first
            view = []
            dl = [int(x) for x in a.view_drop.split(',')] if a.view_drop else M.drop_used[f]
            drop = set(dl)
            info['drop'] = dl
            for k in range(192):
                if k in drop:
                    continue
                if len(view) >= 160:
                    break
                ln = first + k
                view.append(rows[ln] if ln < lines and ln < 320 else [0] * 160)
            with open(os.path.join(out, 'view_%d.pic' % f), 'wb') as fo:
                fo.write(bytes(c & 127 for row in view for c in row))
            save_png(os.path.join(out, 'view_%d.png' % f), view)
    if a.dump_npz:
        import numpy as np
        d = {}
        for f in sorted(fulls):
            if f >= len(M.summary):
                continue
            _, lines, _, _, _, fs = M.summary[f]
            d['f%d' % f] = np.array([[c & 127 for c in TIA.lines.get(fs + k, [0] * 160)] for k in range(lines)], dtype=np.uint8)
            d['first%d' % f] = np.array(M.first_used[f])
        np.savez_compressed(a.dump_npz, **d)
    if M.trace:
        with open(os.path.join(out, 'trace_%d_%d-%d.txt' % trace), 'w') as fo:
            fo.write('frame line cyc  addr  bytes     instruction        A  X  Y  S  P\n')
            for fr, ln, cy, pc, by, txt, ra, rx, ry, rs, rp in M.trace:
                fo.write('%5d %4d %3d  %04X  %-8s  %-17s  %02X %02X %02X %02X %02X\n' % (fr, ln, cy, pc, by, txt, ra, rx, ry, rs, rp))
    if a.audit:
        with open(os.path.join(out, 'audit.txt'), 'w') as fo:
            fo.write('Places where %s relies on behaviour the GBA player does differently (%d frames)\n\n' % (os.path.basename(a.rom), len(M.summary)))
            for cat, (cnt, pcs) in sorted(AUDIT.items(), key=lambda kv: -kv[1][0]):
                fo.write('%8d  %s  (%d instruction addresses)\n' % (cnt, cat, len(pcs)))
                for pc, (n, ex) in sorted(pcs.items(), key=lambda kv: -kv[1][0])[:12]:
                    fo.write('    %7d x PC=$%04X  %s\n' % (n, pc, ex))
                fo.write('\n')
    # sound: per-frame hash of all frames, the writes, the chosen frames' samples, a WAV
    au = AUDIO
    with open(os.path.join(out, 'audsum.csv'), 'w', newline='') as fo:
        fo.write('frame,samples,hash,nonzero,mixhash\n')
        for f, lines, w, h, vb, fs in M.summary:
            s0, s1 = 2 * fs, 2 * (fs + lines)
            nz = sum(1 for i in range(s0, s1) if au.out[i])
            fo.write('%d,%d,%d,%d,%d\n' % (f, s1 - s0, audio_hash(au.out, s0, s1), nz, audio_hash(au.out, s0, s1, True)))
    with open(os.path.join(out, 'audwrites.csv'), 'w', newline='') as fo:
        fo.write('frame,line,cycle,reg,value\n')
        for r in M.awrites:
            fo.write('%d,%d,%d,%d,%d\n' % r)
    for f in sorted(parse_range(a.audio_frames)):
        if f >= len(M.summary):
            continue
        _, lines, _, _, _, fs = M.summary[f]
        s0, s1 = 2 * fs, 2 * (fs + lines)
        with open(os.path.join(out, 'audio_%d.raw' % f), 'wb') as fo:
            fo.write(bytes(au.out[s0:s1]))
        with open(os.path.join(out, 'audio_%d.csv' % f), 'w', newline='') as fo:
            fo.write('frame,sample,line,ch0,ch1,bit0,bit1\n')
            for i in range(s0, s1):
                o = au.out[i]; bt = au.bits[i]
                fo.write('%d,%d,%d,%d,%d,%d,%d\n' % (f, i - s0, (i - s0) >> 1, o & 15, o >> 4, bt & 1, bt >> 1))
    if a.wav:
        fr = sorted(f for f in parse_range(a.wav) if f < len(M.summary))
        if fr:
            s0 = 2 * M.summary[fr[0]][5]
            s1 = 2 * (M.summary[fr[-1]][5] + M.summary[fr[-1]][1])
            write_wav(os.path.join(out, 'audio.wav'), au.out, s0, s1)
    lines = [s[1] for s in M.summary]
    tail = lines[-50:]
    hist = {}
    for x in tail:
        hist[x] = hist.get(x, 0) + 1
    with open(os.path.join(out, 'info.txt'), 'w') as fo:
        fo.write('rom: %s\nframes: %d\nseconds: %.1f\nfirst (view of frame %d): %s\n' % (os.path.basename(a.rom), len(M.summary), dt, pic, info.get('first')))
        fo.write('squeeze: %s, left out (view of frame %d): %s\n' % (a.squeeze, pic, info.get('drop')))
        if M.sq is not None:
            fo.write('squeeze events (frame, kind, cost of the old choice, cost of the new, changed): %s\n' % M.sq.events)
            fo.write('left out after the last frame: %s\n' % ','.join(map(str, M.drop_used[len(M.summary)])))
        fo.write('lines per frame (last 50 frames): %s\n' % ', '.join('%d x%d' % (k, v) for k, v in sorted(hist.items())))
        fo.write('vbOffLine of the last frames: %s\n' % ' '.join(str(s[4]) for s in M.summary[-10:]))
        fo.write('cart %s, banks %d, hotspots $%03X, super chip %s, reset %s, timer %s, branch offset %s\n' % (
            CART, NBANKS, HOTBASE, HASSC, a.reset, a.timer, a.branch_page_offset))
    print('%s: %d frames in %.1fs, lines/frame (last 50) %s, first %s -> %s' % (
        os.path.basename(a.rom), len(M.summary), dt, hist, info.get('first'), out))

if __name__ == '__main__':
    main()
