// cart.c - cartridge bank switching and cartridge RAM for VCSAdvance, an Atari 2600 emulator for the GBA.
// romWin (glue.s) is what the 6502 sees at $1000-$1FFF: the core reads it directly, and only accesses at or
// above romHotLo (hotspots) and cartridge writes come here (vcs.c vcsRead / vcsWrite). Everything here is
// rare, so it runs from EWRAM. (Split from vcs.c in 2026-12, when E0, E7, CV, FA and 3F were added, so that
// the code in IWRAM did not grow.)
#include <gba_types.h>
#include "M6502.h"
#include "vcs.h"

#define COLD __attribute__((section(".ewram"), noinline))
extern M6502Core cpu;
extern u8 romWin[4096];
extern u32 romHotLo;
extern u8 feJSR[], feRTS[];                      // M6502.s (FE cartridges)

int curBank __attribute__((section(".sbss")));          // plain carts: the 4K bank in romWin (TRACE logs it)
static const u8 *romData __attribute__((section(".sbss")));
static int nBanks __attribute__((section(".sbss"))), hotBase __attribute__((section(".sbss")));
enum { CART_PLAIN, CART_E0, CART_E7, CART_CV, CART_3F, CART_FE };
static int cartType __attribute__((section(".sbss")));
static u32 scSize __attribute__((section(".sbss")));     // RAM at the start of a 4K bank: Super Chip 128
                                                         // bytes, FA 256 (write port at 0, read port at scSize)

// romWin is what the CPU sees at $1000-$1FFF. Plain carts (2K, 4K, F8, F6, F4, with or without Super
// Chip RAM, and FA) copy a whole 4K bank in; E0, E7 and CV build it from smaller pieces. The Python
// reference (tools\ref2600\ref2600.py, cart_init / hotspot / cart_write) does exactly the same.
static COLD void winCopy(u32 dst, const void *src, u32 bytes) {
	volatile u32 *dma3 = (volatile u32 *)0x040000D4;    // DMA 3 copies about three times faster than a
	dma3[0] = (u32)src;                                 // CPU loop (the CPU waits for it anyway)
	dma3[1] = (u32)(romWin + dst);
	dma3[2] = 0x84000000 | (bytes >> 2);                // start now, 32-bit words
	while (dma3[2] & 0x80000000) ;
}
static COLD void setBank(int b) {
	if (b == curBank) return;
	curBank = b;
	u32 skip = scSize * 2;                              // keep the Super Chip / FA RAM (both ports)
	winCopy(skip, romData + b * 4096 + skip, 4096 - skip);
}

// E0 (Parker Brothers, 8K): four 1K slices; $FE0-$FE7 / $FE8-$FEF / $FF0-$FF7 pick the bank of slices
// 0 / 1 / 2, slice 3 is always the last bank.
// E7 (M-Network, 16K; 8K and 12K images are the top banks of a 16K one): $1000-$17FF holds a 2K bank
// ($FE0-$FE6) or ($FE7) 1K of RAM, written at $1000-$13FF and read at $1400-$17FF; $1800-$18FF writes and
// $1900-$19FF reads one of four 256-byte RAM banks ($FE8-$FEB); $1A00-$1FFF is the last bank's top 1.5K.
// CV (CommaVid, 2K): 1K of RAM read at $1000-$13FF and written at $1400-$17FF, the ROM at $1800-$1FFF.
// The write ports read back as the RAM (Stella would also store the data bus there: no game relies on it).
static s8 slice[4] __attribute__((section(".sbss")));   // E0: bank of each slice; E7: [0] bank or 7 = RAM, [1] RAM bank
static u8 xram[2048] __attribute__((section(".sbss"), aligned(4)));  // E7: 1K + 4 x 256 bytes; CV: 1K
static int e7Base __attribute__((section(".sbss")));     // E7: hotspot bank number - e7Base = bank of the image

static COLD void e0Slice(int s, int b) {
	if (slice[s] == b) return;
	slice[s] = b;
	winCopy(s * 1024, romData + b * 1024, 1024);
}
static COLD void e7Slice(int b) {
	if (slice[0] == b) return;
	slice[0] = b;
	if (b == 7) { winCopy(0, xram, 1024); winCopy(1024, xram, 1024); }
	else {
		b = b >= e7Base ? b - e7Base : b % (8 - e7Base);
		winCopy(0, romData + b * 2048, 2048);
	}
}
static COLD void e7Ram(int r) {
	if (slice[1] == r) return;
	slice[1] = r;
	winCopy(0x800, xram + 1024 + r * 256, 256);
	winCopy(0x900, xram + 1024 + r * 256, 256);
}
static COLD void cartHot(u32 off) {                     // hotspots of E0 / E7
	if (off < 0xFE0) return;                            // (cartPoke comes here with every cartridge write)
	if (cartType == CART_E0) { if (off < 0xFF8) e0Slice((off - 0xFE0) >> 3, off & 7); }
	else if (cartType == CART_E7) {
		if (off < 0xFE8) e7Slice(off & 7);
		else if (off < 0xFEC) e7Ram(off & 3);
	}
}
static COLD void cartRamWrite(u32 off, u32 v) {         // E7 / CV RAM write ports
	if (cartType == CART_E7) {
		if (off < 0x400 && slice[0] == 7) { xram[off] = v; romWin[off] = v; romWin[0x400 + off] = v; }
		else if (off - 0x800 < 0x100) { xram[1024 + slice[1] * 256 + off - 0x800] = v; romWin[off] = v; romWin[off + 0x100] = v; }
	} else if (cartType == CART_CV) {
		if (off - 0x400 < 0x400) { xram[off - 0x400] = v; romWin[off - 0x400] = v; romWin[off] = v; }
	}
}
// 3F (Tigervision, 8K): any write to $00-$3F also puts 2K bank (value mod 4) at $1000-$17FF; $1800-$1FFF
// is always the last 2K. glue.s st3F* (the store opcodes, patched in only for these cartridges) call this.
COLD void cart3F(u32 v) {
	int b = v & 3;
	if (slice[0] == b) return;
	slice[0] = b;
	winCopy(0, romData + b * 2048, 2048);
}
extern u8 st3F84[], st3F85[], st3F86[], st3F94[], st3F95[], st3F96[], st3F8C[], st3F8D[], st3F8E[];
extern void (*st3FOrig[9])(void);
COLD void cartPatch(void) {                            // vcsInit, after m6502Init
	if (cartType == CART_FE) { cpu.opz[0x20] = (void (*)(void))feJSR; cpu.opz[0x60] = (void (*)(void))feRTS; }
	if (cartType != CART_3F) return;
	static const u8 op[9] = {0x84, 0x85, 0x86, 0x94, 0x95, 0x96, 0x8C, 0x8D, 0x8E};
	void *fn[9] = {st3F84, st3F85, st3F86, st3F94, st3F95, st3F96, st3F8C, st3F8D, st3F8E};
	for (int k = 0; k < 9; k++) { st3FOrig[k] = cpu.opz[op[k]]; cpu.opz[op[k]] = (void (*)(void))fn[k]; }
}

// FE (Activision, 8K): bank 0 or 1 in the whole window, picked by bit 5 of the high byte of a JSR target or an
// RTS return address when the stack is at its top (M6502.s feJSR / feRTS, patched in only for these carts).

COLD void cartFE(u32 hi) { setBank((hi & 0x20) ? 0 : 1); }

// a read or write of the cartridge at or above romHotLo (vcs.c vcsRead / cartPoke)
COLD void hotspot(u32 off) {
	if ((int)off >= hotBase && (int)off < hotBase + nBanks) setBank(off - hotBase);
	else if (cartType) cartHot(off);
}

// Which scheme a cartridge uses, from its size and the code in it: Stella's CartDetector rules, in its
// order, for the sizes the player takes. Types the player cannot run (3E, UA, 0840, FC) keep
// the plain scheme of their size, as before. The player's Super Chip test (the first 128 bytes repeat)
// comes first, as it always has. (ref2600.py detect_cart is the same.)
static COLD int hasSig(const u8 *rom, u32 size, const u8 *sigs, int minHits) {
	// sigs: a list of signatures, each a length byte and the bytes; a 0 length ends it
	for (; *sigs; sigs += *sigs + 1) {
		int n = *sigs, hits = 0;
		for (u32 i = 0; i + n <= size; i++) {
			int k = 0;
			while (k < n && rom[i + k] == sigs[1 + k]) k++;
			if (k == n && ++hits >= minHits) return 1;
		}
	}
	return 0;
}
static const u8 sigCV[] = {3, 0x9D, 0xFF, 0xF3, 3, 0x99, 0x00, 0xF4, 0};
static const u8 sigE0[] = {3, 0x8D, 0xE0, 0x1F, 3, 0x8D, 0xE0, 0x5F, 3, 0x8D, 0xE9, 0xFF, 3, 0x0C, 0xE0, 0x1F,
	3, 0xAD, 0xE0, 0x1F, 3, 0xAD, 0xE9, 0xFF, 3, 0xAD, 0xED, 0xFF, 3, 0xAD, 0xF3, 0xBF, 0};
static const u8 sig3E[] = {4, 0x85, 0x3E, 0xA9, 0x00, 0};
static const u8 sig3F[] = {2, 0x85, 0x3F, 0};
static const u8 sigUA[] = {3, 0x8D, 0x40, 0x02, 3, 0xAD, 0x40, 0x02, 3, 0xBD, 0x1F, 0x02, 3, 0x2C, 0xC0, 0x02,
	3, 0x8D, 0xC0, 0x02, 3, 0xAD, 0xC0, 0x02, 3, 0xBD, 0x9F, 0x02, 0};
static const u8 sigF8[] = {3, 0x8D, 0xF9, 0x1F, 3, 0x8D, 0xF9, 0xFF, 0};
static const u8 sigFE[] = {5, 0x20, 0x00, 0xD0, 0xC6, 0xC5, 5, 0x20, 0xC3, 0xF8, 0xA5, 0x82, 5, 0xD0, 0xFB, 0x20, 0x73, 0xFE,
	5, 0x20, 0x00, 0xF0, 0x84, 0xD6, 0};
static const u8 sig0840[] = {3, 0xAD, 0x00, 0x08, 3, 0xAD, 0x40, 0x08, 3, 0x2C, 0x00, 0x08,
	4, 0x0C, 0x00, 0x08, 0x4C, 4, 0x0C, 0xFF, 0x0F, 0x4C, 0};
static const u8 sigE78K[] = {3, 0xAD, 0xE4, 0xFF, 3, 0xAD, 0xE5, 0xFF, 3, 0xAD, 0xE6, 0xFF, 0};
static const u8 sigE7[] = {3, 0xAD, 0xE2, 0xFF, 3, 0xAD, 0xE5, 0xFF, 3, 0xAD, 0xE5, 0x1F, 3, 0xAD, 0xE7, 0x1F,
	3, 0x0C, 0xE7, 0x1F, 3, 0x8D, 0xE7, 0xFF, 3, 0x8D, 0xE7, 0x1F, 0};
static COLD int detectCart(const u8 *rom, u32 size, int sc) {
	if (size == 2048) return hasSig(rom, size, sigCV, 1) ? CART_CV : CART_PLAIN;
	if (sc) return CART_PLAIN;
	if (size == 8192) {
		int same = 1;
		for (int i = 0; i < 4096; i++) if (rom[i] != rom[i + 4096]) { same = 0; break; }
		if (same) return CART_PLAIN;
		if (hasSig(rom, size, sigE0, 1)) return CART_E0;
		if (hasSig(rom, size, sig3E, 1)) return CART_PLAIN;
		if (hasSig(rom, size, sig3F, 2)) return CART_3F;
		if (hasSig(rom, size, sigUA, 1)) return CART_PLAIN;
		if (!hasSig(rom, size, sigF8, 2) && hasSig(rom, size, sigFE, 1)) return CART_FE;
		if (hasSig(rom, size, sig0840, 2)) return CART_PLAIN;
		if (hasSig(rom, size, sigE78K, 1)) return CART_E7;
	}
	if (size == 16384 && hasSig(rom, size, sigE7, 1)) return CART_E7;
	return CART_PLAIN;
}

// a cartridge write below the hotspots (RAM write ports) or on one
COLD void cartPoke(u32 off, u32 v) {
	if (off < scSize) romWin[scSize + off] = v;         // Super Chip / FA RAM write port
	else if (cartType) cartRamWrite(off, v);
	hotspot(off);
}

// vcsInit: the cartridge type and the first window
COLD int cartInit(const u8 *rom, u32 size) {
	romData = rom; scSize = 0; curBank = -1;
	if (size != 2048 && size != 4096 && size != 8192 && size != 12288 && size != 16384 && size != 32768) return 0;
	int sc = 1;                                         // Super Chip: first 256 bytes of a bank are RAM ports
	for (int i = 0; i < 128; i++) if (rom[i] != rom[i + 128]) { sc = 0; break; }
	cartType = detectCart(rom, size, sc);
	slice[0] = slice[1] = slice[2] = slice[3] = -1;
	for (int i = 0; i < 2048; i++) xram[i] = 0;
	if (size == 2048 || size == 4096) { nBanks = 1; hotBase = 0x1000; }
	else if (cartType == CART_3F || cartType == CART_FE) { nBanks = 0; hotBase = 0x1000; }   // no hotspots
	                                                    // (3F: cart3F, FE: cartFE)
	else if (cartType != CART_PLAIN) { nBanks = 0; hotBase = 0xFE0; }   // E0 / E7: cartHot
	else if (size == 8192) { nBanks = 2; hotBase = 0xFF8; }
	else if (size == 12288) { nBanks = 3; hotBase = 0xFF8; }        // FA (CBS RAM Plus)
	else if (size == 16384) { nBanks = 4; hotBase = 0xFF6; }
	else { nBanks = 8; hotBase = 0xFF4; }
	if (size == 12288) scSize = 256;                    // FA: 256 bytes of RAM
	else if (nBanks > 1 && sc) scSize = 128;
	romHotLo = hotBase;
	if (cartType == CART_CV) {                          // RAM at $1000-$17FF (both ports), ROM at $1800
		for (int i = 0; i < 2048; i++) { romWin[i] = 0; romWin[2048 + i] = rom[i]; }
		curBank = 0;
	} else if (size == 2048) { for (int i = 0; i < 4096; i++) romWin[i] = rom[i & 2047]; curBank = 0; }
	else if (cartType == CART_E0) {                     // Stella's start: slices 0-2 = banks 4, 5, 6
		for (int i = 0; i < 4; i++) e0Slice(i, 4 + i);
		curBank = 0;
	} else if (cartType == CART_3F) {
		winCopy(2048, rom + 6144, 2048);
		cart3F(0);
		curBank = 0;
	} else if (cartType == CART_E7) {
		e7Base = 8 - (int)(size >> 11);
		winCopy(0xA00, rom + size - 0x600, 0x600);      // $1A00-$1FFF: the last bank's top 1.5K
		e7Ram(0);
		e7Slice(e7Base);
		curBank = 0;
	} else if (cartType == CART_FE) setBank(0);        // (Stella's start bank)
	else setBank(nBanks == 2 ? 1 : nBanks == 3 ? 2 : 0);   // F8: bank 1, FA: bank 2, F6/F4: bank 0
	for (u32 i = 0; i < scSize * 2; i++) romWin[i] = 0;
	return 1;
}
