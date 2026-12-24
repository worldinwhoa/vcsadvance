// main.c - VCSAdvance, an Atari 2600 emulator for the GBA: screen, buttons, game loading.
// The game is appended to this program: a 32-byte header ("HV2600GM", size, name) at a
// 256-byte boundary after the end of the player, then the raw 2600 cartridge image.
#include <gba.h>
#include <string.h>
#include "vcs.h"
#include "sound.h"
#include "M6502.h"
extern M6502Core cpu;

extern u8 __rom_end__[];

// NTSC 2600 palette (128 colours, RGB888)
static const u32 ntsc[128] = {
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
	0x442800,0x644818,0x846830,0xA08444,0xB89C58,0xD0B46C,0xE8CC7C,0xFCE08C };

static s16 dispRow[VCS_LINES_MAX] __attribute__((section(".sbss")));   // read once a line: EWRAM is fine
static u8 rowTouched[170];              // rows 160-169: spare rows past the screen (smart squeeze)
static volatile u32 vbCount;
static void onVBlank(void) { vbCount++; }

#ifdef TRACE
// Trace build (trace.ps1): BENCH plus a record of the TIA writes (vcs.c). The parameters below are
// read from ROM at run time; trace.ps1 finds "TRCPARM1" in the .gba file and patches the words after it.
#ifndef TRACE_LOG_FROM
#define TRACE_LOG_FROM 298
#endif
#ifndef TRACE_LOG_TO
#define TRACE_LOG_TO 300
#endif
#ifndef TRACE_FLAGS
#define TRACE_FLAGS 1
#endif
const volatile u32 traceParam[8] __attribute__((used)) =
	{ 0x50435254, 0x314D5241, TRACE_LOG_FROM, TRACE_LOG_TO, TRACE_FLAGS, 0, 0, 0 };
#ifndef BENCH_END
#define BENCH_END TRACE_END                       // run until the last traced frame
#endif
#endif
#ifdef BENCH
// Test build (see the speed-test script): runs BENCH_END frames as fast as it can, drawing every 4th
// frame, times every frame exactly, then saves the results and frame BENCH_END's picture into save
// memory and stops. Nothing here is in the normal build.
#ifndef BENCH_START
#define BENCH_START 60
#endif
#ifndef BENCH_END
#define BENCH_END 300
#endif
static inline u32 clockCpu(void) {                 // timers 2+3: GBA CPU cycles
	u32 h, l;
	do { h = *(volatile u16 *)0x0400010C; l = *(volatile u16 *)0x04000108; } while (h != *(volatile u16 *)0x0400010C);
	return (h << 16) | l;
}
static void sram32(u32 off, u32 v) {
	volatile u8 *s = (volatile u8 *)0x0E000000;
	s[off] = v; s[off + 1] = v >> 8; s[off + 2] = v >> 16; s[off + 3] = v >> 24;
}
#endif

#ifdef PACETEST
#ifndef PACE_START
#define PACE_START 120
#endif
#ifndef PACE_END
#define PACE_END 1320                              // 20 seconds of game
#endif
#endif

// ---- which 2600 lines the 160 screen rows show ("smart squeeze") ---------------------------------
// A 2600 picture has about 192 lines (first..first+191), the GBA screen 160 rows, so 32 lines are left
// out. Many games draw each row of their graphics on two lines (or show blank areas), and leaving out
// one of two equal lines loses nothing; leaving out a line that differs from the one above makes small
// text and thin details ragged (the old rule left out every 6th line). So the player learns which
// lines repeat and leaves those out:
// - On a "sample frame" (every 4th frame while learning, every SQ_WATCH-th frame after that) eight
//   or nine of the left-out lines are drawn too, into spare rows 160-168 past the end of the screen
//   page, and after the frame each line k of a part of the window is compared with the line above
//   (sqAfter). Four sample frames make a round, in which every line k = 1..191 is compared once.
// - sqCost[k] = in how many of the last SQ_ROUNDS rounds line k differed from the line above.
// - The lines left out are the 32 with the least total cost, each at most SQ_B rows away from the
//   even spread (every 6th line) so the picture keeps its shape, and among equal choices the one
//   nearest the even spread (sqBest). Line 0 of the window always shows.
// - The first choice is made after SQ_LEARN rounds (64 frames, about a second); until then the even
//   spread is shown. After that the choice changes only when the current one loses clearly more than
//   the best one over the last SQ_ROUNDS rounds (about 17 seconds): by SQ_T plus a quarter of its own
//   cost. That is a new screen, not a sprite passing by, so the rows never flicker. When "first"
//   changes (the game moved its picture), learning starts again; the lines left out stay as they are.
// Cost: a sample frame is always drawn, draws 8-9 more lines and compares up to ~50 pairs of rows
// (pairs whose pictures are unchanged since the last comparison are not compared again).
// tools\ref2600\ref2600.py (class Squeeze) follows the same rules, so its view pictures stay comparable.
// Build with -DSQ_OFF for the old fixed rule (no sample frames).
#define SQ_ROUNDS 8
#define SQ_LEARN 4
#define SQ_B 3
#define SQ_T 16
#ifndef SQ_WATCH
#define SQ_WATCH 32                 // after learning, every SQ_WATCH-th frame is a sample frame (a power of 2)
#endif
#define SQ_ROW0 160                 // first spare row (rows 160-169 lie in the gap after each screen page)
// (all of this lives in EWRAM: it is used a few times a second, and work RAM is short)
#define EW __attribute__((section(".sbss")))
static u8 sqDrop[32] EW;            // the left-out lines, as k = line - first, ascending
static u32 sqBits[SQ_ROUNDS][6] EW; // per round: bit k = line k differed from the line above
static u32 sqNew[6] EW;             // the round being collected
static u8 sqCost[192] EW;
static int sqRound EW, sqFilled EW, sqPart EW, sqLearn EW;   // ring slot, rounds kept, part of the round, learning
// Comparing two rows again is skipped when both still show the same pictures as when they were last
// compared (vcs.c names each row's picture with a number, pageGen; 0 = unknown, always compared).
static u32 sqMemo[192][2] EW;       // picture numbers of lines k-1 and k
static u32 sqMemoDiff[6] EW;        // and whether they differed
#ifdef BENCH
// saved with the results, so the choice can be checked against ref2600 and its cost seen
static u32 sqEvents EW, sqLastEvent EW, sqCycles EW, sqFrames EW;
#endif

static void setRowMap(int first) {
	// 2600 lines first..first+191 shown on 160 GBA rows, without the 32 lines in sqDrop
	for (int i = 0; i < VCS_LINES_MAX; i++) dispRow[i] = -1;
	for (int k = 0, row = 0, j = 0; k < 192 && row < 160; k++) {
		if (j < 32 && sqDrop[j] == k) { j++; continue; }
		if (first + k < VCS_LINES_MAX) dispRow[first + k] = row;
		row++;
	}
}

static void sqReset(void) {         // start learning again (the left-out lines stay)
	for (int i = 0; i < 6; i++) sqNew[i] = 0;
	for (int k = 0; k < 192; k++) sqCost[k] = 0;
	sqRound = sqFilled = sqPart = 0;
	sqLearn = 1;
}

#ifdef SQ_OFF
static inline int sqSample(u32 frame) { (void)frame; return 0; }
#else
static inline int sqSample(u32 frame) { return (frame & (sqLearn ? 3 : SQ_WATCH - 1)) == 0; }
#endif

// the left-out lines drawn into spare rows on this sample frame: sqDrop[g0..g1-1] (with the one before
// the part, so that two left-out lines in a row across the part's start can be compared)
static inline int sqG0(void) { return sqPart ? sqPart * 8 - 1 : 0; }
static inline int sqG1(void) { return sqPart * 8 + 8; }

static int sqRowsDiffer(const u32 *a, const u32 *b) {   // 160 bytes; 0 = a black row
	if (a && b) {
		for (const u32 *e = a + 40; a != e; a += 4, b += 4)
			if ((a[0] ^ b[0]) | (a[1] ^ b[1]) | (a[2] ^ b[2]) | (a[3] ^ b[3])) return 1;
	} else if (a || b) {
		const u32 *c = a ? a : b;
		for (const u32 *e = c + 40; c != e; c += 4) if (c[0] | c[1] | c[2] | c[3]) return 1;
	}
	return 0;
}

static u32 sqCostOf(const u8 *drop) { u32 c = 0; for (int i = 0; i < 32; i++) c += sqCost[drop[i]]; return c; }

// no choice can cost less than the 32 cheapest lines together
static u32 sqLowest32(void) {
	u8 n[SQ_ROUNDS + 1];
	for (int c = 0; c <= SQ_ROUNDS; c++) n[c] = 0;
	for (int k = 1; k < 192; k++) n[sqCost[k]]++;
	u32 lb = 0, left = 32;
	for (int c = 0; c <= SQ_ROUNDS && left; c++) { u32 t = n[c] < left ? n[c] : left; lb += t * c; left -= t; }
	return lb;
}

// the best 32 lines to leave out (see above): a walk over k = 0..191 keeping, for each number d of
// lines left out so far (at most SQ_B from the even spread's t), the cheapest way to get there;
// cost * 1024 + the distances from the even spread, so cost always comes first
static __attribute__((noinline)) void sqBest(u8 *out) {
	enum { NS = 2 * SQ_B + 1 };
	static u8 pick[192] EW;         // bit s: the best way to state s after line k leaves line k out
	// state s = SQ_B + d - t; c[1 + s] (c[0] and c[NS + 1] stay "impossible", so no range checks)
	u32 a[NS + 2], b[NS + 2], *cur = a, *nxt = b;
	const u32 INF = 0x3FFFFFFF;     // impossible (far above any real total, and adding to it cannot overflow)
	for (int s = 0; s < NS + 2; s++) a[s] = b[s] = INF;
	cur[1 + SQ_B] = 0;
	for (int k = 0, t = 0, m6 = 1; k < 192; k++, m6++) {
		int sh = 0, pk = 0;
		if (m6 == 6) { m6 = 0; sh = 1; t++; } // the even spread drops line k ((k + 1) % 6 == 0): t goes up
		u32 c = k ? sqCost[k] * 1024 : INF;   // line 0 always shows
		for (int s = 0; s < NS; s++) {
			int d = t + s - SQ_B;
			u32 keep = cur[1 + s + sh], drop = cur[s + sh] + c;   // same d before line k / one fewer
			u32 v = keep;
			if (drop < keep) { v = drop; pk |= 1 << s; }
			if (d < 0 || d > 32) v = INF;
			nxt[1 + s] = v + (s >= SQ_B ? s - SQ_B : SQ_B - s);  // + |d - t|
		}
		pick[k] = pk;
		u32 *x = cur; cur = nxt; nxt = x;
	}
	for (int k = 191, d = 32, j = 31, t = 32; k >= 0; k--) {
		if (pick[k] >> (d - t + SQ_B) & 1) { out[j--] = k; d--; }
		if ((k + 1) % 6 == 0) t--;                      // t before line k
	}
}

// after a sample frame (drawn on page dst): compare this part's lines, finish a round when complete
// (not inlined: main's stack frame stays small while a frame runs on top of it)
static __attribute__((noinline)) void sqAfter(const u8 *dst, int first, u32 frame) {
	int lo = sqPart ? sqDrop[sqPart * 8] : 1, hi = sqPart < 3 ? sqDrop[sqPart * 8 + 8] : 192;
	const u32 *gens = pageGen[((u32)dst >> 15) & 1];
	const u32 *prev = 0;
	u32 prevGen = 0;
	for (int k = lo - 1; k < hi; k++) {
		int ln = first + k, row = ln < VCS_LINES_MAX ? dispRow[ln] : -1;
		const u32 *p = 0;                               // not drawn: black
		u32 g = 0;
		if (row >= 0 && rowTouched[row]) { p = (const u32 *)(dst + row * 240); g = gens[row]; }
		if (k >= lo) {
			u32 bit = 1u << (k & 31), *m = sqMemo[k];
			if (!g || !prevGen || m[0] != prevGen || m[1] != g) {
				m[0] = prevGen; m[1] = g;
				if (sqRowsDiffer(prev, p)) sqMemoDiff[k >> 5] |= bit; else sqMemoDiff[k >> 5] &= ~bit;
			}
			sqNew[k >> 5] |= sqMemoDiff[k >> 5] & bit;
		}
		prev = p; prevGen = g;
	}
	for (int i = sqG0(), e = sqG1(); i < e; i++) if (first + sqDrop[i] < VCS_LINES_MAX) dispRow[first + sqDrop[i]] = -1;
	if (++sqPart < 4) return;
	sqPart = 0;                                       // a round is complete
	u32 *old = sqBits[sqRound];
	for (int i = 0; i < 6; i++) {                     // add this round, take off the one it replaces
		u32 add = sqNew[i], sub = sqFilled == SQ_ROUNDS ? old[i] : 0, d = add ^ sub;
		for (u8 *c = sqCost + i * 32; d; d &= d - 1) {
			int b = __builtin_ctz(d);
			c[b] += add >> b & 1 ? 1 : -1;
		}
		old[i] = add; sqNew[i] = 0;
	}
	if (++sqRound == SQ_ROUNDS) sqRound = 0;
	if (sqFilled < SQ_ROUNDS) sqFilled++;
	if (sqFilled < (sqLearn ? SQ_LEARN : SQ_ROUNDS)) return;
	u32 c = sqCostOf(sqDrop);
	if (!sqLearn && c - sqLowest32() < SQ_T + (c >> 2)) return;   // no choice could be better enough
	u8 best[32];
	sqBest(best);
	u32 cb = sqCostOf(best);
	if (sqLearn || c - cb >= SQ_T + (c >> 2)) {
		if (memcmp(best, sqDrop, 32)) { memcpy(sqDrop, best, 32); setRowMap(first); }
#ifdef BENCH
		sqEvents++; sqLastEvent = frame;
#endif
	}
	(void)frame;
	sqLearn = 0;
}

static const u8 *findGame(u32 *size, char *name) {
	for (const u8 *p = (const u8 *)(((u32)__rom_end__ + 255) & ~255u); p < (const u8 *)0x0A000000; p += 256) {
		if (p[0] == 'H' && p[1] == 'V' && p[2] == '2' && p[3] == '6' && memcmp(p + 4, "00GM", 4) == 0) {
			*size = p[8] | (p[9] << 8) | (p[10] << 16);
			memcpy(name, p + 12, 20); name[20] = 0;
			return p + 32;
		}
	}
	return 0;
}

static void showMessage(const char *msg) {
	// no font yet: show a red screen; the message is for whoever reads the code
	(void)msg;
	SetMode(MODE_0 | BG0_ON);
	BG_PALETTE[0] = RGB5(20, 0, 0);
	for (;;) VBlankIntrWait();
}

int main(void) {
#if defined(BENCH) || defined(PACETEST)
	// fill the unused stack with a marker so the results can show how deep the stack really went
	// (a few bytes of library data sit after .bss, so the free area starts at __iwram_overlay_end)
	{ extern u32 __iwram_overlay_end[]; u32 sp; __asm__ volatile ("mov %0, sp" : "=r"(sp));
	  for (u32 *p = __iwram_overlay_end; (u32)p < sp - 64; p++) *p = 0x57AC57AC; }
#endif
	irqInit();
	irqSet(IRQ_VBLANK, onVBlank);
	irqEnable(IRQ_VBLANK);
	*(volatile u16 *)0x04000204 = 0x4317;         // faster cartridge reads (same as most GBA games)

	// (static, in EWRAM: main's stack frame stays live under the whole emulation, and the stack is short)
	static u32 size __attribute__((section(".sbss"))); static char name[21] __attribute__((section(".sbss")));
	const u8 *rom = findGame(&size, name);
	if (!rom) showMessage("no game attached");
	if (!vcsInit(rom, size)) showMessage("this cartridge type is not supported yet");
	soundInit();                                  // (uses timers 0 and 1, DMA1 and the timer 1 interrupt)

	for (int i = 0; i < 128; i++) {
		u32 c = ntsc[i];
		BG_PALETTE[i] = RGB5(((c >> 16) & 0xFF) >> 3, ((c >> 8) & 0xFF) >> 3, (c & 0xFF) >> 3);
	}
	// Mode 4 bitmap, 160 pixels stretched to 240 with the BG2 scaler
	REG_BG2PA = 171; REG_BG2PB = 0; REG_BG2PC = 0; REG_BG2PD = 256;
	REG_BG2X = 0; REG_BG2Y = 0;
	SetMode(MODE_4 | BG2_ON);

	int first = 40, guessFrames = 0, page = 1;
	for (int i = 0; i < 32; i++) sqDrop[i] = 6 * i + 5;  // the even spread until the first choice
	sqReset();
	memset(sqMemo, 0, sizeof sqMemo);
#ifdef BENCH
	sqEvents = sqLastEvent = sqCycles = sqFrames = 0;
#endif
	setRowMap(first);
	u32 emuFrames = 0;
	extern int drawThisFrame;
#ifdef BENCH
	static const char tag[] __attribute__((used)) = "SRAM_V113";   // tells emulators: 32K save memory
	(void)tag;
	*(volatile u16 *)0x04000108 = 0; *(volatile u16 *)0x0400010C = 0;
	*(volatile u16 *)0x0400010E = 0x84;           // timer 3 counts timer 2 overflows
	*(volatile u16 *)0x0400010A = 0x80;           // timer 2 counts every CPU cycle
	// (static, in EWRAM, for the same reason; they are used once a frame)
	static u32 drawnSum EW, drawnN EW, skipSum EW, skipN EW, maxDrawn EW, maxSkip EW, soundSum EW;
	drawnSum = drawnN = skipSum = skipN = maxDrawn = maxSkip = soundSum = 0;
#if defined(PROF) || defined(PROF2)
	extern u32 profCpu, profRender, profFill, profComp, profCopy;
#endif
#endif

	for (;;) {
		scanKeys();
		u32 k = keysHeld();
#ifdef BENCH
		k = 0;                                        // no buttons, so every run is the same
#endif
		u8 sa = 0xFF;
		if (k & KEY_RIGHT) sa &= ~0x80;
		if (k & KEY_LEFT)  sa &= ~0x40;
		if (k & KEY_DOWN)  sa &= ~0x20;
		if (k & KEY_UP)    sa &= ~0x10;
		inSWCHA = sa;
		inFire = (k & (KEY_A | KEY_B)) ? 0x00 : 0x80;
		u8 sb = 0x0B;                                   // colour TV, both difficulty switches "B"
		if (k & KEY_START)  sb &= ~0x01;                // Reset
		if (k & KEY_SELECT) sb &= ~0x02;                // Select
		if (k & KEY_L) sb |= 0x40;                      // left difficulty A
		if (k & KEY_R) sb |= 0x80;                      // right difficulty A
		inSWCHB = sb;
#ifdef AUDPRESS
		// sound test build (bench -Extra '-DAUDCHECK -DAUDPRESS'): the buttons of ref2600.py --press generic,
		// so the games start and make sound: RESET on frames 10-19; from frame 40 fire 8 frames in 16 and
		// the joystick right 80 frames, up 40, left 80, down 40, centre 80 (a 320-frame cycle)
		{
			u32 f = emuFrames, ph = (f - 40) % 320;
			sa = 0xFF; sb = 0x0B; inFire = 0x80;
			if (f >= 10 && f <= 19) sb &= ~0x01;
			if (f >= 40) {
				if ((f >> 3) & 1) inFire = 0x00;
				if (ph < 80) sa &= ~0x80; else if (ph < 120) sa &= ~0x10; else if (ph < 200) sa &= ~0x40; else if (ph < 240) sa &= ~0x20;
			}
			inSWCHA = sa; inSWCHB = sb;
		}
#endif

		u8 *dst = (u8 *)(page ? 0x0600A000 : 0x06000000);
		memset(rowTouched, 0, sizeof rowTouched);
		int sample = sqSample(emuFrames);
#ifdef BENCH
		drawThisFrame = (emuFrames & 3) == 0;
		if (emuFrames == BENCH_START) {
#if defined(PROF) || defined(PROF2)
			profCpu = profRender = profFill = profComp = profCopy = 0;
#endif
		}
		u32 c0 = clockCpu();
#endif
		if (sample) {                                   // a sample frame is drawn, with some left-out lines in spare rows
			drawThisFrame = 1;
			for (int i = sqG0(), e = sqG1(); i < e; i++)
				if (first + sqDrop[i] < VCS_LINES_MAX) dispRow[first + sqDrop[i]] = SQ_ROW0 + i - sqG0();
		}
		soundMark();
		vcsRunFrame(dst, dispRow, rowTouched);
#ifdef BENCH
		u32 c1 = clockCpu();
#endif
		soundFrame(vcsFrameLines);                     // the frame's sound (two samples a line)
#ifdef BENCH
		u32 dc = clockCpu() - c0;
		if (emuFrames >= BENCH_START && emuFrames < BENCH_END) {
			soundSum += c0 + dc - c1;                     // (part of dc)
			if (drawThisFrame) { drawnSum += dc; drawnN++; if (dc > maxDrawn) maxDrawn = dc; }
			else { skipSum += dc; skipN++; if (dc > maxSkip) maxSkip = dc; }
		}
#endif
		if (drawThisFrame) {
			for (int r = 0; r < 160; r++)
				if (!rowTouched[r]) { u32 *d = (u32 *)(dst + r * 240); for (int i = 0; i < 40; i++) d[i] = 0; }
			if (page) REG_DISPCNT |= BACKBUFFER; else REG_DISPCNT &= ~BACKBUFFER;
			page ^= 1;
		}
		if (sample) {
#ifdef BENCH
			u32 q0 = clockCpu();
#endif
			sqAfter(dst, first, emuFrames);
#ifdef BENCH
			if (emuFrames >= BENCH_START && emuFrames < BENCH_END) { sqCycles += clockCpu() - q0; sqFrames++; }
#endif
		}
#ifdef BENCH
		if (emuFrames == BENCH_END) {
			// results at 0x00, palette at 0x100, picture (160 x 160 palette numbers) at 0x1000
			volatile u8 *s = (volatile u8 *)0x0E000000;
#ifdef TRACE
			if (traceParam[4] & 1)                        // (without it, 0x1000 on holds the trace log)
#endif
			for (int r = 0; r < 160; r++) for (int x = 0; x < 160; x++) s[0x1000 + r * 160 + x] = dst[r * 240 + x];
			for (int i = 0; i < 128; i++) { u16 c = BG_PALETTE[i]; s[0x100 + i * 2] = c; s[0x101 + i * 2] = c >> 8; }
			sram32(0x04, 1);
			sram32(0x08, drawnSum); sram32(0x0C, drawnN); sram32(0x10, skipSum); sram32(0x14, skipN);
			sram32(0x18, maxDrawn); sram32(0x1C, maxSkip);
#if defined(PROF) || defined(PROF2)
			sram32(0x20, profCpu); sram32(0x24, profRender); sram32(0x28, profFill); sram32(0x2C, profComp); sram32(0x30, profCopy);
#endif
			sram32(0x34, BENCH_END - BENCH_START); sram32(0x38, first); sram32(0x3C, vbOffLine);
			for (int i = 0; i < 32; i++) s[0x48 + i] = sqDrop[i];   // smart squeeze: the lines left out (of frame
			sram32(0x68, sqEvents); sram32(0x6C, sqLastEvent);       // BENCH_END + 1), choices made, the last one
			sram32(0x70, sqCycles); sram32(0x74, sqFrames);                 // GBA cycles in sqAfter, sample frames
			{ extern u32 __iwram_overlay_end[]; sram32(0x40, (u32)__iwram_overlay_end);
			  u32 *p = __iwram_overlay_end;
			  while (*p == 0x57AC57AC) p++;
			  sram32(0x44, (u32)p); }                        // deepest stack address used
			sram32(0x78, soundSum);                           // GBA cycles in soundFrame (frames BENCH_START on;
			                                                  // 0x48-0x77 hold the squeeze results)
#ifdef TRACE
			traceSave();
#endif
			s[0] = 'B'; s[1] = 'N'; s[2] = 'C'; s[3] = 'H';      // written last: results complete
			for (;;) VBlankIntrWait();
		}
#endif

		// centre the picture on where the game actually starts drawing
		if (vbOffLine > 0 && vbOffLine < 120 && vbOffLine != first) {
			if (++guessFrames > 10) { first = vbOffLine; setRowMap(first); guessFrames = 0; sqReset(); }
		} else guessFrames = 0;
		emuFrames++;

#ifdef PACETEST
		// pacing test build (a developer tool): the normal build plus statistics of frames PACE_START to
		// PACE_END in save memory (0x00 "PACE", then counters: see pace.ps1)
		{
			extern u32 ptOn, ptExt, ptExtS, ptUnder, ptMinL, ptLate, ptWait;
			extern u32 soundPlayed(void), soundWritten(void);
			static u32 t0, p0, w0, drawnN;
			static const char tag[] __attribute__((used)) = "SRAM_V113";
			(void)tag;
			if (emuFrames == PACE_START) {
				*(volatile u16 *)0x04000108 = 0; *(volatile u16 *)0x0400010C = 0;
				*(volatile u16 *)0x0400010E = 0x84; *(volatile u16 *)0x0400010A = 0x80;   // timers 2+3: CPU cycles
				ptOn = 1; ptMinL = ~0u; p0 = soundPlayed(); w0 = soundWritten();
			}
			if (emuFrames > PACE_START && drawThisFrame) drawnN++;
			if (emuFrames == PACE_END) {
				u32 h, l;
				do { h = *(volatile u16 *)0x0400010C; l = *(volatile u16 *)0x04000108; } while (h != *(volatile u16 *)0x0400010C);
				u32 v[16] = { PACE_END - PACE_START, (h << 16 | l) - t0, drawnN, ptExt, ptExtS, ptUnder, ptMinL, ptLate,
					ptWait, soundWritten() - w0, soundPlayed() - p0, 0, 0, 0, 0, 0 };
				{ extern u32 __iwram_overlay_end[]; v[11] = (u32)__iwram_overlay_end;
				  u32 *p = __iwram_overlay_end; while (*p == 0x57AC57AC) p++; v[12] = (u32)p; }   // deepest stack use
				volatile u8 *sv = (volatile u8 *)0x0E000000;
				for (int i = 0; i < 16; i++) { sv[4 + 4 * i] = v[i]; sv[5 + 4 * i] = v[i] >> 8; sv[6 + 4 * i] = v[i] >> 16; sv[7 + 4 * i] = v[i] >> 24; }
				sv[0] = 'P'; sv[1] = 'A'; sv[2] = 'C'; sv[3] = 'E';
				for (;;) VBlankIntrWait();
			}
		}
#endif
#if !defined(BENCH)
		// keep the game at real 2600 speed, paced by its sound (sound.c): wait while enough sound is
		// queued; when behind, skip drawing (at most 3 frames in a row); when even that is too slow, the
		// game runs in slow motion while its sound plays on
		drawThisFrame = soundPace(drawThisFrame);
#endif
	}
}
