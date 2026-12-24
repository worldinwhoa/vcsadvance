// vcs.c - Atari 2600 TIA (graphics), RIOT (RAM, timer, joystick) and cartridge banking
// for VCSAdvance, an Atari 2600 emulator for the GBA. Built as ARM code in IWRAM (the GBA's fast memory).
//
// How drawing works: while the 6502 runs a scanline (76 cycles), every write to the TIA graphics
// chip is only logged (glue.s, a few instructions each) with the cycle it happened on. At the end of
// the line, lineEnd() replays the log: the line is drawn in segments, each segment with the register
// values that were live while the TV beam crossed it. Sprites are kept as 160-bit masks (5 words,
// one bit per pixel), so collisions are a handful of ANDs and empty parts of the line cost nothing.
#include <gba_types.h>
#include "M6502.h"
#include "vcs.h"
#include "sound.h"

M6502Core cpu;
extern u8 zp[512];                               // RAM lives at zp[$80-$FF] (glue.s, after romWin)
extern u8 romWin[4096];                          // the 4K cartridge bank the CPU sees (glue.s)
u32 romHotLo = 0x1000;                           // offsets >= this go to C (bank switching)
static u8 lineBuf[160] __attribute__((aligned(4)));     // background + playfield
static u8 spr[160] __attribute__((aligned(4)));         // sprite layer: colour | 0x80, 0 = nothing
static u32 sprU[5];                                     // which sprite-layer pixels are set this line

extern u8 cartRead[], cartWrite[];
// cold code goes to EWRAM: IWRAM is full
#define COLD __attribute__((section(".ewram"), noinline))
// The TIA write log of a line: glue.s pushes one word per write onto the ARM stack (newest at the
// lowest address), register | value<<8 | cycle of the line<<16.
#define LOG_REG(e) ((e) & 0x3F)
#define LOG_VAL(e) (((e) >> 8) & 0xFF)
#define LOG_EL(e) ((s32)(e) >> 16)

u8 inSWCHA = 0xFF, inSWCHB = 0x0B;                // inFire lives in glue.s
int vbOffLine = -1;
u8 audRegs[6];
int drawThisFrame = 1;
int vcsFrameLines __attribute__((section(".sbss")));

extern int curBank;                               // cart.c
void hotspot(u32 off);                            // cart.c: a cartridge access at or above romHotLo
void cartPoke(u32 off, u32 v);                    // cart.c: any other cartridge write
int cartInit(const u8 *rom, u32 size);            // cart.c: 0 = not a size the player takes
void cartPatch(void);                             // cart.c: after m6502Init
static u32 lineStartCycle;
static int vline, newFrame;

// TIA registers. Everything that decides how a line looks is kept in one struct, so the state at the
// start of a line can be compared and saved as a few words (see the line cache below). What most
// often differs from one frame to the next (positions, then reflection and colours) comes first:
// the cache walks the words that differ from the low end.
#define TIA_WORDS 9
#define TIA_COLOURS 3                              // the word with the four colours
static struct {
	u8 pP0, pP1, pM0, pM1;                         // positions 0-159
	u8 pBL, vblank, nus0, nus1;
	u8 ref0, ref1, rm0, rm1;
	u8 cBK, cPF, cP0, cP1;
	u8 ctrlpf, pf0, pf1, pf2;
	u8 g0n, g0o, g1n, g1o;
	u8 vd0, vd1, vdbl, bln;
	u8 blo, em0, em1;
	s8 hP0, hP1, hM0, hM1, hBL;                    // HMOVE amounts
} tia __attribute__((aligned(4)));
// the drawing code uses the plain register names
#define cBK tia.cBK
#define cPF tia.cPF
#define cP0 tia.cP0
#define cP1 tia.cP1
#define ctrlpf tia.ctrlpf
#define pf0 tia.pf0
#define pf1 tia.pf1
#define pf2 tia.pf2
#define nus0 tia.nus0
#define nus1 tia.nus1
#define ref0 tia.ref0
#define ref1 tia.ref1
#define g0n tia.g0n
#define g0o tia.g0o
#define g1n tia.g1n
#define g1o tia.g1o
#define vd0 tia.vd0
#define vd1 tia.vd1
#define vdbl tia.vdbl
#define bln tia.bln
#define blo tia.blo
#define em0 tia.em0
#define em1 tia.em1
#define rm0 tia.rm0
#define rm1 tia.rm1
#define vblank tia.vblank
#define pP0 tia.pP0
#define pP1 tia.pP1
#define pM0 tia.pM0
#define pM1 tia.pM1
#define pBL tia.pBL
#define hP0 tia.hP0
#define hP1 tia.hP1
#define hM0 tia.hM0
#define hM1 tia.hM1
#define hBL tia.hBL
extern u32 cx;                     // collision latches (in glue.s, where the 6502 reads them)
static u32 cxPrev;                 // collision bits from before this line (see lineEnd)
static u8 vsync;

// line masks: bit j of word i = pixel 32*i+j; objects P0, P1, M0, M1, BL, then PF, then any sprite
static u32 msk[7][5];
#define mP0 msk[0]
#define mP1 msk[1]
#define mM0 msk[2]
#define mM1 msk[3]
#define mBL msk[4]
#define mPF msk[5]
#define mAny msk[6]
static u8 occ[5];                  // which mask words each sprite object has pixels in (bit i = word i)
static u32 pfLo, pfHi;             // playfield as 40 groups of 4 pixels: groups 0-31, 32-39
static u32 dirty;                  // which masks need rebuilding
enum { D_P0 = 1, D_P1 = 2, D_M0 = 4, D_M1 = 8, D_BL = 16, D_PF = 32 };

// RIOT timer (MOS 6532, as Stella's M6532 models it). Times are T = 6502 bus cycle + 1 since power-on.
// A write of N at T sets the timer to N and decrements it on the next cycle and then once every
// interval (1, 8, 64 or 1024 cycles): it reads N - ((T - tStart) >> tShift) with tStart = Twrite + 1 -
// interval. After 0 it wraps to $FF, sets the interrupt flag (TIMINT bit 7) and counts down every cycle.
// Reading INTIM clears the flag (unless it is reading $FF, the wrap cycle) and the timer goes back to
// counting once per interval from the value read, on the same phase. Power-on: $FF, 1024, tStart 0.
static u32 tStart, tVal = 0xFF;
static int tShift = 10;
u32 skipCycles;                    // read by glue.s after vcsRead: cycles to add to the 6502 clock
// collisions are only worked out while the game is reading them
extern u32 cxLastFrame, frameNo;   // in glue.s, next to cx

// 8 bits -> 32 bits, each bit 4 wide (playfield, quad players); 8 -> 16 bits, each bit 2 wide (double
// players). Only read when a playfield or a wide player changes: they live in EWRAM (IWRAM is full).
static u32 exp4[256] __attribute__((section(".sbss")));
static u16 exp2[256] __attribute__((section(".sbss")));
static u8 rev[256] __attribute__((section(".sbss")));     // bit-reversed bytes

// ---- masks ------------------------------------------------------------------------------------
// ORs pattern e (bit 0 = leftmost pixel) into mask m from pixel p (0-159) on, wrapping at 160;
// returns the words it touched
static inline u32 place(u32 *m, int p, u32 e) {
	int wi = p >> 5, sh = p & 31;
	u32 o = 1u << wi;
	m[wi] |= e << sh;
	if (sh) {
		u32 r = e >> (32 - sh);
		if (r) { int w2 = wi == 4 ? 0 : wi + 1; m[w2] |= r; o |= 1u << w2; }
	}
	return o;
}
// gaps between the copies of NUSIZ modes 0-7, one byte each (0: no more copies); the wide
// modes 5 and 7 have one copy
static u16 copySteps[8] __attribute__((section(".data"))) = { 0, 16, 32, 0x1010, 64, 0, 0x2020, 0 };

// A RESPx/RESMx in the visible part of a line (Stella, ref2600): the object's counter restarts, so
// the copies still to come on this line are the new position's +16/+32/+64 copies only; the main
// copy first shows on the next line. A copy already being drawn goes on to its end, and one that
// started less than 4 clocks before the reset starts again at the new position (as the main copy
// would). At most one copy is being drawn at any clock (copies are 16 or more clocks apart, longer
// than a copy takes), so until the line ends such an object is drawn as: that one copy (specS: the
// clock its counter started, -999: none) and the copies after the main one at the new position
// (buildObj). Only pixels from the reset on are drawn after it, so pixels before it in the mask do
// not matter (copies that start on the next line may wrap round to the start of the mask).
static u32 specOn;                     // objects 0-3 (P0 P1 M0 M1, as D_ bits) drawn so this line
static s16 specS[4] __attribute__((section(".sbss")));
// the copy specS of object k into mask m: pattern e, pos as for buildObj (a wide player's pos is one
// more than its position byte, and its pixels start one clock later); returns the words it touched
static u32 __attribute__((noinline)) specCopy(u32 *m, int k, u32 e, int pos) {
	int f = specS[k] + (k < 2 ? 6 : 5) + (pos != (&pP0)[k]);   // its first pixel
	if (f >= 160) f -= 160;                           // (starts on the next line: harmless here)
	else if (f < 0) {                                 // started on the line before (or none: -999)
		if (f <= -32) return 0;
		e >>= -f; f = 0;
	}
	return place(m, f, e);
}

// rebuilds sprite object k (0-4) as pattern e at pos plus its copies (or its list: specOn; a wide
// player's pos is one more than its position byte); returns the words that changed
static u32 buildObj(int k, int pos, u32 e, u32 steps) {
	u32 *m = msk[k];
	u32 old = occ[k], o = 0;
	m[0] = m[1] = m[2] = m[3] = m[4] = 0;
	if (e) for (u32 main = specOn >> k & 1 ? (o = specCopy(m, k, e, pos), 0) : 1;; main = 1) {
		if (main) o |= place(m, pos, e);              // (not after a reset in the visible part: specS)
		if (!steps) break;
		pos += steps & 0xFF; steps >>= 8;
		if (pos >= 160) pos -= 160;
	}
	occ[k] = o;
	return old | o;
}
static u32 buildPlayer(int k, int pos, u32 g, int nus, int ref) {
	if (!g) return buildObj(k, 0, 0, 0);
	if (!(ref & 8)) g = rev[g];                       // bit 0 = leftmost pixel
	int mode = nus & 7;
	if (mode == 5 || mode == 7) {                     // double / quad width: one copy, one pixel later
		g = mode == 5 ? exp2[g] : exp4[g];
		if (++pos == 160) pos = 0;
	}
	return buildObj(k, pos, g, copySteps[mode]);
}
static u32 buildMissile(int k, int pos, int en, int rm, int nus) {
	u32 e = (en & 2) && !(rm & 2) ? (1u << (1 << ((nus >> 4) & 3))) - 1 : 0;
	return buildObj(k, pos, e, copySteps[nus & 7]);
}
static void buildPF(void) {
	// left half: PF0 bits 4-7 (16 px), PF1 bits 7-0 (32 px), PF2 bits 0-7 (32 px)
	u32 a = exp4[pf0 >> 4], b = exp4[rev[pf1]], c = exp4[pf2];
	mPF[0] = a | (b << 16);
	mPF[1] = (b >> 16) | (c << 16);
	u32 w2 = c >> 16;
	u32 l = (pf0 >> 4) | ((u32)rev[pf1] << 4) | ((u32)pf2 << 12);
	u32 r = (ctrlpf & 1) ? (rev[pf2] | ((u32)pf1 << 8) | ((u32)(rev[pf0] & 0x0F) << 16)) : l;
	pfLo = l | (r << 20); pfHi = r >> 12;
	if (ctrlpf & 1) {                                // right half mirrored: PF2 7-0, PF1 0-7, PF0 7-4
		u32 c2 = exp4[rev[pf2]], b2 = exp4[pf1], a2 = exp4[rev[pf0] & 0x0F];
		mPF[2] = w2 | (c2 << 16);
		mPF[3] = (c2 >> 16) | (b2 << 16);
		mPF[4] = (b2 >> 16) | (a2 << 16);
	} else {                                         // right half repeats the left
		mPF[2] = w2 | (a << 16);
		mPF[3] = b;
		mPF[4] = c;
	}
}
// object k (0-3) is reset at pixel X (visible part); its position byte is still the old one: the copy
// being drawn at X goes on (specS), or one that started less than 4 clocks before starts again at X - 1
static void __attribute__((noinline)) resCopies(u32 k, int X) {
	u32 nus = k & 1 ? nus1 : nus0, mode = nus & 7, b = 1u << k, st = copySteps[mode], on = specOn & b;
	int win = k >= 2 ? 4 + (1 << ((nus >> 4) & 3)) : mode == 5 ? 22 : mode == 7 ? 38 : 13;   // clocks from a
	int c = (&pP0)[k] - (k < 2 ? 6 : 5), s = -999, p;   // copy's start to its last pixel; c: where the main
	if (!on && c < 0) c += 160;                       // copy's counter started
	// the copies: reset before on this line: specS, then the ones after the main copy (those past 160
	// start on the next line); otherwise the usual ones, and each one's copy on the line before (it
	// may run into this one)
	for (int cs = on ? specS[k] : c;; cs = c) {
		p = X - cs - 1;                               // clocks of this copy before the reset
		if ((u32)p < (u32)win) s = p < 4 ? X - 1 : cs;
		else if (!on && (u32)(p + 160) < (u32)win) s = cs - 160;   // (p + 160 >= 4 here)
		if (!st) break;
		c += st & 0xFF; st >>= 8;
		if (!on && c >= 160) c -= 160;
	}
	specS[k] = s;
	specOn |= b; dirty |= b;
}

static void rebuild(void) {
	u32 d = dirty;
	dirty = 0;
	u32 t = 0;                                        // mask words that changed
	if (d & D_P0) t |= buildPlayer(0, pP0, (vd0 & 1) ? g0o : g0n, nus0, ref0);
	if (d & D_P1) t |= buildPlayer(1, pP1, (vd1 & 1) ? g1o : g1n, nus1, ref1);
	if (d & D_M0) t |= buildMissile(2, pM0, em0, rm0, nus0);
	if (d & D_M1) t |= buildMissile(3, pM1, em1, rm1, nus1);
	if (d & D_BL) t |= buildObj(4, pBL, ((vdbl & 1) ? blo : bln) & 2 ? (1u << (1 << ((ctrlpf >> 4) & 3))) - 1 : 0, 0);
	if (d & D_PF) buildPF();
	for (int i = 0; t; i++, t >>= 1)
		if (t & 1) mAny[i] = mP0[i] | mP1[i] | mM0[i] | mM1[i] | mBL[i];
}

// ---- drawing a segment of the current line ------------------------------------------------------
static inline void putBits(int base, u32 bits, u8 c) {
	c |= 0x80;
	u8 *lb = spr + base;
	while (bits) {
		if (bits & 0xFF) {
			if (bits & 1) lb[0] = c;
			if (bits & 2) lb[1] = c;
			if (bits & 4) lb[2] = c;
			if (bits & 8) lb[3] = c;
			if (bits & 16) lb[4] = c;
			if (bits & 32) lb[5] = c;
			if (bits & 64) lb[6] = c;
			if (bits & 128) lb[7] = c;
		}
		bits >>= 8; lb += 8;
	}
}

// fillGroups(w, n, bits, bg, fg): n words from w, word j = fg if bit j of bits is set, else bg.
// Eight words are worked out in registers and stored with one STM.
void fillGroups(u32 *w, int n, u32 bits, u32 bg, u32 fg) __attribute__((short_call));
__asm__(
	".pushsection .text\n\t.align 2\n\t.arm\n"
	"fillGroups:\n\t"
	"push {r4-r11}\n\t"
	"ldr r12,[sp,#32]\n\t"
	"cmp r2,#0\n\t"
	"cmpne r3,r12\n\t"
	"beq 6f\n\t"                                  // no playfield, or it has the background colour
	"subs r1,r1,#8\n\t"
	"bmi 2f\n"
	"1:\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r4,r3\n\tmovcs r4,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r5,r3\n\tmovcs r5,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r6,r3\n\tmovcs r6,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r7,r3\n\tmovcs r7,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r8,r3\n\tmovcs r8,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r9,r3\n\tmovcs r9,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r10,r3\n\tmovcs r10,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r11,r3\n\tmovcs r11,r12\n\t"
	"stmia r0!,{r4-r11}\n\t"
	"subs r1,r1,#8\n\t"
	"bpl 1b\n"
	"2:\n\t"                                      // r1 = left - 8: its low 3 bits are what is left
	"tst r1,#4\n\t"
	"beq 3f\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r4,r3\n\tmovcs r4,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r5,r3\n\tmovcs r5,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r6,r3\n\tmovcs r6,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r7,r3\n\tmovcs r7,r12\n\t"
	"stmia r0!,{r4-r7}\n"
	"3:\n\t"
	"tst r1,#2\n\t"
	"beq 4f\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r4,r3\n\tmovcs r4,r12\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r5,r3\n\tmovcs r5,r12\n\t"
	"stmia r0!,{r4-r5}\n"
	"4:\n\t"
	"tst r1,#1\n\t"
	"beq 5f\n\t"
	"movs r2,r2,lsr#1\n\tmovcc r4,r3\n\tmovcs r4,r12\n\t"
	"str r4,[r0]\n"
	"5:\n\t"
	"pop {r4-r11}\n\t"
	"bx lr\n"
	"6:\n\t"                                      // one colour: store it eight words at a time
	"mov r4,r3\n\tmov r5,r3\n\tmov r6,r3\n\tmov r7,r3\n\t"
	"mov r8,r3\n\tmov r9,r3\n\tmov r10,r3\n\tmov r11,r3\n\t"
	"subs r1,r1,#8\n\t"
	"bmi 8f\n"
	"7:\n\t"
	"stmia r0!,{r4-r11}\n\t"
	"subs r1,r1,#8\n\t"
	"bpl 7b\n"
	"8:\n\t"
	"tst r1,#4\n\t"
	"stmneia r0!,{r4-r7}\n\t"
	"tst r1,#2\n\t"
	"stmneia r0!,{r4-r5}\n\t"
	"tst r1,#1\n\t"
	"strne r4,[r0]\n\t"
	"pop {r4-r11}\n\t"
	"bx lr\n\t"
	".popsection");

// VBLANK: the beam draws black
static void zeroBytes(int a, int b) {
	u8 *p = lineBuf;
	while (a < b && (a & 3)) p[a++] = 0;
	if (b - a >= 4) { fillGroups((u32 *)(p + a), (b - a) >> 2, 0, 0, 0); a += (b - a) & ~3; }
	if (a < b) p[a++] = 0;                         // at most 3 left (a loop here becomes a memset call)
	if (a < b) p[a++] = 0;
	if (a < b) p[a] = 0;
}

#ifdef PROF2
extern u32 profFill, profComp, profCopy;
#define TMR (*(volatile u16 *)0x04000108)
#endif
// The playfield bit of a group of 4 pixels is latched on the group's first pixel (Stella), and the
// colours are live on every pixel. So a segment draws the groups that START in it, whole (the part
// after its end is redrawn by the next segment when needed). A segment that starts inside a group
// keeps the pixels the segment before drew there, unless a colour or VBLANK changed at the split:
// then headFill redraws them with the new colours and the group's playfield bit (taken as the
// current one: a playfield change within the same group before such a change is not followed).
static int headNeed;                   // a colour or VBLANK change at the split (chgCol, w01)
static COLD void headFill(int a, int b) {   // (rare: EWRAM)
	if (dirty & D_PF) rebuild();
	int g = a >> 2, e = (a | 3) + 1;
	if (e > b) e = b;
	u32 on = g < 20 ? pfLo >> g & 1 : ((pfLo >> 20) | (pfHi << 12)) >> (g - 20) & 1;
	u8 c = (vblank & 2) ? 0 : on ? ((ctrlpf & 2) ? (g < 20 ? cP0 : cP1) : cPF) : cBK;
	for (; a < e; a++) lineBuf[a] = c;
}
// a segment [a, b) of a drawn line: background, playfield and sprites, and collisions
static void __attribute__((noinline)) segment(int a, int b) {
	if (b <= a) return;
	if (headNeed && (a & 3)) headFill(a, b);
	headNeed = 0;
	if (vblank & 2) {                                 // VBLANK: the beam draws black
		zeroBytes(a, b);
		return;
	}
	if (dirty) rebuild();
#ifdef PROF2
	u32 pf0t = TMR;
#endif
	// background + playfield: the groups that start in [a, b), whole (see headFill)
	int ga = (a + 3) >> 2, gb = (b + 3) >> 2;
	if (ga < gb) {
		u32 bgw = cBK * 0x01010101u;
		u32 *w = (u32 *)lineBuf;
		int k = ga;
		if (k < 20) {                                 // left half
			int e = gb < 20 ? gb : 20;
			fillGroups(w + k, e - k, pfLo >> k, bgw, ((ctrlpf & 2) ? cP0 : cPF) * 0x01010101u);
			k = e;
		}
		if (k < gb)                                   // right half
			fillGroups(w + k, gb - k, ((pfLo >> 20) | (pfHi << 12)) >> (k - 20), bgw, ((ctrlpf & 2) ? cP1 : cPF) * 0x01010101u);
	}
#ifdef PROF2
	profFill += (u16)(TMR - pf0t);
#endif
	u32 c = cx;                                         // (kept in a register for the loop)
	for (int i = a >> 5, ie = (b - 1) >> 5; i <= ie; i++) {
		u32 rm = ~0u;
		if (i == (a >> 5)) rm &= ~0u << (a & 31);
		if (i == ie && (b & 31)) rm &= ~0u >> (32 - (b & 31));
		u32 any = mAny[i] & rm;
		if (!any) continue;
		u32 p0 = mP0[i] & rm, p1 = mP1[i] & rm, m0 = mM0[i] & rm, m1 = mM1[i] & rm, bl = mBL[i] & rm, pf = mPF[i] & rm;
		// collisions (bit = register*2 + 0 for D7, 1 for D6)
		if (m0) { if (m0 & p1) c |= 1 << 0; if (m0 & p0) c |= 1 << 1; if (m0 & pf) c |= 1 << 8; if (m0 & bl) c |= 1 << 9; if (m0 & m1) c |= 1 << 15; }
		if (m1) { if (m1 & p0) c |= 1 << 2; if (m1 & p1) c |= 1 << 3; if (m1 & pf) c |= 1 << 10; if (m1 & bl) c |= 1 << 11; }
		if (p0) { if (p0 & pf) c |= 1 << 4; if (p0 & bl) c |= 1 << 5; if (p0 & p1) c |= 1 << 14; }
		if (p1) { if (p1 & pf) c |= 1 << 6; if (p1 & bl) c |= 1 << 7; }
		if (bl & pf) c |= 1 << 12;
		int base = i << 5;
		sprU[i] |= any | (pf & any);
		if (ctrlpf & 4) {                              // playfield and ball in front of players
			putBits(base, m1 | p1, cP1);
			putBits(base, m0 | p0, cP0);
			putBits(base, pf & any, cPF);
			putBits(base, bl, cPF);
		} else {
			putBits(base, bl, cPF);
			putBits(base, m1 | p1, cP1);
			putBits(base, m0 | p0, cP0);
		}
	}
	cx = c;
}

// The same for a line that is not drawn: collisions only, so none of the drawing set-up.
static void __attribute__((noinline)) segCx(int a, int b) {
	if (b <= a || (vblank & 2)) return;
	if (dirty) rebuild();
	u32 c = cx;
	int i = a >> 5, ie = (b - 1) >> 5;
	u32 rm = ~0u << (a & 31);
	for (;; rm = ~0u) {
		if (i == ie && (b & 31)) rm &= ~0u >> (32 - (b & 31));
		if (mAny[i] & rm) {
			u32 p0 = mP0[i] & rm, p1 = mP1[i] & rm, m0 = mM0[i] & rm, m1 = mM1[i] & rm, bl = mBL[i] & rm, pf = mPF[i] & rm;
			if (m0) { if (m0 & p1) c |= 1 << 0; if (m0 & p0) c |= 1 << 1; if (m0 & pf) c |= 1 << 8; if (m0 & bl) c |= 1 << 9; if (m0 & m1) c |= 1 << 15; }
			if (m1) { if (m1 & p0) c |= 1 << 2; if (m1 & p1) c |= 1 << 3; if (m1 & pf) c |= 1 << 10; if (m1 & bl) c |= 1 << 11; }
			if (p0) { if (p0 & pf) c |= 1 << 4; if (p0 & bl) c |= 1 << 5; if (p0 & p1) c |= 1 << 14; }
			if (p1) { if (p1 & pf) c |= 1 << 6; if (p1 & bl) c |= 1 << 7; }
			if (bl & pf) c |= 1 << 12;
		}
		if (++i > ie) break;
	}
	cx = c;
}

// ---- cartridge ------------------------------------------------------------------------------
// Bank switching and cartridge RAM live in cart.c (EWRAM code: only bank switches use them).

// ---- the 6502's view of the machine (called from glue.s) ------------------------------------
// Cartridge hotspots and the RIOT come here; ROM, RAM and the TIA are handled in glue.s / M6502.s.
// cyc = the core's counter at the start of the instruction: cycles left in the line - 1 (<< 8)
static inline u32 nowCycle(s32 cyc, int delay) { return lineStartCycle + 75 - (cyc >> 8) + delay; }

// A game waiting for its timer runs a two-instruction loop: LDA/LDX/LDY/BIT INTIM (or TIMINT) and a
// branch back to it. Running every trip of it is slow, so when the read comes from such a loop (the
// instruction bytes say so), the clock jumps straight to the first trip whose read ends the loop.
// The trips skipped all read the timer while it counts by its interval, which changes nothing, and
// their outcome is known from the branch: exact, not a guess.
// pc = the host address of the next instruction (the branch); e = T - tStart of this read.
static COLD u32 timerSkip(u32 addr, const u8 *pc, u32 e) {
	if ((u32)(pc - romWin) - 3 >= 4096 - 5) return 0;     // the loop must be in the cartridge window
	u32 op = pc[-3], br = pc[0];
	if ((op != 0xAD && op != 0xAE && op != 0xAC && op != 0x2C) || (s8)pc[1] != -5) return 0;
	if (pc[-2] != (addr & 0xFF) || pc[-1] != (addr >> 8 & 0xFF)) return 0;   // an absolute read of this address
	u32 lim = (tVal + 1) << tShift, bound;
	if (e >= lim) return 0;                               // wrapped already: reading INTIM changes the timer
	u32 v = tVal - (e >> tShift);                         // what this read gives (interval mode)
	if (!(addr & 1)) {                                    // INTIM
		if (br == 0xD0) { if (op == 0x2C) return 0; bound = tVal << tShift; }      // BNE: until it reads 0
		else if (br == 0xF0) { if (op == 0x2C || v) return 0; bound = lim; }       // BEQ: while it reads 0
		else if (br == 0x10) { if (v & 0x80) return 0; bound = lim; }              // BPL: until the wrap
		else if (br == 0x30) { if (tVal < 0x80) return 0; bound = (tVal - 0x7F) << tShift; } // BMI: until < $80
		else return 0;
	} else {                                              // TIMINT: bit 7 = the flag, clear until the wrap
		if (br == 0x10 || (br == 0xF0 && op != 0x2C)) bound = lim;          // BPL / BEQ: until the wrap
		else return 0;
	}
	if (e >= bound) return 0;
	u32 gap = 7 + ((((u32)pc + 2) ^ ((u32)pc - 3)) >> 8 & 1);   // load 4 + branch 3 (+1 page crossed)
	return (bound - e + gap - 1) / gap * gap;               // whole trips whose reads keep the loop going
}

u32 vcsRead(u32 addr, s32 cyc, const u8 *pc) {
	if (addr & 0x1000) { u32 off = addr & 0xFFF; hotspot(off); return romWin[off]; }
	if (addr & 0x80) {                                  // RIOT (RAM is handled in glue.s)
		switch (addr & 7) {
		case 0: return inSWCHA;
		case 2: return inSWCHB;
		case 1: case 3: return 0;
		}
		u32 e = nowCycle(cyc, 4) - tStart;                  // the read is on bus cycle start + 3: T = that + 1
#ifndef NO_TIMER_SKIP                                   // (diagnostic build switch: never skip)
		u32 k = timerSkip(addr, pc, e);
		if (k) { skipCycles = k; e += k; }
#endif
		u32 lim = (tVal + 1) << tShift;
		if (addr & 1) return e >= lim ? 0x80 : 0;           // TIMINT
		if (e < lim) return (tVal - (e >> tShift)) & 0xFF;  // INTIM, counting once per interval
		u32 v = (0xFF - (e - lim)) & 0xFF;                  // after the wrap: once per cycle
		if (v != 0xFF) {                                    // reading clears the flag: back to the interval,
			u32 ph = (e >> tShift) << tShift;               // same phase (tStart moves on whole intervals)
			tStart += ph; tVal = v;
		}
		return v;
	}
	return 0;                                           // (TIA reads are done in glue.s)
}

// cartridge and RIOT writes (TIA writes go to the log in glue.s)
// Returns addr: glue.s puts it back in r12, which the core needs for a read-modify-write instruction's
// second write (INC $1FF8 writes $1FF8 twice). (Until 2026-12 this returned a plain cartridge address,
// or 0/1 after a real bank switch, which sent that second write to the TIA.)
COLD u32 vcsWrite(u32 addr, u32 v, s32 cyc, u32 delay) {
	v &= 0xFF;
	if (addr & 0x1000) {
		u32 off = addr & 0xFFF;
		cartPoke(off, v);
		return addr;
	}
	if ((addr & 0x294) == 0x294) {                     // RIOT timer
		static const u8 sh[4] = {0, 3, 6, 10};
		tShift = sh[addr & 3]; tVal = v;
		tStart = nowCycle(cyc, delay) + 1 - (1u << tShift);   // T of the write (bus cycle + 1) + 1 - interval
	}
	return addr;
}

// ---- line cache -----------------------------------------------------------------------------
// Most scanlines are the same from one frame to the next: same TIA state at the start of the line,
// same writes on the same cycles. Such a line adds the same collision bits and draws the same pixels
// as before, so for every line the cache keeps its input (state at the start + write log), the
// collision bits it added and a number naming its picture. A line whose input is unchanged adds the
// remembered collision bits, and when the screen page row it goes to already shows that picture,
// drawing is skipped too. Its writes are still replayed so the state after it is right; when the
// whole line repeats last frame's exactly, that state is simply the next line's saved start state.
// The cache lives in EWRAM: comparing ~10-30 words there is far cheaper than redrawing the line.
#define LC_LOG 64
static int combNext;              // the next line starts with the HMOVE comb (see upTo)
enum { LC_CXOK = 1 << 8, LC_VBW = 2 << 8, LC_MOK = 4 << 8, LC_FX = 8 << 8, LC_AUD = 16 << 8, LC_CLR = 32 << 8,
	LC_COMB = 64 << 8, LC_SETC = 128 << 8 };
typedef struct {
	u32 info;                     // bits 0-7: log length (0xFF: nothing stored); LC_CXOK: cxAdd worked out,
	                              // LC_VBW: writes VBLANK (its picture can depend on the line before),
	                              // LC_MOK: mask worked out, LC_FX: writes VSYNC or VBLANK, LC_AUD: writes
	                              // sound registers, LC_CLR: writes CXCLR, LC_COMB: starts with the comb of
	                              // a late HMOVE on the line before (part of the input, like the log),
	                              // LC_SETC: its own late HMOVE combs the next line; bits 16-21: masks its writes
	                              // can dirty; bits 22-30: words of the TIA state its writes read or change
	u32 gen;                      // names the line's picture: a new number whenever its input changes
	u32 cxAdd;                    // collision bits the line adds (after its last CXCLR)
	u32 st[TIA_WORDS];            // TIA state at the start of the line
	u32 mask[TIA_WORDS];          // the bytes of st that matter for this line (see lineMask)
	u32 log[LC_LOG];              // the line's TIA writes
} LineCache;
static LineCache lc[VCS_LINES_MAX] __attribute__((section(".sbss")));
u32 pageGen[2][170] __attribute__((section(".sbss")));   // picture shown by each row of each page (0: none
                                  // known; rows 160-169: spare rows past the screen; main.c sqAfter reads it)
static u32 condBytes[TIA_WORDS] __attribute__((section(".sbss")));   // the bytes lineMask looks at
static u32 lcGen;                 // last picture number handed out
static u32 lcChain;               // the line before had the same state and writes as last frame
static u32 prevLines;             // lines 0 to prevLines-1 ran last frame (their entries are last frame's)
static u32 *rowGen, *otherGen;    // pageGen of the page being drawn and of the one on show
static s32 otherOff;              // from a row of the page being drawn to the same row of the other
static u8 *lbSrc;                 // screen row holding what lineBuf would hold (after a skipped draw)
static LineCache *tiaFrom;        // when set, the TIA state is its saved start state (not yet copied)
static u32 lcDiff;                // words of the TIA state that may differ from that saved state (they
                                  // are up to date in tia even while tiaFrom is set)
static u32 lcHits;                // lines this frame that were the same as last frame
static u32 lcBad, lcOff;          // frames in a row with few such lines; frames left with the cache off

// what a write to each register does, for the cache: bits 0-5 = masks it can make dirty (D_),
// FXB = VSYNC/VBLANK, AUD = sound, CLR = CXCLR (effects outside the TIA state struct), W_ = kinds for
// lineMask, T(w) = words of the TIA state that the replay reads or changes for it
enum { FXB = 1 << 6, AUD = 1 << 7, W_VBL = 1 << 8, W_CTRL = 1 << 9, W_PF = 1 << 10, W_GRP0 = 1 << 11,
	W_GRP1 = 1 << 12, W_EM0 = 1 << 13, W_EM1 = 1 << 14, W_EBL = 1 << 15, W_VD0 = 1 << 16, W_VD1 = 1 << 17,
	W_VDBL = 1 << 18, W_RM0 = 1 << 19, W_RM1 = 1 << 20, W_HMOVE = 1 << 21, CLR = 1u << 31 };
#define T(w) (1u << (22 + (w)))
static const u32 regFx[64] = {
	FXB, FXB | W_VBL | T(1), 0, 0, D_P0 | D_M0 | T(1), D_P1 | D_M1 | T(1), T(3), T(3),
	T(3), T(3), D_PF | D_BL | W_CTRL | T(4), D_P0 | T(2), D_P1 | T(2), D_PF | W_PF | T(4), D_PF | W_PF | T(4), D_PF | W_PF | T(4),
	D_P0 | T(0), D_P1 | T(0), D_M0 | T(0), D_M1 | T(0), D_BL | T(1), AUD, AUD, AUD,
	AUD, AUD, AUD, D_P0 | D_P1 | W_GRP0 | T(5), D_P0 | D_P1 | D_BL | W_GRP1 | T(5) | T(6) | T(7),
	D_M0 | W_EM0 | T(7), D_M1 | W_EM1 | T(7), D_BL | W_EBL | T(6),
	T(7), T(8), T(8), T(8), T(8), D_P0 | W_VD0 | T(6), D_P1 | W_VD1 | T(6), D_BL | W_VDBL | T(6),
	D_M0 | W_RM0 | T(0) | T(1) | T(2), D_M1 | W_RM1 | T(0) | T(1) | T(2),
	D_P0 | D_P1 | D_M0 | D_M1 | D_BL | W_HMOVE | T(0) | T(1) | T(7) | T(8), T(7) | T(8), CLR, 0, 0, 0 };
#define T_ALL 0x7FC00000u

// one 160-pixel row (the other screen page may already show the line)
static __attribute__((noinline)) void rowCopy(u8 *dst, const u8 *src) {
	u32 *d = (u32 *)dst; const u32 *s = (const u32 *)src;
	__asm__ volatile(
		"ldmia %1!,{r2-r9}\n\tstmia %0!,{r2-r9}\n\t"
		"ldmia %1!,{r2-r9}\n\tstmia %0!,{r2-r9}\n\t"
		"ldmia %1!,{r2-r9}\n\tstmia %0!,{r2-r9}\n\t"
		"ldmia %1!,{r2-r9}\n\tstmia %0!,{r2-r9}\n\t"
		"ldmia %1!,{r2-r9}\n\tstmia %0!,{r2-r9}\n\t"
		: "+r"(d), "+r"(s) : : "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "memory");
}

// word copy that the compiler keeps as a loop (it would call memcpy in ROM)
static inline void copyWords(u32 *d, const u32 *s, u32 n) {
	while (n--) { u32 v = *s++; __asm__("" : "+r"(v)); *d++ = v; }
}

#define TB(m, f) ((u8 *)(m))[(u8 *)&f - (u8 *)&tia]
static COLD void lcReset(void) {
	for (int i = 0; i < VCS_LINES_MAX; i++) lc[i].info = 0xFF;
	for (int i = 0; i < 170; i++) pageGen[0][i] = pageGen[1][i] = 0;
	lcGen = 0; lcChain = 0; lcDiff = 0; prevLines = 0; tiaFrom = 0; lcHits = lcBad = lcOff = 0;
	u32 *m = condBytes;
	for (int i = 0; i < TIA_WORDS; i++) m[i] = 0;
	TB(m, vblank) = TB(m, vd0) = TB(m, vd1) = TB(m, vdbl) = TB(m, g0n) = TB(m, g0o) = TB(m, g1n) = TB(m, g1o) = 0xFF;
	TB(m, em0) = TB(m, em1) = TB(m, rm0) = TB(m, rm1) = TB(m, bln) = TB(m, blo) = 0xFF;
	TB(m, pf0) = TB(m, pf1) = TB(m, pf2) = TB(m, ctrlpf) = 0xFF;
}

// Which bytes of the start state can change this line's picture or collisions, given its writes
// (1 bits = they can). Left out: the place, reflection, size and colour of objects that stay
// invisible all line (also when the line writes them only "off"), the reflection of a player whose
// graphics are all symmetric, the HMOVE amounts when there is no HMOVE, everything during VBLANK.
// The conditions only read bytes that stay in (condBytes) and the log, so any state that agrees with
// this one on the kept bytes looks the same and gets the same mask: it is kept with the line.
static __attribute__((noinline)) void lineMask(u32 *m, const u32 *log, u32 n) {
	u32 wr = 0, on = 0;                                 // kinds written, writes that can show something
	int sym0 = rev[g0n] == g0n && rev[g0o] == g0o, sym1 = rev[g1n] == g1n && rev[g1o] == g1o;
	for (u32 i = 0; i < n; i++) {
		u32 w = log[i], r = LOG_REG(w), v = LOG_VAL(w);
		wr |= regFx[r];
		switch (r) {
		case 0x0D: if (v & 0xF0) on |= W_PF; break;
		case 0x0E: case 0x0F: if (v) on |= W_PF; break;
		case 0x1B: if (v) on |= W_GRP0; if (rev[v] != v) sym0 = 0; break;
		case 0x1C: if (v) on |= W_GRP1; if (rev[v] != v) sym1 = 0; break;
		case 0x1D: if (v & 2) on |= W_EM0; break;
		case 0x1E: if (v & 2) on |= W_EM1; break;
		case 0x1F: if (v & 2) on |= W_EBL; break;
		}
	}
	for (int i = 0; i < TIA_WORDS; i++) m[i] = 0;
	TB(m, vblank) = 0xFF;
	if ((vblank & 2) && !(wr & W_VBL)) return;            // blank all line
	for (int i = 0; i < TIA_WORDS; i++) m[i] = ~0u;
	if (!(wr & W_HMOVE)) TB(m, hP0) = TB(m, hP1) = TB(m, hM0) = TB(m, hM1) = TB(m, hBL) = 0;
	int g0z = !g0n && !(on & W_GRP0), g1z = !g1n && !(on & W_GRP1);   // GRPx stays 0 all line
	int p0q = !(wr & W_VD0) && ((vd0 & 1) ? !g0o && (g0z || !(wr & W_GRP1)) : g0z);
	int p1q = !(wr & W_VD1) && ((vd1 & 1) ? !g1o && (g1z || !(wr & W_GRP0)) : g1z);
	int m0q = (!(em0 & 2) && !(on & W_EM0)) || ((rm0 & 2) && !(wr & W_RM0));
	int m1q = (!(em1 & 2) && !(on & W_EM1)) || ((rm1 & 2) && !(wr & W_RM1));
	int blz = !(bln & 2) && !(on & W_EBL);
	int blq = !(wr & W_VDBL) && ((vdbl & 1) ? !(blo & 2) && (blz || !(wr & W_GRP1)) : blz);
	int pfq = !(pf0 & 0xF0) && !pf1 && !pf2 && !(on & W_PF);
	int score = !pfq && ((ctrlpf & 2) || (wr & W_CTRL));  // the playfield may take the player colours
	if (p0q && !(wr & W_RM0)) TB(m, pP0) = 0;             // RESMP0 copies the player position
	if (p1q && !(wr & W_RM1)) TB(m, pP1) = 0;
	if (p0q || sym0) TB(m, ref0) = 0;
	if (p1q || sym1) TB(m, ref1) = 0;
	if (m0q) TB(m, pM0) = 0;
	if (m1q) TB(m, pM1) = 0;
	if (p0q && m0q) { TB(m, nus0) = 0; if (!score) TB(m, cP0) = 0; }
	if (p1q && m1q) { TB(m, nus1) = 0; if (!score) TB(m, cP1) = 0; }
	if (blq) TB(m, pBL) = 0;
	if (blq && pfq) { TB(m, cPF) = 0; if (!(wr & W_CTRL)) TB(m, ctrlpf) = 0; }
}

// Whole lines that look exactly like the last one worked out in one piece are not worked out
// again: lineCx keeps the collisions that line had, lineBuf still holds its pixels.
static u32 lineCx;
static int cacheCx, cachePix;          // lineCx / lineBuf still match the registers

// A line whose start state and writes are last frame's (the line before was, and its writes match)
// needs nothing more when it is not drawn or its picture is on screen already: its collision bits
// are known and the state after it is the next line's saved start state. Words of the state that
// may differ (lcDiff) are fine when they do not matter for this line (its mask) and its writes leave
// them alone: then they pass through the line unchanged.
// The rarer cases are kept out of line, so the common one (a line not drawn, the state as saved)
// stays short: it runs for most lines of most frames.
static u8 *framePage, *frameRowTouched;
static const s16 *frameDispRow;

// the words of the state in d that differ from e's saved start state but do not matter for the
// line; ~0 when one of them matters or the line's writes touch it
static u32 __attribute__((noinline)) lcDiffOk(const LineCache *e, u32 info, u32 d) {
	if (!(info & LC_MOK)) return ~0u;
	const u32 *s = (const u32 *)&tia, *st = e->st, *m = e->mask;
	u32 diff = 0;
	for (u32 w = 0; d >> w; w++)
		if ((d >> w & 1) && s[w] != st[w]) {
			if ((s[w] ^ st[w]) & m[w]) return ~0u;
			diff |= 1u << w;
		}
	return diff & info >> 22 ? ~0u : diff;
}
// a drawn line: is its picture on the screen page already (or on the other page, to copy)?
static int __attribute__((noinline)) lcOnScreen(const LineCache *e, u32 info, int row) {
	u32 g = e->gen;
	if ((info & (LC_VBW | LC_CXOK)) != LC_CXOK || (rowGen[row] != g && otherGen[row] != g)) return 0;
	lbSrc = framePage + row * 240;
	if (rowGen[row] != g) { rowCopy(lbSrc, lbSrc + otherOff); rowGen[row] = g; }
	frameRowTouched[row] = 1;
	return 1;
}
// A sound register write: noted for sound.c, which works out the frame's samples after the frame.
// It records which audio phase the write comes before: the line's four phases fall on colour clocks
// 9, 37, 81 and 149 (cycles 3, 12.3, 27 and 49.7), and a write on cycle el takes effect at colour
// clock 3 * el, like the graphics registers without a delay (writes on cycle 76+ count on into the
// next line's phases).
static COLD void audLog(u32 w) {
	u32 r = LOG_REG(w) - 0x15, v = LOG_VAL(w);
	s32 el = LOG_EL(w);
	audRegs[r] = v;
	u32 k = vline * 4 + (el >= 4) + (el >= 13) + (el >= 28) + (el >= 50) + (el >= 80) + (el >= 89) + (el >= 104) + (el >= 126);
	if (soundEvN < SOUND_EV_MAX) soundEv[soundEvN++] = k << 12 | r << 8 | v;
}
static void __attribute__((noinline)) lcSound(const u32 *a, u32 n) {
	for (u32 k = n; k--;) { u32 r = LOG_REG(a[k]) - 0x15; if (r < 6) audLog(a[k]); }
}
static int __attribute__((noinline)) lineFast(const u32 *log, u32 n) {
	u32 v = vline;
	if (!lcChain || v + 1 >= prevLines) return 0;      // this line and the next must have run last frame
	LineCache *e = &lc[v];
	u32 info = e->info;
	if ((info & (0xFF | LC_FX | LC_COMB)) != (n | (u32)combNext << 14)) return 0;   // (LC_COMB: see upTo)
	for (const u32 *a = log, *b = e->log, *ae = log + n; a != ae; ) if (*a++ != *b++) return 0;
	u32 diff = 0;
	if (lcDiff) { diff = lcDiffOk(e, info, lcDiff); if (diff == ~0u) return 0; }
	u32 c = info & LC_CLR ? 0 : cx;                    // CXCLR: only bits from after it are left
	int row = drawThisFrame ? frameDispRow[v] : -1;
	if (row >= 0) {
		if (!lcOnScreen(e, info, row)) return 0;
		c |= e->cxAdd;
	} else if (frameNo - cxLastFrame <= 1) {
		if (!(info & LC_CXOK)) return 0;
		c |= e->cxAdd;
	}
	cx = c;
	if (diff) {
		const u32 *s = (const u32 *)&tia;
		u32 *st = e->st;
		for (u32 w = 0; diff >> w; w++) if (diff >> w & 1) st[w] = s[w];
	}
	if (info & LC_AUD) lcSound(log, n);
	if (info & (LC_COMB | LC_SETC)) combNext = info >> 15 & 1;   // LC_SETC (combNext is 0 otherwise)
	tiaFrom = e + 1;
	lcDiff = diff;
	dirty |= (info >> 16) & 0x3F;
	cacheCx = cachePix = 0;                             // the registers jump to the line's end state
	lcHits++;
	return 1;
}

// bring the TIA state up to date after lineFast
static inline void tiaLoad(void) {
	if (!tiaFrom) return;
	u32 *t = (u32 *)&tia, d = lcDiff;
	const u32 *s = tiaFrom->st;
	for (u32 w = 0; w < TIA_WORDS; w++) { u32 x = s[w]; if (!(d >> w & 1)) t[w] = x; }
	tiaFrom = 0;
}

// ---- end of a scanline: replay the logged TIA writes ---------------------------------------
// The line is worked out in segments: a write that changes what the beam shows (or which objects
// overlap) first finishes the line up to the beam position with the old values. A write that
// changes nothing visible (the same value again, no motion, a disabled object, ...) costs no split.
static int segCur, segDraw;            // pixels of this line already worked out; drawing or not
// HMOVE comb: an HMOVE whose motion starts inside HBLANK (write on cycle 0-20: the TIA applies it
// 6 colour clocks later, before clock 68) extends HBLANK by 8 clocks, so pixels 0-7 of that line
// are black and collide with nothing (Stella; Berzerk's missile-missile test on frame 55 line 49
// depends on it). An HMOVE written on cycle 76-96 (an instruction that ran over the line end)
// blanks the next line. segComb: pixels 0-7 of this line are blanked; combNext: of the next one.
static int segComb, lineComb;
static void __attribute__((noinline)) upTo(int xs) {
	if (xs > 160) xs = 160;
	if (xs <= segCur) return;
	if (segComb && segCur < 8) {                       // the blanked pixels: black, no collisions
		int e = xs < 8 ? xs : 8;
		if (segDraw) zeroBytes(segCur, e);
		segCur = e;
		if (xs <= e) return;
	}
	if (!segDraw && cacheCx && !(lineCx & ~cx)) { segCur = xs; return; }   // nothing new can collide
	if (segDraw) segment(segCur, xs); else segCx(segCur, xs);
	segCur = xs;
}
static void __attribute__((noinline)) chg(int xs) { upTo(xs); cacheCx = cachePix = 0; }   // objects change
static void __attribute__((noinline)) chgCol(int xs) { cachePix = 0; if (segDraw) { upTo(xs); headNeed = 1; } }   // colours change
static inline int wrapPos(int p) { return p >= 160 ? p - 160 : p < 0 ? p + 160 : p; }

// RESxx after an HMOVE that made the comb (written on cycles 0-20 of this line), in HBLANK or in the
// 8 pixels the comb blanks: the counter starts at 159 (158 on the comb's last clocks), still gets the
// motion clocks that come after the reset (the HMxx amount + 8 of them in all, every 4 colour clocks
// from hmA, only those in HBLANK count), and is not clocked during the comb (Stella, ref2600; Robot
// Tank's RESBL on cycle 10). first: 6 for players, 5 for missiles and the ball.
static COLD int combResPos(int k, int el, int hmA) {
	int hr = 3 * el, t0 = (hmA + 3) & ~3;             // the motion clocks: t0, t0 + 4, ...
	int jmin = hr > t0 ? (hr - t0 + 3) >> 2 : 0;      // those from the reset on count,
	int n = (&hP0)[k] + 8, jmax = (79 - t0) >> 2;     // those in the visible part do not
	if (n > jmax) n = jmax;
	n -= jmin;
	int p = 8 + 156 - (hr >= 73 ? 158 : 159) - (n > 0 ? n : 0) + (k < 2 ? 6 : 5);   // (-7 .. 10)
	return p < 0 ? p + 160 : p;
}
// RESxx on cycles 0-25: its position (combResPos when an HMOVE written on cycles 0-20 of this line,
// before it, made the comb: older = the line's writes before it, newest first), or -1 for the visible
// part (cycles 23-25 without the comb)
static COLD int hbRes(int k, int el, const u32 *older, u32 m) {
	for (u32 j = 0; j < m; j++)
		if (LOG_REG(older[j]) == 0x2A && LOG_EL(older[j]) <= 20) return combResPos(k, el, 3 * LOG_EL(older[j]) + 6);
	return el >= 23 ? -1 : k < 2 ? 3 : 2;
}

// sprite objects d change: split first (the line up to the beam keeps their old look)
#define OBJCHG(d, update) do { u32 d_ = (d); if (d_) chg(X); update; dirty |= d_; } while (0)

// one playfield half as 20 groups of 4 pixels, bit 0 = leftmost
static inline u32 pfLeft(u32 p0, u32 p1, u32 p2) { return (p0 >> 4) | ((u32)rev[p1] << 4) | (p2 << 12); }
static inline u32 pfRight(u32 p0, u32 p1, u32 p2) {
	return (ctrlpf & 1) ? rev[p2] | (p1 << 8) | ((u32)(rev[p0] & 0x0F) << 16) : pfLeft(p0, p1, p2);
}
static inline u32 bitsFromTo(int a, int b) { return (1u << b) - (1u << a); }   // 0 <= a <= b <= 20
// a playfield register is about to change at xs: split only if a group not yet worked out changes
static void __attribute__((noinline)) pfChg(int xs, u32 n0, u32 n1, u32 n2) {
	if (xs > 160) xs = 160;
	if (xs > segCur) {
		int ga = segCur >> 2, gb = (xs + 3) >> 2;          // groups the part up to xs covers
		if (gb > 40) gb = 40;
		u32 dl = ga < 20 ? (pfLeft(pf0, pf1, pf2) ^ pfLeft(n0, n1, n2)) & bitsFromTo(ga, gb < 20 ? gb : 20) : 0;
		u32 dr = gb > 20 ? (pfRight(pf0, pf1, pf2) ^ pfRight(n0, n1, n2)) & bitsFromTo(ga > 20 ? ga - 20 : 0, gb - 20) : 0;
		if (dl | dr) upTo(xs);
	}
	cacheCx = cachePix = 0;
	dirty |= D_PF;
}

static void lineEnd(u8 *page, const s16 *dispRow, u8 *rowTouched, const u32 *log, u32 n) {
	int row = (vline < VCS_LINES_MAX && drawThisFrame) ? dispRow[vline] : -1;
	int draw = row >= 0, keep = 0, cached = 0, hit = 0;
	int need = draw ? 1 : (frameNo - cxLastFrame <= 1) ? 2 : 0;   // drawing / collisions only / nothing
	u32 k, info = 0, gen = 0;
	LineCache *e = 0;
	tiaLoad();
	u32 chain = lcChain, maybe = lcDiff;               // only words in maybe can differ from last time
	lcChain = lcDiff = 0;
	if (!lcOff && vline < VCS_LINES_MAX) {
		e = &lc[vline];
		info = e->info;
		u32 oldTouch = (info & 0xFF) == 0xFF ? T_ALL : info & T_ALL;   // words last time's writes touched
		u32 fresh = vline < prevLines, logCx = 0;
		u32 logSame = (info & (0xFF | LC_COMB)) == (n | (u32)combNext << 14);   // (combNext: this line's comb)
		k = 0;
		if (logSame) {
			for (; k < n; k++) if (log[k] != e->log[k]) break;
			if (k < n) {                                  // only colours written differently? (no collisions change)
				logSame = 0; logCx = 1;
				for (u32 j = k; j < n; j++) {
					u32 a = log[j], d = a ^ e->log[j];
					if (d && ((d & 0xFFFF00FF) || LOG_REG(a) - 0x06 > 3)) { logCx = 0; break; }
				}
			}
		}
		if (!logSame) {                                   // a new log: keep it and sum up what it does
			copyWords(e->log + k, log + k, n - k);
			if (!logCx) {
				u32 fx = 0;
				for (k = 0; k < n; k++) fx |= regFx[LOG_REG(log[k])];
				info = n | (info & LC_CXOK) | (fx & W_VBL ? LC_VBW : 0) | (fx & FXB ? LC_FX : 0) | (fx & AUD ? LC_AUD : 0)
					| (fx & CLR ? LC_CLR : 0) | (fx & 0x3F) << 16 | (fx & T_ALL) | (u32)combNext << 14;
			}
		}
		// the words of the state that differ from last time (after a line that matched, only those
		// in maybe can)
		const u32 *a = (const u32 *)&tia;
		u32 *b = e->st, dw = 0, cxSame = logSame | logCx;
		if (!(chain && fresh)) maybe = (1 << TIA_WORDS) - 1;
		for (u32 w = 0, d = maybe; d; w++, d >>= 1) if ((d & 1) && a[w] != b[w]) dw |= 1u << w;
		hit = logSame;
		if (dw) {
			u32 cd = 0;                                   // differences in the bytes that decide what shows
			for (u32 w = 0, d = dw; d; w++, d >>= 1) if (d & 1) cd |= (a[w] ^ b[w]) & condBytes[w];
			if (cd) {
				// these decide what is visible: a new picture (working out a new mask each time costs
				// more than it saves), unless the line is blank from end to end both times
				if (!(cxSame && (vblank & 2) && !(info & LC_VBW) && TB(b, vblank) == vblank)) {
					hit = cxSame = 0;
					info &= ~LC_MOK;
				}
			} else if (cxSame) {                          // the same writes: maybe only unseen things changed
				u32 *m = e->mask, pix = 1;
				if (!(info & LC_MOK)) { lineMask(m, log, n); info |= LC_MOK; }
				for (u32 w = 0, d = dw; d; w++, d >>= 1)
					if ((d & 1) && ((a[w] ^ b[w]) & m[w])) { pix = 0; if (w != TIA_COLOURS) { cxSame = 0; break; } }
				hit &= pix;
			} else hit = 0;
			for (u32 w = 0, d = dw; d; w++, d >>= 1) if (d & 1) b[w] = a[w];
		}
		// after the line, words that differ still may, and so may those the writes (this time's or
		// last time's) touch, unless the writes are the same and touch no differing word
		if (fresh) {
			u32 t = (info | oldTouch) & T_ALL;
			lcChain = 1; lcDiff = dw | (logSame && !(dw & t >> 22) ? 0 : t >> 22);
		}
		if (!hit) {                                       // a new picture
			if (lcGen == 0xFFFFFFFFu) lcReset();
			gen = e->gen = ++lcGen;
			if (!cxSame) info &= ~LC_CXOK;
		} else {
			lcHits++;
			gen = e->gen;
			if (draw && !(info & LC_VBW)) {               // already on screen, or on the other page
				if (rowGen[row] == gen) keep = 1;
				else if (otherGen[row] == gen) {
					u8 *d = page + row * 240;
					rowCopy(d, d + otherOff);
					rowGen[row] = gen; keep = 1;
				}
				if (keep) { draw = 0; need = 2; }
			}
		}
		if (need == 2 && (info & LC_CXOK)) { cached = 1; need = 0; }                              // collisions known
		e->info = info;
	}

	if (draw && lbSrc) {
		// lineBuf should hold the last line drawn (a VBLANK change mid-line leaves a few of its pixels)
		u32 vbw = info & LC_VBW;
		if (!e) for (u32 j = 0; j < n; j++) if (LOG_REG(log[j]) == 0x01) vbw = 1;   // (cache off)
		if (vbw) { copyWords((u32 *)lineBuf, (const u32 *)lbSrc, 40); cachePix = 0; }
		lbSrc = 0;
	}
	cxPrev = cx; cx = 0;                                // collect this line's collision bits on their own
	segDraw = draw;
	segCur = need ? 0 : 160;                            // nothing needed: never split
	segComb = combNext; combNext = 0;
	// where each TIA register's write is handled (the log keeps 6 address bits). A table of label
	// offsets rather than a switch, whose table the compiler would put in the slower cartridge ROM;
	// this one is kept in IWRAM.
#define L(r) &&w##r - &&w00
	static s16 wr[64] __attribute__((section(".data"))) = {
		L(00), L(01), L(None), L(None), L(04), L(05), L(06), L(07), L(08), L(09), L(0A), L(0B), L(0C), L(0D), L(0E), L(0F),
		L(10), L(10), L(10), L(10), L(10), L(15), L(15), L(15), L(15), L(15), L(15), L(1B), L(1C), L(1D), L(1E), L(1F),
		L(20), L(21), L(22), L(23), L(24), L(25), L(26), L(27), L(28), L(29), L(2A), L(2B), L(2C), L(None), L(None), L(None),
		L(None), L(None), L(None), L(None), L(None), L(None), L(None), L(None), L(None), L(None), L(None), L(None), L(None), L(None), L(None), L(None) };
#undef L
	for (u32 i = n; i--;) {                             // oldest write first
		u32 w = log[i], v = LOG_VAL(w), d;
		int el = LOG_EL(w), p;
#define X (el >= 76 ? 160 : el * 3 - 68)                // beam position the write lands on
#define X1 (el >= 76 ? 160 : el * 3 - 67)               // one clock later: GRP, ENAM, ENABL, REFP, VBLANK (Stella)
#define OBJCHG1(d, update) do { u32 d_ = (d); if (d_) chg(X1); update; dirty |= d_; } while (0)
		goto *(&&w00 + wr[LOG_REG(w)]);
		w00: if ((v & 2) && !(vsync & 2)) newFrame = 1; vsync = v; continue;
		w01:
			if ((vblank ^ v) & 2) { chg(X1); headNeed = 1; }
			if ((vblank & 2) && !(v & 2) && vbOffLine < 0) vbOffLine = vline;
			vblank = v; continue;
		w04: d = nus0 ^ v; OBJCHG(d & 7 ? D_P0 | D_M0 : d & 0x30 ? D_M0 : 0, nus0 = v); continue;
		w05: d = nus1 ^ v; OBJCHG(d & 7 ? D_P1 | D_M1 : d & 0x30 ? D_M1 : 0, nus1 = v); continue;
		w06: v >>= 1; if (cP0 != v) { chgCol(X); cP0 = v; } continue;
		w07: v >>= 1; if (cP1 != v) { chgCol(X); cP1 = v; } continue;
		w08: v >>= 1; if (cPF != v) { chgCol(X); cPF = v; } continue;
		w09: v >>= 1; if (cBK != v) { chgCol(X); cBK = v; } continue;
		w0A:                                         // bits 1-2 (score, priority) only change colours
			d = ctrlpf ^ v;
			if (d & 0x31) chg(X);
			else if (d & 6) chgCol(X);
			if (d & 1) dirty |= D_PF;
			if (d & 0x30) dirty |= D_BL;
			ctrlpf = v; continue;
		w0B: OBJCHG1((ref0 ^ v) & 8 ? D_P0 : 0, ref0 = v); continue;
		w0C: OBJCHG1((ref1 ^ v) & 8 ? D_P1 : 0, ref1 = v); continue;
		// playfield changes land a little later
		w0D: if ((pf0 ^ v) & 0xF0) pfChg(X + 2, v, pf1, pf2); pf0 = v; continue;
		w0E: if (pf1 != v) pfChg(X + 2, pf0, v, pf2); pf1 = v; continue;
		w0F: if (pf2 != v) pfChg(X + 2, pf0, pf1, v); pf2 = v; continue;
		// RESP0-RESBL (one handler; d = object, its position byte (&pP0)[d], its mask bit 1 << d):
		// in HBLANK position 3 (players) / 2 (hbRes: also after a comb HMOVE), in the visible part 5 / 4
		// pixels after the beam, and a player or missile there keeps its copies for the rest of the line
		// (resCopies; not needed when it is reset to where it is already, unless reset before this line)
		w10:
			d = LOG_REG(w) - 0x10;
			if (el >= 76) p = d < 2 ? 3 : 2;
			else if (el > 25 || (p = hbRes(d, el, log + i + 1, n - 1 - i)) < 0) {   // the visible part
				p = wrapPos(X + (d < 2 ? 5 : 4));
				if (d < 4) {
					if (p != (&pP0)[d] || (specOn & (1u << d))) { chg(X); resCopies(d, X); }
					(&pP0)[d] = p;
					continue;
				}
			}
			OBJCHG(p != (&pP0)[d] ? 1u << d : 0, (&pP0)[d] = p);
			continue;
		w15: audLog(w); continue;                    // sound (sound.c)
		w1B:                                         // GRP0 (also moves GRP1 to its delayed copy)
			d = 0;
			if (g0n != v && !(vd0 & 1)) d = D_P0;
			if (g1o != g1n && (vd1 & 1)) d |= D_P1;
			OBJCHG1(d, (g0n = v, g1o = g1n));
			continue;
		w1C:                                         // GRP1 (also moves GRP0 and ENABL to delayed copies)
			d = 0;
			if (g1n != v && !(vd1 & 1)) d = D_P1;
			if (g0o != g0n && (vd0 & 1)) d |= D_P0;
			if (((blo ^ bln) & 2) && (vdbl & 1)) d |= D_BL;
			OBJCHG1(d, (g1n = v, g0o = g0n, blo = bln));
			continue;
		w1D: OBJCHG1(((em0 ^ v) & 2) && !(rm0 & 2) ? D_M0 : 0, em0 = v); continue;
		w1E: OBJCHG1(((em1 ^ v) & 2) && !(rm1 & 2) ? D_M1 : 0, em1 = v); continue;
		w1F: OBJCHG1(((bln ^ v) & 2) && !(vdbl & 1) ? D_BL : 0, bln = v); continue;
		w20: hP0 = (s8)v >> 4; continue;
		w21: hP1 = (s8)v >> 4; continue;
		w22: hM0 = (s8)v >> 4; continue;
		w23: hM1 = (s8)v >> 4; continue;
		w24: hBL = (s8)v >> 4; continue;
		w25: OBJCHG(((vd0 ^ v) & 1) && g0o != g0n ? D_P0 : 0, vd0 = v); continue;
		w26: OBJCHG(((vd1 ^ v) & 1) && g1o != g1n ? D_P1 : 0, vd1 = v); continue;
		w27: OBJCHG(((vdbl ^ v) & 1) && ((blo ^ bln) & 2) ? D_BL : 0, vdbl = v); continue;
		w28:                                         // RESMP0: the missile is hidden, or shown again on the player
			// (at the 1x position + 4 / 8 / 11 for 1x / 2x / 4x players: Stella's getRespClock)
			OBJCHG((rm0 ^ v) & 2 ? D_M0 : 0, {
				if (!(v & 2) && (rm0 & 2)) pM0 = wrapPos(pP0 + ((nus0 & 7) == 5 ? 8 : (nus0 & 7) == 7 ? 11 : 4));
				if ((rm0 ^ v) & 2) specOn &= ~D_M0; rm0 = v; });   // (a copy list from a reset this line no longer applies)
			continue;
		w29:
			OBJCHG((rm1 ^ v) & 2 ? D_M1 : 0, {
				if (!(v & 2) && (rm1 & 2)) pM1 = wrapPos(pP1 + ((nus1 & 7) == 5 ? 8 : (nus1 & 7) == 7 ? 11 : 4));
				if ((rm1 ^ v) & 2) specOn &= ~D_M1; rm1 = v; });   // (a copy list from a reset this line no longer applies)
			continue;
		w2A:                                         // HMOVE: only objects with motion move
			if (el <= 20) segComb = 1;                // the comb (see upTo; segCur is still 0 here); hbRes
			else if (el >= 76) combNext = 1;            // (el is at most 81)
			d = (hP0 ? D_P0 : 0) | (hP1 ? D_P1 : 0) | (hM0 ? D_M0 : 0) | (hM1 ? D_M1 : 0) | (hBL ? D_BL : 0);
			if (d) OBJCHG(d, {
				pP0 = wrapPos(pP0 - hP0); pP1 = wrapPos(pP1 - hP1);
				pM0 = wrapPos(pM0 - hM0); pM1 = wrapPos(pM1 - hM1); pBL = wrapPos(pBL - hBL); });
			continue;
		w2B: hP0 = hP1 = hM0 = hM1 = hBL = 0; continue;
		w2C:                                         // CXCLR: collisions before it no longer matter
			if (draw) upTo(X);
			else if (X > segCur) segCur = X;
			cx = cxPrev = 0; continue;
		wNone: continue;
#undef X
#undef X1
#undef OBJCHG1
	}
	int pixSame = 0, whole = segCur == 0;               // (then nothing was worked out yet: cx is 0)
	if (whole) {                                        // no split: the whole line in one piece
		if (cacheCx && lineComb == segComb && (!draw || cachePix)) { cx = lineCx; pixSame = 1; }
		else {
			int a = 0;
			if (segComb) { a = 8; if (draw) zeroBytes(0, 8); }
			if (draw) segment(a, 160); else segCx(a, 160);
			lineCx = cx; lineComb = segComb; cacheCx = 1;
		}
	} else upTo(160);
	if (specOn) { dirty |= specOn; specOn = 0; }      // next line: the usual copies again
	if (e) {
		info |= (u32)combNext << 15;                    // LC_SETC (a same log has it already)
		if (need) { e->cxAdd = cx; e->info = info | LC_CXOK; }
		else { e->info = info; if (cached) cx = e->cxAdd; }
	}
	cx |= cxPrev;
	if (keep) { rowTouched[row] = 1; lbSrc = page + row * 240; }
#ifdef PROF2
	u32 pc0 = TMR;
#endif
	if (draw) {
		if (!pixSame) for (int i = 0; i < 5; i++) {     // merge the sprite layer onto the background
			u32 bits = sprU[i];
			if (!bits) continue;
			sprU[i] = 0;
			u8 *sp = spr + (i << 5), *lb = lineBuf + (i << 5);
			for (; bits; bits >>= 4, sp += 4, lb += 4) {
				if (!(bits & 15)) continue;
				if (sp[0]) { lb[0] = sp[0] & 0x7F; sp[0] = 0; }
				if (sp[1]) { lb[1] = sp[1] & 0x7F; sp[1] = 0; }
				if (sp[2]) { lb[2] = sp[2] & 0x7F; sp[2] = 0; }
				if (sp[3]) { lb[3] = sp[3] & 0x7F; sp[3] = 0; }
			}
		}
#ifdef PROF2
		u32 pc1 = TMR; profComp += (u16)(pc1 - pc0); pc0 = pc1;
#endif
		if (whole) cachePix = 1;
		rowCopy(page + row * 240, lineBuf);
		rowTouched[row] = 1;
		rowGen[row] = info & LC_VBW ? 0 : gen;           // (a line that writes VBLANK can keep pixels of the line
		                                                  // before: its number does not name its picture)
#ifdef PROF2
		profCopy += (u16)(TMR - pc0);
#endif
	}
}

#ifdef TRACE
// ---- trace (TRACE builds only; trace.ps1 reads it) --------------------------------------------
// vcsLine hands every line's write log (the words as glue.s pushed them: register | value<<8 |
// cycle<<16; in TRACE builds bits 6-7 also say which glue.s path logged the write: 0 = zero page
// or push (cycle = s + 3), 1 = zero page indexed (s + 4), 2 = absolute, via cartWrite (s + 4), where
// s = the line cycle the instruction started on) to traceLine before the line is replayed. Per
// frame: lines, writes and a hash h = (h ^ w) * 16777619 over the words without bits 6-7, oldest
// first, starting from 2166136261.
// Save memory (bytes; the 8-bit bus takes byte stores only):
//   0x00-0x47 BENCH results, 0x80-0xFF trace header (traceSave), 0x100 palette,
//   0x200 frame summaries, frames 0..TRACE_END, 8 bytes each: lines u16, writes u16, hash u32,
//   then the log: one word per write of the frames traceParam[2]..[3], in order:
//     bits 0-5 register, 6-13 value, 14-22 line of the frame, 23-29 s (127: out of range),
//     30-31 path (0-2 as above; the cycle is s + 3 for path 0, s + 4 otherwise)
//   and with traceParam[4] bit 1 one more word after each line of those frames:
//     bits 30-31 = 3, bits 0-8 line, 9-24 (host PC - 1 - romWin) & 0xFFFF = where the next
//     instruction's opcode sits in the 4K window, 25-27 bank, 28 the line was ended by WSYNC,
//     29 the next line starts with the CPU still waiting (timer skip).
//   With traceParam[4] bit 0 the picture fills 0x1000-0x73FF, so the log is split: from the end
//   of the summaries to 0x1000, then 0x7400-0x7FFF. Without it the log runs to 0x7FFF.
#define TR_SUM 0x200
#define TR_LOG (TR_SUM + 8 * (TRACE_END + 1))
static u32 trH __attribute__((section(".sbss")));
static u32 trWrites __attribute__((section(".sbss")));
static u32 trLines __attribute__((section(".sbss")));
static u32 trN __attribute__((section(".sbss")));          // log words stored
static u32 trDrop __attribute__((section(".sbss")));       // log words that did not fit
static u32 trDropFrame __attribute__((section(".sbss")));  // first frame that lost words
static u32 trCap __attribute__((section(".sbss")));        // log words that fit
static u32 trAEnd __attribute__((section(".sbss")));       // end of the first log part
static u32 trBGap __attribute__((section(".sbss")));       // from there to the second part
static u32 trCycBig __attribute__((section(".sbss")));     // logged writes with s outside 0..126
static u32 trMaxN __attribute__((section(".sbss")));       // most writes in one line
static u32 trLineBad __attribute__((section(".sbss")));    // frames where trLines != vline
static u32 trRamFirst __attribute__((section(".sbss")));   // first frame with a jump into A12=0 memory
static u32 trFrom __attribute__((section(".sbss")));
static u32 trTo __attribute__((section(".sbss")));
static u32 trFlags __attribute__((section(".sbss")));
u32 traceRamJump[2] __attribute__((section(".sbss")));     // M6502.s: jumps to A12=0 memory, last target

static COLD void trPut8(u32 o, u32 v) { volatile u8 *s = (volatile u8 *)0x0E000000; s[o] = v; }
static COLD void trPut32(u32 o, u32 v) { trPut8(o, v); trPut8(o + 1, v >> 8); trPut8(o + 2, v >> 16); trPut8(o + 3, v >> 24); }
static COLD void trPut(u32 e) {
	if (trN >= trCap) { if (!trDrop++) trDropFrame = frameNo; return; }
	u32 o = TR_LOG + trN * 4;
	if (o >= trAEnd) o += trBGap;
	trPut32(o, e);
	trN++;
}
static COLD void traceInit(void) {
	trH = 2166136261u; trWrites = trLines = trN = trDrop = trCycBig = trMaxN = trLineBad = 0;
	trDropFrame = trRamFirst = ~0u;
	traceRamJump[0] = traceRamJump[1] = 0;
	trFrom = traceParam[2]; trTo = traceParam[3]; trFlags = traceParam[4];
	if (trFlags & 1) { trAEnd = 0x1000; trBGap = 0x7400 - 0x1000; trCap = (0x1000 - TR_LOG + 0x8000 - 0x7400) / 4; }
	else { trAEnd = 0x8000; trBGap = 0; trCap = (0x8000 - TR_LOG) / 4; }
}
static COLD void traceLine(const u32 *log, u32 n, s32 cyc, const u8 *pc) {
	u32 h = trH, logIt = frameNo >= trFrom && frameNo <= trTo;
	for (u32 i = n; i--;) {                             // oldest write first
		u32 w = log[i], path = (w >> 6) & 3, wc = w & ~0xC0u;
		h = (h ^ wc) * 16777619u;
		if (logIt) {
			s32 s = (s32)(wc >> 16) - (path ? 4 : 3);
			if (s < 0 || s > 126 || path == 3) { s = 127; trCycBig++; }
			trPut((w & 0x3F) | ((w >> 8) & 0xFF) << 6 | (u32)vline << 14 | (u32)s << 23 | path << 30);
		}
	}
	if (logIt && (trFlags & 2)) {
		s32 next = (cyc < -(1 << 27) ? (cyc < -0x14000000 ? -(1 << 27) : (cyc & 0xFF) - (1 << 8)) : cyc) + (76 << 8);
		trPut(0xC0000000u | (u32)vline | (((u32)(pc - 1 - romWin)) & 0xFFFF) << 9 | (u32)(curBank & 7) << 25
			| (cyc < -(1 << 27) ? 1u << 28 : 0) | (next < 0 ? 1u << 29 : 0));
	}
	trH = h; trWrites += n; trLines++;
	if (n > trMaxN) trMaxN = n;
}
static COLD void traceFrame(void) {
	u32 f = frameNo;
	if (f <= TRACE_END) {
		u32 o = TR_SUM + f * 8;
		trPut8(o, trLines); trPut8(o + 1, trLines >> 8); trPut8(o + 2, trWrites); trPut8(o + 3, trWrites >> 8);
		trPut32(o + 4, trH);
	}
	if (trLines != (u32)vline) trLineBad++;
	if (traceRamJump[0] && trRamFirst == ~0u) trRamFirst = f;
	trH = 2166136261u; trWrites = trLines = 0;
}
COLD void traceSave(void) {                          // header: see trace.ps1 (parse-trace.py)
	trPut32(0x80, 0x31435254);                          // "TRC1"
	trPut32(0x84, TRACE_END);   trPut32(0x88, trFrom);     trPut32(0x8C, trTo);        trPut32(0x90, trFlags);
	trPut32(0x94, trN);         trPut32(0x98, trDrop);     trPut32(0x9C, trCap);       trPut32(0xA0, trDropFrame);
	trPut32(0xA4, trCycBig);    trPut32(0xA8, trMaxN);     trPut32(0xAC, trLineBad);   trPut32(0xB0, traceRamJump[0]);
	trPut32(0xB4, trRamFirst);  trPut32(0xB8, traceRamJump[1]); trPut32(0xBC, (u32)romWin); trPut32(0xC0, (u32)zp);
	trPut32(0xC4, TR_LOG);      trPut32(0xC8, trAEnd);     trPut32(0xCC, trAEnd + trBGap); trPut32(0xD0, frameNo);
}
#endif

// ---- frame loop -----------------------------------------------------------------------------
// The 6502 runs the whole frame in one call: each time it reaches the end of a scanline the core
// calls vcsLine(), which finishes the line, so the CPU registers are not saved and restored per line.
#if defined(PROF) || defined(PROF2)
u32 profCpu, profRender, profFill, profComp, profCopy;   // GBA cycles, summed (main.c reads and clears them)
static u32 profLast;
#define PTMR (*(volatile u16 *)0x04000108)
#endif
static int frameLines;

// called by the 6502 core (M6502.s) at the end of each scanline with its cycle counter and the end
// of the line's TIA write log; returns the counter for the next line, plus 1<<32 when the frame is
// complete
#ifdef TRACE
unsigned long long vcsLine(s32 cyc, const u32 *logEnd, const u8 *pc) {   // pc: M6502.s passes m6502pc
#else
unsigned long long vcsLine(s32 cyc, const u32 *logEnd) {
#endif
#if defined(PROF) || defined(PROF2)
	u32 t1 = PTMR;
	profCpu += (u16)(t1 - profLast);
#endif
	u32 n = cpu.tiaLogTop - logEnd;
#ifdef TRACE
	traceLine(logEnd, n, cyc, pc);
#endif
	if (!lineFast(logEnd, n))
		lineEnd(framePage, frameDispRow, frameRowTouched, logEnd, n);
	lineStartCycle += 76;
	vline++;
	if (cyc < -(1 << 27)) {                             // WSYNC (glue.s set the top bits): the next line starts at cycle 0
		if (cyc < -0x14000000) cyc = (cyc & 0xFF) | 0xF0000000;   // (glue.s wsyncLate) its write was on the next
		else cyc = (cyc & 0xFF) - (1 << 8);             // line already: that line is a WSYNC line too
	}
	cyc += 76 << 8;                                     // the counter holds cycles left - 1: >= 0 on cycles 0-75
	u32 done = newFrame || frameLines++ > 330;          // >330: no VSYNC, end anyway
#if defined(PROF) || defined(PROF2)
	u32 t2 = PTMR;
	profRender += (u16)(t2 - t1); profLast = t2;
#endif
	return (unsigned long long)done << 32 | (u32)cyc;
}

// the rows not drawn this frame: their pictures are gone (main.c clears them)
static void __attribute__((noinline)) rowsGone(const u8 *rowTouched) {
	for (int r = 0; r < 160; r++) if (!rowTouched[r]) rowGen[r] = 0;
}
// (runs once a frame, so it lives in EWRAM: IWRAM is full)
COLD void vcsRunFrame(u8 *page, const s16 *dispRow, u8 *rowTouched) {
	vbOffLine = -1;
	lcChain = 0;
	rowGen = pageGen[((u32)page >> 15) & 1];           // page 0 at 0x06000000, page 1 at 0x0600A000
	otherGen = pageGen[(((u32)page >> 15) & 1) ^ 1];
	otherOff = ((u32)page >> 15) & 1 ? -0xA000 : 0xA000;
	framePage = page; frameDispRow = dispRow; frameRowTouched = rowTouched; frameLines = 0;
#if defined(PROF) || defined(PROF2)
	profLast = PTMR;
#endif
	m6502RunXCyclesC(0, &cpu);                          // returns when vcsLine() says the frame is done
#if defined(PROF) || defined(PROF2)
	profCpu += (u16)(PTMR - profLast);
#endif
#ifdef TRACE
	traceFrame();                                       // (frameNo and vline are still this frame's)
#endif
	// When few lines repeat (the picture moves or flickers all over, or frames do not line up), the
	// cache costs more than it saves: it is switched off for a while, then tried again (its first
	// frame back only refreshes the entries, the second tells whether it pays).
	prevLines = vline < VCS_LINES_MAX ? vline : VCS_LINES_MAX;
	if (lcOff) { lcOff--; prevLines = 0; }             // entries are not last frame's
	else if (lcHits * 8 < vline) { if (++lcBad >= 2) { lcOff = 14; lcBad = 0; } }
	else lcBad = 0;
	lcHits = 0;
	vcsFrameLines = vline;                              // (sound.c: two samples a line)
	newFrame = 0; vline = 0; frameNo++;
	if (drawThisFrame) rowsGone(rowTouched);
}

// ---- start-up -------------------------------------------------------------------------------
COLD int vcsInit(const u8 *rom, u32 size) {
	if (!cartInit(rom, size)) return 0;
	for (int b = 0; b < 256; b++) {
		u32 e4 = 0, e2 = 0, r = 0;
		for (int k = 0; k < 8; k++) if (b & (1 << k)) { e4 |= 0xFu << (4 * k); e2 |= 3u << (2 * k); r |= 0x80 >> k; }
		exp4[b] = e4; exp2[b] = e2; rev[b] = r;
	}
	for (int i = 0; i < 512; i++) zp[i] = 0;
	m6502Init(&cpu);
	cartPatch();                                        // (3F cartridges: their store opcodes)
	for (int i = 0; i < 8; i++) {
		cpu.memTbl[i] = (u8 *)((u32)romWin - 0x1000 - i * 0x2000);
		cpu.readTbl[i] = (void *)cartRead;
		cpu.writeTbl[i] = (void *)cartWrite;
	}
	m6502Reset(&cpu);
	cpu.cycles += 75 << 8;                              // the first scanline (the counter is cycles left - 1)
	cpu.regPc = (u8 *)0x5B77;                           // the reset pushes this: RAM $00/$FF start as $5B/$77,
	                                                    // as they always have (some games read them)
	cpu.zeroPage = (u32)zp;
	pP0 = pP1 = pM0 = pM1 = pBL = 0;
	dirty = 0x3F;
	lcReset();
#ifdef TRACE
	traceInit();
#endif
	return 1;
}
