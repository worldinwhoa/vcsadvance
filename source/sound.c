// sound.c - Atari 2600 sound for VCSAdvance, an Atari 2600 emulator for the GBA.
//
// The TIA has two sound channels. Each line has two audio clocks, each in two phases at fixed colour
// clocks of the line: phase 0 at 9 and 81, phase 1 at 37 and 149 (Stella's model; tools\ref2600 has
// the same model clock by clock, see its README.txt "SOUND"). Every phase 1 gives one sample per
// channel, so there are two samples a line: 31,400 a second, 524 for a 262-line frame. A channel has
// a 5-bit divider (the channel steps when the divider has counted up to AUDF), a 4-bit pulse counter
// and a 5-bit noise counter whose feedback AUDC chooses; its output is pulse bit 0 * AUDV.
//
// While the 6502 runs, vcs.c only records the sound register writes with the audio phase they come
// before (sound.h). After the frame, soundFrame() works out the frame's samples in one go and puts
// them into a ring buffer; DMA1 feeds the ring to Direct Sound FIFO A, one sample per overflow of
// timer 0, and timer 1 counts the samples played. The work is done in runs: a channel's output only
// changes when it steps, so the cost is per step, not per sample; a silent channel (AUDV 0) is not
// stepped until it matters (tables jump 64, 8 or 1 steps), and a channel that steps on every audio
// clock (AUDF 0, common for noise) takes 8 steps per table lookup.
//
// Where it runs: IWRAM is full, and Thumb code in cartridge ROM and buffers in EWRAM (both slow,
// 16-bit, with wait states) made the sound cost 3-10% of a frame. The player draws in Mode 4, which
// leaves the sprite part of VRAM (0x06014000-0x06017FFF) unused, and VRAM has a 16-bit bus without
// wait states: Thumb code there runs as fast as from IWRAM. So the generator (genBlock: one routine
// with no calls, branch tables or division, so it can be copied) is copied there at start-up, and its
// channel state, sample buffers and the ring live there too. VRAM takes 16- and 32-bit writes only
// (8-bit writes to this part are lost), so all writes there are halfwords or words.
//
// The game's speed follows the sound (soundPace): a frame is emulated whenever the ring is short of
// sound. When the GBA is too slow for the game, the sound does not stop or stutter: both channels
// keep playing their current settings between frames (as the real TIA would if the 6502 paused), so
// pitch stays right, notes and effects last longer, and the game runs in slow motion as before.
#include <gba.h>
#include "vcs.h"
#include "sound.h"

#define EW __attribute__((section(".sbss")))       // EWRAM, cleared at start-up
// the generator: copied to VRAM by soundInit (the section's name gives __start_/__stop_ symbols)
#define VRC __attribute__((section("vramcode"), noinline, used))
#define INL static inline __attribute__((always_inline))

// ---- memory: sprite VRAM (see above) ----------------------------------------------------------
#define VR_CODE 0x06014000                          // genBlock, at most 0x2000 bytes
#define VR_RING 0x06016000                          // the ring: RING bytes, then room for a block that runs past
                                                    // its end (its first MIRROR bytes: the mirror of the start)
#define VR_CH   0x06017700                          // the two channels' state (Chan)
#define VR_EXP4 0x06017780                          // exp4 (below)
#define RING 4096                                   // samples in the ring (a multiple of 64)
#define MIRROR 64                                   // ring[0..63] repeated after the end (soundIrq)
#define BLOCK 680                                   // most samples per block (a frame has at most 664)
#define ring ((s8 *)VR_RING)                        // (sound samples are 0-120)

// ---- hardware: DMA1 -> FIFO A, timer 0 = sample clock, timer 1 = samples played ------------------
#define PERIOD 534                                  // GBA cycles per sample: 16777216 / 534 = 31,418 Hz
                                                    // (the 2600 makes 3579545 / 114 = 31,400 a second)
#define REG16(a) (*(volatile u16 *)(a))
#define REG32(a) (*(volatile u32 *)(a))
#define SNDH 0x0304                                 // SOUNDCNT_H: FIFO A at full volume, both speakers, timer 0
#define DMA1ON 0xB640                               // DMA1: on, FIFO timing, 32 bits, repeat, fixed destination

u32 soundEv[SOUND_EV_MAX] EW;                       // this frame's sound register writes (vcs.c)
u32 soundEvN EW;
static volatile u32 sndLap EW;                      // times the whole ring has been played
u32 sndW EW;                                        // samples written so far (ring index sndW % RING); even
#define W sndW
#ifdef PACETEST
// pacing test build (main.c): what the pacing did, saved at the end of the run
u32 ptOn EW, ptExt EW, ptExtS EW, ptUnder EW, ptMinL EW, ptLate EW, ptWait EW;
#define PT(x) do { if (ptOn) { x; } } while (0)
#else
#define PT(x) do { } while (0)
#endif

// Timer 1 overflowed: the whole ring has been played (DMA1 has already fetched a little past its
// end, from the mirror). Restart DMA1 at the start: empty FIFO A and fill it again from where the
// sound really is (ring[0], or a few samples on when this interrupt came late; the mirror played
// those meanwhile). Runs once every 4096 samples.
static void soundIrq(void) {
	u32 d = (u16)(REG16(0x04000104) - (65536 - RING));
	PT(if (d > ptLate) ptLate = d);
	d &= ~3u;
	REG16(0x040000C6) = 0;
	REG16(0x04000082) = SNDH | 0x0800;
	const u32 *s = (const u32 *)(ring + d);
	volatile u32 *fifo = (volatile u32 *)0x040000A0;
	*fifo = s[0]; *fifo = s[1]; *fifo = s[2]; *fifo = s[3]; *fifo = s[4]; *fifo = s[5]; *fifo = s[6]; *fifo = s[7];
	REG32(0x040000BC) = (u32)(s + 8);
	REG16(0x040000C6) = DMA1ON;
	sndLap++;
}

// samples played since start-up
static u32 played(void) {
	u16 ime = REG16(0x04000208);
	REG16(0x04000208) = 0;
	u32 lap = sndLap, t = REG16(0x04000104), f = REG16(0x04000202) & 0x10, t2 = REG16(0x04000104);
	REG16(0x04000208) = ime;
	if (f) { lap++; t = t2; }                       // overflowed, interrupt not served yet
	return lap * RING + (u16)(t - (65536 - RING));
}

// ---- the TIA sound channels -------------------------------------------------------------------
// Times are counted in audio clocks ("pairs": phase 0 + phase 1) from the start of the current block
// (a frame, or the stretch between two frames that soundPace adds when the game runs slow). Sample p
// is the output at phase 1 of pair p. A write recorded with phase index K comes before phase K
// (phase 2p = phase 0 of pair p, 2p+1 = phase 1): it changes the samples from K/2 on.
typedef struct {
	u32 s;              // noise counter (bits 0-4) | pulse counter (bits 5-8)
	u32 fl;             // what phase 0 worked out: bit 0 noise feedback, bit 1 noise bit 0, bit 2 pulse hold
	u32 pend;           // 1: fl is still to be worked out, at phase 0 of pair fdue (from s and AUDC then)
	s32 fdue;
	s32 ne;             // next pair whose phase 0 finds the divider at AUDF: the channel steps at its phase 1
	u32 audc, audf, audv;
	u32 o;              // output now: pulse bit 0 * AUDV
	s32 pos;            // samples of the current block worked out
	u32 pad[2];
} Chan;
#define ch ((Chan *)VR_CH)

// One step: G1 when fl comes fresh from s and the current AUDC (the usual case), G8 / G64 = 8 / 64
// such steps, B8 = the outputs (pulse bit 0) after each of the 8 steps (bit j: after step j + 1).
static u16 G1[16][512] EW, G8[16][512] EW, G64[16][512] EW;
static u8 B8[16][512] EW;
static u32 recip[33] EW;                            // (2^20 + d - 1) / d: x / d = x * recip[d] >> 20 for x < 1024
static const u32 exp4[16] = {                       // 4 bits -> 4 bytes of 0 / 1 (bit 0 -> byte 0); copied to VR_EXP4
	0x00000000, 0x00000001, 0x00000100, 0x00000101, 0x00010000, 0x00010001, 0x00010100, 0x00010101,
	0x01000000, 0x01000001, 0x01000100, 0x01000101, 0x01010000, 0x01010001, 0x01010100, 0x01010101 };

// phase 0 of a pair after a step (Stella's AudioChannel::phase0)
INL u32 flagsOf(u32 c, u32 s) {
	u32 nz = s & 31, pu = s >> 5, b4 = nz & 1, c3 = c & 3, hold, nf;
	hold = c3 < 2 ? 0 : c3 == 2 ? (nz & 0x1E) != 0x02 : !b4;
	if (c3 == 0) nf = ((pu ^ nz) & 1) || !(nz || pu != 0x0A) || !(c & 0x0C);
	else nf = (((nz >> 2) ^ nz) & 1) || nz == 0;
	return nf | b4 << 1 | hold << 2;
}
// phase 1 of a pair in which the channel steps (AudioChannel::phase1)
INL u32 stepWith(u32 c, u32 s, u32 fl) {
	u32 pu = s >> 5, nz = s & 31, pf, k = c >> 2;
	if (k == 0) pf = (((pu >> 1) ^ pu) & 1) && pu != 0x0A && (c & 3);
	else if (k == 1) pf = !(pu & 8);
	else if (k == 2) pf = !(fl & 2);
	else pf = !((pu & 2) || !(pu & 0x0E));
	nz = (nz >> 1) | (fl & 1) << 4;
	if (!(fl & 4)) pu = (~(pu >> 1) & 7) | pf << 3;
	return nz | pu << 5;
}

INL void chStep(Chan *h) {
	if (h->pend) h->s = G1[h->audc][h->s];
	else { h->s = stepWith(h->audc, h->s, h->fl); h->pend = 1; }
	h->fdue = h->ne + 1;
	h->ne += h->audf + 1;
	h->o = (h->s >> 5 & 1) * h->audv;
}

// a silent channel: do its steps before pair p at once
INL void chSkip(Chan *h, s32 p) {
	if (h->ne >= p) return;
	if (!h->pend) { chStep(h); if (h->ne >= p) return; }
	u32 f1 = h->audf + 1, k = ((u32)(p - 1 - h->ne) * recip[f1] >> 20) + 1, s = h->s, j;
	const u16 *g = G64[h->audc];
	for (j = k >> 6; j; j--) s = g[s];
	g = G8[h->audc];
	for (j = (k >> 3) & 7; j; j--) s = g[s];
	g = G1[h->audc];
	for (j = k & 7; j; j--) s = g[s];
	h->s = s;
	h->fdue = h->ne + (s32)((k - 1) * f1) + 1;
	h->ne += k * f1;
	h->o = (s >> 5 & 1) * h->audv;
}

// Samples go straight into the ring, as (ch0 + ch1) * 4 (0-120): the first channel of a block writes
// its output * 4, the second adds its own (the bytes cannot carry into each other). VRAM takes no byte
// writes, so a lone byte is a halfword read-modify-write. add = 0: write, 1: add.
INL void put1(u32 a, u32 v, u32 add) {
	u16 *hw = (u16 *)(a & ~1u);
	u32 x = *hw, sh = (a & 1) << 3;
	*hw = add ? x + (v << sh) : (x & ~(0xFFu << sh)) | v << sh;
}
// n samples from address a = v (or + v)
INL void fillV(u32 a, u32 n, u32 v, u32 add) {
	if (!n || (add && !v)) return;
	if (a & 1) { put1(a, v, add); a++; n--; }
	u32 w = v * 0x01010101u;
	if (n >= 2 && (a & 2)) { if (add) *(u16 *)a += w; else *(u16 *)a = w; a += 2; n -= 2; }
	if (add) for (; n >= 4; n -= 4, a += 4) *(u32 *)a += w;
	else for (; n >= 4; n -= 4, a += 4) *(u32 *)a = w;
	if (n >= 2) { if (add) *(u16 *)a += w; else *(u16 *)a = w; a += 2; n -= 2; }
	if (n) put1(a, v, add);
}

// the channel's samples up to (not including) p into buf, and its steps before pair p
INL void chGen(Chan *h, u8 *buf, s32 p, u32 add) {
	s32 pos = h->pos;
	if (pos >= p) return;
	h->pos = p;
	if (!h->audv) { chSkip(h, p); fillV((u32)buf + pos, p - pos, 0, add); return; }
	if (!h->pend && h->ne < p) {                    // a step with flags worked out under an earlier AUDC
		fillV((u32)buf + pos, h->ne - pos, h->o << 2, add); pos = h->ne; chStep(h);
	}
	// AUDC 0 and 11 give a constant 1 once the pulse counter has settled at 5: then the steps change
	// nothing that is heard, so they are done at once (as for a silent channel)
	u32 cst = h->audc == 0 || h->audc == 11;
	if (h->audf) {                                  // a step every AUDF + 1 audio clocks: the state in registers
		s32 ne = h->ne, f1 = h->audf + 1, fd = h->fdue;
		u32 s = h->s, v4 = h->audv << 2, o = h->o << 2;
		const u16 *g1 = G1[h->audc];
		while (ne < p && !(cst && (s >> 5) == 5)) {
			fillV((u32)buf + pos, ne - pos, o, add); pos = ne;
			s = g1[s]; fd = ne + 1; ne += f1;
			o = s & 0x20 ? v4 : 0;
		}
		h->s = s; h->ne = ne; h->fdue = fd; h->o = o >> 2;
		if (ne < p) chSkip(h, p);
		fillV((u32)buf + pos, p - pos, o, add);
		return;
	}
	// AUDF 0: a step on every audio clock
	if (h->ne > pos) { s32 e = h->ne < p ? h->ne : p; fillV((u32)buf + pos, e - pos, h->o << 2, add); pos = e; }
	if (cst && (h->s >> 5) == 5) { chSkip(h, p); fillV((u32)buf + pos, p - pos, h->o << 2, add); return; }
	while (pos < p && (((u32)buf + pos) & 3)) { chStep(h); put1((u32)buf + pos, h->o << 2, add); pos++; }
	if (pos >= p) return;
	u32 s = h->s, v = h->audv << 2;
	const u16 *g8 = G8[h->audc];
	const u8 *b8 = B8[h->audc];
	const u32 *x4 = (const u32 *)VR_EXP4;
	u32 *d = (u32 *)(buf + pos);
	if (add) for (; p - pos >= 8; pos += 8, d += 2) {
		u32 b = b8[s];
		s = g8[s];
		d[0] += x4[b & 15] * v; d[1] += x4[b >> 4] * v;
	} else for (; p - pos >= 8; pos += 8, d += 2) {
		u32 b = b8[s];
		s = g8[s];
		d[0] = x4[b & 15] * v; d[1] = x4[b >> 4] * v;
	}
	const u16 *g1 = G1[h->audc];
	for (; pos < p; pos++) { s = g1[s]; put1((u32)buf + pos, (s >> 5 & 1) * v, add); }
	h->s = s; h->ne = h->fdue = p; h->o = (s >> 5 & 1) * h->audv;
}

// a sound register write (sound.h format), coming before phase K of the block
INL void chWrite(Chan *h, u32 K, u32 r, u32 v) {
	if (r == 0) {                                   // AUDC: a phase 0 before it still uses the old one
		if (h->pend && 2 * h->fdue < (s32)K) { h->fl = flagsOf(h->audc, h->s); h->pend = 0; }
		h->audc = v & 15;
	} else if (r == 1) {                            // AUDF: the divider keeps counting from where it is
		u32 a = h->audf, nv = v & 31;
		s32 q = (K + 1) >> 1;                       // the first phase 0 that sees it
		if (q <= h->ne) {                           // (else it is the phase 1 of a step: the step uses it)
			u32 m = h->ne - q, d = m <= a ? a - m : 32 + a - m;   // divider value before that phase 0
			h->ne = q + (d <= nv ? nv - d : 32 - d + nv);       // (counts on to 31 and wraps when above)
		}
		h->audf = nv;
	} else {
		h->audv = v & 15;
		h->o = (h->s >> 5 & 1) * h->audv;
	}
}

// Works out a block of n samples (n even, at most BLOCK) with the writes ev[0..nev-1] (all before
// phase 2n) into the ring at W. The channels do not affect each other, so each runs through the block
// on its own: one that is heard somewhere in the block writes first, the other adds (a channel that is
// silent all block only steps). The block goes in a straight line from ring + W % RING; what lands
// past the end of the ring (the area after it) is copied to its start. Runs from VRAM: no calls.
VRC void genBlock(s32 n, const u32 *ev, u32 nev) {
	u32 r = W % RING, heard = (ch[0].audv ? 1 : 0) | (ch[1].audv ? 2 : 0);
	u8 *buf = (u8 *)ring + r;
	for (u32 i = 0; i < nev; i++) {                 // AUDV set to something heard
		u32 e = ev[i];
		if (((e >> 8) & 7) >= 4 && (e & 15)) heard |= 1 << ((e >> 8) & 1);
	}
	u32 first = heard == 2 ? 1 : 0;
	for (u32 k = 0; k < 2; k++) {
		u32 c = first ^ k;
		Chan *h = &ch[c];
		h->pos = 0;
		for (u32 i = 0; i <= nev; i++) {            // up to each of its writes, then to the end
			u32 e = i < nev ? ev[i] : (u32)(2 * n) << 12 | c << 8;
			if (((e >> 8) & 1) != c) continue;
			chGen(h, buf, (e >> 12) >> 1, k);
			if (i < nev) chWrite(h, e >> 12, ((e >> 8) & 7) >> 1, e & 0xFF);
		}
		h->ne -= n; h->fdue -= n;
	}
	if (r + n > RING) {                             // past the end: to the start
		u32 *d = (u32 *)ring; const u32 *sp = (const u32 *)(ring + RING);
		u32 m = r + n - RING;
		for (; m >= 4; m -= 4) *d++ = *sp++;
		if (m) *(u16 *)d = *(const u16 *)sp;
	}
	if (r < MIRROR || r + n > RING) {               // the mirror of the start after the end
		u32 *mm = (u32 *)(ring + RING); const u32 *s0 = (const u32 *)ring;
		for (u32 i = 0; i < MIRROR / 4; i++) mm[i] = s0[i];
	}
	W += n;
}
static void (*genV)(s32 n, const u32 *ev, u32 nev) EW;  // genBlock's copy in VRAM

// ---- blocks of samples ------------------------------------------------------------------------
static u32 carry[16] EW, nCarry EW;                // writes that land in the next frame (cycle 76+ of the last line)
static int sndFrameNo EW;

#ifdef AUDCHECK
// save memory: 0x200 + 4 f = hash of frame f (f <= 300; FNV-1 over the samples as played, (ch0 + ch1) * 4:
// ref2600.py's audsum.csv column mixhash), 0x6C0 + 2 f = its sample count, 0x7400 on = the samples of
// frames 297-300 (as played)
static u32 audRaw EW;                               // samples stored at 0x7400 so far
static void audCheck(const u8 *a, u32 n) {
	volatile u8 *sv = (volatile u8 *)0x0E000000;
	u32 f = sndFrameNo, h = 2166136261u;
	for (u32 i = 0; i < n; i++) {
		u32 v = a[i];
		h = (h ^ v) * 16777619u;
		if (f >= 297 && f <= 300 && audRaw < 0x8000 - 0x7400) sv[0x7400 + audRaw++] = v;
	}
	if (f <= 300) {
		sv[0x200 + 4 * f] = h; sv[0x201 + 4 * f] = h >> 8; sv[0x202 + 4 * f] = h >> 16; sv[0x203 + 4 * f] = h >> 24;
		sv[0x6C0 + 2 * f] = n; sv[0x6C1 + 2 * f] = n >> 8;
	}
}
#endif

// Hold the last level for HOLD samples after the end, in case the next frame comes late: if the sound runs
// dry, this is what the gap plays (soundFrame then moves on), not old samples from a lap ago.
#define HOLD 512
static void holdTail(void) {
	u16 *rh = (u16 *)ring;
	u32 last = ((u8 *)ring)[(W - 1) % RING], v = last | last << 8;
	for (u32 k = 0, r = W % RING; k < HOLD; k += 2, r = (r + 2) % RING) { rh[r >> 1] = v; if (r < MIRROR) rh[(RING + r) >> 1] = v; }
}

// the frame that just ended: lines * 2 samples from the writes vcs.c recorded
void soundFrame(int lines) {
	s32 n = 2 * lines;
#ifndef BENCH
	u32 P = played();
	if ((s32)(W - P) < 64) { W = (P + 64) & ~1u; PT(ptUnder++); }   // the sound ran dry (the gap played the held level)
	PT(if ((u32)(W - P) < ptMinL) ptMinL = W - P);
#endif
	if (n > BLOCK) n = BLOCK;                       // (vcs.c ends a frame after 332 lines)
	u32 lim = 2 * n, i = 0, j = 0;
	static u32 ev[16 + SOUND_EV_MAX] EW;            // the carried writes, then this frame's
	u32 m = 0;
	for (; i < nCarry && (carry[i] >> 12) < lim; i++) ev[m++] = carry[i];
	for (; j < soundEvN && (soundEv[j] >> 12) < lim; j++) ev[m++] = soundEv[j];
	u32 r0 = W % RING;
	genV(n, ev, m);
#ifdef AUDCHECK
	audCheck((const u8 *)ring + r0, n);             // (straight on past the ring's end, see genBlock)
#else
	(void)r0;
#endif
	// what lands after the frame (a write on cycle 76+ of its last line) waits for the next one
	u32 c = 0;
	for (; i < nCarry; i++) if (c < 16) carry[c++] = carry[i] - (lim << 12);
	for (; j < soundEvN; j++) if (c < 16) carry[c++] = soundEv[j] - (lim << 12);
	nCarry = c;
	soundEvN = 0;
	sndFrameNo++;
#ifndef BENCH
	holdTail();
#endif
}

// n more samples with no writes: the channels keep their settings (soundPace)
static void soundExtend(u32 n) {
	while (n) {
		u32 k = n > BLOCK ? BLOCK : n;
		genV(k, 0, 0);
		n -= k;
	}
	holdTail();                                     // (else what follows is the ring's sound of a lap ago)
}

// ---- pacing -------------------------------------------------------------------------------------
// A frame's emulation can take several hundred samples longer than the frames before it (measured with the
// generic input: up to 400-800 more in Combat, Asteroids, H.E.R.O., Space Invaders), so the guess of how long
// the next frame takes is a peak that decays slowly, and MARGIN more is kept queued on top of it, also when the
// game keeps up. (With the last two frames' maximum + 256 the sound ran dry in 26 of 32 games, up to 1 frame
// in 10.)
#define TARGET 1300                                 // samples queued after a frame when the game keeps up (41 ms)
#define MARGIN 512                                  // samples kept in hand against a frame that takes longer
#define DRAWM 256                                   // margin of the draw-or-skip decision (speed vs smoothness)
#define NEEDMAX 2800                                // most kept queued: + a block (680) + HOLD stays in the ring
static u32 pMark EW;
static u32 dPeak[2] EW;                             // samples played while a skipped / drawn frame ran: the peak,
                                                    // 1/32 less each frame of that kind
static int skipped EW;

void soundMark(void) { pMark = played(); }
#ifdef PACETEST
u32 soundPlayed(void) { return played(); }
u32 soundWritten(void) { return W; }
#endif

int soundPace(int drawn) {
	u32 P = played(), D = P - pMark;
	drawn = drawn != 0;
	u32 pk = dPeak[drawn];
	pk -= pk >> 5;
	if (D > pk) pk = D;
	dPeak[drawn] = pk;
	u32 dd = dPeak[1], ds = dPeak[0];               // a drawn / a skipped frame takes (guess)
	if (!ds) ds = dd;
	s32 L = W - P;                                  // queued now
#ifdef UNCAPPED
	(void)ds; (void)L;
	return 1;
#else
	// skip drawing the next frame (at most 3 in a row) when drawing it could run the sound low
	int draw = !(L < (s32)(dd + 262 + DRAWM) && skipped < 3);
	skipped = draw ? 0 : skipped + 1;
	s32 need = (draw ? dd : ds) + MARGIN;
	if (need > NEEDMAX) need = NEEDMAX;
	if (L < need) { soundExtend((need - L + 1) & ~1); PT((ptExt++, ptExtS += (need - L + 1) & ~1)); }   // too slow for the game: the sound plays on
	else {                                          // the game keeps up: wait for the sound (keeping need queued)
		s32 keep = need > TARGET ? need : TARGET;
		PT(if ((s32)(W - played()) > keep) ptWait++);
		while ((s32)(W - played()) > keep) {}
	}
	return draw;
#endif
}

// ---- start-up -----------------------------------------------------------------------------------
INL u32 stepFresh(u32 c, u32 s) { return stepWith(c, s, flagsOf(c, s)); }

void soundInit(void) {
	// the generator into VRAM (halfword copies: VRAM takes no byte writes)
	extern u16 __start_vramcode[], __stop_vramcode[];
	u16 *dv = (u16 *)VR_CODE;
	for (const u16 *sp = __start_vramcode; sp < __stop_vramcode; ) *dv++ = *sp++;
	genV = (void (*)(s32, const u32 *, u32))(VR_CODE + ((u32)genBlock - (u32)__start_vramcode));
	for (u32 i = 0; i < 16; i++) ((u32 *)VR_EXP4)[i] = exp4[i];
	for (u32 c = 0; c < 16; c++) {
		for (u32 s = 0; s < 512; s++) G1[c][s] = stepFresh(c, s);
		for (u32 s = 0; s < 512; s++) {
			u32 t = s, b = 0;
			for (u32 k = 0; k < 8; k++) { t = G1[c][t]; b |= (t >> 5 & 1) << k; }
			G8[c][s] = t; B8[c][s] = b;
		}
		for (u32 s = 0; s < 512; s++) {
			u32 t = s;
			for (u32 k = 0; k < 8; k++) t = G8[c][t];
			G64[c][s] = t;
		}
	}
	for (u32 d = 1; d <= 32; d++) recip[d] = ((1u << 20) + d - 1) / d;
	for (int c = 0; c < 2; c++) {                   // power-on: all 0, the divider matches AUDF 0 at once
		u32 *z = (u32 *)&ch[c];
		for (u32 i = 0; i < sizeof(Chan) / 4; i++) z[i] = 0;
	}
	nCarry = 0; soundEvN = 0; sndFrameNo = 0;
	for (u32 i = 0; i < (RING + BLOCK + 8) / 4; i++) ((u32 *)ring)[i] = 0;
	W = 512; sndLap = 0;
	REG16(0x04000084) = 0x0080;                     // sound on
	REG16(0x04000080) = 0;                          // (the tone and noise channels stay off)
	REG16(0x04000082) = SNDH | 0x0800;              // FIFO A empty
	volatile u32 *fifo = (volatile u32 *)0x040000A0;
	for (int i = 0; i < 8; i++) *fifo = 0;          // ring[0..31]
	REG32(0x040000BC) = (u32)(ring + 32);
	REG32(0x040000C0) = 0x040000A0;
	REG16(0x040000C6) = DMA1ON;
	irqSet(IRQ_TIMER1, soundIrq);
	irqEnable(IRQ_TIMER1);
	REG16(0x04000104) = 65536 - RING;               // timer 1 counts samples, interrupt each lap
	REG16(0x04000106) = 0x00C4;
	REG16(0x04000100) = 65536 - PERIOD;             // timer 0: the sample clock
	REG16(0x04000102) = 0x0080;
}
