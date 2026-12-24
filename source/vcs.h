// vcs.h - Atari 2600 machine for VCSAdvance, an Atari 2600 emulator for the GBA.
#ifndef VCS_H
#define VCS_H
#include <gba_types.h>

#define VCS_LINES_MAX 320

// Set by main.c before each frame
extern u8 inSWCHA, inSWCHB, inFire;

// Read by main.c after each frame
extern int vbOffLine;           // line (counted from VSYNC) where the game turned VBLANK off
extern u8 audRegs[6];           // AUDC0, AUDC1, AUDF0, AUDF1, AUDV0, AUDV1
extern int vcsFrameLines;       // lines of the frame vcsRunFrame just ran
extern u32 pageGen[2][170];     // per screen page (0x06000000, 0x0600A000) and row: a number naming the
                                // picture in it, 0 = not known (two rows with the same number look the same)

int  vcsInit(const u8 *rom, u32 size);  // 0 = this cartridge type is not supported
void vcsRunFrame(u8 *page, const s16 *dispRow, u8 *rowTouched);

#ifdef TRACE
// TRACE builds (a developer tool on top of BENCH, see trace.ps1): every TIA write is recorded in
// save memory. Nothing of this is in the normal build.
#ifndef BENCH
#error TRACE needs BENCH
#endif
#ifndef TRACE_END
#define TRACE_END 300                    // frames 0..TRACE_END get a summary (count and hash)
#endif
#if TRACE_END > 440
#error TRACE_END too large: the summaries must fit in save memory 0x200-0x1000
#endif
// in main.c, read from ROM so trace.ps1 can patch it in the .gba file: "TRCPARM1", log from,
// log to, flags (bit 0: save frame BENCH_END's picture, bit 1: add a PC word at each line end)
extern const volatile u32 traceParam[8];
void traceSave(void);                    // vcs.c: the trace header (save memory 0x80-0xFF)
#endif

#endif
