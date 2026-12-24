// sound.h - Atari 2600 sound (TIA AUDC/AUDF/AUDV) for VCSAdvance, an Atari 2600 emulator for the GBA.
#ifndef SOUND_H
#define SOUND_H
#include <gba_types.h>

// vcs.c records every sound register write of the frame here (oldest first):
// audio phase index << 12 | register 0-5 (AUDC0, AUDC1, AUDF0, AUDF1, AUDV0, AUDV1) << 8 | value.
// The audio phase index counts the four audio phases of each line from the start of the frame
// (line * 4 + phases before the write's colour clock), see sound.c.
#define SOUND_EV_MAX 1024
extern u32 soundEv[SOUND_EV_MAX];
extern u32 soundEvN;

void soundInit(void);          // tables, DirectSound FIFO A, timer 0 (sample clock), timer 1 + DMA1
void soundFrame(int lines);    // the samples of the emulated frame that just ended (two per line)
void soundMark(void);          // main.c: a frame's emulation starts now (for soundPace)
int  soundPace(int drawn);     // main.c (not BENCH): keeps the game at the speed of its sound;
                               // returns whether to draw the next frame

#endif
