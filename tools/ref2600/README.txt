ref2600.py - reference Atari 2600 emulator (timing + pictures) for debugging the GBA player
==========================================================================================

USAGE
  python -I ref2600.py "<rom.a26>" [--frames 301] [--out DIR]
         [--pic-frame 300]            frame for full_/view_ pictures (default: last frame)
         [--full-frames 10,20-22]     more frames for full_<f>.png
         [--log-frames 296-300]       frames for log_<f>.csv (default: last 5)
         [--first N]                  first 2600 line of the view (default: main.c rule, vbOffLine + guessFrames)
         [--trace-instr F:L0-L1]      instruction trace: trace_F_L0-L1.txt (frame line cycle addr bytes mnemonic A X Y S P)
         [--reset player|hw]          power-on state: player (default) mirrors vcsInit + m6502Reset; hw = normal 6502 reset
         [--timer stella|player]      RIOT timer: Stella's M6532 (default) or the player's model (vcs.c)
         [--branch-page-offset 0x90]  charge branch page crossings like the player's core (host address = romWin+0x90)
         [--audit]                    audit.txt: every place the game relies on behaviour the player does differently
         [--audio-frames 297-300]     sound samples of these frames: audio_<f>.raw (one byte a sample: ch0 | ch1 << 4,
                                      two samples a line) and audio_<f>.csv (sample, line, ch0, ch1, pulse bits)
         [--wav 40-339]               audio.wav of these frames: 16-bit mono, 31400 Hz, ch0 + ch1 with a gentle
                                      DC-blocking high-pass (like a TV's sound circuit)
         [--press generic]            input by frame (else none): RESET on frames 10-19; from frame 40 fire held 8
                                      frames in 16 and the joystick right 80 frames, up 40, left 80, down 40, centre 80
                                      (a 320-frame cycle). The player's -DAUDPRESS test build uses the same schedule.
         [--squeeze smart|even]       the view's 32 left-out lines: main.c's smart squeeze (default, class Squeeze)
                                      or the old fixed rule k % 6 == 5 (players built with -DSQ_OFF)
         [--dump-npz FILE]            all lines of the --full-frames and the picture frame as numpy arrays (f<frame>,
                                      first<frame>), for statistics
         [--view-drop 5,11,..]        the view's left-out lines given (e.g. a bench run's leftOut), not the squeeze's
         [--sq-dump FILE]             every 4th frame: "frame first bits" (bit k = line first+k differs from the line
                                      above, k = 1..191), to try other squeeze rules offline
  Outputs in DIR: summary.csv (frame,lines,writes,hash), log_<f>.csv (frame,line,cycle,reg,value),
  full_<f>.png (all lines of the frame, 160 wide, 2x2 pixels, HMOVE comb included), view_<f>.pic (160x160 palette
  indices, the player's row map: lines first..first+191 without the 32 left-out lines of that frame) and
  view_<f>.png (320x320), info.txt (lines/frame histogram, first, vbOffLine, banking, the squeeze's left-out lines
  and its choices: frame, kind, cost of the old and the new choice), optional trace and audit.
  Smart squeeze: the reference keeps the pixels of every 4th frame and runs main.c's rules on them (compare each
  line with the one above on the player's sample frames, choose with the same walk sqBest/sq_best), so view_<f>.pic
  shows the rows the player shows. A bench run saves the player's left-out lines (leftOut in results.json): they
  must equal info.txt's "left out after the last frame".
  Speed: 301 frames in 2-12 s (17-20 s with --audit).

  run_all.py [KEY,KEY..] [extra ref2600 args]   runs the 20 bench games into out\<KEY>, compares view_300.pic with
                                                the player's bench picture, writes out\validation.csv
  side.py KEY merged|merged-extra               out\KEY\side.png: reference | player | differing pixels (magenta)
  cmp_pic.py a.pic b.pic                        pixel / row / value-pair difference of two .pic files

DESIGN
  CPU    NMOS 6502, all 256 opcodes (illegal ones incl. LAX SAX DCP ISB SLO RLA SRE RRA ANC ALR ARR SBX LAS
         SHA/SHX/SHY/TAS, ANE/LXA with magic $EE like the player, NOP variants with their operand reads, KIL halts).
         Handlers are generated per opcode (gen_op) with every bus cycle explicit: reads, dummy reads (with side
         effects only where they matter: bank hotspots and RIOT), writes on their real cycle (RMW: old value then
         new value). Page-cross +1 for indexed reads only; branches +1 taken, +1 more if the target is on another
         page than the next instruction; JMP (ind) wrap bug; NMOS decimal mode ADC/SBC flags.
  Bus    13 bits. A12=1 cartridge (2K mirrored, 4K, F8/F6/F4 hotspots on reads and writes; Super Chip when
         rom[0:128]==rom[128:256], RAM writes at $x000-$x07F, reads at $x080-$x0FF; 8K starts in bank 1; as vcs.c).
         A12=0,A7=0 TIA (write reg = a&$3F, read a&$0F). A7=1,A9=0 RAM. A7=1,A9=1 RIOT.
         TIA reads return the undriven low bits as glue.s tiaRead does (a&$3F) plus D7/D6 collision bits; INPT0-3
         bit7 = 0, INPT4/5 = $80 (not pressed). SWCHA=$FF, SWCHB=$0B, SWACNT/SWBCNT read 0.
  RIOT   Stella's M6532: after a write of N the timer decrements on the next cycle and then every interval;
         after 0 it wraps to $FF and decrements every cycle, TIMINT bit 7 set; reading INTIM clears the flag
         (unless it wrapped on that cycle).
  TIA    Colour-clock exact event model (after Stella's TIA: objects are a counter + render state machine).
         A write on CPU bus cycle c takes effect at colour clock 3*(c+1) plus a per-register delay:
         PF0/1/2 +2, GRP0/1 and the VDEL shuffle +1, ENAM/ENABL +1, REFP +1, HMxx/HMCLR +2, HMOVE +6, VBLANK +1,
         others immediate. Counters run 0..159; main copy decodes at 156, other copies at 12/28/60 (NUSIZ).
         First pixel 6 clocks after a player decode (7 for double/quad), 5 after missile/ball decode.
         RESPx: counter reset to 157 in the visible area, 159 in HBLANK, 158 at the end of an extended HBLANK.
         HMOVE: motion clocks every 4 colour clocks while each object's 4-bit counter compare (HM ^ 8) has not
         matched (max 15), only while the object's clock is blanked; HMOVE landing at hctr 1..67 extends HBLANK by
         8 pixels (the black comb). HMxx writes while motion runs change the compare value (Stella's behaviour).
         PF is latched per 4-pixel group, reflect latched at x=80; score mode and PF priority; collisions every
         visible pixel on every frame (masks), none while VBLANK is on. WSYNC: CPU halted until the start of the next
         line; a WSYNC whose write cycle is already on the next line halts until the end of that line.
  Power-on (--reset player, mirrors vcsInit + m6502Reset in M6502.s): S=$FD after the reset sequence pushed
         PC=$5B77 and P=$26 into zero page (RAM $FF=$77, $FE=$26; $00=$5B lands in TIA reg 0 but the player only
         writes its shadow array, so it is NOT logged), I=1, Z=1, first instruction at cycle 7, timer $FF/1024,
         banks as vcsInit. --reset hw = plain 6502 reset (S=$FD, no stack writes).
  Cartridges (cart.c in the player, cart_init/detect_cart here; 2026-12-19): the type comes from the size and
         Stella's CartDetector signatures, in its order. 2K, 4K, F8, F6, F4 (Super Chip when the first 128 bytes
         repeat, as before), FA (12K, 256 bytes of RAM), E0 (start slices 4/5/6/7), E7 (16K; 8K/12K images are the
         top banks of a 16K one; RAM write ports read back as the RAM), CV (2K) and 3F (8K; any write to $00-$3F
         picks the 2K bank at $1000) and FE (after an access to $01FE, bit 5 of the next byte picks bank 0 or 1).
         3E, UA, 0840 and FC keep the plain scheme of their size (not emulated).
         info.txt starts with "cart <type>". Hotspots switch on reads, writes and dummy reads here; the player
         has no dummy reads and opcode fetches never switch there (the audit reports both).
  Frames Shared trace format: a frame ends at the end of the line on which a TIA write sets VSYNC bit 1, or after
         332 lines. The view's first line follows main.c (first=40; vbOffLine counted when VBLANK bit1 goes 1->0;
         first = vbOffLine after more than 10 consecutive frames that disagree).

VALIDATION (301 frames each, see out\validation.csv, out\sheet0..3.png = full_300 of all 20 games)
  All 20 games run; lines/frame 262 except Combat 263, H.E.R.O. 263 (see below), Asteroids 265 for frames
  11-266 then 262. H.E.R.O.: POWER, power bar, 3 lives, 6 dynamite, "Copyright 1984" crisp. Activision logos
  (Freeway, River Raid, Kaboom!, Seaquest) and copyright lines (Pitfall!, Enduro, Keystone Kapers, MegaMania)
  crisp; score digits readable; Berzerk shows its maze. Pictures equal the player's exactly for Combat,
  Adventure, Demon Attack, Missile Command (0 pixels) once the player's +1 line (late timer) is taken into account.

KNOWN SIMPLIFICATIONS / UNCERTAIN
  - RSYNC not emulated (every game writes it once at boot, frame 0; the player ignores it too).
  - No missile "starfield" / RESMx-during-draw width effects; player width fixed at decode (NUSIZ changes
    mid-draw take effect on the next copy); copies that wrap across the line end use the new line's state.
  - RESMPx locking offsets (5/9/12 by player size) and the score-mode right-half priority are from memory of
    Stella, not checked against hardware.
  - Delays (PF +2, GRP +1, HM +2, HMOVE +6, VBLANK +1) are Stella's values as I remember them.
  - RIOT: the "decrement on the next cycle" choice; with it Combat and H.E.R.O. give 263 lines (timing shown in
    the report). TIA undriven bits mirror the player, not real hardware.
  - Paddles (INPT0-3) read as glue.s does.

SOUND (TIA audio; audsum.csv = frame,samples,hash,nonzero,mixhash for every frame (mixhash: the same hash over
(ch0 + ch1) * 4, the bytes the player plays); audwrites.csv = every AUDC/AUDF/AUDV
write as frame,line,cycle,reg,value; hash = FNV-1 over the frame's sample bytes ch0 | ch1 << 4, h = (h ^ b) *
16777619 from 2166136261, the same as the player's -DAUDCHECK build stores)
  Model: Stella 6's Audio.cxx / AudioChannel.cxx (after Chris Brenner's analysis of the TIA schematics), written
  from memory, colour clock by colour clock:
  - Two audio clocks per line, each in two phases at fixed colour clocks of the line (0 = start of HBLANK = CPU
    cycle 0): phase 0 at 9 and 81, phase 1 at 37 and 149. Assumed: Stella's audio counter runs in step with the
    line counter (both start at 0 at power-on and nothing here moves them apart; RSYNC is not emulated).
  - Phase 0, per channel: if the channel was clocked at the previous phase 0, latch noise bit 0, work out the
    pulse-counter hold (AUDC&3: 0/1 never, 2 unless noise&$1E == 2, 3 unless the latched noise bit) and the
    noise feedback (AUDC&3 == 0: (pulse^noise)&1 or (noise == 0 and pulse == 10) or AUDC&$C == 0; else
    noise bit 2 ^ bit 0, or noise == 0). Then clocked = (divider == AUDF); divider = 0 if it equals AUDF or 31,
    else divider + 1. (So a divider above a new, smaller AUDF counts on to 31 and wraps.)
  - Phase 1: if clocked: pulse feedback from AUDC>>2 (0: bit1^bit0 and pulse != 10 and AUDC&3; 1: !bit3;
    2: !latched noise bit; 3: !(bit1 or !(pulse&$E))); noise = noise>>1 | feedback<<4; unless held,
    pulse = (~pulse>>1 & 7) | feedback<<3. Output sample = pulse bit 0 * AUDV, per channel (0-15).
  - Waveforms this gives (stepped with AUDF 0; period in steps, ones per period): AUDC 0/11 constant 1;
    1 poly4 15 (8); 2/3 465 (248); 4/5 div 2; 6/10 div 31 (18); 7/9 poly5 -> div 2, 31 (16); 8 poly9 511 (256);
    12/13 div 6 (3); 14 div 93 (49); 15 poly5 -> div 6, 93 (47). These are the documented TIA waveforms.
  - A write takes effect at colour clock 3 * (bus cycle + 1) (the graphics registers' rule, no extra delay):
    a phase on that clock or later sees it. Power-on: every register, counter and flag 0 (Stella's reset).
  - Samples belong to the line of their phase: frame f's samples are 2 * fstart .. 2 * (fstart + lines).
  Not modelled: the analogue output stage (Stella mixes the two channels non-linearly; here audio.wav simply
  adds them). Uncertain: the exact phase positions (9/37/81/149) and the write-timing edge cases are Stella's as
  remembered, not checked against hardware.
