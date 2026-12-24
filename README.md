# VCSAdvance

An Atari 2600 emulator for the Game Boy Advance, with sound. It runs on a real GBA from a flash cart, or in a GBA emulator.

**No games are included.** Use your own cartridge dumps.

## Quick start

1. Install Python 3 and [devkitPro](https://devkitpro.org/wiki/Getting_Started) with the `gba-dev` package, and set `DEVKITPRO`.
2. Build the emulator: `python build.py`
3. Add a game: `python pack.py game.a26 game.gba`
4. Copy `game.gba` to your flash cart. Each game becomes its own file.

## Controls

| GBA | Atari 2600 |
|---|---|
| D-pad | Joystick |
| A or B | Fire |
| Start | Game Reset (starts most games) |
| Select | Game Select |
| Hold L / hold R | Left / right difficulty switch to A |

## What works

- **Cartridges:** 2K, 4K, F8, F6, F4 (with or without Super Chip RAM), E0, E7, FA, CV, 3F and FE.
- **Accuracy:** in 32 test games, every graphics and sound chip write and the picture matched our cycle-exact reference emulator (in `tools/ref2600`) for the first 301 frames, and the sound matched sample for sample. That was without any buttons pressed.
- **Speed:** 15 of those 32 games ran at the full 60 frames per second and 24 stayed above 50, drawing one frame in four. The slowest were Jr. Pac-Man (29), Enduro (35) and Centipede (41). These were measured in mGBA, not on a real GBA.
- **Picture:** the 2600 shows about 192 lines and the GBA has 160. The emulator learns which lines repeat the one above and leaves those out, so small text stays readable.

## What does not work yet

- Paddles, keypads and a second player
- PAL colors and speed: PAL games run with NTSC colors at 60 Hz
- UA, FC, AR (Supercharger), DPC (Pitfall II), F0 and WD cartridges
- Small drawing errors in some games, and larger ones in a few, such as Star Raiders and Masters of the Universe

## How it works

The 6502 runs a whole scanline while each write to the graphics chip is only logged with its exact cycle. At the end of the line the log is replayed and the line is drawn in pieces. Lines that did not change since the last frame are not drawn again. The 6502 core and the drawing code run from the GBA's small fast memory, and the sound generator runs from unused video memory. The comments in `source` explain the details. Some of them, and the README of the reference emulator, mention test scripts that are not included here.

## Credits

- **[ARM6502](https://github.com/FluBBaOfWard/ARM6502)** by Fredrik Ahlström (FluBBa), public domain, is the processor core. `arm6502/CHANGES-FOR-2600.txt` lists what was changed.
- **[Stella](https://stella-emu.github.io/)** by Bradford W. Mott, Stephen Anthony and the Stella Team. The timing rules, the sound model and the cartridge detection follow Stella.
- **[devkitPro](https://devkitpro.org/)** for devkitARM and libgba.
- Written with help by [Claude Code](https://claude.com/claude-code).

## License

GNU General Public License, version 2 or later. See `LICENSE`. The ARM6502 core in `arm6502` was released into the public domain by its author and has its own license file.

Atari and Atari 2600 are trademarks of their owner. This project is not connected with Atari or Nintendo.
