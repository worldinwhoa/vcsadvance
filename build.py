#!/usr/bin/env python3
"""Builds VCSAdvance: build/player.gba, the emulator without a game. Add a game with pack.py.

Needs Python 3 and devkitPro's GBA tools (devkitARM and libgba), found through the DEVKITPRO variable."""
import os, re, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
DKP = os.environ.get("DEVKITPRO", "/opt/devkitpro")
if os.name == "nt" and DKP.startswith("/opt/"):
    DKP = "C:/devkitPro"
ARM = os.environ.get("DEVKITARM", "")
if not os.path.isdir(ARM):
    ARM = os.path.join(DKP, "devkitARM")
EXE = ".exe" if os.name == "nt" else ""
ARCH = ["-mcpu=arm7tdmi", "-mtune=arm7tdmi", "-mthumb-interwork"]
DEFS = ["-DGBA", "-DCPU_2600", "-Iarm6502", "-Isource", "-I" + os.path.join(DKP, "libgba", "include")]
ASM = ["-x", "assembler-with-cpp"]
FAST = ["-marm", "-O2", "-fomit-frame-pointer", "-mlong-calls"]
PARTS = [                                       # source, object, flags; the link order matters
    ("source/main.c", "main.o", ["-mthumb", "-O2", "-mlong-calls"]),
    ("source/sound.c", "sound.o", ["-mthumb", "-O2", "-mlong-calls", "-fno-tree-loop-distribute-patterns", "-fno-jump-tables"]),
    ("source/cart.c", "cart.o", FAST),
    ("source/vcs.c", "vcs.iwram.o", FAST),      # .iwram.o: the linker script puts it into fast memory
    ("source/glue.s", "glue.o", ASM),
    ("arm6502/M6502.s", "M6502.o", ASM),
]


def run(tool, *args):
    path = os.path.join(ARM, "bin", "arm-none-eabi-" + tool + EXE)
    return subprocess.run([path, *args], cwd=HERE, check=True, stdout=subprocess.PIPE, universal_newlines=True).stdout


def main():
    if not os.path.isfile(os.path.join(ARM, "bin", "arm-none-eabi-gcc" + EXE)):
        sys.exit("devkitARM not found. Install devkitPro's gba-dev package and set DEVKITPRO.")
    os.makedirs(os.path.join(HERE, "build"), exist_ok=True)
    for src, obj, flags in PARTS:
        run("gcc", *ARCH, *DEFS, *flags, "-c", src, "-o", "build/" + obj)
    run("gcc", *ARCH, "-specs=gba.specs", *["build/" + p[1] for p in PARTS], "-L" + os.path.join(DKP, "libgba", "lib"), "-lgba",
        "-Wl,-Map,build/player.map", "-o", "build/player.elf")
    # The sound generator is copied to sprite VRAM: at most 8 KB, and it must not call other code (see sound.c)
    size = int(re.search(r"^vramcode\s+(\d+)", run("size", "-A", "build/player.elf"), re.M).group(1))
    if size > 8192:
        sys.exit("The sound generator is too big for its place in VRAM: %d bytes" % size)
    code = run("objdump", "-d", "-j", "vramcode", "build/player.elf")
    if [x for x in code.splitlines() if re.search(r"\sbl\s", x) and "genBlock+" not in x]:
        sys.exit("The sound generator calls code outside VRAM")
    run("objcopy", "-O", "binary", "build/player.elf", "build/player.gba")
    subprocess.run([os.path.join(DKP, "tools", "bin", "gbafix" + EXE), "build/player.gba", "-tVCSADVANCE", "-cVCSA", "-m00"],
                   cwd=HERE, check=True, stdout=subprocess.DEVNULL)
    print("Built build/player.gba, %d bytes" % os.path.getsize(os.path.join(HERE, "build", "player.gba")))


if __name__ == "__main__":
    main()
