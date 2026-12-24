#!/usr/bin/env python3
"""Makes one GBA file from the emulator and one 2600 game.   python pack.py game.a26 [game.gba]"""
import os, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIZES = (2048, 4096, 8192, 12288, 16384, 32768)


def pack(player, rom, name):
    """player + padding to 256 bytes + 32-byte header + the cartridge image"""
    if len(rom) not in SIZES:
        raise ValueError("%d bytes is not a cartridge size this emulator knows" % len(rom))
    player += b"\xff" * (-len(player) % 256)
    title = name.encode("ascii", "replace")[:20].ljust(20)
    return player + b"HV2600GM" + len(rom).to_bytes(4, "little") + title + rom


def main():
    if len(sys.argv) not in (2, 3):
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) == 3 else os.path.splitext(src)[0] + ".gba"
    if os.path.abspath(src) == os.path.abspath(out):
        sys.exit("The game and the new file have the same name")
    name = re.sub(r"\s*\(.*$", "", os.path.splitext(os.path.basename(src))[0])
    with open(os.path.join(HERE, "build", "player.gba"), "rb") as f:
        player = f.read()
    with open(src, "rb") as f:
        rom = f.read()
    try:
        data = pack(player, rom, name)
    except ValueError as e:
        sys.exit(str(e))
    with open(out, "wb") as f:
        f.write(data)
    print("Made", out)


if __name__ == "__main__":
    main()
