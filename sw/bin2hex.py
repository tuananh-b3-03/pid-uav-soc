#!/usr/bin/env python3
"""Convert a raw little-endian binary (objcopy -O binary) to a $readmemh image.

One 32-bit word per line, word 0 = address 0x0000_0000, padded with NOPs
(0x00000013) to the IMEM depth so every M10K word is defined.

usage: python bin2hex.py firmware.bin firmware.hex [depth_words=4096]
"""
import sys


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    src, dst = sys.argv[1], sys.argv[2]
    depth = int(sys.argv[3]) if len(sys.argv) > 3 else 4096

    data = open(src, "rb").read()
    data += b"\x00" * ((-len(data)) % 4)
    words = [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]
    if len(words) > depth:
        print(f"error: image is {len(words)} words, IMEM holds {depth}", file=sys.stderr)
        return 2
    words += [0x00000013] * (depth - len(words))

    with open(dst, "w", newline="\n") as f:
        f.write("\n".join(f"{w:08x}" for w in words) + "\n")
    print(f"{dst}: {len(data)} bytes used of {depth * 4} ({100.0 * len(data) / (depth * 4):.1f} %)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
