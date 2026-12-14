#!/usr/bin/env python3
"""Block-level hashing/diff of a disk image, so only changed blocks are written back to the SD card.

  blockhash.py hash IMG HASHFILE            # SHA-1 of every BLOCK-sized block -> HASHFILE (20 B each)
  blockhash.py diff IMG HASHFILE OUTDIR     # write OUTDIR/blocks.bin + OUTDIR/index.csv for changed blocks
"""

import hashlib
import os
import sys

BLOCK = 1024 * 1024  # 1 MiB, sector aligned


def iter_blocks(path):
    with open(path, "rb") as f:
        while True:
            b = f.read(BLOCK)
            if not b:
                return
            yield b


def cmd_hash(img, out):
    n = 0
    with open(out, "wb") as h:
        for b in iter_blocks(img):
            h.write(hashlib.sha1(b).digest())
            n += 1
            if n % 4096 == 0:
                print(f"  {n // 1024} GiB hashed", flush=True)
    print(f"{n} blocks hashed -> {out}")


def cmd_diff(img, hashfile, outdir):
    os.makedirs(outdir, exist_ok=True)
    changed = 0
    with open(hashfile, "rb") as h, open(os.path.join(outdir, "blocks.bin"), "wb") as data, \
            open(os.path.join(outdir, "index.csv"), "w") as idx:
        idx.write("offset,length,orig_sha1,new_sha1\n")
        for i, b in enumerate(iter_blocks(img)):
            orig = h.read(20)
            if len(orig) != 20:
                sys.exit(f"hash file shorter than image at block {i}")
            new = hashlib.sha1(b).digest()
            if new != orig:
                data.write(b)
                idx.write(f"{i * BLOCK},{len(b)},{orig.hex()},{new.hex()}\n")
                changed += 1
        if h.read(1):
            sys.exit("image shorter than hash file: size changed?")
    print(f"{changed} changed blocks ({changed * BLOCK / 2**20:.0f} MiB) -> {outdir}")


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "hash":
        cmd_hash(sys.argv[2], sys.argv[3])
    elif len(sys.argv) == 5 and sys.argv[1] == "diff":
        cmd_diff(sys.argv[2], sys.argv[3], sys.argv[4])
    else:
        sys.exit(__doc__)
