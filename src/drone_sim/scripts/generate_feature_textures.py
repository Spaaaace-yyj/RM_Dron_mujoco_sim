#!/usr/bin/env python3
"""Create missing arena textures; stdlib only, deterministic, never overwrite."""
import argparse
from pathlib import Path
import random
import struct
import zlib


def png(path, seed):
    width = height = 512
    rng = random.Random(seed)
    pixels = bytearray([225, 226, 218] * width * height)
    for _ in range(600):
        x, y = rng.randrange(width), rng.randrange(height)
        w, h = rng.randrange(3, 35), rng.randrange(3, 35)
        color = bytes(rng.choice([(25, 32, 43), (55, 74, 85), (146, 113, 67), (245, 245, 245)]))
        for yy in range(y, min(y+h, height)):
            for xx in range(x, min(x+w, width)):
                index = (yy*width+xx)*3
                pixels[index:index+3] = color
    raw = b''.join(b'\x00'+pixels[y*width*3:(y+1)*width*3] for y in range(height))

    def chunk(name, data):
        return struct.pack('>I', len(data))+name+data+struct.pack('>I', zlib.crc32(name+data))

    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
                     + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    for i in range(8):
        path = args.output / ('features_%d.png' % i)
        if not path.exists():
            png(path, 202710+i)
            print('Generated missing fallback texture:', path)


if __name__ == '__main__':
    main()
