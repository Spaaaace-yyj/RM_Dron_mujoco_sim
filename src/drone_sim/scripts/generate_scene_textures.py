#!/usr/bin/env python3
"""Reproduce the arena's eight feature textures using only Python's stdlib."""
import argparse
import random
import struct
import zlib
from pathlib import Path


def generate(destination):
    destination.mkdir(parents=True, exist_ok=True)
    size = 512
    for index in range(8):
        rng = random.Random(20261216 + index)
        background = bytes((231 + index % 3 * 3, 233, 229 + index % 4 * 3))
        pixels = bytearray(background * (size * size))

        def rectangle(x, y, w, h, color):
            for row in range(max(0, y), min(size, y + h)):
                left, right = max(0, x), min(size, x + w)
                if right > left:
                    pixels[(row * size + left) * 3:(row * size + right) * 3] = bytes(color) * (right - left)

        for row in range(8):
            for col in range(8):
                x, y = col * 64 + rng.randrange(4, 18), row * 64 + rng.randrange(4, 18)
                w, h = rng.randrange(18, 42), rng.randrange(18, 42)
                color = tuple(rng.randrange(25, 90) for _ in range(3))
                if rng.randrange(2):
                    rectangle(x, y, w, 6, color)
                    rectangle(x, y, 6, h, color)
                    rectangle(x + w - 6, y + h // 2, 6, h // 2, color)
                else:
                    rectangle(x, y, w, h, color)
                    rectangle(x + 7, y + 7, max(1, w - 14), max(1, h - 14), background)
                # Asymmetric binary detail prevents every cell being identical.
                for bit in range(4):
                    if rng.randrange(2):
                        rectangle(col * 64 + 8 + bit * 11, row * 64 + 53, 7, 5, color)

        def chunk(kind, data):
            return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff)

        raw = b''.join(b'\x00' + pixels[row * size * 3:(row + 1) * size * 3] for row in range(size))
        png = b'\x89PNG\r\n\x1a\n'
        png += chunk(b'IHDR', struct.pack('>IIBBBBB', size, size, 8, 2, 0, 0, 0))
        png += chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b'')
        (destination / f'features_{index}.png').write_bytes(png)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parents[1] / 'scenes/textures')
    generate(parser.parse_args().output)
