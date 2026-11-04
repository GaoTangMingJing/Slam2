#!/usr/bin/env python3
"""Generate a deterministic concrete albedo with visible, natural SLAM features."""
import hashlib
from pathlib import Path
import random
import struct
import zlib


def png_chunk(kind, data):
    return (struct.pack('>I', len(data)) + kind + data
            + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff))


def bilinear(grid, x, y, cell):
    gy, fy = divmod(y, cell)
    gx, fx = divmod(x, cell)
    fx /= cell
    fy /= cell
    top = grid[gy][gx] * (1 - fx) + grid[gy][gx + 1] * fx
    bottom = grid[gy + 1][gx] * (1 - fx) + grid[gy + 1][gx + 1] * fx
    return top * (1 - fy) + bottom * fy


def main():
    # The texture covers the complete 80 x 60 m ground plane. Matching pixel
    # density in both directions keeps the material from looking stretched.
    width, height = 2048, 1536
    rng = random.Random(
        int.from_bytes(hashlib.sha256(b'garage_concrete_features_v2').digest()[:8], 'big'))
    low = [[rng.randrange(-7, 8) for _ in range(width // 32 + 1)]
           for _ in range(height // 32 + 1)]
    mid = [[rng.randrange(-9, 10) for _ in range(width // 16 + 1)]
           for _ in range(height // 16 + 1)]
    rows = []
    for y in range(height):
        row = bytearray(width)
        for x in range(width):
            value = 119 + bilinear(low, x, y, 32) + bilinear(mid, x, y, 16)
            value += rng.randrange(-12, 13)
            row[x] = max(0, min(255, round(value)))
        rows.append(row)

    # Scattered, softly edged aggregate and tire-worn concrete marks. These are
    # spatially unique rather than a small tile repeated across the floor.
    for _ in range(6500):
        cx = rng.randrange(width)
        cy = rng.randrange(height)
        rx = rng.randrange(2, 12)
        ry = rng.randrange(2, 10)
        shade = rng.choice((-18, -13, -9, 8, 12, 16))
        for dy in range(-ry, ry + 1):
            py = cy + dy
            if not 0 <= py < height:
                continue
            for dx in range(-rx, rx + 1):
                px = cx + dx
                if not 0 <= px < width:
                    continue
                distance = (dx / rx) ** 2 + (dy / ry) ** 2
                if distance <= 1:
                    blend = 1.0 - distance
                    rows[py][px] = max(0, min(255, round(
                        rows[py][px] + shade * blend)))

    # Concrete control joints every 5 m, slightly offset from the parking lines.
    # Ground spans x=[-35,45], y=[-30,30]; one dark pixel is about 4 cm wide.
    for world_x in (-32.5 + 5 * i for i in range(16)):
        px = round((world_x + 35.0) / 80.0 * width)
        if 0 <= px < width:
            for row in rows:
                row[px] = max(0, row[px] - 58)
    for world_y in (-27.5 + 5 * i for i in range(12)):
        py = round((world_y + 30.0) / 60.0 * height)
        if 0 <= py < height:
            row = rows[py]
            for x in range(width):
                row[x] = max(0, row[x] - 58)

    output = Path(__file__).resolve().parents[1] / 'worlds/materials/textures/garage_concrete.png'
    output.parent.mkdir(parents=True, exist_ok=True)
    pixels = b''.join(b'\0' + row for row in rows)
    output.write_bytes(
        b'\x89PNG\r\n\x1a\n'
        + png_chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0))
        + png_chunk(b'IDAT', zlib.compress(pixels, 9))
        + png_chunk(b'IEND', b''))
    print(f'Generated {output}')


if __name__ == '__main__':
    main()
