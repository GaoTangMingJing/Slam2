#!/usr/bin/env python3
"""Generate a UV-mapped tire visual mesh and a seamless procedural tread map."""
from pathlib import Path
import math
import struct
import zlib


ROOT = Path(__file__).resolve().parents[1]
ASSET_DIR = ROOT / 'worlds' / 'meshes'


def png_chunk(kind, data):
    return (struct.pack('>I', len(data)) + kind + data
            + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff))


def write_tread_texture(path):
    width, height, period = 1024, 256, 64
    rows = []
    for py in range(height):
        v = py / (height - 1)
        row = bytearray()
        for px in range(width):
            phase = ((px % period) / period + (v - 0.5) * 1.35) % 1.0
            in_tread = 0.14 < v < 0.86
            longitudinal_groove = any(abs(v - band) < 0.012 for band in (0.27, 0.5, 0.73))
            shoulder_groove = abs(v - 0.16) < 0.018 or abs(v - 0.84) < 0.018
            if not in_tread:
                shade = 42
            elif longitudinal_groove or shoulder_groove or phase < 0.13 or phase > 0.87:
                shade = 23
            else:
                shade = 68 + int(3 * math.sin(px * 0.11 + py * 0.07))
            row.extend((shade, shade + 1, shade + 2))
        rows.append(b'\x00' + row)
    raw = b''.join(rows)
    header = struct.pack('>2I5B', width, height, 8, 2, 0, 0, 0)
    path.write_bytes(b'\x89PNG\r\n\x1a\n'
                     + png_chunk(b'IHDR', header)
                     + png_chunk(b'IDAT', zlib.compress(raw, 9))
                     + png_chunk(b'IEND', b''))


def write_tire_mesh(path):
    segments = 64
    rings = [(-0.15, 0.34), (-0.145, 0.40), (-0.125, 0.445),
             (-0.105, 0.45), (0.105, 0.45), (0.125, 0.445),
             (0.145, 0.40), (0.15, 0.34)]
    vertices, texcoords, normals, faces = [], [], [], []

    def add_vertex(x, y, z, u, v, normal):
        vertices.append((x, y, z))
        texcoords.append((u, v))
        normals.append(normal)
        return len(vertices)

    stride = segments + 1
    for ring_index, (y, radius) in enumerate(rings):
        if ring_index == 0:
            slope = (rings[1][1] - radius) / (rings[1][0] - y)
        elif ring_index == len(rings) - 1:
            slope = (radius - rings[-2][1]) / (y - rings[-2][0])
        else:
            slope = (rings[ring_index + 1][1] - rings[ring_index - 1][1]) / (
                rings[ring_index + 1][0] - rings[ring_index - 1][0])
        normal_scale = math.sqrt(1.0 + slope * slope)
        for j in range(stride):
            theta = 2.0 * math.pi * j / segments
            sin_t, cos_t = math.sin(theta), math.cos(theta)
            normal = (sin_t / normal_scale, -slope / normal_scale, cos_t / normal_scale)
            add_vertex(radius * sin_t, y, radius * cos_t,
                       j / segments, (y + 0.15) / 0.30, normal)

    for ring_index in range(len(rings) - 1):
        for j in range(segments):
            a = ring_index * stride + j + 1
            b = a + 1
            d = (ring_index + 1) * stride + j + 1
            c = d + 1
            faces.append(('TireTread', (a, b, c, d)))

    for y, radius, normal_y in ((-0.15, 0.34, -1.0), (0.15, 0.34, 1.0)):
        center = add_vertex(0.0, y, 0.0, 0.5, 0.5, (0.0, normal_y, 0.0))
        perimeter = []
        for j in range(segments):
            theta = 2.0 * math.pi * j / segments
            sin_t, cos_t = math.sin(theta), math.cos(theta)
            perimeter.append(add_vertex(radius * sin_t, y, radius * cos_t,
                                        0.5 + 0.5 * sin_t, 0.5 + 0.5 * cos_t,
                                        (0.0, normal_y, 0.0)))
        for j in range(segments):
            a, b = perimeter[j], perimeter[(j + 1) % segments]
            face = (center, b, a) if normal_y < 0 else (center, a, b)
            faces.append(('TireSidewall', face))

    lines = ['mtllib robot_tire.mtl', 'o robot_tire']
    lines.extend('v {:.8f} {:.8f} {:.8f}'.format(*v) for v in vertices)
    lines.extend('vt {:.8f} {:.8f}'.format(*uv) for uv in texcoords)
    lines.extend('vn {:.8f} {:.8f} {:.8f}'.format(*n) for n in normals)
    material = None
    for name, face in faces:
        if name != material:
            lines.append('usemtl ' + name)
            material = name
        lines.append('f ' + ' '.join(f'{index}/{index}/{index}' for index in face))
    path.write_text('\n'.join(lines) + '\n')


def main():
    ASSET_DIR.mkdir(parents=True, exist_ok=True)
    write_tread_texture(ASSET_DIR / 'tire_tread_albedo.png')
    write_tire_mesh(ASSET_DIR / 'robot_tire.obj')
    (ASSET_DIR / 'robot_tire.mtl').write_text(
        'newmtl TireTread\n'
        'Ka 0.025 0.025 0.025\n'
        'Kd 1.0 1.0 1.0\n'
        'Ks 0.04 0.04 0.04\n'
        'Ns 12.0\n'
        'map_Kd tire_tread_albedo.png\n'
        '\n'
        'newmtl TireSidewall\n'
        'Ka 0.045 0.048 0.052\n'
        'Kd 0.12 0.13 0.14\n'
        'Ks 0.04 0.04 0.04\n'
        'Ns 10.0\n'
    )


if __name__ == '__main__':
    main()
