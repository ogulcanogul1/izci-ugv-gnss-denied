#!/usr/bin/env python3
"""İZCİ İKA için pürüzsüz sürekli 3B engebeli arazi mesh'i (binary STL) üretir.

- Alan: 24 m x 24 m (-12..+12 m), 96x96 ızgara (0.25 m çözünürlük)
- Merkez (r < 2.0 m): Düz spawn düzlüğü (smoothstep ile pürüzsüz geçiş)
- Engebe: Çok frekanslı sinüzoidal tepeler/çukurlar (genlik ~0.07 m, max eğim < 6 deg)
"""
import os
import struct
import numpy as np


def terrain_height(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    r = np.hypot(x, y)
    # 1.5 m - 3.5 m arası smoothstep geçişi (spawn noktası tam düz z=0)
    t = np.clip((r - 1.5) / 2.0, 0.0, 1.0)
    blend = t * t * (3.0 - 2.0 * t)

    # Çok frekanslı pürüzsüz doğa topografyası (dik basamak yok)
    h = (
        0.045 * np.sin(0.55 * x) * np.cos(0.45 * y)
        + 0.025 * np.sin(0.95 * x + 0.70 * y)
        + 0.015 * np.cos(1.30 * x - 1.10 * y)
    )
    return blend * h


def write_binary_stl(filepath: str, vertices: np.ndarray, faces: np.ndarray):
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    header = b'IZCI 3D Rolling Terrain Mesh (Binary STL)'.ljust(80, b'\x00')
    with open(filepath, 'wb') as f:
        f.write(header)
        f.write(struct.pack('<I', len(faces)))
        for tri in faces:
            v0, v1, v2 = vertices[tri[0]], vertices[tri[1]], vertices[tri[2]]
            n = np.cross(v1 - v0, v2 - v0)
            norm = np.linalg.norm(n)
            if norm > 1e-12:
                n = n / norm
            else:
                n = np.array([0.0, 0.0, 1.0])
            f.write(struct.pack(
                '<12fH',
                n[0], n[1], n[2],
                v0[0], v0[1], v0[2],
                v1[0], v1[1], v1[2],
                v2[0], v2[1], v2[2],
                0,
            ))


def main():
    grid_n = 97  # 96 hücre -> 0.25 m çözünürlük
    xs = np.linspace(-12.0, 12.0, grid_n)
    ys = np.linspace(-12.0, 12.0, grid_n)
    xx, yy = np.meshgrid(xs, ys, indexing='ij')
    zz = terrain_height(xx, yy)

    vertices = np.column_stack([xx.ravel(), yy.ravel(), zz.ravel()])
    faces = []
    for i in range(grid_n - 1):
        for j in range(grid_n - 1):
            p00 = i * grid_n + j
            p10 = (i + 1) * grid_n + j
            p01 = i * grid_n + (j + 1)
            p11 = (i + 1) * grid_n + (j + 1)
            faces.append((p00, p10, p11))
            faces.append((p00, p11, p01))

    out_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', 'meshes', 'rolling_terrain.stl')
    )
    write_binary_stl(out_path, vertices, np.array(faces, dtype=np.int32))
    print(f'Generated {out_path}: {len(vertices)} vertices, {len(faces)} triangles, '
          f'z in [{zz.min():.3f}, {zz.max():.3f}] m')


if __name__ == '__main__':
    main()
