#!/usr/bin/env python3
import argparse
from pathlib import Path
from collections import deque
import numpy as np
from lut_analyzer import read_lut, build_grid, write_lut, Entry


def compute_missing_components(mask: np.ndarray) -> np.ndarray:
    P, R = mask.shape
    comp_sizes = np.zeros_like(mask, dtype=np.int32)
    visited = np.zeros_like(mask, dtype=bool)
    for pi in range(P):
        for ri in range(R):
            if not mask[pi, ri] or visited[pi, ri]:
                continue
            q = deque([(pi, ri)])
            visited[pi, ri] = True
            cells = []
            while q:
                x, y = q.popleft()
                cells.append((x, y))
                for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    nx, ny = x + dx, y + dy
                    if 0 <= nx < P and 0 <= ny < R and mask[nx, ny] and not visited[nx, ny]:
                        visited[nx, ny] = True
                        q.append((nx, ny))
            size = len(cells)
            for (x, y) in cells:
                comp_sizes[x, y] = size
    return comp_sizes


def clip_to_neighbors(val: float, neighbors: list[float]) -> int:
    nmin = min(neighbors)
    nmax = max(neighbors)
    v = min(max(val, nmin), nmax)
    return int(round(v))


def conservative_interpolate(lut, max_cc: int = 5, set_interp_flag: bool = True):
    valid, s2, s3 = build_grid(lut)
    P, R = valid.shape
    valid_o = (valid == 1)  # original valid mask
    missing = (valid == 0)

    # Border mask
    border = np.zeros_like(missing, dtype=bool)
    border[0, :] = True; border[-1, :] = True
    border[:, 0] = True; border[:, -1] = True

    # Connected components of missing
    comp_sizes = compute_missing_components(missing)

    # Eligible mask
    eligible = missing & (~border) & (comp_sizes <= max_cc)

    bilinear_filled = 0
    linear_row_filled = 0
    linear_col_filled = 0

    # Phase 1: four-neighbor bilinear (cardinal neighbors all valid in original mask)
    for pi in range(1, P - 1):
        for ri in range(1, R - 1):
            if not eligible[pi, ri]:
                continue
            up = valid_o[pi - 1, ri]
            down = valid_o[pi + 1, ri]
            left = valid_o[pi, ri - 1]
            right = valid_o[pi, ri + 1]
            if up and down and left and right:
                # Use mean of 4 cardinal neighbors as a simple symmetric bilinear estimate
                n2 = [s2[pi - 1, ri], s2[pi + 1, ri], s2[pi, ri - 1], s2[pi, ri + 1]]
                n3 = [s3[pi - 1, ri], s3[pi + 1, ri], s3[pi, ri - 1], s3[pi, ri + 1]]
                v2 = float(np.mean(n2))
                v3 = float(np.mean(n3))
                v2i = clip_to_neighbors(v2, [float(x) for x in n2])
                v3i = clip_to_neighbors(v3, [float(x) for x in n3])
                e = lut.get(pi, ri)
                new_flags = e.flags | 0x1
                if set_interp_flag:
                    new_flags |= 0x2
                lut.set(pi, ri, Entry(servo2_ticks=v2i, servo3_ticks=v3i, flags=new_flags))
                bilinear_filled += 1

    # Phase 2: 1D linear on remaining eligible cells with two-sided neighbors (still based on original valid mask)
    for pi in range(1, P - 1):
        for ri in range(1, R - 1):
            if not eligible[pi, ri]:
                continue
            # If already filled in phase 1, skip
            if (lut.get(pi, ri).flags & 0x1) != 0:
                continue
            left = valid_o[pi, ri - 1]
            right = valid_o[pi, ri + 1]
            up = valid_o[pi - 1, ri]
            down = valid_o[pi + 1, ri]

            if left and right:
                n2 = [s2[pi, ri - 1], s2[pi, ri + 1]]
                n3 = [s3[pi, ri - 1], s3[pi, ri + 1]]
                v2 = float(np.mean(n2)); v3 = float(np.mean(n3))
                v2i = clip_to_neighbors(v2, [float(x) for x in n2])
                v3i = clip_to_neighbors(v3, [float(x) for x in n3])
                e = lut.get(pi, ri)
                new_flags = e.flags | 0x1
                if set_interp_flag:
                    new_flags |= 0x2
                lut.set(pi, ri, Entry(servo2_ticks=v2i, servo3_ticks=v3i, flags=new_flags))
                linear_row_filled += 1
            elif up and down:
                n2 = [s2[pi - 1, ri], s2[pi + 1, ri]]
                n3 = [s3[pi - 1, ri], s3[pi + 1, ri]]
                v2 = float(np.mean(n2)); v3 = float(np.mean(n3))
                v2i = clip_to_neighbors(v2, [float(x) for x in n2])
                v3i = clip_to_neighbors(v3, [float(x) for x in n3])
                e = lut.get(pi, ri)
                new_flags = e.flags | 0x1
                if set_interp_flag:
                    new_flags |= 0x2
                lut.set(pi, ri, Entry(servo2_ticks=v2i, servo3_ticks=v3i, flags=new_flags))
                linear_col_filled += 1

    return bilinear_filled, linear_row_filled, linear_col_filled


def main():
    ap = argparse.ArgumentParser(description='Conservative interpolation for neck pose LUT')
    ap.add_argument('src', type=Path, help='Source pose_lut.bin')
    ap.add_argument('--max-cc-size', type=int, default=5, help='Max connected-component size to allow interpolation')
    ap.add_argument('--dst', type=Path, help='Destination file (default: pose_lut.fix.bin beside src)')
    ap.add_argument('--no-flag', action='store_true', help='Do not set interpolation flag bit (0x2)')
    args = ap.parse_args()

    src = args.src
    dst = args.dst or (src.with_name(src.stem + '.fix').with_suffix('.bin'))

    # Read
    lut = read_lut(src)
    valid0, _, _ = build_grid(lut)
    total = int(valid0.size)
    valid0_count = int(valid0.sum())

    # Interpolate conservatively
    bfill, rfill, cfill = conservative_interpolate(lut, max_cc=args.max_cc_size, set_interp_flag=not args.no_flag)
    filled = bfill + rfill + cfill

    # Write new file (CRC recalculated inside)
    write_lut(dst, lut)

    # Validate by re-reading
    lut2 = read_lut(dst)
    valid1, _, _ = build_grid(lut2)
    valid1_count = int(valid1.sum())

    print({
        'src': str(src),
        'dst': str(dst),
        'total': total,
        'valid_before': valid0_count,
        'filled_bilinear': bfill,
        'filled_row_1d': rfill,
        'filled_col_1d': cfill,
        'filled_total': filled,
        'valid_after': valid1_count,
        'delta_valid': valid1_count - valid0_count,
    })

    # Sanity checks
    assert valid1_count - valid0_count == filled, 'Valid count delta mismatch filled count'
    assert valid1_count <= total, 'Valid count exceeds total'


if __name__ == '__main__':
    main()
