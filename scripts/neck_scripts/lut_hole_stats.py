#!/usr/bin/env python3
from pathlib import Path
from collections import deque
import numpy as np
from lut_analyzer import read_lut, build_grid

def main(p: Path):
    lut = read_lut(p)
    valid, s2, s3 = build_grid(lut)
    P, R = valid.shape
    missing = (valid == 0)
    missing_count = int(missing.sum())
    edge_mask = np.zeros_like(missing, dtype=bool)
    edge_mask[0, :] = True; edge_mask[-1, :] = True
    edge_mask[:, 0] = True; edge_mask[:, -1] = True
    edge_missing = int((missing & edge_mask).sum())
    interior_missing = int((missing & (~edge_mask)).sum())

    fully_surrounded_idx = []
    for pi in range(1, P - 1):
        for ri in range(1, R - 1):
            if missing[pi, ri]:
                fully_surrounded_idx.append((pi, ri))
    four_valid = 0
    three_plus_valid = 0
    for (pi, ri) in fully_surrounded_idx:
        neigh = [(pi - 1, ri), (pi + 1, ri), (pi, ri - 1), (pi, ri + 1)]
        v = sum(1 for (p2, r2) in neigh if valid[p2, r2] == 1)
        if v >= 3: three_plus_valid += 1
        if v == 4: four_valid += 1

    visited = np.zeros_like(missing, dtype=bool)
    max_cc = 0
    for pi in range(P):
        for ri in range(R):
            if missing[pi, ri] and not visited[pi, ri]:
                q = deque([(pi, ri)]); visited[pi, ri] = True; size = 0
                while q:
                    x, y = q.popleft(); size += 1
                    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                        nx, ny = x + dx, y + dy
                        if 0 <= nx < P and 0 <= ny < R and missing[nx, ny] and not visited[nx, ny]:
                            visited[nx, ny] = True; q.append((nx, ny))
                if size > max_cc: max_cc = size

    def grad_stats(grid):
        gmax = 0.0; gmean = []
        for pi in range(P):
            for ri in range(R):
                if np.isnan(grid[pi, ri]):
                    continue
                for dx, dy in ((1, 0), (0, 1)):
                    nx, ny = pi + dx, ri + dy
                    if 0 <= nx < P and 0 <= ny < R and not np.isnan(grid[nx, ny]):
                        d = abs(grid[nx, ny] - grid[pi, ri])
                        gmean.append(d)
                        if d > gmax: gmax = d
        return gmax, (float(np.mean(gmean)) if gmean else 0.0)

    s2gmax, s2gmean = grad_stats(s2)
    s3gmax, s3gmean = grad_stats(s3)

    print({
        'shape': (int(P), int(R)),
        'missing': missing_count,
        'edge_missing': edge_missing,
        'interior_missing': interior_missing,
        'fully_surrounded': len(fully_surrounded_idx),
        'four_valid_neighbors': four_valid,
        'three_plus_valid_neighbors': three_plus_valid,
        'largest_missing_cc': max_cc,
        's2_grad_max': float(s2gmax), 's2_grad_mean': float(s2gmean),
        's3_grad_max': float(s3gmax), 's3_grad_mean': float(s3gmean),
    })

if __name__ == '__main__':
    main(Path(r'D:\work\esp32\xiaozhi-esp32_v1.9.2\scripts\neck_scripts\neck\pose_lut.bin'))
