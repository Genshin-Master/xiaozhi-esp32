#!/usr/bin/env python3
import argparse
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import List, Tuple, Optional

try:
    import matplotlib.pyplot as plt
    import numpy as np
except Exception:
    plt = None
    np = None


MAGIC = 0x424B544E  # 'NKTB'
HEADER_LEN = 32


@dataclass
class GridAxis:
    min_deg: int
    step_deg: int
    count: int


@dataclass
class LUTHeader:
    magic: int
    version: int
    header_len: int
    pitch: GridAxis
    roll: GridAxis
    table_crc32: int


@dataclass
class Entry:
    servo2_ticks: int
    servo3_ticks: int
    flags: int


class NeckPoseLUT:
    def __init__(self, header: LUTHeader, entries: List[Entry]):
        self.header = header
        self.entries = entries

    def index(self, pi: int, ri: int) -> int:
        return pi * self.header.roll.count + ri

    def get(self, pi: int, ri: int) -> Entry:
        return self.entries[self.index(pi, ri)]

    def set(self, pi: int, ri: int, e: Entry) -> None:
        self.entries[self.index(pi, ri)] = e


def read_lut(path: Path) -> NeckPoseLUT:
    data = path.read_bytes()
    if len(data) < HEADER_LEN:
        raise ValueError(f"File too small for header: {len(data)} bytes")

    # Primary header layout (little-endian, firmware v1):
    # uint32 magic, uint16 version, uint16 header_len,
    # int16 pitch.min, uint16 pitch.step, uint16 pitch.count,
    # int16 roll.min,  uint16 roll.step,  uint16 roll.count,
    # uint32 table_crc32
    (
        magic,
        version,
        header_len,
        pmin,
        pstep,
        pcount,
        rmin,
        rstep,
        rcount,
        table_crc32,
    ) = struct.unpack_from('<I H H h H H h H H I', data, 0)

    if magic != MAGIC:
        raise ValueError(f"Bad magic: 0x{magic:08x}")
    if header_len != HEADER_LEN:
        raise ValueError(f"Unexpected header_len: {header_len}")

    # Some files use packed variants:
    # Variant A: (step<<8 | count) stored in step field (count field stays 0)
    # Variant B: pitch (step<<8|count) in pstep, roll (step<<8|count) in rmin,
    #            and rstep/rcount are zeros; pcount actually holds roll.min (int16)
    used_packed = False

    def plausible_step_count(x: int) -> bool:
        step = x & 0xFF
        cnt = (x >> 8) & 0xFF
        return 0 < step <= 10 and 5 <= cnt <= 100

    # Detect Variant A
    if (pcount == 0 and plausible_step_count(pstep)) and (rcount == 0 and plausible_step_count(rstep)):
        pstep, pcount = (pstep & 0xFF), (pstep >> 8) & 0xFF
        rstep, rcount = (rstep & 0xFF), (rstep >> 8) & 0xFF
        used_packed = True

    # Detect Variant B
    u_rmin = rmin & 0xFFFF
    if (rstep == 0 and rcount == 0 and plausible_step_count(pstep) and plausible_step_count(u_rmin)):
        # Decode pitch step/count from pstep; decode roll step/count from rmin (raw bits)
        pitch_step_dec = pstep & 0xFF
        pitch_cnt_dec = (pstep >> 8) & 0xFF
        roll_step_dec = u_rmin & 0xFF
        roll_cnt_dec = (u_rmin >> 8) & 0xFF
        # roll.min actually resides in the position we read as pcount (int16)
        rmin = pcount if pcount <= 0x7FFF else pcount - 0x10000
        pstep, pcount = pitch_step_dec, pitch_cnt_dec
        rstep, rcount = roll_step_dec, roll_cnt_dec
        used_packed = True

    pitch = GridAxis(min_deg=pmin, step_deg=pstep, count=pcount)
    roll = GridAxis(min_deg=rmin, step_deg=rstep, count=rcount)

    # If counts are still zero or unreasonable, fall back to deriving from file size.
    entries_count = pitch.count * roll.count
    body = data[HEADER_LEN:]
    if entries_count == 0 and len(body) % 6 == 0:
        derived = len(body) // 6
        # Try to infer counts by keeping known roll count for 2-degree grid (19) if plausible
        # or just set pitch.count=derived, roll.count=1 as a last resort.
        if derived in (26 * 19, 25 * 19, 26 * 18):
            # Prefer 26x19 typical grid
            pitch = GridAxis(min_deg=pitch.min_deg or -25, step_deg=pitch.step_deg or 2, count=26)
            roll = GridAxis(min_deg=roll.min_deg or -18, step_deg=roll.step_deg or 2, count=19)
        else:
            pitch = GridAxis(min_deg=pitch.min_deg, step_deg=pitch.step_deg or 1, count=derived)
            roll = GridAxis(min_deg=roll.min_deg, step_deg=roll.step_deg or 1, count=1)
        entries_count = pitch.count * roll.count

    # Validate body size against counts
    body_expected = entries_count * 6
    if len(body) != body_expected:
        if len(body) < body_expected:
            print(f"[warn] LUT body too small: {len(body)} < {body_expected}; padding with zeros for recovery")
            body = body + bytes(body_expected - len(body))
        else:
            print(f"[warn] LUT body larger than expected: {len(body)} > {body_expected}; truncating excess bytes")
            body = body[:body_expected]

    header = LUTHeader(magic=magic, version=version, header_len=header_len,
                       pitch=pitch, roll=roll, table_crc32=table_crc32)

    # Decode entries
    entries: List[Entry] = []
    off = 0
    for _ in range(entries_count):
        s2, s3, flags = struct.unpack_from('<H H H', body, off)
        off += 6
        entries.append(Entry(s2, s3, flags))

    # Report if we used packed header workaround
    if used_packed:
        print(f"[warn] Detected packed header variant. Decoded as: "
              f"pitch step={pitch.step_deg} count={pitch.count}, roll step={roll.step_deg} count={roll.count}")

    return NeckPoseLUT(header, entries)


def write_lut(path: Path, lut: NeckPoseLUT) -> None:
    # Recompute CRC over table bytes (same as firmware, little-endian)
    import zlib
    hdr = lut.header
    body_bytes = bytearray()
    for e in lut.entries:
        body_bytes += struct.pack('<H H H', e.servo2_ticks, e.servo3_ticks, e.flags)
    # Compute CRC32 over body (uint8 stream), match esp_crc32_le default
    crc = zlib.crc32(body_bytes) & 0xFFFFFFFF
    # Compose 32-byte header: 24 bytes of fields + 8 bytes reserved padding
    header_bytes_24 = struct.pack('<I H H h H H h H H I',
                                  hdr.magic, hdr.version, hdr.header_len,
                                  hdr.pitch.min_deg, hdr.pitch.step_deg, hdr.pitch.count,
                                  hdr.roll.min_deg, hdr.roll.step_deg, hdr.roll.count,
                                  crc)
    if len(header_bytes_24) != 24:
        raise RuntimeError(f"Internal error: header pack size {len(header_bytes_24)} != 24")
    header_pad = bytes(8)
    path.write_bytes(header_bytes_24 + header_pad + body_bytes)


def analyze(lut: NeckPoseLUT) -> dict:
    pitch, roll = lut.header.pitch, lut.header.roll
    total = pitch.count * roll.count
    valid = sum(1 for e in lut.entries if (e.flags & 0x1) != 0)
    invalid = total - valid
    s2_vals = [e.servo2_ticks for e in lut.entries if (e.flags & 0x1) != 0]
    s3_vals = [e.servo3_ticks for e in lut.entries if (e.flags & 0x1) != 0]
    stats = {
        'pitch': pitch,
        'roll': roll,
        'total': total,
        'valid': valid,
        'invalid': invalid,
        's2_min': min(s2_vals) if s2_vals else None,
        's2_max': max(s2_vals) if s2_vals else None,
        's3_min': min(s3_vals) if s3_vals else None,
        's3_max': max(s3_vals) if s3_vals else None,
    }
    return stats


def build_grid(lut: NeckPoseLUT) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    pitch, roll = lut.header.pitch, lut.header.roll
    P = pitch.count
    R = roll.count
    valid = np.zeros((P, R), dtype=np.uint8)
    s2 = np.full((P, R), np.nan, dtype=np.float64)
    s3 = np.full((P, R), np.nan, dtype=np.float64)
    for pi in range(P):
        for ri in range(R):
            e = lut.get(pi, ri)
            if (e.flags & 0x1) != 0:
                valid[pi, ri] = 1
                s2[pi, ri] = float(e.servo2_ticks)
                s3[pi, ri] = float(e.servo3_ticks)
    return valid, s2, s3


def interpolate_missing(lut: NeckPoseLUT, method: str = 'bilinear') -> int:
    """Fill missing entries (flags==0) by interpolation from neighbors.

    Returns number of entries filled.
    """
    if np is None:
        print("numpy not available; interpolation requires numpy", file=sys.stderr)
        return 0

    valid, s2, s3 = build_grid(lut)
    P, R = valid.shape

    def fill_grid(grid: np.ndarray, valid_mask: np.ndarray) -> np.ndarray:
        # Simple inpainting: for each missing cell, average valid neighbors in its 4-neighborhood.
        filled = grid.copy()
        changed = True
        # Iterate a few passes to propagate values inward
        for _ in range(10):
            changed = False
            for pi in range(P):
                for ri in range(R):
                    if valid_mask[pi, ri]:
                        continue
                    neighbors = []
                    for dpi, dri in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                        p2, r2 = pi + dpi, ri + dri
                        if 0 <= p2 < P and 0 <= r2 < R and not np.isnan(filled[p2, r2]):
                            neighbors.append(filled[p2, r2])
                    if neighbors:
                        filled[pi, ri] = float(np.mean(neighbors))
                        valid_mask[pi, ri] = 1
                        changed = True
            if not changed:
                break
        return filled

    s2_filled = fill_grid(s2, valid.copy())
    s3_filled = fill_grid(s3, valid.copy())

    # Apply back into LUT for cells that were invalid but have filled values
    filled_count = 0
    for pi in range(P):
        for ri in range(R):
            e = lut.get(pi, ri)
            if (e.flags & 0x1) == 0 and not (np.isnan(s2_filled[pi, ri]) or np.isnan(s3_filled[pi, ri])):
                lut.set(pi, ri, Entry(servo2_ticks=int(round(s2_filled[pi, ri])),
                                      servo3_ticks=int(round(s3_filled[pi, ri])),
                                      flags=e.flags | 0x1))
                filled_count += 1
    return filled_count


def visualize(lut: NeckPoseLUT, show: bool = True, save_prefix: Optional[Path] = None) -> None:
    if plt is None or np is None:
        print("matplotlib/numpy not available; skipping visualizations")
        return
    stats = analyze(lut)
    print(f"Grid pitch: min={stats['pitch'].min_deg} step={stats['pitch'].step_deg} count={stats['pitch'].count}")
    print(f"Grid roll:  min={stats['roll'].min_deg} step={stats['roll'].step_deg} count={stats['roll'].count}")
    print(f"Total={stats['total']} valid={stats['valid']} invalid={stats['invalid']}")
    print(f"Servo2 range: {stats['s2_min']}..{stats['s2_max']} Servo3 range: {stats['s3_min']}..{stats['s3_max']}")

    valid, s2, s3 = build_grid(lut)

    fig, axes = plt.subplots(1, 3, figsize=(16, 4))
    im0 = axes[0].imshow(valid.T, origin='lower', aspect='auto', cmap='Greens')
    axes[0].set_title('Validity (1=ok)')
    axes[0].set_xlabel('Pitch index')
    axes[0].set_ylabel('Roll index')
    fig.colorbar(im0, ax=axes[0])

    im1 = axes[1].imshow(np.nan_to_num(s2, nan=0).T, origin='lower', aspect='auto', cmap='viridis')
    axes[1].set_title('Servo2 ticks')
    fig.colorbar(im1, ax=axes[1])

    im2 = axes[2].imshow(np.nan_to_num(s3, nan=0).T, origin='lower', aspect='auto', cmap='magma')
    axes[2].set_title('Servo3 ticks')
    fig.colorbar(im2, ax=axes[2])

    plt.tight_layout()

    if save_prefix:
        out = save_prefix.with_suffix('.png')
        plt.savefig(out)
        print(f"Saved visualization to {out}")
    if show:
        plt.show()


def main():
    ap = argparse.ArgumentParser(description='Analyze and visualize neck pose LUT .bin files')
    ap.add_argument('bin', type=Path, help='Path to pose_lut.bin')
    ap.add_argument('--plot', action='store_true', help='Show matplotlib visualizations')
    ap.add_argument('--save-plot', type=Path, help='Save plot to given prefix (PNG)')
    ap.add_argument('--interpolate', action='store_true', help='Interpolate missing entries and mark as valid')
    ap.add_argument('--write', type=Path, help='Write modified LUT to this path after interpolation')
    args = ap.parse_args()

    lut = read_lut(args.bin)
    stats = analyze(lut)
    print(f"Total={stats['total']} Valid={stats['valid']} Invalid={stats['invalid']}")

    if args.plot or args.save_plot:
        visualize(lut, show=args.plot, save_prefix=args.save_plot)

    if args.interpolate:
        filled = interpolate_missing(lut)
        print(f"Interpolated and filled {filled} entries")
        if args.write:
            write_lut(args.write, lut)
            print(f"Wrote modified LUT to {args.write}")


if __name__ == '__main__':
    main()
