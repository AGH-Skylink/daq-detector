"""Geometry of the body triangle (M1-M3) from a recording with a source going round the array in the horizontal plane.

Why: on the prototype the M1-M3 time differences were ~72 % of what main/config.h predicts for a horizontal source
(26.11.2026), so every method using the body mics put the source ~44 deg too high. The arm mics (M4-M6, 0.6 m apart)
matched config.h, so they fix the scale and the rotation and the body mics are fitted to them.

  1. play music / noise (not a pure tone) and walk once or twice round the array at roughly its height, 1-2 m away,
     record with daq_term (key w),
  2. python tools/pc_localize.py recordings/usb_<time> --pc-alg BGR --log recordings/pc_calib
  3. python tools/ring_calib.py recordings/pc_calib  [--config main/config.h]

Joint fit over the voice frames: azimuth of every frame (elevation 0) and x, y of M1, M2, M3 plus a time offset per
channel (alternating: azimuths by grid search, then linear least squares). Prints the fitted triangle, the channel
offsets (a few us = fine) and `mic N x y z` console commands with the origin moved to the centre of M1-M3.
Measure the triangle with a ruler as well: the fit assumes the source stayed in the horizontal plane.
"""
import argparse
import csv
import re
from pathlib import Path

import numpy as np

C_DEFAULT = 343.0
PAIRS = [(i, j) for i in range(6) for j in range(i + 1, 6)]


def config_mics(path):
    text = Path(path).read_text()
    block = re.search(r"#define DAQ_MIC_XYZ_MM \{(.*?)\n\}", text, re.S).group(1)
    nums = [float(v) for v in re.findall(r"(-?\d+\.?\d*)f", block)]
    return np.array(nums, dtype=float).reshape(6, 3) / 1000.0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log", help="session log folder with frames.csv (pc_localize.py --log, or daq_term key g)")
    ap.add_argument("--config", default=str(Path(__file__).resolve().parent.parent / "main" / "config.h"))
    ap.add_argument("--c", type=float, default=C_DEFAULT, help="speed of sound, m/s")
    ap.add_argument("--min-peak", type=float, default=0.3, help="GCC-PHAT peak below this: pair not used")
    args = ap.parse_args()

    mics = config_mics(args.config)
    rows = [r for r in csv.DictReader(open(Path(args.log) / "frames.csv")) if r["voice"] in ("1", "True")]
    if len(rows) < 50:
        raise SystemExit(f"only {len(rows)} voice frames: record longer, louder or closer")
    tau = np.array([[float(r[f"t{i + 1}{j + 1}_us"]) for i, j in PAIRS] for r in rows]) * 1e-6
    peak = np.array([[float(r[f"p{i + 1}{j + 1}"]) for i, j in PAIRS] for r in rows])
    az = np.radians(np.arange(0, 360, 1.0))
    U = np.stack([np.cos(az), np.sin(az), np.zeros_like(az)], axis=1)

    P = mics.copy()
    off = np.zeros(6)
    for _ in range(12):
        t = -(U @ P.T) / args.c + off[None, :]                      # arrival time per mic (closer = earlier)
        M = np.stack([t[:, i] - t[:, j] for i, j in PAIRS], axis=1)  # tau_ij = t_i - t_j, (360, 15)
        w = (peak > args.min_peak).astype(float)
        cost = (np.minimum(np.abs(tau[:, None, :] - M[None]), 60e-6) * w[:, None, :]).sum(2)
        k = np.argmin(cost, axis=1)
        u = U[k]
        good = (np.abs(tau - M[k]) < 40e-6) & (peak > args.min_peak)
        A, b = [], []
        for f in range(len(tau)):
            for q, (i, j) in enumerate(PAIRS):
                if not good[f, q]:
                    continue
                row = np.zeros(12)
                rhs = tau[f, q]
                for m, sgn in ((i, 1.0), (j, -1.0)):
                    if m < 3:
                        row[2 * m] -= sgn * u[f, 0] / args.c
                        row[2 * m + 1] -= sgn * u[f, 1] / args.c
                    else:
                        rhs += sgn * (mics[m] @ u[f]) / args.c
                    row[6 + m] += sgn
                A.append(row)
                b.append(rhs)
        A = np.vstack([A, np.r_[np.zeros(6), np.full(6, 10.0)]])    # offsets sum to 0
        b = np.r_[b, 0.0]
        sol, *_ = np.linalg.lstsq(A, b, rcond=None)
        P[:3, 0], P[:3, 1], off = sol[0:6:2], sol[1:6:2], sol[6:]
    rms = np.sqrt(np.mean((A @ sol - b)[:-1] ** 2)) * 1e6

    print(f"{len(rows)} voice frames, {int(good.sum())} pair values used, fit rms {rms:.1f} us")
    side = lambda a, c: np.linalg.norm(P[a, :2] - P[c, :2]) * 1000
    print(f"body triangle sides: M1-M2 {side(0, 1):.1f}  M1-M3 {side(0, 2):.1f}  M2-M3 {side(1, 2):.1f} mm "
          f"(config.h {np.linalg.norm(mics[0] - mics[1]) * 1000:.1f})")
    print("channel time offsets [us] (+ = late; a few us is noise):", " ".join(f"M{m + 1} {o * 1e6:+.1f}" for m, o in enumerate(off)))
    cen = P[:3, :2].mean(axis=0)
    out = P.copy()
    out[:, :2] -= cen
    print("\nconsole commands (origin = centre of M1-M3), saved to NVS:")
    for m in range(6):
        print(f"  mic {m + 1} {out[m, 0] * 1000:.1f} {out[m, 1] * 1000:.1f} {out[m, 2] * 1000:.1f}")


if __name__ == "__main__":
    main()
