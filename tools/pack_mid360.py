"""Quantize Livox's 800k azimuth/zenith pairs as little-endian 16-bit turns."""

from pathlib import Path
import numpy as np

root = Path(__file__).resolve().parents[1]
source = root / '3rd/livox_gz_sim/scan_patterns/mid360.csv'
target = root / 'src/ma_mujoco_sim/patterns/mid360.bin'
table = np.loadtxt(source, skiprows=1, delimiter=',')
if table.shape != (800000, 3) or not np.array_equal(table[:, 0], np.arange(1, 800001)):
    raise ValueError('Expected four seconds of consecutive Mid360 samples')
angles = table[:, 1:]
if not np.isfinite(angles).all() or np.any(angles < [0, 37]) or np.any(angles > [360, 98]):
    raise ValueError('Unexpected azimuth / zenith range')
(np.rint(angles * (65536 / 360)) % 65536).astype('<u2').tofile(target)
