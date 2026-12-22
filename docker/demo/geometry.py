"""Checks A and B: CAD dimensions and constant-curvature workspace of CoLI."""
import pathlib
import struct

import numpy as np

KAPPA_MAX = 40.0
JOINTS, GROUPS = 15, 3
PAPER_DIAMETER = 430.0


def stl_bounds(path):
    """Axis-aligned bounds of a binary STL file, in millimetres."""
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    record = np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
    points = np.frombuffer(data, record, count, 84)["v"].reshape(-1, 3)
    return points.min(0), points.max(0)


def check_cad(repo):
    """Compare the shipped continuum-robot STL files with Sec. III-A."""
    folder = pathlib.Path(repo) / "CAD" / "Continuum_robot"
    disks = sorted((stl_bounds(p) for p in folder.glob("*spacer*.STL")),
                   key=lambda b: b[0][1])
    low = np.array([b[0] for b in disks])
    high = np.array([b[1] for b in disks])
    height = high[:, 1].max() - low[:, 1].min()
    thickness = high[:, 1] - low[:, 1]
    gaps = low[1:, 1] - high[:-1, 1]
    # The bottom plate (last in file coordinates) has a mounting flange.
    diameter = (high - low)[:-1, 0]
    print(f"[cad] disks {len(disks)} (paper 16), height {height:.2f} mm (243), "
          f"diameter {diameter.min():.2f}-{diameter.max():.2f} mm (50), thickness "
          f"{thickness.min():.2f}-{thickness.max():.2f} mm (3), joint gap "
          f"{gaps.min():.2f}-{gaps.max():.2f} mm (13)")
    passed = (len(disks) == 16 and abs(height - 243) <= 1
              and np.all(np.abs(diameter - 50) <= 0.5)
              and np.all(np.abs(thickness - 3) <= 0.1)
              and np.all(np.abs(gaps - 13) <= 0.1))
    return bool(passed), float(thickness.mean()), float(gaps.mean())


def tip_positions(kappa, phi, disk, gap):
    """Tip positions for per-joint curvature (1/m) and direction arrays, in mm."""
    count = len(kappa)
    rotation = np.tile(np.eye(3), (count, 1, 1))
    tip = np.tile([0.0, 0.0, disk], (count, 1))
    for joint in range(JOINTS):
        k = np.maximum(kappa[:, joint], 1e-9) / 1000
        theta = k * gap
        c, s = np.cos(phi[:, joint]), np.sin(phi[:, joint])
        radial, axial = (1 - np.cos(theta)) / k, np.sin(theta) / k
        tip += np.einsum("nij,nj->ni", rotation, np.stack([radial * c, radial * s, axial], 1))
        axis = np.stack([-s, c, np.zeros(count)], 1)
        cross = np.zeros((count, 3, 3))
        cross[:, 0, 1], cross[:, 0, 2] = -axis[:, 2], axis[:, 1]
        cross[:, 1, 0], cross[:, 1, 2] = axis[:, 2], -axis[:, 0]
        cross[:, 2, 0], cross[:, 2, 1] = -axis[:, 1], axis[:, 0]
        bend = (np.eye(3) + np.sin(theta)[:, None, None] * cross
                + (1 - np.cos(theta))[:, None, None] * cross @ cross)
        rotation = rotation @ bend
        tip += rotation[:, :, 2] * disk
    return tip


def check_workspace(disk, gap, samples=200000, seed=0):
    """Sample the reachable workspace and compare its diameter with the paper."""
    rng = np.random.default_rng(seed)
    results = {}
    for label, units in (("3 groups of 5 joints", GROUPS), ("15 independent joints", JOINTS)):
        repeat = JOINTS // units
        kappa = np.repeat(rng.uniform(0, KAPPA_MAX, (samples, units)), repeat, axis=1)
        phi = np.repeat(rng.uniform(0, 2 * np.pi, (samples, units)), repeat, axis=1)
        tip = tip_positions(kappa, phi, disk, gap)
        diameter = 2 * np.hypot(tip[:, 0], tip[:, 1]).max()
        results[label] = diameter
        print(f"[workspace] {label}: {samples} samples, horizontal diameter "
              f"{diameter:.1f} mm (paper about 430), height range "
              f"{tip[:, 2].min():.0f} to {tip[:, 2].max():.0f} mm")
    error = results["3 groups of 5 joints"] / PAPER_DIAMETER - 1
    print(f"[workspace] actuated-group model differs from the paper by {100 * error:+.1f} %")
    return abs(error) <= 0.05
