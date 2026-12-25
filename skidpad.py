"""Generate the skidpad path and driver commands without an input file."""
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d

from driver import export, generate


def skidpad() -> np.ndarray:
    radius = 9.125  # m, nominal centerline
    angle = np.linspace(0, 4*np.pi, 461)
    x = radius*(1-np.cos(angle))
    y = radius*np.sin(angle)
    entry = np.arange(-60, 0)*0.25
    exit_y = np.arange(1, 81)*0.25
    # travel north, twice clockwise, twice counterclockwise, then north
    points = np.vstack([
        np.column_stack((np.zeros_like(entry), entry)),
        np.column_stack((x, y)),
        np.column_stack((-x[1:], y[1:])),
        np.column_stack((np.zeros_like(exit_y), exit_y)),
    ])
    # soften curvature changes and preserve straight endpoints
    path = gaussian_filter1d(points, sigma=5, axis=0, mode="nearest")
    path[:25, 1] = entry[:25]
    path[-25:, 1] = exit_y[-25:]
    return path.round(10)


def run(root: Path) -> Path:
    points = skidpad()
    data = generate(points, closed=False, start=0, end=0)
    folder = export(data, root, "skidpad")
    np.savetxt(folder/"skidpad.csv", points, delimiter=",", header="x,y",
               comments="", fmt="%.10f")
    print(f"Skidpad: {data['s'][-1]:.2f} m | {data['t'][-1]:.3f} s | {len(data['t'])} samples")
    print(folder.resolve())
    return folder


if __name__ == "__main__":
    run(Path(__file__).resolve().parent/"runs")
