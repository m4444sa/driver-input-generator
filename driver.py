"""Offline, open-loop driver inputs. SI units except angles in degrees."""
import argparse
import csv
from dataclasses import dataclass, fields
from pathlib import Path
from tempfile import mkdtemp

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.io import savemat


@dataclass(frozen=True)
class Settings:
    wheelbase: float = 1.6
    ratio: float = 5.0
    wheel_limit: float = 30.0
    mu: float = 1.2
    vmax: float = 30.0
    accel: float = 4.0
    decel: float = 7.0
    ds: float = 0.1
    dt: float = 0.01


def read_track(path: Path) -> np.ndarray:
    with path.open(encoding="utf-8-sig", newline="") as f:
        reader = csv.reader(f, strict=True)
        if next(reader, None) != ["x", "y"]:
            raise ValueError("expected CSV header x,y")
        return np.array(list(reader), dtype=float)


def geometry(points, closed, cfg):
    p = np.asarray(points, dtype=float)
    if p.ndim != 2 or p.shape[1] != 2 or not np.isfinite(p).all():
        raise ValueError("expected finite x,y pairs")
    p = p[np.r_[True, np.any(np.diff(p, axis=0) != 0, axis=1)]]
    if closed and np.array_equal(p[0], p[-1]):
        p = p[:-1]
    if len(np.unique(p, axis=0)) < (3 if closed else 2):
        raise ValueError("too few distinct points")
    if closed:
        p = np.vstack([p, p[0]])
    edges = np.diff(p, axis=0)
    lengths = np.linalg.norm(edges, axis=1)
    if np.min(lengths) < 1e-8:
        raise ValueError("near-coincident points")
    unit = edges / lengths[:, None]
    if closed:
        unit = np.vstack([unit, unit[0]])
    if np.any(np.sum(unit[:-1]*unit[1:], axis=1) < -0.9999):
        raise ValueError("path reverses direction")
    u = np.r_[0., np.cumsum(lengths)]
    curve = CubicSpline(u, p, bc_type="periodic" if closed else "natural")
    # approximate spline length, resolving even short input intervals
    grid = np.unique(np.r_[np.linspace(0, u[-1], max(3, int(np.ceil(u[-1]/cfg.ds))+1)),
                           np.linspace(u[:-1], u[1:], 9).ravel()])
    grid = grid[np.r_[np.diff(grid) > 1e-10, True]]
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(curve(grid), axis=0), axis=1))]
    if np.any(np.diff(s) <= 0):
        raise ValueError("degenerate spline")
    k = curvature(curve, grid)
    if np.max(abs(np.degrees(np.arctan(cfg.wheelbase*k)))) > cfg.wheel_limit:
        raise ValueError("road-wheel limit exceeded")
    return curve, grid, s, k


def curvature(curve, u):
    dx, dy = curve(u, 1).T
    ddx, ddy = curve(u, 2).T
    if np.min(np.hypot(dx, dy)) < 1e-5:
        raise ValueError("singular tangent")
    return (dx*ddy - dy*ddx) / np.hypot(dx, dy)**3


def generate(points, closed=False, start=0., end=None, cfg=Settings()):
    if any(not np.isfinite(x) or x <= 0 for x in vars(cfg).values()):
        raise ValueError("settings must be finite and positive")
    curve, grid, s, k = geometry(points, closed, cfg)
    ds = np.diff(s)
    q = np.minimum(cfg.vmax**2, cfg.mu*9.81/np.maximum(abs(k), 1e-12))
    for i, speed in [(0, start), (-1, end)]:
        if speed is not None:
            if not np.isfinite(speed) or speed < 0 or speed > np.sqrt(q[i])+1e-10:
                raise ValueError("invalid boundary speed or local cap exceeded")
            q[i] = speed**2
    for i, d in enumerate(ds):
        q[i+1] = min(q[i+1], q[i]+2*cfg.accel*d)
    for i in reversed(range(len(ds))):
        q[i] = min(q[i], q[i+1]+2*cfg.decel*ds[i])
    v = np.sqrt(q)
    if abs(v[0]-start) > 1e-8 or (end is not None and abs(v[-1]-end) > 1e-8):
        raise ValueError("infeasible start/end speed")
    sums = v[1:]+v[:-1]
    if np.any(sums <= 0):
        raise ValueError("zero-speed segment")
    times = np.r_[0., np.cumsum(2*ds/sums)]
    t = np.arange(0, times[-1], cfg.dt)
    t = np.r_[t[(t == 0) | (t < times[-1]-1e-10)], times[-1]]
    j = np.minimum(np.searchsorted(times, t, side="right")-1, len(ds)-1)
    tau = t-times[j]
    a = np.clip((np.diff(q)/(2*ds))[j], -cfg.decel, cfg.accel)
    speed = v[j]+a*tau
    distance = s[j]+v[j]*tau+0.5*a*tau**2
    speed[-1], distance[-1] = v[-1], s[-1]
    u = np.interp(distance, s, grid)
    x, y = curve(u).T
    k = curvature(curve, u)
    wheel = np.degrees(np.arctan(cfg.wheelbase*k))
    if max(abs(wheel)) > cfg.wheel_limit:
        raise ValueError("road-wheel limit exceeded between nodes")
    return dict(t=t, s=distance, x=x, y=y, curvature=k, v_ref=speed, a_ref=a,
                wheel_angle_deg=wheel, steering_deg=cfg.ratio*wheel,
                throttle=np.maximum(a, 0)/cfg.accel, brake=np.maximum(-a, 0)/cfg.decel)


def export(data, root: Path, name="run"):
    root.mkdir(parents=True, exist_ok=True)
    folder = Path(mkdtemp(prefix=name+"-", dir=root))
    np.savetxt(folder/"driver_inputs.csv", np.column_stack(list(data.values())),
               delimiter=",", header=",".join(data), comments="")
    savemat(folder/"driver_inputs.mat", data, oned_as="column")
    (folder/"driver_inputs.m").write_text(Path(__file__).with_name("adapter.m").read_text())
    fig, axes = plt.subplots(4, 1, figsize=(10, 7), sharex=True, layout="constrained")
    for ax, key, label in zip(axes, ["steering_deg","throttle","brake","v_ref"],
                              ["Steering [deg]", "Throttle [0-1]", "Brake [0-1]", "Reference [m/s]"]):
        ax.plot(data["t"], data[key], drawstyle="steps-post" if key in ("brake","throttle") else "default")
        ax.set_ylabel(label)
        ax.grid(alpha=.25)
    axes[-1].set_xlabel("Time [s]")
    fig.savefig(folder/"driver_inputs.png", dpi=150)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(9,5), layout="constrained")
    ax.plot(data["x"], data["y"], color="lightgray", zorder=0)
    dots = ax.scatter(data["x"], data["y"], c=data["v_ref"], s=10)
    ax.set(xlabel="x [m]", ylabel="y [m]", aspect="equal")
    fig.colorbar(dots, label="Reference speed [m/s]")
    fig.savefig(folder/"track_profile.png", dpi=150)
    plt.close(fig)
    return folder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("track", type=Path)
    parser.add_argument("--out", type=Path, default=Path("runs"))
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--closed", action="store_true")
    mode.add_argument("--open", action="store_true")
    parser.add_argument("--start", type=float, default=0.)
    parser.add_argument("--end", type=float)
    for field in fields(Settings):
        parser.add_argument("--"+field.name.replace("_","-"), type=float, default=field.default)
    args = parser.parse_args()
    cfg = Settings(**{f.name: getattr(args, f.name) for f in fields(Settings)})
    try:
        data = generate(read_track(args.track), args.closed, args.start, args.end, cfg)
        folder = export(data, args.out, args.track.stem)
    except (ValueError, OSError, csv.Error, OverflowError) as error:
        parser.error(str(error))
    print(folder, len(data["t"]), data["t"][-1], data["v_ref"][-1])


if __name__ == "__main__":
    main()

