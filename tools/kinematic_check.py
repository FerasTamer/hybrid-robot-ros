"""Offline check of the waypoint controller, without ROS.

Imports the real node (scripts/lyapunov_controller.py) with stub ROS modules,
then drives an ideal unicycle with its compute_control() at the node's 20 Hz
rate, following the node's waypoint-switching rule. No Gazebo dynamics, no
wheel slip, perfect odometry: it checks the control law and its gains, not
the simulated robot.

    python tools/kinematic_check.py            # writes docs/kinematic_check.png
"""

from __future__ import annotations

import importlib.util
import math
import sys
import types
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NODE_PATH = ROOT / "scripts" / "lyapunov_controller.py"
DT = 1.0 / 20.0  # the node's rospy.Rate(20)
MAX_TIME_S = 120.0

# Defaults of the node and of launch/waypoint_nav.launch
GAINS = {"k_rho": 0.4, "k_alpha": 1.2, "k_beta": -0.3}
LIMITS = {"max_linear": 0.3, "max_angular": 1.0, "goal_tol": 0.05}
WAYPOINTS = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)]


def _install_ros_stubs() -> None:
    """Minimal stand-ins so the node module imports outside ROS."""
    if "rospy" in sys.modules:
        return
    rospy = types.ModuleType("rospy")
    rospy.ROSInterruptException = type("ROSInterruptException", (Exception,), {})
    geometry_msgs = types.ModuleType("geometry_msgs")
    geometry_msgs_msg = types.ModuleType("geometry_msgs.msg")
    geometry_msgs_msg.Twist = object
    nav_msgs = types.ModuleType("nav_msgs")
    nav_msgs_msg = types.ModuleType("nav_msgs.msg")
    nav_msgs_msg.Odometry = object
    tf = types.ModuleType("tf")
    tf_transformations = types.ModuleType("tf.transformations")
    tf_transformations.euler_from_quaternion = None
    sys.modules.update(
        {
            "rospy": rospy,
            "geometry_msgs": geometry_msgs,
            "geometry_msgs.msg": geometry_msgs_msg,
            "nav_msgs": nav_msgs,
            "nav_msgs.msg": nav_msgs_msg,
            "tf": tf,
            "tf.transformations": tf_transformations,
        }
    )


def load_controller_class() -> type:
    _install_ros_stubs()
    spec = importlib.util.spec_from_file_location("lyapunov_controller", NODE_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.LyapunovController


def make_controller(gains: dict | None = None, limits: dict | None = None):
    """A controller object without rospy.init_node: only the state compute_control uses."""
    cls = load_controller_class()
    ctrl = cls.__new__(cls)
    for name, value in {**GAINS, **(gains or {}), **LIMITS, **(limits or {})}.items():
        setattr(ctrl, name, value)
    ctrl.x = ctrl.y = ctrl.yaw = 0.0
    return ctrl


@dataclass(frozen=True)
class Run:
    t: list[float]
    x: list[float]
    y: list[float]
    yaw: list[float]
    arrivals_s: list[float]  # time each waypoint was reached

    @property
    def finished(self) -> bool:
        return len(self.arrivals_s) == len(WAYPOINTS)


def simulate(ctrl, waypoints=WAYPOINTS, start=(0.0, 0.0, 0.0)) -> Run:
    """Ideal unicycle under the node's loop: one command per 20 Hz tick, held for DT."""
    ctrl.x, ctrl.y, ctrl.yaw = start
    t, xs, ys, yaws, arrivals = [0.0], [ctrl.x], [ctrl.y], [ctrl.yaw], []
    now, wp = 0.0, 0
    while wp < len(waypoints) and now < MAX_TIME_S:
        v, w, rho = ctrl.compute_control(*waypoints[wp])
        if rho < ctrl.goal_tol:
            arrivals.append(now)
            wp += 1
            continue  # the node also pauses 0.5 s here, with the robot stopped
        ctrl.x += v * math.cos(ctrl.yaw) * DT
        ctrl.y += v * math.sin(ctrl.yaw) * DT
        ctrl.yaw = ctrl.wrap_angle(ctrl.yaw + w * DT)
        now += DT
        t.append(now)
        xs.append(ctrl.x)
        ys.append(ctrl.y)
        yaws.append(ctrl.yaw)
    return Run(t, xs, ys, yaws, arrivals)


def stability_margins(k_rho: float, k_alpha: float, k_beta: float) -> dict[str, float]:
    """Conditions for the polar-coordinate law (Siegwart et al., Autonomous Mobile Robots, 3.6).

    Locally exponentially stable if k_rho > 0, k_beta < 0, k_alpha - k_rho > 0;
    "strong" (no reversal of the direction of travel) if additionally
    k_alpha + 5/3 k_beta - 2/pi k_rho > 0. Each margin must be positive.
    """
    return {
        "k_rho > 0": k_rho,
        "-k_beta > 0": -k_beta,
        "k_alpha - k_rho > 0": k_alpha - k_rho,
        "k_alpha + 5/3 k_beta - 2/pi k_rho > 0": k_alpha + 5 / 3 * k_beta - 2 / math.pi * k_rho,
    }


def path_length(run: Run) -> float:
    pts = list(zip(run.x, run.y))
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))  # noqa: RUF007 (pairwise needs 3.10; Noetic ships 3.8)


def max_excursion(run: Run) -> float:
    """Largest distance the path strays outside the waypoint square."""
    return max(max(0.0, -x, x - 1.0, -y, y - 1.0) for x, y in zip(run.x, run.y))


def plot(runs: dict[str, Run], path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, muted, grid = "#191919", "#666666", "#e6e6e6"
    colors = ["#257de0", "#f47230"]
    fig, ax = plt.subplots(figsize=(6.4, 6.4), dpi=150)
    xs, ys = [0.0] + [p[0] for p in WAYPOINTS], [0.0] + [p[1] for p in WAYPOINTS]
    ax.plot(xs, ys, color=muted, lw=1, ls="--", label="straight lines between waypoints")
    for color, (label, run) in zip(colors, runs.items()):
        ax.plot(run.x, run.y, color=color, lw=2, label=label)
    for i, (gx, gy) in enumerate(WAYPOINTS):
        ax.plot(gx, gy, "o", ms=8, color=ink, mec="white", mew=2, zorder=3)
        ax.annotate(f"WP{i}", (gx, gy), xytext=(8, -14), textcoords="offset points", color=ink, fontsize=9)
    ax.plot(0, 0, marker=(3, 0, -90), ms=12, color=ink, zorder=4)
    ax.set_aspect("equal")
    ax.set_xlim(-0.4, 1.5)
    ax.set_ylim(-0.4, 1.75)
    ax.set_xlabel("x (m)", color=muted)
    ax.set_ylabel("y (m)", color=muted)
    ax.grid(color=grid, lw=0.8)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(grid)
    ax.tick_params(colors=muted)
    ax.set_title(
        "Waypoint controller on an ideal unicycle (20 Hz, no Gazebo)", color=ink, fontsize=11, loc="left"
    )
    ax.legend(
        loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=1, frameon=False, fontsize=8.5, labelcolor=ink
    )
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main() -> None:
    for name, margin in stability_margins(**GAINS).items():
        print(f"{name:42s} {margin:+.3f}  {'ok' if margin > 0 else 'VIOLATED'}")
    runs = {
        "as shipped (k_beta = -0.3)": simulate(make_controller()),
        "without heading term (k_beta = 0)": simulate(make_controller({"k_beta": 0.0})),
    }
    for label, run in runs.items():
        arrivals = ", ".join(f"{t:.1f}" for t in run.arrivals_s)
        print(
            f"{label}: arrivals {arrivals} s, path {path_length(run):.2f} m, "
            f"max excursion {max_excursion(run):.2f} m, finished {run.finished}"
        )
    out = ROOT / "docs" / "kinematic_check.png"
    plot(runs, out)
    print("figure:", out.relative_to(ROOT))


if __name__ == "__main__":
    main()
