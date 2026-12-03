"""Generate telemetry charts, scenario comparisons, and an animated highway GIF."""

from __future__ import annotations

from pathlib import Path
import sys
from typing import Any, Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.patches as patches
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from simulation.run_simulation import (  # noqa: E402
    TelemetryRecord,
    run_scenario,
    save_telemetry_csv,
)


def plot_telemetry_overview(records: List[TelemetryRecord], output_path: Path) -> None:
    """Create a 4-panel engineering telemetry dashboard for the autonomous truck."""
    t = np.array([r.time_s for r in records])
    y = np.array([r.y_m for r in records])
    speed_kmh = np.array([r.speed_mps * 3.6 for r in records])
    target_kmh = np.array([r.target_speed_mps * 3.6 for r in records])
    throttle = np.array([r.throttle for r in records])
    brake = np.array([r.brake for r in records])
    steer_deg = np.array([r.steer * 28.0 for r in records])
    gap = np.array([r.nearest_front_gap_m for r in records])

    plt.style.use("seaborn-v0_8-whitegrid")
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), dpi=150)
    fig.suptitle(
        "Autonomous Highway Truck — Closed-Loop Telemetry Overview",
        fontsize=14,
        fontweight="bold",
        y=0.98,
    )

    # 1. Lateral trajectory across the 3 highway lanes
    ax = axes[0, 0]
    for lane_idx in range(3):
        center = (lane_idx + 0.5) * 3.7
        ax.axhline(center, color="#94a3b8", linestyle="--", linewidth=0.9, alpha=0.8)
        ax.text(t[-1] * 0.99, center + 0.15, f"Lane {lane_idx}", ha="right", fontsize=8, color="#475569")
    ax.plot(t, y, color="#0284c7", linewidth=2.2, label="Truck lateral position")
    ax.set_title("Lateral Trajectory & Lane Changes", fontweight="bold")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Lateral position y (m)")
    ax.set_ylim(0.0, 11.5)
    ax.legend(loc="upper left", frameon=True)

    # 2. Speed tracking
    ax = axes[0, 1]
    ax.plot(t, target_kmh, color="#f97316", linestyle="--", linewidth=1.8, label="Planned target speed")
    ax.plot(t, speed_kmh, color="#0f766e", linewidth=2.2, label="Actual truck speed")
    ax.set_title("Longitudinal PID Speed Tracking", fontweight="bold")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Speed (km/h)")
    ax.set_ylim(40, 88)
    ax.legend(loc="lower right", frameon=True)

    # 3. Actuator commands
    ax = axes[1, 0]
    ax.plot(t, throttle, color="#16a34a", linewidth=1.8, label="Throttle [0..1]")
    ax.plot(t, -brake, color="#dc2626", linewidth=1.8, label="Brake [-1..0]")
    ax.set_title("Longitudinal Control Commands & Steering", fontweight="bold")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Throttle / Brake")
    ax.set_ylim(-1.05, 1.05)
    ax_r = ax.twinx()
    ax_r.plot(t, steer_deg, color="#6366f1", linewidth=1.4, alpha=0.85, label="Steer (deg)")
    ax_r.set_ylabel("Steering angle (deg)", color="#6366f1")
    ax_r.set_ylim(-10, 10)
    lines_l, labels_l = ax.get_legend_handles_labels()
    lines_r, labels_r = ax_r.get_legend_handles_labels()
    ax.legend(lines_l + lines_r, labels_l + labels_r, loc="upper right", fontsize=8, frameon=True)

    # 4. Safety headway clearance
    ax = axes[1, 1]
    ax.plot(t, gap, color="#7c3aed", linewidth=2.0, label="Nearest lead vehicle gap")
    ax.axhline(18.0, color="#dc2626", linestyle=":", linewidth=1.5, label="Minimum safety threshold (18 m)")
    ax.set_title("Front Safety Clearance in Current Lane", fontweight="bold")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Bumper-to-bumper gap (m)")
    ax.set_ylim(0, 175)
    ax.legend(loc="lower right", frameon=True)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    output_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_path)
    plt.close(fig)


def plot_scenario_comparison(
    base_records: List[TelemetryRecord],
    auto_records: List[TelemetryRecord],
    base_summary: Dict[str, Any],
    auto_summary: Dict[str, Any],
    output_path: Path,
) -> None:
    """Compare keep-lane adaptive cruise vs. autonomous overtaking planner."""
    t = np.array([r.time_s for r in auto_records])
    base_kmh = np.array([r.speed_mps * 3.6 for r in base_records])
    auto_kmh = np.array([r.speed_mps * 3.6 for r in auto_records])

    plt.style.use("seaborn-v0_8-whitegrid")
    fig, axes = plt.subplots(1, 2, figsize=(12.5, 4.8), dpi=150)
    fig.suptitle(
        "Performance Comparison: Keep-Lane Baseline vs. Autonomous Overtaking",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Left: speed profile comparison
    ax = axes[0]
    ax.plot(t, base_kmh, color="#64748b", linewidth=2.0, linestyle="--", label="Baseline (keep lane)")
    ax.plot(t, auto_kmh, color="#0284c7", linewidth=2.3, label="Autonomous lane-change planner")
    ax.fill_between(t, base_kmh, auto_kmh, where=(auto_kmh >= base_kmh), color="#38bdf8", alpha=0.2)
    ax.set_title("Truck Speed Over Time", fontweight="bold")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Speed (km/h)")
    ax.set_ylim(44, 88)
    ax.legend(loc="upper left", frameon=True)

    # Right: normalized KPI bars
    ax = axes[1]
    metrics = ["Avg Speed\n(km/h)", "Distance\n(x10 m)", "Est. Fuel\n(L/100km)"]
    base_vals = [
        base_summary["avg_speed_kmh"],
        base_summary["distance_m"] / 10.0,
        base_summary["fuel_l_per_100km"],
    ]
    auto_vals = [
        auto_summary["avg_speed_kmh"],
        auto_summary["distance_m"] / 10.0,
        auto_summary["fuel_l_per_100km"],
    ]

    x_pos = np.arange(len(metrics))
    width = 0.34
    bars1 = ax.bar(x_pos - width / 2, base_vals, width, label="Baseline Keep-Lane", color="#94a3b8")
    bars2 = ax.bar(x_pos + width / 2, auto_vals, width, label="Autonomous Planner", color="#0284c7")

    for bar in list(bars1) + list(bars2):
        h = bar.get_height()
        ax.text(bar.get_x() + bar.get_width() / 2, h + 1.5, f"{h:.1f}", ha="center", va="bottom", fontsize=9)

    ax.set_title("Key Scenario Metrics (0 Collisions in Both)", fontweight="bold")
    ax.set_xticks(x_pos)
    ax.set_xticklabels(metrics)
    ax.set_ylim(0, max(base_vals + auto_vals) * 1.18)
    ax.legend(loc="upper right", frameon=True)

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    output_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_path)
    plt.close(fig)


def generate_highway_gif(frames: List[Dict[str, Any]], output_path: Path) -> None:
    """Render a smooth top-down moving-window GIF of the autonomous truck."""
    fig, ax = plt.subplots(figsize=(10.5, 3.6), dpi=110)
    fig.patch.set_facecolor("#0f172a")

    lane_width = 3.7
    road_top = 3 * lane_width

    def draw_frame(idx: int) -> None:
        frame = frames[idx]
        ego = frame["ego"]
        ax.clear()
        ax.set_facecolor("#1e293b")

        x_min = ego["x"] - 45.0
        x_max = ego["x"] + 115.0
        ax.set_xlim(x_min, x_max)
        ax.set_ylim(-1.6, road_top + 1.6)
        ax.set_aspect("equal", adjustable="box")

        # Asphalt surface & shoulders
        road_rect = patches.Rectangle((x_min, 0.0), x_max - x_min, road_top, facecolor="#334155", edgecolor="none")
        ax.add_patch(road_rect)
        ax.plot([x_min, x_max], [0.0, 0.0], color="#f8fafc", linewidth=2.0)
        ax.plot([x_min, x_max], [road_top, road_top], color="#f8fafc", linewidth=2.0)

        # Dashed lane markings moving naturally with world coordinates
        dash_start = int(x_min // 12) * 12
        for lane_boundary in (lane_width, 2 * lane_width):
            for dx in range(dash_start, int(x_max) + 12, 12):
                ax.plot([dx, dx + 6], [lane_boundary, lane_boundary], color="#cbd5e1", linewidth=1.3, alpha=0.85)

        # Planned cubic waypoint path
        wps = frame["waypoints"]
        if wps:
            wx = [p[0] for p in wps]
            wy = [p[1] for p in wps]
            ax.plot(wx, wy, color="#38bdf8", linewidth=2.2, linestyle="--", alpha=0.95, zorder=3)

        # Surrounding traffic vehicles
        color_map = {
            "slow_truck": "#f59e0b",
            "van": "#a855f7",
            "car": "#94a3b8",
            "fast_car": "#ef4444",
        }
        for v in frame["traffic"]:
            if v["x"] < x_min - 15 or v["x"] > x_max + 15:
                continue
            rect = patches.FancyBboxPatch(
                (v["x"] - 0.5 * v["length"], v["y"] - 0.5 * v["width"]),
                v["length"],
                v["width"],
                boxstyle="round,pad=0.12,rounding_size=0.35",
                facecolor=color_map.get(v["type"], "#94a3b8"),
                edgecolor="#0f172a",
                linewidth=1.0,
                zorder=4,
            )
            ax.add_patch(rect)

        # Ego autonomous truck (trailer + cab highlight)
        ego_len, ego_w = 9.0, 2.5
        ego_rect = patches.FancyBboxPatch(
            (ego["x"] - 0.5 * ego_len, ego["y"] - 0.5 * ego_w),
            ego_len,
            ego_w,
            boxstyle="round,pad=0.1,rounding_size=0.3",
            facecolor="#06b6d4",
            edgecolor="#ecfeff",
            linewidth=1.6,
            zorder=5,
        )
        ax.add_patch(ego_rect)
        cab_rect = patches.Rectangle(
            (ego["x"] + 0.5 * ego_len - 2.1, ego["y"] - 0.5 * ego_w + 0.2),
            1.9,
            ego_w - 0.4,
            facecolor="#e0f2fe",
            edgecolor="#0284c7",
            linewidth=0.8,
            zorder=6,
        )
        ax.add_patch(cab_rect)

        # Clean HUD header
        status = (
            f"t = {frame['time_s']:4.1f} s  |  "
            f"Speed: {ego['speed'] * 3.6:5.1f} km/h  |  "
            f"Lane: {ego['lane_id']} -> {ego['target_lane']}  |  "
            f"Front Gap: {ego['front_gap']:5.1f} m  |  "
            f"Planner: {ego['reason']}"
        )
        ax.set_title(status, color="#f8fafc", fontsize=10, fontweight="bold", pad=8)
        ax.set_xlabel("Highway longitudinal position x (m)", color="#cbd5e1", fontsize=9)
        ax.tick_params(colors="#cbd5e1", labelsize=8)
        ax.set_yticks([0.5 * lane_width, 1.5 * lane_width, 2.5 * lane_width])
        ax.set_yticklabels(["Lane 0\n(Truck)", "Lane 1\n(Mid)", "Lane 2\n(Fast)"])

    # Subsample frames slightly for compact file size & smooth 10 FPS playback
    sampled = frames[::2]
    anim = FuncAnimation(fig, draw_frame, frames=len(sampled), interval=100)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    anim.save(output_path, writer=PillowWriter(fps=10))
    plt.close(fig)


def main() -> None:
    assets_dir = PROJECT_ROOT / "assets"
    outputs_dir = PROJECT_ROOT / "outputs"

    auto_records, auto_summary, frames = run_scenario(
        duration_s=55.0, dt=0.05, allow_lane_changes=True, record_frames=True
    )
    base_records, base_summary, _ = run_scenario(
        duration_s=55.0, dt=0.05, allow_lane_changes=False, record_frames=False
    )

    save_telemetry_csv(auto_records, outputs_dir / "telemetry_autonomous.csv")
    save_telemetry_csv(base_records, outputs_dir / "telemetry_baseline.csv")

    plot_telemetry_overview(auto_records, assets_dir / "telemetry_overview.png")
    plot_scenario_comparison(
        base_records,
        auto_records,
        base_summary,
        auto_summary,
        assets_dir / "scenario_comparison.png",
    )
    generate_highway_gif(frames, assets_dir / "highway_simulation.gif")

    print("Generated visual assets in:", assets_dir)
    print("Autonomous summary:", auto_summary)
    print("Baseline summary:", base_summary)


if __name__ == "__main__":
    main()
