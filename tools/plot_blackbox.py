#!/usr/bin/env python3
"""Parse and visualize 5kHz binary blackbox telemetry logs (.bin) from aero_core."""

from __future__ import annotations

import argparse
import math
import pathlib
import struct
import sys
from typing import Any

HEADER_STRUCT = struct.Struct("<IHHII")
FRAME_STRUCT = struct.Struct("<Q3f3f3f3f4f2f8fI4B")
EXPECTED_MAGIC = 0x58424541  # "AEBX"

FLAG_NAMES = {
    0: "GNSS_ISOLATED",
    1: "MAG_ISOLATED",
    2: "IMU_SHOCK",
    3: "BACKUP_IMU",
    4: "YAW_SHED",
    5: "GEOFENCE_BREACH",
    6: "ESC_KILLED",
}


def quat_to_euler_deg(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def parse_blackbox(path: pathlib.Path) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    raw = path.read_bytes()
    if len(raw) < HEADER_STRUCT.size:
        raise ValueError(f"File too small for blackbox header: {len(raw)} bytes")

    magic, version, frame_size, sample_rate_hz, _ = HEADER_STRUCT.unpack_from(raw, 0)
    if magic != EXPECTED_MAGIC:
        raise ValueError(f"Invalid blackbox magic: 0x{magic:08X} (expected 0x{EXPECTED_MAGIC:08X})")
    if frame_size != FRAME_STRUCT.size:
        raise ValueError(f"Unsupported frame size {frame_size} (expected {FRAME_STRUCT.size})")

    header = {
        "version": version,
        "frame_size": frame_size,
        "sample_rate_hz": sample_rate_hz,
    }
    frames: list[dict[str, Any]] = []
    offset = HEADER_STRUCT.size
    while offset + FRAME_STRUCT.size <= len(raw):
        vals = FRAME_STRUCT.unpack_from(raw, offset)
        offset += FRAME_STRUCT.size
        ts_us = vals[0]
        acc = vals[1:4]
        gyro = vals[4:7]
        pos = vals[7:10]
        vel = vals[10:13]
        quat = vals[13:17]
        gnss_d2, mag_d2 = vals[17], vals[18]
        wpca = vals[19:27]
        flags, nav_mode, failsafe_tier, armed, parachute = vals[27:32]
        roll_deg, pitch_deg, yaw_deg = quat_to_euler_deg(*quat)
        frames.append(
            {
                "t_s": ts_us * 1e-6,
                "acc": acc,
                "gyro": gyro,
                "pos": pos,
                "vel": vel,
                "roll_deg": roll_deg,
                "pitch_deg": pitch_deg,
                "yaw_deg": yaw_deg,
                "gnss_d2": gnss_d2,
                "mag_d2": mag_d2,
                "wpca": wpca,
                "flags": flags,
                "nav_mode": nav_mode,
                "failsafe_tier": failsafe_tier,
                "armed": armed,
                "parachute": parachute,
            }
        )
    return header, frames


def summarize(header: dict[str, Any], frames: list[dict[str, Any]]) -> str:
    if not frames:
        return "No frames recorded."
    t0 = frames[0]["t_s"]
    t1 = frames[-1]["t_s"]
    union_flags = 0
    max_tier = 0
    any_chute = False
    for f in frames:
        union_flags |= f["flags"]
        max_tier = max(max_tier, f["failsafe_tier"])
        any_chute = any_chute or bool(f["parachute"])
    active_flags = [name for bit, name in FLAG_NAMES.items() if (union_flags & (1 << bit)) != 0]
    return (
        f"Blackbox v{header['version']} @ {header['sample_rate_hz']} Hz | "
        f"frames={len(frames)} | duration={t1 - t0:.4f} s | "
        f"max_failsafe_tier={max_tier} | parachute={any_chute} | "
        f"flags={active_flags or ['NONE']}"
    )


def plot_diagnostics(
    header: dict[str, Any],
    frames: list[dict[str, Any]],
    output_png: pathlib.Path | None,
    show: bool,
) -> None:
    import matplotlib.pyplot as plt

    t0 = frames[0]["t_s"]
    t = [f["t_s"] - t0 for f in frames]

    fig, axes = plt.subplots(3, 2, figsize=(14, 10), sharex=True)
    fig.suptitle(
        f"Autonomous Drone 5kHz Blackbox Diagnostics ({len(frames)} frames @ {header['sample_rate_hz']} Hz)",
        fontsize=12,
    )

    # 1. Attitude Euler angles
    ax = axes[0, 0]
    ax.plot(t, [f["roll_deg"] for f in frames], label="Roll (deg)")
    ax.plot(t, [f["pitch_deg"] for f in frames], label="Pitch (deg)")
    ax.plot(t, [f["yaw_deg"] for f in frames], label="Yaw (deg)", alpha=0.8)
    ax.set_ylabel("Attitude (deg)")
    ax.set_title("EKF Attitude Estimate")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    # 2. IMU Acceleration
    ax = axes[0, 1]
    ax.plot(t, [f["acc"][0] for f in frames], label="Ax")
    ax.plot(t, [f["acc"][1] for f in frames], label="Ay")
    ax.plot(t, [f["acc"][2] for f in frames], label="Az")
    ax.set_ylabel("Accel (m/s^2)")
    ax.set_title("IMU Body Specific Force")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    # 3. EKF Position NED
    ax = axes[1, 0]
    ax.plot(t, [f["pos"][0] for f in frames], label="North (m)")
    ax.plot(t, [f["pos"][1] for f in frames], label="East (m)")
    ax.plot(t, [-f["pos"][2] for f in frames], label="Altitude (m)")
    ax.set_ylabel("Position (m)")
    ax.set_title("EKF Position & Altitude")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    # 4. WPCA Actuator Outputs
    ax = axes[1, 1]
    for ch in range(4):
        ax.plot(t, [f["wpca"][ch] for f in frames], label=f"M{ch + 1}")
    ax.set_ylabel("Normalized Cmd")
    ax.set_title("WPCA Actuator Commands (M1-M4)")
    ax.set_ylim(-0.05, 1.05)
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    # 5. Spoofing & Mahalanobis Innovation Distance
    ax = axes[2, 0]
    ax.plot(t, [f["gnss_d2"] for f in frames], label="GNSS d^2")
    ax.plot(t, [f["mag_d2"] for f in frames], label="Mag d^2")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Mahalanobis d^2")
    ax.set_title("Innovation Gating (GNSS / Mag)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    # 6. Failsafe Tier & Armed/Parachute State
    ax = axes[2, 1]
    ax.step(t, [f["failsafe_tier"] for f in frames], where="post", label="Failsafe Tier")
    ax.step(t, [f["nav_mode"] for f in frames], where="post", label="Nav Mode", linestyle="--")
    ax.step(t, [f["parachute"] for f in frames], where="post", label="Parachute")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("State / Tier")
    ax.set_title("Failsafe & Navigation Mode Transitions")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    fig.tight_layout()
    if output_png is not None:
        fig.savefig(output_png, dpi=150)
        print(f"Saved plot to {output_png}")
    if show:
        plt.show()
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Parse and plot aero_core blackbox .bin files.")
    parser.add_argument("logfile", type=pathlib.Path, help="Path to blackbox .bin file")
    parser.add_argument("--output", "-o", type=pathlib.Path, default=None, help="Output PNG path")
    parser.add_argument("--no-show", action="store_true", help="Do not open interactive window")
    parser.add_argument("--summary-only", action="store_true", help="Only print parsed summary")
    args = parser.parse_args(argv)

    header, frames = parse_blackbox(args.logfile)
    print(summarize(header, frames))
    if not args.summary_only and frames:
        plot_diagnostics(header, frames, args.output, show=not args.no_show)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
