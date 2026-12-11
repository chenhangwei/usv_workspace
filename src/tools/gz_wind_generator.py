#!/usr/bin/env python3
"""Gazebo 动态周期风场发生器（面向 gz_world:=windy）。

通过周期发布 `/world/<world>/wind` (gz.msgs.Wind, enable_wind: true)，
模拟风速与风向随时间周期变化、阵风脉冲或全向扫风。

坐标系采用 ENU：
  - 0°   = +X (东)
  - 90°  = +Y (北)
  - 180° = -X (西)
  - 270° = -Y (南)
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from typing import Tuple


def resolve_gz_binary() -> str:
    vendor_gz = "/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"
    if os.path.isfile(vendor_gz) and os.access(vendor_gz, os.X_OK):
        return vendor_gz
    found = shutil.which("gz")
    if found:
        return found
    raise FileNotFoundError("未找到 gz 命令，请确认已安装 Gazebo 或已 source ROS 2 环境")


def compute_wind(
    t: float,
    mode: str,
    min_speed: float,
    max_speed: float,
    speed_period: float,
    base_dir_deg: float,
    dir_amp_deg: float,
    dir_period: float,
    z_amp: float,
    z_period: float,
    gust_interval: float,
    gust_duration: float,
) -> Tuple[float, float, float, float, float]:
    """返回 (vx, vy, vz, speed, dir_deg)。"""
    if mode == "constant":
        speed = max_speed
        dir_deg = base_dir_deg
    elif mode == "periodic":
        mean_speed = 0.5 * (min_speed + max_speed)
        amp_speed = 0.5 * (max_speed - min_speed)
        speed = mean_speed + amp_speed * math.sin(2.0 * math.pi * t / speed_period)
        dir_deg = base_dir_deg + dir_amp_deg * math.sin(2.0 * math.pi * t / dir_period)
    elif mode == "rotate":
        mean_speed = 0.5 * (min_speed + max_speed)
        amp_speed = 0.5 * (max_speed - min_speed)
        speed = mean_speed + amp_speed * math.sin(2.0 * math.pi * t / speed_period)
        dir_deg = (base_dir_deg + 360.0 * (t / dir_period)) % 360.0
    elif mode == "gust":
        phase = t % gust_interval
        if phase < gust_duration:
            # 半正弦平滑阵风脉冲
            envelope = math.sin(math.pi * phase / gust_duration)
            speed = min_speed + (max_speed - min_speed) * envelope
            dir_deg = base_dir_deg + dir_amp_deg * envelope
        else:
            speed = min_speed
            dir_deg = base_dir_deg
    else:
        raise ValueError(f"不支持的模式: {mode}")

    speed = max(0.0, speed)
    rad = math.radians(dir_deg)
    vx = speed * math.cos(rad)
    vy = speed * math.sin(rad)
    vz = z_amp * math.sin(2.0 * math.pi * t / z_period) if z_amp > 0.0 else 0.0
    return vx, vy, vz, speed, dir_deg


def publish_wind(
    gz_bin: str,
    topic: str,
    vx: float,
    vy: float,
    vz: float,
    enable: bool,
    dry_run: bool = False,
) -> None:
    enable_str = "true" if enable else "false"
    payload = (
        f"linear_velocity: {{x: {vx:.3f}, y: {vy:.3f}, z: {vz:.3f}}}, "
        f"enable_wind: {enable_str}"
    )
    cmd = [gz_bin, "topic", "-t", topic, "-m", "gz.msgs.Wind", "-p", payload]
    if dry_run:
        return
    subprocess.run(cmd, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Gazebo 周期动态风场发生器 (发布 gz.msgs.Wind 到 /world/<world>/wind)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--world", default="windy", help="Gazebo 世界名称")
    parser.add_argument(
        "--mode",
        choices=["periodic", "gust", "rotate", "constant"],
        default="periodic",
        help="风场模式: periodic(周期正弦) | gust(间歇阵风) | rotate(全向扫风) | constant(恒定风)",
    )
    parser.add_argument("--min-speed", type=float, default=3.0, help="最小水平风速 (m/s)")
    parser.add_argument("--max-speed", type=float, default=10.0, help="最大水平风速 (m/s)")
    parser.add_argument("--speed-period", type=float, default=30.0, help="风速变化周期 (s)")
    parser.add_argument("--base-dir", type=float, default=45.0, help="基准风向 (度, ENU: 0=东, 90=北)")
    parser.add_argument("--dir-amp", type=float, default=45.0, help="风向摆动幅度 (度, ±范围)")
    parser.add_argument("--dir-period", type=float, default=45.0, help="风向摆动/旋转周期 (s)")
    parser.add_argument("--z-amp", type=float, default=0.3, help="垂直气流幅值 (m/s, 0 为关闭)")
    parser.add_argument("--z-period", type=float, default=15.0, help="垂直气流周期 (s)")
    parser.add_argument("--gust-interval", type=float, default=20.0, help="阵风模式: 两次阵风间隔 (s)")
    parser.add_argument("--gust-duration", type=float, default=5.0, help="阵风模式: 单次阵风持续时间 (s)")
    parser.add_argument("--interval", type=float, default=1.0, help="发布周期 (s)")
    parser.add_argument("--duration", type=float, default=0.0, help="总运行时长 (s, 0 表示一直运行)")
    parser.add_argument(
        "--keep-wind-on-exit",
        action="store_true",
        help="退出时不自动关闭风场（默认退出时自动恢复无风）",
    )
    parser.add_argument("--dry-run", action="store_true", help="仅打印计算结果，不实际调用 gz topic")
    return parser


def main() -> int:
    args = build_parser().parse_args()

    if args.min_speed < 0 or args.max_speed < args.min_speed:
        print("错误: 需满足 0 <= min-speed <= max-speed", file=sys.stderr)
        return 2
    if args.speed_period <= 0 or args.dir_period <= 0 or args.z_period <= 0 or args.interval <= 0:
        print("错误: 周期和发布间隔必须大于 0", file=sys.stderr)
        return 2
    if args.mode == "gust" and (args.gust_interval <= 0 or args.gust_duration <= 0 or args.gust_duration > args.gust_interval):
        print("错误: 阵风模式需满足 0 < gust-duration <= gust-interval", file=sys.stderr)
        return 2

    gz_bin = "gz" if args.dry_run else resolve_gz_binary()
    topic = f"/world/{args.world}/wind"

    stop_requested = False

    def _handle_signal(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    print(
        f"[gz_wind_generator] topic={topic} mode={args.mode} "
        f"speed=[{args.min_speed}, {args.max_speed}]m/s (T={args.speed_period}s) "
        f"dir={args.base_dir}°±{args.dir_amp}° (T={args.dir_period}s) "
        f"z_amp={args.z_amp}m/s{' [DRY-RUN]' if args.dry_run else ''}"
    )

    t0 = time.monotonic()
    try:
        while not stop_requested:
            t = time.monotonic() - t0
            if args.duration > 0.0 and t >= args.duration:
                break

            vx, vy, vz, speed, dir_deg = compute_wind(
                t=t,
                mode=args.mode,
                min_speed=args.min_speed,
                max_speed=args.max_speed,
                speed_period=args.speed_period,
                base_dir_deg=args.base_dir,
                dir_amp_deg=args.dir_amp,
                dir_period=args.dir_period,
                z_amp=args.z_amp,
                z_period=args.z_period,
                gust_interval=args.gust_interval,
                gust_duration=args.gust_duration,
            )
            publish_wind(gz_bin, topic, vx, vy, vz, enable=True, dry_run=args.dry_run)
            print(
                f"t={t:6.1f}s | speed={speed:5.2f} m/s | dir={dir_deg:6.1f}° | "
                f"v=({vx:6.2f}, {vy:6.2f}, {vz:5.2f})",
                flush=True,
            )

            next_tick = t + args.interval
            while not stop_requested:
                remain = next_tick - (time.monotonic() - t0)
                if remain <= 0.0:
                    break
                time.sleep(min(remain, 0.2))
    finally:
        if not args.keep_wind_on_exit:
            publish_wind(gz_bin, topic, 0.0, 0.0, 0.0, enable=False, dry_run=args.dry_run)
            print("\n[gz_wind_generator] 已恢复无风 (enable_wind: false)")
        else:
            print("\n[gz_wind_generator] 已退出（保留当前风场）")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
