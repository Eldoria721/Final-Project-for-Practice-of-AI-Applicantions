#!/usr/bin/env python3
"""RMUA19 场地环境自检（`env/rmua19_field.py`）。

重点验证：
    1. 场地几何与 Gazebo SDF 一致（围墙/木箱数量与坐标）；
    2. 射线-AABB 激光与"暴力采样"结果一致（关键正确性）；
    3. 运动学正确（前进 +x / 横移 +y / 旋转增 theta）；
    4. 撞箱触发终止且奖励为负；到达目标触发终止且奖励为正；
    5. 起点/目标点采样不与障碍重叠；
    6. 连续随机 rollout 不崩溃。

运行：  python verify_field_env.py
"""

from __future__ import annotations

import sys

import numpy as np

import env.rmua19_field as F
from env.rmua19_field import (
    BOXES,
    DT,
    MAX_RANGE,
    N_RAYS,
    OBS_DIM,
    ROBOT_RADIUS,
    V_MAX,
    W_MAX,
    Rmua19FieldEnv,
)

results: list = []


def check(name: str, cond: bool, detail: str = "") -> None:
    results.append((name, cond))
    print(f"{'[PASS]' if cond else '[FAIL]'} {name}" + (f"  ({detail})" if detail else ""))
    if not cond:
        raise AssertionError(f"自检失败：{name} {detail}")


def brute_force_ray(env: Rmua19FieldEnv, angle: float, step: float = 0.005) -> float:
    """暴力采样求射线到"膨胀矩形"的首个交点距离（作为射线-AABB 的对照）。"""
    xmin = env.box_xmin - ROBOT_RADIUS
    xmax = env.box_xmax + ROBOT_RADIUS
    ymin = env.box_ymin - ROBOT_RADIUS
    ymax = env.box_ymax + ROBOT_RADIUS
    c, s = np.cos(angle), np.sin(angle)
    for t in np.arange(0.0, MAX_RANGE, step):
        px, py = env.x + c * t, env.y + s * t
        inside = (px >= xmin) & (px <= xmax) & (py >= ymin) & (py <= ymax)
        if inside.any():
            return float(t)
    return MAX_RANGE


def main() -> int:
    print("=" * 66)
    print(" RMUA19 场地环境自检")
    print("=" * 66)

    env = Rmua19FieldEnv()

    # ---- 1. 几何 ----
    check("场地含 4 围墙 + 7 木箱 = 11 个矩形", len(BOXES) == 11)
    check("围墙/木箱坐标与 SDF 一致（抽样核对）",
          abs(env.box_cy[0] - 2.6) < 1e-9 and abs(env.box_cx[10] + 2.475) < 1e-9)

    # ---- 2. 射线-AABB vs 暴力采样 ----
    F.LIDAR_NOISE_STD = 0.0   # 临时去噪，便于对比
    max_err = 0.0
    rng = np.random.default_rng(0)
    for _ in range(20):
        env.reset(seed=int(rng.integers(1 << 30)))
        env.x = float(rng.uniform(-3.5, 3.5))
        env.y = float(rng.uniform(-2.0, 2.0))
        env.theta = float(rng.uniform(0, 2 * np.pi))
        lidar, _ = env._sensor_scan()
        for k in range(0, N_RAYS, 7):
            angle = env.ray_angles[k] + env.theta
            bf = brute_force_ray(env, angle)
            err = abs(float(lidar[k]) * MAX_RANGE - bf)
            max_err = max(max_err, err)
    check("射线-AABB 与暴力采样一致（误差 < 0.02 m）", max_err < 0.02,
          f"max_err={max_err:.4f} m")
    F.LIDAR_NOISE_STD = 0.01  # 恢复噪声

    # ---- 3. 运动学 ----
    env.reset(seed=1, options={"start": (-3.5, -2.0), "goal": (3.5, 2.0), "theta": 0.0})
    env.x, env.y, env.theta = 0.0, -2.0, 0.0
    env.prev_goal_dist = float(np.hypot(env.goal_x - 0, env.goal_y + 2.0))
    env.step(np.array([1.0, 0.0, 0.0]))
    check("前进沿 +x", abs(env.x - V_MAX * DT) < 1e-6 and abs(env.y + 2.0) < 1e-9,
          f"x={env.x:.4f}, y={env.y:.4f}")
    env.x, env.y, env.theta = 0.0, -2.0, 0.0
    env.prev_goal_dist = float(np.hypot(env.goal_x, env.goal_y + 2.0))
    env.step(np.array([0.0, 1.0, 0.0]))
    check("横移沿 +y", abs(env.y + 2.0 - V_MAX * DT) < 1e-6 and abs(env.x) < 1e-9,
          f"x={env.x:.4f}, y={env.y:.4f}")
    env.x, env.y, env.theta = 0.0, -2.0, 0.0
    env.prev_goal_dist = float(np.hypot(env.goal_x, env.goal_y + 2.0))
    env.step(np.array([0.0, 0.0, 1.0]))
    check("旋转使 theta 增加", abs(env.theta - W_MAX * DT) < 1e-6, f"theta={env.theta:.4f}")

    # ---- 4. 撞箱 / 到达 ----
    env.reset(seed=2, options={"start": (-2.0, 0.0), "goal": (-3.5, 0.0), "theta": 0.0})
    collided = coll_rew = None
    for _ in range(40):                      # 沿 +x 直冲原点处的 obstacle_1
        obs, rew, term, trunc, info = env.step(np.array([1.0, 0.0, 0.0]))
        if info["is_collision"]:
            collided, coll_rew = term, rew
            break
    check("撞木箱触发终止且奖励为负", bool(collided) and coll_rew < 0,
          f"reward={coll_rew:.2f}" if coll_rew is not None else "no collision")

    env.reset(seed=3, options={"start": (-3.5, -2.0), "goal": (-3.0, -2.0), "theta": 0.0})
    reached = goal_rew = None
    for _ in range(40):
        obs, rew, term, trunc, info = env.step(np.array([1.0, 0.0, 0.0]))
        if info["is_success"]:
            reached, goal_rew = term, rew
            break
    check("到达目标触发终止且奖励为正", bool(reached) and goal_rew > 0,
          f"reward={goal_rew:.2f}" if goal_rew is not None else "not reached")

    # ---- 5. 采样不与障碍重叠 ----
    bad = 0
    for s in range(200):
        env.reset(seed=s)
        if env.min_clearance(env.x, env.y) < 0 or env.min_clearance(env.goal_x, env.goal_y) < 0:
            bad += 1
    check("随机采样 200 次的起终点均不与障碍重叠", bad == 0, f"bad={bad}")

    # ---- 6. rollout ----
    rng = np.random.default_rng(7)
    steps = 0
    for ep in range(5):
        obs, info = env.reset(seed=1000 + ep)
        done = False
        while not done:
            obs, rew, term, trunc, info = env.step(rng.uniform(-1, 1, 3).astype(np.float32))
            assert obs.shape == (OBS_DIM,) and np.all(np.isfinite(obs))
            steps += 1
            done = term or trunc
    check("连续随机 rollout 不崩溃", steps > 0, f"{steps} 步")

    env.close()
    print("-" * 66)
    print(f"全部 {len(results)} 项自检通过 ✅")
    return 0


if __name__ == "__main__":
    sys.exit(main())
