#!/usr/bin/env python3
"""环境自检脚本（对应验收标准 2）。

逐项验证：
    1. reset 正常，观测维度/类型正确；
    2. 运动学正确：前进沿 +x、横移沿 +y、旋转使 theta 增加（且位置不变）；
    3. 激光值均落在 [0, 1]；
    4. 碰撞触发终止（terminated=True）且该步奖励为负；
    5. 到达目标触发终止且奖励为正；
    6. 动态障碍会移动（且速率等于设定值 0.4 m/s）；
    7. 连续随机 rollout 不崩溃。

运行：  python verify_env.py
"""

from __future__ import annotations

import sys

import numpy as np

from env.omnidirectional_nav import (
    DT,
    MAX_RANGE,
    N_RAYS,
    OBS_DIM,
    ROBOT_RADIUS,
    V_MAX,
    W_MAX,
    OmnidirectionalNavEnv,
)

PASS = "[PASS]"
FAIL = "[FAIL]"
results: list = []


def check(name: str, cond: bool, detail: str = "") -> None:
    results.append((name, cond))
    print(f"{PASS if cond else FAIL} {name}" + (f"  ({detail})" if detail else ""))
    if not cond:
        raise AssertionError(f"自检失败：{name} {detail}")


def clear_obstacles(env: OmnidirectionalNavEnv) -> None:
    """清空障碍（用于隔离测试运动学/到达逻辑）。"""
    env.static_centers = np.zeros((0, 2))
    env.static_radii = np.zeros(0)
    env.dyn_centers = np.zeros((0, 2))
    env.dyn_radii = np.zeros(0)
    env.dyn_vels = np.zeros((0, 2))


def set_single_obstacle(env: OmnidirectionalNavEnv, cx: float, cy: float, r: float) -> None:
    """放置单个静态障碍（用于碰撞测试）。"""
    env.static_centers = np.array([[cx, cy]], dtype=np.float64)
    env.static_radii = np.array([r], dtype=np.float64)
    env.dyn_centers = np.zeros((0, 2))
    env.dyn_radii = np.zeros(0)
    env.dyn_vels = np.zeros((0, 2))


def main() -> int:
    print("=" * 66)
    print(" OmniNav 环境自检")
    print("=" * 66)

    env = OmnidirectionalNavEnv()

    # ---- 1. reset ----
    obs, info = env.reset(seed=42)
    check("reset 返回观测维度 = 69", obs.shape == (OBS_DIM,), f"shape={obs.shape}")
    check("观测 dtype = float32", obs.dtype == np.float32, f"dtype={obs.dtype}")
    check("观测在 observation_space 内", env.observation_space.contains(obs))
    check("障碍总数 = 11 (8 静态 + 3 动态)", env.all_centers.shape[0] == 11)

    # ---- 2. 运动学 ----
    env.reset(seed=1)
    clear_obstacles(env)
    env.x, env.y, env.theta = 0.0, 0.0, 0.0
    env.goal_x, env.goal_y = 4.0, 0.0
    env.prev_goal_dist = 4.0
    env.step(np.array([1.0, 0.0, 0.0]))  # 前进
    check("前进沿 +x（x += vmax*dt）",
          abs(env.x - V_MAX * DT) < 1e-6 and abs(env.y) < 1e-9,
          f"x={env.x:.4f}, y={env.y:.4f}")

    env.x, env.y, env.theta = 0.0, 0.0, 0.0
    env.prev_goal_dist = 4.0
    env.step(np.array([0.0, 1.0, 0.0]))  # 横移
    check("横移沿 +y（y += vmax*dt）",
          abs(env.y - V_MAX * DT) < 1e-6 and abs(env.x) < 1e-9,
          f"x={env.x:.4f}, y={env.y:.4f}")

    env.x, env.y, env.theta = 0.0, 0.0, 0.0
    env.prev_goal_dist = 4.0
    env.step(np.array([0.0, 0.0, 1.0]))  # 自转
    check("旋转使 theta 增加（theta += wmax*dt）且位置不变",
          abs(env.theta - W_MAX * DT) < 1e-6 and abs(env.x) < 1e-9 and abs(env.y) < 1e-9,
          f"theta={env.theta:.4f}")

    # 机体速度旋到世界系：theta=90° 时前进应沿世界 +y
    env.x, env.y, env.theta = 0.0, 0.0, np.pi / 2
    env.prev_goal_dist = 4.0
    env.step(np.array([1.0, 0.0, 0.0]))
    check("theta=90° 前进在世界系沿 +y（机体→世界旋转变换正确）",
          abs(env.x) < 1e-6 and abs(env.y - V_MAX * DT) < 1e-6,
          f"x={env.x:.4f}, y={env.y:.4f}")


    # ---- 3. 激光范围 ----
    env.reset(seed=7)
    lidar_min, lidar_max = 1.0, 0.0
    for _ in range(200):
        obs, *_ = env.step(env.action_space.sample())
        lidar_min = min(lidar_min, float(obs[:N_RAYS].min()))
        lidar_max = max(lidar_max, float(obs[:N_RAYS].max()))
    check("激光归一化值均落在 [0, 1]",
          0.0 <= lidar_min and lidar_max <= 1.0,
          f"min={lidar_min:.3f}, max={lidar_max:.3f}")

    # 单束正前方障碍：距离应等于 (1.0 - R)/MAX_RANGE
    env.reset(seed=3)
    clear_obstacles(env)
    env.x, env.y, env.theta = 0.0, 0.0, 0.0
    set_single_obstacle(env, 1.0, 0.0, 0.2)
    env.goal_x, env.goal_y = -4.0, 0.0
    env.prev_goal_dist = 4.0
    obs, *_ = env.step(np.array([0.0, 0.0, 0.0]))
    expected = (1.0 - (0.2 + ROBOT_RADIUS)) / MAX_RANGE
    check("射线-圆求交数值正确（0° 束正对障碍）",
          abs(float(obs[0]) - expected) < 1e-5,
          f"lidar[0]={obs[0]:.4f}, expect={expected:.4f}")

    # ---- 4. 碰撞 ----
    env.reset(seed=5)
    clear_obstacles(env)
    env.x, env.y, env.theta = 0.0, 0.0, 0.0
    set_single_obstacle(env, 1.0, 0.0, 0.2)
    env.goal_x, env.goal_y = 4.0, 0.0
    env.prev_goal_dist = 4.0
    collided, coll_reward, coll_term = False, 0.0, False
    for _ in range(30):
        obs, rew, term, trunc, info = env.step(np.array([1.0, 0.0, 0.0]))
        if info["is_collision"]:
            collided, coll_reward, coll_term = True, rew, term
            break
    check("碰撞触发终止（terminated）", collided and coll_term)
    check("碰撞该步奖励为负", coll_reward < 0.0, f"reward={coll_reward:.2f}")

    # ---- 5. 到达目标 ----
    env.reset(seed=6)
    clear_obstacles(env)
    env.x, env.y, env.theta = 0.0, 0.0, 0.0
    env.goal_x, env.goal_y = 1.0, 0.0
    env.prev_goal_dist = 1.0
    reached, goal_reward, goal_term = False, 0.0, False
    for _ in range(30):
        obs, rew, term, trunc, info = env.step(np.array([1.0, 0.0, 0.0]))
        if info["is_success"]:
            reached, goal_reward, goal_term = True, rew, term
            break
    check("到达目标触发终止（terminated）", reached and goal_term)
    check("到达目标该步奖励为正（含 +200）", goal_reward > 0.0, f"reward={goal_reward:.2f}")

    # ---- 6. 动态障碍移动 ----
    env.reset(seed=11)
    before = env.dyn_centers.copy()
    speeds = np.linalg.norm(env.dyn_vels, axis=1)
    env.step(np.array([0.0, 0.0, 0.0]))
    after = env.dyn_centers.copy()
    check("动态障碍会移动", not np.allclose(before, after))
    check("动态障碍速率 = 0.4 m/s",
          np.allclose(speeds, 0.4, atol=1e-9), f"speeds={np.round(speeds, 3)}")

    # ---- 7. 随机 rollout 不崩溃 ----
    rng = np.random.default_rng(0)
    total_steps, episodes = 0, 0
    for ep in range(5):
        obs, info = env.reset(seed=100 + ep)
        done = False
        while not done:
            action = rng.uniform(-1.0, 1.0, size=3).astype(np.float32)
            obs, rew, term, trunc, info = env.step(action)
            assert obs.shape == (OBS_DIM,) and np.all(np.isfinite(obs)), "观测出现非法值"
            assert np.isfinite(rew), "奖励出现非法值"
            total_steps += 1
            done = term or trunc
        episodes += 1
    check("连续随机 rollout 不崩溃",
          episodes == 5 and total_steps > 0, f"{episodes} 回合 / {total_steps} 步")

    env.close()
    print("-" * 66)
    print(f"全部 {len(results)} 项自检通过 ✅")
    return 0


if __name__ == "__main__":
    sys.exit(main())

