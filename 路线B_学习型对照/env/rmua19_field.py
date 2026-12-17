"""与 Gazebo RMUA19 场地几何一致的轻量 2D 训练环境（路线 B：同场部署用）。

目的：把"轻量环境训练 → Gazebo 部署"的 **sim-to-sim 差异**压到最小。
本环境的场地几何、机器人半径、速度上限、激光量程与噪声，全部对齐 Gazebo 里的
`rmua19_world.sdf` / `rmua19_standard_robot_a.sdf.xmacro` / `nav2_params.yaml`：

    * 场地：内净空 x∈[-4.0,4.0], y∈[-2.5,2.5]；四周围墙（内面 x=±4.0, y=±2.5）。
    * 障碍：7 个固定木箱（axis-aligned box），坐标取自 SDF。
    * 机器人半径 0.30 m（与 Nav2 costmap `robot_radius` 一致）。
    * 激光 64 束、360°、量程截断到 5.0 m、高斯噪声 σ=0.01 m（对齐 gpu_lidar）。
    * 速度上限 vmax=0.8 m/s、wmax=1.8 rad/s（与 Nav2 一致）。

与 `env/omnidirectional_nav.py` 的差异：障碍由"随机圆"改为"固定矩形（射线-AABB）"，
场地由 10×10 改为 8.4×5.4，速度上限与激光量程按本车对齐。

诚实声明：仍是理想化模型（无麦轮打滑、无执行时延、无定位误差、障碍完全已知）。
它只是把 sim-to-sim 差异**减小**，不等于消除。
"""

from __future__ import annotations

from typing import Optional

import numpy as np

import gymnasium as gym
from gymnasium import spaces

# ---------------------------------------------------------------------------
# 场地几何（直接取自 rmua19_battlefield/model.sdf.xmacro）
#   (中心x, 中心y, 尺寸x, 尺寸y)
# ---------------------------------------------------------------------------
BOXES = [
    # 四周围墙
    (0.0, 2.6, 8.4, 0.2),
    (0.0, -2.6, 8.4, 0.2),
    (4.1, 0.0, 0.2, 5.4),
    (-4.1, 0.0, 0.2, 5.4),
    # 7 个固定木箱
    (0.0, 0.0, 1.0, 0.25),
    (-2.3, 1.375, 1.0, 0.25),
    (2.3, -1.375, 1.0, 0.25),
    (0.625, 2.0, 0.25, 1.0),
    (-0.625, -2.0, 0.25, 1.0),
    (2.475, 0.6, 0.25, 1.0),
    (-2.475, -0.6, 0.25, 1.0),
]
N_WALLS = 4                      # BOXES 前 4 个是围墙（画图区分颜色用）

# 自由区（围墙内面），用于采样起点/目标点
FREE_X = (-4.0 + 0.30, 4.0 - 0.30)     # 预留机器人半径
FREE_Y = (-2.5 + 0.30, 2.5 - 0.30)

# 本车/本场地对齐参数（与 nav2_params.yaml、rplidar_a2、SDF 一致）
ROBOT_RADIUS: float = 0.30
N_RAYS: int = 64
MAX_RANGE: float = 5.0
LIDAR_NOISE_STD: float = 0.01
V_MAX: float = 0.8               # m/s
W_MAX: float = 1.8               # rad/s
DT: float = 0.1                  # 10 Hz（与训练/部署一致）
MAX_STEPS: int = 400             # 单回合上限 40 s
GOAL_RADIUS: float = 0.30        # 训练用到达判定（评估另用统一口径）
SAFE_DIST: float = 0.35
MIN_START_GOAL_DIST: float = 3.0
MAX_SAMPLE_TRIES: int = 300

OBS_DIM: int = N_RAYS + 2 + 3    # 69


class Rmua19FieldEnv(gym.Env):
    """RMUA19 场地（围墙 + 7 木箱）上的全向底盘导航环境。"""

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": int(1.0 / DT)}

    def __init__(self, render_mode: Optional[str] = None,
                 lidar_inflate: bool = True,
                 self_occlusion_sector: Optional[tuple] = None,
                 self_return: float = 0.17) -> None:
        super().__init__()
        self.render_mode = render_mode

        # 传感器模型开关（对齐真实激光）：
        #   lidar_inflate=True ：激光测到"膨胀机器人半径后的障碍"（=到车体外廓的间隙）
        #   lidar_inflate=False：激光测到障碍**真实表面**（与 Gazebo gpu_lidar 一致）
        #   self_occlusion_sector=(k0,k1)：把第 k0..k1-1 束强制为 self_return（模拟车身自遮挡）
        self.lidar_inflate = lidar_inflate
        self.self_occlusion_sector = self_occlusion_sector
        self.self_return = float(self_return)

        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(3,), dtype=np.float32)
        obs_low = np.array([0.0] * N_RAYS + [-2.0, -2.0] + [-1.0, -1.0, -1.0], dtype=np.float32)
        obs_high = np.array([1.0] * N_RAYS + [2.0, 2.0] + [1.0, 1.0, 1.0], dtype=np.float32)
        self.observation_space = spaces.Box(low=obs_low, high=obs_high, dtype=np.float32)

        self.ray_angles = np.linspace(0.0, 2.0 * np.pi, N_RAYS, endpoint=False)

        # 矩形预计算（AABB：xmin, xmax, ymin, ymax）
        b = np.array(BOXES, dtype=np.float64)
        self.box_cx, self.box_cy = b[:, 0], b[:, 1]
        self.box_sx, self.box_sy = b[:, 2], b[:, 3]
        self.box_xmin = self.box_cx - self.box_sx / 2.0
        self.box_xmax = self.box_cx + self.box_sx / 2.0
        self.box_ymin = self.box_cy - self.box_sy / 2.0
        self.box_ymax = self.box_cy + self.box_sy / 2.0
        self.n_boxes = b.shape[0]

        # 机器人状态
        self.x = self.y = self.theta = 0.0
        self.vx = self.vy = self.omega = 0.0
        self.goal_x = self.goal_y = 0.0
        self.step_count = 0
        self.path_length = 0.0
        self.prev_goal_dist = 0.0
        self._rng: np.random.Generator = np.random.default_rng()

    # ------------------------------------------------------------------
    # 几何工具
    # ------------------------------------------------------------------
    def _point_box_distance(self, px: float, py: float) -> float:
        """点到最近矩形表面的距离（点在矩形内为 0，未扣机器人半径）。"""
        dx = np.maximum(np.maximum(self.box_xmin - px, px - self.box_xmax), 0.0)
        dy = np.maximum(np.maximum(self.box_ymin - py, py - self.box_ymax), 0.0)
        return float(np.min(np.hypot(dx, dy)))

    def min_clearance(self, px: float, py: float) -> float:
        """机器人中心到最近障碍**表面**的距离（<0 表示碰撞）。"""
        return self._point_box_distance(px, py) - ROBOT_RADIUS

    def _point_free(self, px: float, py: float, clearance: float = 0.05) -> bool:
        """点是否在自由区且离障碍足够远。"""
        if not (FREE_X[0] <= px <= FREE_X[1] and FREE_Y[0] <= py <= FREE_Y[1]):
            return False
        return self._point_box_distance(px, py) >= ROBOT_RADIUS + clearance

    def _sample_positions(self) -> None:
        """在自由区采样起点与目标点（互不重叠、彼此距离 >= MIN_START_GOAL_DIST）。"""
        for _ in range(MAX_SAMPLE_TRIES):
            sx = self._rng.uniform(*FREE_X)
            sy = self._rng.uniform(*FREE_Y)
            gx = self._rng.uniform(*FREE_X)
            gy = self._rng.uniform(*FREE_Y)
            if not (self._point_free(sx, sy) and self._point_free(gx, gy)):
                continue
            if np.hypot(gx - sx, gy - sy) >= MIN_START_GOAL_DIST:
                self.x, self.y, self.goal_x, self.goal_y = sx, sy, gx, gy
                return
        # 兜底：用先导实验的 A→B
        self.x, self.y, self.goal_x, self.goal_y = -3.5, -2.0, 3.5, 2.0


    # ------------------------------------------------------------------
    # 传感器
    # ------------------------------------------------------------------
    def _sensor_scan(self):
        """64 束激光（射线-AABB，膨胀机器人半径）+ 到最近障碍表面距离。

        返回 lidar_norm (N_RAYS,) ∈ [0,1]、min_obs（<0 即碰撞）。
        lidar 加高斯噪声（σ=0.01）以对齐 Gazebo gpu_lidar，再截断到 MAX_RANGE。
        """
        p = np.array([self.x, self.y])
        angles = self.ray_angles + self.theta
        dirs = np.stack([np.cos(angles), np.sin(angles)], axis=1)      # (N,2)
        d_safe = np.where(np.abs(dirs) < 1e-12, 1e-12, dirs)           # 防止除零
        inv_d = 1.0 / d_safe

        # 矩形向外膨胀机器人半径（Minkowski 的保守近似，角部略大）
        pad = ROBOT_RADIUS if self.lidar_inflate else 0.0
        xmin = self.box_xmin - pad
        xmax = self.box_xmax + pad
        ymin = self.box_ymin - pad
        ymax = self.box_ymax + pad

        tx1 = (xmin[None, :] - p[0]) * inv_d[:, 0:1]
        tx2 = (xmax[None, :] - p[0]) * inv_d[:, 0:1]
        tminx = np.minimum(tx1, tx2)
        tmaxx = np.maximum(tx1, tx2)
        ty1 = (ymin[None, :] - p[1]) * inv_d[:, 1:2]
        ty2 = (ymax[None, :] - p[1]) * inv_d[:, 1:2]
        tminy = np.minimum(ty1, ty2)
        tmaxy = np.maximum(ty1, ty2)

        tmin = np.maximum(tminx, tminy)          # (N,M)
        tmax = np.minimum(tmaxx, tmaxy)
        valid = tmax >= np.maximum(tmin, 0.0)
        t_hit = np.where(valid, np.maximum(tmin, 0.0), np.inf)   # 起点在矩形内取 0
        min_t = np.min(t_hit, axis=1)

        # 量程截断 + 噪声
        raw = np.minimum(min_t, MAX_RANGE)
        noise = self._rng.normal(0.0, LIDAR_NOISE_STD, size=raw.shape)
        raw = np.clip(raw + noise, 0.0, MAX_RANGE)
        lidar_norm = raw / MAX_RANGE

        # 车身自遮挡扇区（模拟真实激光被自身结构遮挡的固定短返回）
        if self.self_occlusion_sector is not None:
            k0, k1 = self.self_occlusion_sector
            lidar_norm[k0:k1] = self.self_return / MAX_RANGE

        min_obs = self.min_clearance(self.x, self.y)
        return lidar_norm.astype(np.float32), float(min_obs)

    def _build_obs(self, lidar_norm: np.ndarray) -> np.ndarray:
        dx = self.goal_x - self.x
        dy = self.goal_y - self.y
        cos_t, sin_t = np.cos(self.theta), np.sin(self.theta)
        gx = (cos_t * dx + sin_t * dy) / MAX_RANGE
        gy = (-sin_t * dx + cos_t * dy) / MAX_RANGE
        vel = np.array([self.vx / V_MAX, self.vy / V_MAX, self.omega / W_MAX])
        return np.concatenate([lidar_norm, np.array([gx, gy]), vel]).astype(np.float32)

    # ------------------------------------------------------------------
    # Gym API
    # ------------------------------------------------------------------
    def reset(self, *, seed: Optional[int] = None, options: Optional[dict] = None):
        super().reset(seed=seed)
        self._rng = np.random.default_rng(seed)

        self.step_count = 0
        self.path_length = 0.0
        self.vx = self.vy = self.omega = 0.0
        self.theta = float(self._rng.uniform(0.0, 2.0 * np.pi))

        if options and "start" in options and "goal" in options:
            self.x, self.y = float(options["start"][0]), float(options["start"][1])
            self.goal_x, self.goal_y = float(options["goal"][0]), float(options["goal"][1])
            if "theta" in options:
                self.theta = float(options["theta"])
        else:
            self._sample_positions()

        self.prev_goal_dist = float(np.hypot(self.goal_x - self.x, self.goal_y - self.y))
        lidar, _ = self._sensor_scan()
        obs = self._build_obs(lidar)
        info = {
            "is_success": False, "is_collision": False,
            "dist_to_goal": self.prev_goal_dist, "step": 0,
            "goal": np.array([self.goal_x, self.goal_y]),
            "start": np.array([self.x, self.y]),
            "box_centers": np.stack([self.box_cx, self.box_cy], axis=1).copy(),
            "box_sizes": np.stack([self.box_sx, self.box_sy], axis=1).copy(),
            "n_walls": N_WALLS,
            # 兼容 evaluate.py / make_plots.py 的字段（矩形按外接圆近似给出半径，仅用于绘图/记录）
            "obstacle_centers": np.stack([self.box_cx, self.box_cy], axis=1).copy(),
            "obstacle_radii": (np.maximum(self.box_sx, self.box_sy) / 2.0).copy(),
            "static_count": self.n_boxes,
        }
        return obs, info

    def step(self, action):
        action = np.clip(np.asarray(action, dtype=np.float64).reshape(3), -1.0, 1.0)
        self.vx = float(action[0] * V_MAX)
        self.vy = float(action[1] * V_MAX)
        self.omega = float(action[2] * W_MAX)

        cos_t, sin_t = np.cos(self.theta), np.sin(self.theta)
        wx = self.vx * cos_t - self.vy * sin_t
        wy = self.vx * sin_t + self.vy * cos_t
        self.x += wx * DT
        self.y += wy * DT
        self.theta = float((self.theta + self.omega * DT) % (2.0 * np.pi))
        self.path_length += float(np.hypot(wx, wy) * DT)

        lidar, min_obs = self._sensor_scan()
        dist_goal = float(np.hypot(self.goal_x - self.x, self.goal_y - self.y))

        reward = 0.0
        reward += (self.prev_goal_dist - dist_goal) * 10.0
        if min_obs < SAFE_DIST:
            reward -= (SAFE_DIST - min_obs) * 2.0
        reward -= 0.05

        terminated = is_success = is_collision = False
        if dist_goal < GOAL_RADIUS:
            reward += 200.0
            terminated, is_success = True, True
        elif min_obs < 0.0:
            reward += -100.0
            terminated, is_collision = True, True

        self.prev_goal_dist = dist_goal
        self.step_count += 1
        truncated = (not terminated) and self.step_count >= MAX_STEPS

        obs = self._build_obs(lidar)
        info = {
            "is_success": is_success, "is_collision": is_collision,
            "dist_to_goal": dist_goal, "min_obstacle_distance": float(min_obs),
            "step": self.step_count, "path_length": self.path_length,
            "robot_pose": np.array([self.x, self.y, self.theta], dtype=np.float64),
            "goal": np.array([self.goal_x, self.goal_y], dtype=np.float64),
        }
        return obs, reward, terminated, truncated, info

    def close(self) -> None:
        return None

