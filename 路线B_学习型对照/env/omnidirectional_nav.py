"""轻量 2D 全向底盘（麦轮）导航避障环境 —— 路线 B（学习型对照）的训练环境。

设计要点（对照提示词"第二步：实现环境"的精确规格）：
    * 世界：10 x 10 m 正方形（x, y ∈ [-5, 5]）。
    * 机器人：半径 0.22 m 的圆，全向运动（前进 / 横移 / 自转）。
    * 观测：69 维 float32 = 64 束归一化激光 + 2 维机体坐标系目标点 + 3 维归一化速度。
    * 动作：3 维连续，[-1, 1] → (vx, vy, w) = 动作 × (1.0, 1.0, 2.0)。
    * 激光：64 束 360° 均匀分布，最大量程 5 m，射线-圆求交，输出归一化到 [0, 1]。
    * 障碍：8 个静态圆 + 3 个动态圆（匀速 0.4 m/s，边界反弹）。
    * 奖励：到达 +200（终止）/ 碰撞 -100（终止）/ 每步进步 ×10 / 贴障惩罚 / 每步 -0.05。

为什么用手写 numpy 而不是 Gazebo/MuJoCo：
    轮式导航避障的核心是"激光感知 + 运动学"而不是接触动力学。纯几何环境
    单步开销极小（激光用向量化射线-圆求交），配合 PPO 可在 CPU 上数分钟跑到百万级
    样本，从而把"学习型 vs 经典规划器"的对照实验变成可复现、可控变量的离线实验。

诚实声明：
    本环境是理想化模型——理想圆障碍、无传感器噪声、理想全向运动学（无打滑/无时延）。
    与 Gazebo 之间存在 sim-to-sim 差异，未做同场部署前不能据此下"谁更强"的严格结论。
"""

from __future__ import annotations

from typing import Optional

import numpy as np

import gymnasium as gym
from gymnasium import spaces

# ---------------------------------------------------------------------------
# 全局常量（对应提示词规格；改动需同步更新 README / 文档）
# ---------------------------------------------------------------------------
MAP_HALF: float = 5.0          # 地图为 [-5, 5] x [-5, 5]
ROBOT_RADIUS: float = 0.22     # 机器人（麦轮底盘）等效半径
DT: float = 0.1                # 控制周期，秒
MAX_STEPS: int = 400           # 单回合最大步数
N_RAYS: int = 64               # 激光束数
MAX_RANGE: float = 5.0         # 激光最大量程，米
V_MAX: float = 1.0             # 线速度上限（机体 vx, vy），m/s
W_MAX: float = 2.0             # 角速度上限，rad/s
GOAL_RADIUS: float = 0.3       # 到达判定半径，米
SAFE_DIST: float = 0.35        # 贴障惩罚阈值，米
N_STATIC: int = 8              # 静态障碍数量
N_DYNAMIC: int = 3             # 动态障碍数量
DYN_SPEED: float = 0.4         # 动态障碍速度，m/s
OBS_R_MIN: float = 0.2         # 障碍半径下限
OBS_R_MAX: float = 0.5         # 障碍半径上限
OBS_CLEARANCE: float = 0.3     # 障碍与起点/目标点的最小间距
POS_LIMIT: float = 4.0         # 起点/目标点采样范围（留边距，避免贴墙出生）
MIN_GOAL_DIST: float = 3.0     # 起点与目标点的最小距离（保证"有路可走"）
MAX_SAMPLE_TRIES: int = 200    # 随机采样最大尝试次数

OBS_DIM: int = N_RAYS + 2 + 3  # 64 + 2 + 3 = 69


class OmnidirectionalNavEnv(gym.Env):
    """麦轮全向底盘从起点自主导航到目标点、并躲避静态/动态圆障碍的 gymnasium 环境。"""

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": int(1.0 / DT)}

    def __init__(self, render_mode: Optional[str] = None) -> None:
        super().__init__()
        self.render_mode = render_mode

        # 动作空间：3 维连续，归一化到 [-1, 1]
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(3,), dtype=np.float32)
        # 观测空间：69 维。激光与速度归一化后在 [0,1]/[-1,1]，目标点 /5 后约为 [-1.4,1.4]，
        # 这里用较宽的物理边界（后续由 VecNormalize 做统一标准化）。
        obs_low = np.array([0.0] * N_RAYS + [-2.0, -2.0] + [-1.0, -1.0, -1.0], dtype=np.float32)
        obs_high = np.array([1.0] * N_RAYS + [2.0, 2.0] + [1.0, 1.0, 1.0], dtype=np.float32)
        self.observation_space = spaces.Box(low=obs_low, high=obs_high, dtype=np.float32)

        # 激光束角度（机体坐标系，固定），第 0 束沿机体 +x（前进方向）
        self.ray_angles = np.linspace(0.0, 2.0 * np.pi, N_RAYS, endpoint=False)

        # 机器人状态
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0

        # 目标点
        self.goal_x = 0.0
        self.goal_y = 0.0

        # 障碍：numpy 数组，便于向量化
        self.static_centers = np.zeros((N_STATIC, 2), dtype=np.float64)
        self.static_radii = np.zeros(N_STATIC, dtype=np.float64)
        self.dyn_centers = np.zeros((N_DYNAMIC, 2), dtype=np.float64)
        self.dyn_vels = np.zeros((N_DYNAMIC, 2), dtype=np.float64)
        self.dyn_radii = np.zeros(N_DYNAMIC, dtype=np.float64)

        self.step_count = 0
        self.path_length = 0.0
        self.prev_goal_dist = 0.0
        # 场景随机数发生器（由 reset(seed=...) 初始化）
        self._rng: np.random.Generator = np.random.default_rng()

    # ------------------------------------------------------------------
    # 内部工具
    # ------------------------------------------------------------------
    @property
    def all_centers(self) -> np.ndarray:
        """所有障碍圆心，形状 (N_STATIC + N_DYNAMIC, 2)。"""
        return np.concatenate([self.static_centers, self.dyn_centers], axis=0)

    @property
    def all_radii(self) -> np.ndarray:
        """所有障碍半径，形状 (N_STATIC + N_DYNAMIC,)。"""
        return np.concatenate([self.static_radii, self.dyn_radii], axis=0)

    def _distance_ok(self, cand: np.ndarray, radius: float, existing_c: np.ndarray,
                     existing_r: np.ndarray) -> bool:
        """判断候选障碍是否与已有障碍、起点、目标点保持足够间距。"""
        for px, py in ((self.x, self.y), (self.goal_x, self.goal_y)):
            if np.hypot(cand[0] - px, cand[1] - py) < radius + OBS_CLEARANCE:
                return False
        if existing_c.shape[0] > 0:
            dists = np.hypot(existing_c[:, 0] - cand[0], existing_c[:, 1] - cand[1])
            if np.any(dists < existing_r + radius + 0.05):
                return False
        return True

    def _sample_positions(self) -> None:
        """采样机器人起点与目标点：均在 [-4,4]^2 内，且两者距离 >= MIN_GOAL_DIST。"""
        for _ in range(MAX_SAMPLE_TRIES):
            sx = self._rng.uniform(-POS_LIMIT, POS_LIMIT)
            sy = self._rng.uniform(-POS_LIMIT, POS_LIMIT)
            gx = self._rng.uniform(-POS_LIMIT, POS_LIMIT)
            gy = self._rng.uniform(-POS_LIMIT, POS_LIMIT)
            if np.hypot(gx - sx, gy - sy) >= MIN_GOAL_DIST:
                self.x, self.y = float(sx), float(sy)
                self.goal_x, self.goal_y = float(gx), float(gy)
                return
        # 兜底：万一采样失败，用固定的对角点对
        self.x, self.y = -POS_LIMIT, -POS_LIMIT
        self.goal_x, self.goal_y = POS_LIMIT, POS_LIMIT

    def _spawn_obstacles(self) -> None:
        """生成 8 个静态圆 + 3 个动态圆，均满足与起点/目标点、彼此之间的最小间距。"""
        placed_c: list = []
        placed_r: list = []

        def try_place() -> bool:
            for _ in range(MAX_SAMPLE_TRIES):
                r = float(self._rng.uniform(OBS_R_MIN, OBS_R_MAX))
                c = self._rng.uniform(-MAP_HALF + r + 0.1, MAP_HALF - r - 0.1, size=2)
                if self._distance_ok(c, r, np.array(placed_c).reshape(-1, 2),
                                     np.array(placed_r)):
                    placed_c.append(c)
                    placed_r.append(r)
                    return True
            # 兜底：放松约束，强行放置（极少发生）
            r = float(self._rng.uniform(OBS_R_MIN, OBS_R_MAX))
            c = self._rng.uniform(-MAP_HALF + r + 0.1, MAP_HALF - r - 0.1, size=2)
            placed_c.append(c)
            placed_r.append(r)
            return False

        for _ in range(N_STATIC):
            try_place()

        self.static_centers = np.array(placed_c[:N_STATIC], dtype=np.float64).reshape(N_STATIC, 2)
        self.static_radii = np.array(placed_r[:N_STATIC], dtype=np.float64)

        dyn_c: list = []
        dyn_r: list = []
        for _ in range(N_DYNAMIC):
            try_place()
            dyn_c.append(placed_c[-1])
            dyn_r.append(placed_r[-1])

        self.dyn_centers = np.array(dyn_c, dtype=np.float64).reshape(N_DYNAMIC, 2)
        self.dyn_radii = np.array(dyn_r, dtype=np.float64)
        # 均匀随机方向的单位速度
        angs = self._rng.uniform(0.0, 2.0 * np.pi, size=N_DYNAMIC)
        self.dyn_vels = DYN_SPEED * np.stack([np.cos(angs), np.sin(angs)], axis=1)


    # ------------------------------------------------------------------
    # Gym API
    # ------------------------------------------------------------------
    def reset(self, *, seed: Optional[int] = None, options: Optional[dict] = None):
        """重置一个新场景（起点/目标点/障碍随机，由 seed 完全决定）。"""
        super().reset(seed=seed)
        # 用 seed 构造独立的 numpy 随机数发生器，保证同 seed 场景可完全复现
        self._rng = np.random.default_rng(seed)

        self.step_count = 0
        self.path_length = 0.0
        self.vx = self.vy = self.omega = 0.0
        self.theta = float(self._rng.uniform(0.0, 2.0 * np.pi))

        # 先定起点/目标点，再据此生成与之保持间距的障碍
        self._sample_positions()
        self._spawn_obstacles()

        self.prev_goal_dist = float(np.hypot(self.goal_x - self.x, self.goal_y - self.y))
        lidar, _ = self._sensor_scan()
        obs = self._build_obs(lidar)
        info = {
            "is_success": False,
            "is_collision": False,
            "dist_to_goal": self.prev_goal_dist,
            "step": 0,
            "goal": np.array([self.goal_x, self.goal_y]),
            "start": np.array([self.x, self.y]),
            "obstacle_centers": self.all_centers.copy(),
            "obstacle_radii": self.all_radii.copy(),
            "static_count": N_STATIC,
        }
        return obs, info

    def step(self, action):
        """推进一个控制步（dt = 0.1 s），返回 (obs, reward, terminated, truncated, info)。"""
        action = np.clip(np.asarray(action, dtype=np.float64).reshape(3), -1.0, 1.0)
        # 归一化动作 → 实际机体速度
        self.vx = float(action[0] * V_MAX)
        self.vy = float(action[1] * V_MAX)
        self.omega = float(action[2] * W_MAX)

        # ---- 全向运动学：机体速度旋到世界系 ----
        cos_t, sin_t = np.cos(self.theta), np.sin(self.theta)
        wx = self.vx * cos_t - self.vy * sin_t
        wy = self.vx * sin_t + self.vy * cos_t
        new_x = self.x + wx * DT
        new_y = self.y + wy * DT
        # 场地外沿视作硬墙：不允许机器人（含半径）越界（提示词未规定，作为合理补充）
        lim = MAP_HALF - ROBOT_RADIUS
        new_x = float(np.clip(new_x, -lim, lim))
        new_y = float(np.clip(new_y, -lim, lim))
        self.path_length += float(np.hypot(new_x - self.x, new_y - self.y))
        self.x, self.y = new_x, new_y
        self.theta = float((self.theta + self.omega * DT) % (2.0 * np.pi))

        # ---- 动态障碍匀速直线运动 + 边界反弹 ----
        self._move_dynamic()

        # ---- 传感器与几何量 ----
        lidar, min_obs = self._sensor_scan()
        dist_goal = float(np.hypot(self.goal_x - self.x, self.goal_y - self.y))

        # ---- 奖励（逐项累加，口径见文档）----
        reward = 0.0
        reward += (self.prev_goal_dist - dist_goal) * 10.0     # 每步进步
        if min_obs < SAFE_DIST:                                 # 贴障惩罚
            reward -= (SAFE_DIST - min_obs) * 2.0
        reward -= 0.05                                          # 每步时间惩罚

        terminated = False
        is_success = False
        is_collision = False
        if dist_goal < GOAL_RADIUS:                             # 到达目标
            reward += 200.0
            terminated, is_success = True, True
        elif min_obs < 0.0:                                     # 碰撞
            reward += -100.0
            terminated, is_collision = True, True

        self.prev_goal_dist = dist_goal
        self.step_count += 1

        truncated = False
        if not terminated and self.step_count >= MAX_STEPS:     # 超时
            truncated = True

        obs = self._build_obs(lidar)
        info = {
            "is_success": is_success,
            "is_collision": is_collision,
            "dist_to_goal": dist_goal,
            "min_obstacle_distance": float(min_obs),
            "step": self.step_count,
            "path_length": self.path_length,
            "robot_pose": np.array([self.x, self.y, self.theta], dtype=np.float64),
            "goal": np.array([self.goal_x, self.goal_y], dtype=np.float64),
        }
        return obs, reward, terminated, truncated, info


    # ------------------------------------------------------------------
    # 物理 / 传感器内部实现
    # ------------------------------------------------------------------
    def _move_dynamic(self) -> None:
        """动态障碍匀速直线运动，碰到场地边界按轴反弹。"""
        if self.dyn_centers.shape[0] == 0:
            return
        self.dyn_centers += self.dyn_vels * DT
        for i in range(self.dyn_centers.shape[0]):
            r = self.dyn_radii[i]
            lo, hi = -MAP_HALF + r, MAP_HALF - r
            for axis in (0, 1):
                if self.dyn_centers[i, axis] < lo:
                    self.dyn_centers[i, axis] = lo + (lo - self.dyn_centers[i, axis])
                    self.dyn_vels[i, axis] = -self.dyn_vels[i, axis]
                elif self.dyn_centers[i, axis] > hi:
                    self.dyn_centers[i, axis] = hi - (self.dyn_centers[i, axis] - hi)
                    self.dyn_vels[i, axis] = -self.dyn_vels[i, axis]

    def _sensor_scan(self):
        """向量化 64 束激光（射线-圆求交）+ 到最近障碍表面的真实距离。

        对障碍圆 (c, r)：使用膨胀半径 R = r_obs + r_robot 做射线-圆求交，
        近交点 t = -b - sqrt(b^2 - cc)，其中 rel = p - c、b = d·rel、cc = |rel|^2 - R^2。
        返回：
            lidar_norm  (N_RAYS,)  归一化激光距离，[0,1]，1 表示无遮挡
            min_obs     float      机器人到最近障碍表面的距离（<0 即碰撞）
        """
        centers = self.all_centers                    # (M, 2)
        # 边界情形：无障碍时激光全为最大量程（自检脚本会临时清空障碍来测运动学）
        if centers.shape[0] == 0:
            return np.ones(N_RAYS, dtype=np.float32), float(MAX_RANGE)
        inflated = self.all_radii + ROBOT_RADIUS      # (M,)
        p = np.array([self.x, self.y])

        angles = self.ray_angles + self.theta
        dirs = np.stack([np.cos(angles), np.sin(angles)], axis=1)   # (N, 2)
        rel = p[None, :] - centers                                  # (M, 2)

        b = dirs @ rel.T                                            # (N, M)
        cc = np.sum(rel * rel, axis=1) - inflated * inflated        # (M,)
        disc = np.maximum(b * b - cc[None, :], 0.0)                 # (N, M)
        sqrt_disc = np.sqrt(disc)
        t1 = -b - sqrt_disc                                         # 近交点
        t2 = -b + sqrt_disc                                         # 远交点
        # 起点在圆外时取近交点；起点在圆内（已穿透）时取远交点；否则无穷远
        t = np.where(t1 > 1e-9, t1, np.where(t2 > 1e-9, t2, np.inf))
        min_t = np.min(t, axis=1)
        lidar_norm = np.minimum(min_t, MAX_RANGE) / MAX_RANGE

        # 真实表面距离（用原始障碍半径 + 机器人半径）
        center_dist = np.sqrt(np.sum(rel * rel, axis=1))
        min_obs = float(np.min(center_dist - inflated))
        return lidar_norm.astype(np.float32), min_obs

    def _build_obs(self, lidar_norm: np.ndarray) -> np.ndarray:
        """拼装 69 维观测：64 激光 + 2 机体系目标 + 3 归一化速度。"""
        dx = self.goal_x - self.x
        dy = self.goal_y - self.y
        cos_t, sin_t = np.cos(self.theta), np.sin(self.theta)
        gx = (cos_t * dx + sin_t * dy) / MAX_RANGE     # 提示词规定除以 5.0
        gy = (-sin_t * dx + cos_t * dy) / MAX_RANGE
        vel = np.array([self.vx / V_MAX, self.vy / V_MAX, self.omega / W_MAX])
        obs = np.concatenate([lidar_norm, np.array([gx, gy]), vel]).astype(np.float32)
        return obs

    # ------------------------------------------------------------------
    # 渲染（可选，评测/调试用）
    # ------------------------------------------------------------------
    def render(self):  # pragma: no cover - 仅用于人工可视化
        import matplotlib.pyplot as plt
        from matplotlib.patches import Circle

        fig, ax = plt.subplots(figsize=(6, 6))
        ax.set_xlim(-MAP_HALF, MAP_HALF)
        ax.set_ylim(-MAP_HALF, MAP_HALF)
        ax.set_aspect("equal")
        for c, r in zip(self.static_centers, self.static_radii):
            ax.add_patch(Circle(c, r, color="dimgray"))
        for c, r in zip(self.dyn_centers, self.dyn_radii):
            ax.add_patch(Circle(c, r, color="tab:red"))
        ax.add_patch(Circle((self.x, self.y), ROBOT_RADIUS, color="tab:blue"))
        ax.plot(self.goal_x, self.goal_y, "g*", markersize=15)
        fig.canvas.draw()
        if self.render_mode == "rgb_array":
            data = np.frombuffer(fig.canvas.tostring_rgb(), dtype=np.uint8)
            data = data.reshape(fig.canvas.get_width_height()[::-1] + (3,))
            plt.close(fig)
            return data
        plt.pause(0.001)
        return None

    def close(self) -> None:
        return None

