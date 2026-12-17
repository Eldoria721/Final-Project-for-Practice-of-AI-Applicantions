"""env 包：路线 B（学习型对照）的训练环境。

模块：
    omnidirectional_nav.OmnidirectionalNavEnv
        通用轻量环境（10×10 m、随机圆障碍），用于算法可行性验证。
    rmua19_field.Rmua19FieldEnv
        与 Gazebo RMUA19 场地几何一致的轻量环境（围墙 + 7 木箱），用于同场部署。
"""

from .omnidirectional_nav import OmnidirectionalNavEnv  # noqa: F401
from .rmua19_field import Rmua19FieldEnv  # noqa: F401

__all__ = ["OmnidirectionalNavEnv", "Rmua19FieldEnv"]

