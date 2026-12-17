#!/usr/bin/env bash
# =============================================================================
# 路线 B（学习型对照）：一键搭建训练/评估环境
#   用法：  bash install.sh
#   完成后： source .venv/bin/activate
# =============================================================================
set -euo pipefail

# 定位脚本所在目录（保证在任何路径下都能执行）
cd "$(dirname "$(realpath "$0")")"
PROJECT_DIR="$(pwd)"
echo "==> 项目目录：${PROJECT_DIR}"

# 0. 检查 Python 版本（要求 >= 3.10，Ubuntu 22.04 自带 3.10）
PY="$(command -v python3 || true)"
if [ -z "${PY}" ]; then
  echo "!! 未找到 python3，请先安装：sudo apt install -y python3 python3-venv" >&2
  exit 1
fi
PYVER="$(${PY} -c 'import sys; print("%d.%d" % sys.version_info[:2])')"
echo "==> 检测到 Python ${PYVER}"
${PY} -c 'import sys; sys.exit(0 if sys.version_info[:2] >= (3, 10) else 1)' || {
  echo "!! 需要 Python >= 3.10，当前为 ${PYVER}" >&2; exit 1;
}

# 1. 创建并激活虚拟环境
#    说明：Ubuntu 22.04 的精简安装可能缺少 python3-venv/ensurepip，且本机无免密 sudo。
#          优先使用 python3 -m venv；若 ensurepip 不可用则回退到 pip 安装的 virtualenv。
if [ ! -d .venv ]; then
  echo "==> 创建虚拟环境 .venv"
  if "${PY}" -m venv .venv 2>/dev/null; then
    echo "    使用标准库 venv 创建成功"
  else
    echo "    标准库 venv 不可用（缺少 ensurepip），回退到 virtualenv"
    rm -rf .venv
    if ! "${PY}" -m virtualenv --version >/dev/null 2>&1; then
      "${PY}" -m pip install --user --upgrade virtualenv
    fi
    "${PY}" -m virtualenv .venv
  fi
else
  echo "==> 复用已存在的 .venv"
fi
# shellcheck disable=SC1091
source .venv/bin/activate
python -m pip install --upgrade pip

# 2. 先装 CPU 版 PyTorch（体积小、无需 CUDA；本 2D 环境 CPU 训练足够快）
#    注意：stable-baselines3 依赖 torch，若直接 pip install sb3 会拉取 CUDA 版 wheel。
echo "==> 安装 CPU 版 PyTorch"
pip install "torch==2.2.2" --index-url https://download.pytorch.org/whl/cpu

# 3. 安装其余依赖（锁定版本，保证可复现）
echo "==> 安装项目依赖"
pip install -r requirements.txt

# 4. 自检：导入关键库
echo "==> 依赖自检"
python - <<'PYCHK'
import numpy, gymnasium, stable_baselines3, torch, matplotlib
print("  numpy            ", numpy.__version__)
print("  gymnasium        ", gymnasium.__version__)
print("  stable_baselines3", stable_baselines3.__version__)
print("  torch            ", torch.__version__, "(cuda:", torch.cuda.is_available(), ")")
print("  matplotlib       ", matplotlib.__version__)
PYCHK

cat <<'DONE'

==============================================================
 环境安装完成！
 下一步：
   source .venv/bin/activate     # 激活环境
   python verify_env.py          # 环境自检（验收标准 2）
   python train_ppo.py --timesteps 500000    # 先小规模验证全链路
   python train_ppo.py --timesteps 2000000   # 出正式结果
   python evaluate.py            # 评估（100 个固定随机种子场景）
   python make_plots.py          # 画代表性轨迹图
==============================================================
DONE
