#!/usr/bin/env bash
# Onero H1 环境激活脚本（由一键部署生成，不要直接执行，请用 source）
#
# 用法：source ~/h1_env.sh
# 数据集默认路径：@DATASETS@
# 如需修改，source 之后再执行：export HF_LEROBOT_HOME=/your/path

if [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
fi

# 显式加载 Zenoh RMW 环境：非交互 shell 中 ~/.bashrc 会提前 return，
# 不能只依赖其中的 Zenoh 配置，否则 LeRobot 会退回默认 RMW，和主臂节点互相发现不到。
if [ -f /etc/zenoh/ros.env ]; then
    set -a
    source /etc/zenoh/ros.env
    set +a
    export RMW_IMPLEMENTATION ROS_DOMAIN_ID ZENOH_SESSION_CONFIG_URI
    unset CYCLONEDDS_URI ZENOH_CONFIG_OVERRIDE
fi

# 先加载 ~/.bashrc（它会重设 PS1）；H1_ENV_LOADED 防止用户把它写进 bashrc 后递归
if [ -z "${H1_ENV_LOADED:-}" ] && [ -f "$HOME/.bashrc" ]; then
    H1_ENV_LOADED=1 source "$HOME/.bashrc"
fi

source "@VENV@/bin/activate"

export HF_LEROBOT_HOME="${HF_LEROBOT_HOME:-@DATASETS@}"

# 离线推理：禁止 Hugging Face / Transformers 联网下载（本地缓存由部署脚本安装）。
# 缓存路径固定为 ~/.cache/huggingface，与部署脚本解压位置保持一致。
# 如需联网下载模型或数据集，可在激活前覆盖：HF_HUB_OFFLINE=0 source ~/h1_env.sh
export HF_HOME="$HOME/.cache/huggingface"
export HF_HUB_CACHE="$HOME/.cache/huggingface/hub"
export HF_HUB_OFFLINE="${HF_HUB_OFFLINE:-1}"
export TRANSFORMERS_OFFLINE="${TRANSFORMERS_OFFLINE:-1}"

# 新版主臂程序需要 rtprio>=90（SCHED_RR/75、SCHED_FIFO/90）。
_h1_rtprio="$(ulimit -r 2>/dev/null || echo 0)"
if [ "${_h1_rtprio:-0}" -lt 90 ] 2>/dev/null; then
    echo "[WARN] 当前会话实时调度优先级限制 ulimit -r=${_h1_rtprio:-0} < 90，主臂程序可能无法启动；请重新登录，或执行：sudo prlimit --pid \$\$ --rtprio=95:95" >&2
fi
unset _h1_rtprio
