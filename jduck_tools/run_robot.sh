#!/usr/bin/env bash
# jduck 真机启动脚本（在泰山派 RK3566 上运行）。
#
#   jduck_tools/run_robot.sh                                      # 默认：M1_v2 主力走路模型（KP=4 固件 + imu_spi_m1.yaml）
#   jduck_tools/run_robot.sh -m models/jduck_velstand_M1_v2_kp4.onnx --tilt 180   # 单模型合一（走路+站立+摔倒自起）
#   jduck_tools/run_robot.sh -m models/jduck_M1_v2_kp4.onnx -- --getup-policy models/jduck_M1_getup_kp4.onnx   # 双模型切换
#   jduck_tools/run_robot.sh --hold-home                          # 只移到 HOME 并保持（不跑策略）
#   jduck_tools/run_robot.sh --log /userdata/run.npz              # 录每一拍遥测数据
#   jduck_tools/run_robot.sh -- --dry-run                         # `--` 之后的参数原样传给 jduck_run.py
#
# 选项：
#   -m, --model PATH       策略 ONNX（默认 models/jduck_M1_v2_kp4.onnx；舵机需 KP=4 FF=0 DB=0）
#   --imu-config PATH      IMU 配置文件（默认 jduck_tools/imu_spi_m1.yaml；旧 N 系用 jduck_tools/imu_spi.yaml）
#   --vx/--vy/--wz V       按键速度上限（默认 0.11 / 0.05 / 0.42）
#   --tilt DEG             倾斜超过就卸力（默认 25；跑 VelStand 自起模型时请设 --tilt 180）
#   --ramp S               上电后移到 HOME 用几秒（默认 6）
#   --blend S              策略输出渐入秒数（默认 1.5）
#   --heading-hold         开启直线前后走陀螺仪航向锁定
#   --turn-vx-trim V       纯原地转弯前移配平（默认 -0.032 m/s）
#   --hold-home            只保持 HOME，不执行策略
#   --log PATH             录数据到 .npz
#   --stand-hold           零指令时不跑策略、保持 HOME（旧 N9d/O21b 用；M1_v2 原生静立不需要）
#   --stand-ankle-deg DEG  零速 HOME 的左右踝镜像偏移（配合 --stand-hold 或 --hold-home）
#   --wz-scale X           发给策略的转向缩放
#   -y, --yes              跳过上电确认提示
#
# 键盘遥控：
#   ↑ / ↓（或 W / S）：跨死区前进 / 后退（±0.08 -> ±0.11 m/s）
#   ← / →           ：原地左转 / 右转（±0.30 -> ±0.42 rad/s，纯转弯自动配平防前移）
#   A / D           ：左横移 / 右横移
#   空格 (Space)    ：全清零急停站定
#   Ctrl + C        ：安全卸力退出
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
cd "$REPO"

MODEL=models/jduck_M1_v2_kp4.onnx
IMU_CFG=jduck_tools/imu_spi_m1.yaml
VX=0.11; VY=0.05; WZ=0.42; TILT=25; RAMP=6; BLEND=1.5; TURN_TRIM=-0.032
EXTRA=(--limit-margin-deg 2.5)
while [ $# -gt 0 ]; do
  case "$1" in
    -m|--model) MODEL=$2; shift 2 ;;
    --imu-config) IMU_CFG=$2; shift 2 ;;
    --vx) VX=$2; shift 2 ;;
    --vy) VY=$2; shift 2 ;;
    --wz) WZ=$2; shift 2 ;;
    --tilt) TILT=$2; shift 2 ;;
    --ramp) RAMP=$2; shift 2 ;;
    --blend) BLEND=$2; shift 2 ;;
    --turn-vx-trim) TURN_TRIM=$2; shift 2 ;;
    --heading-hold) EXTRA+=(--heading-hold); shift ;;
    --hold-home) EXTRA+=(--hold-home); shift ;;
    --stand-hold) EXTRA+=(--stand-hold); shift ;;
    --stand-ankle-deg) EXTRA+=(--stand-ankle-deg "$2"); shift 2 ;;
    --wz-scale) EXTRA+=(--wz-scale "$2"); shift 2 ;;
    --log) EXTRA+=(--log "$2"); shift 2 ;;
    -y|--yes) EXTRA+=(--yes); shift ;;
    -h|--help) sed -n 2,32p "$0"; exit 0 ;;
    --) shift; EXTRA+=("$@"); break ;;
    *) echo "不认识的参数：$1（-h 看用法）" >&2; exit 1 ;;
  esac
done

PY=""
for v in "${JDUCK_VENV:-/userdata/jduck-venv}" /userdata/jduck-runtime/a8df940/venv; do
  if [ -x "$v/bin/python" ]; then PY="$v/bin/python"; break; fi
done
[ -n "$PY" ] || { echo "找不到 Python 环境：先运行 jduck_tools/setup_board.sh" >&2; exit 1; }
[ -f jduck_tools/libjduck_icm.so ] || { echo "缺 jduck_tools/libjduck_icm.so：先运行 jduck_tools/setup_board.sh" >&2; exit 1; }
[ -f "$MODEL" ] || { echo "找不到模型 $MODEL" >&2; exit 1; }

echo "模型 $MODEL | IMU $IMU_CFG | vx $VX vy $VY wz $WZ | 倾斜保护 ${TILT}° | Python $PY"
OPENBLAS_NUM_THREADS=1 exec "$PY" -u jduck_tools/jduck_run.py \
  --port /dev/ttyS3 --baud 230460 \
  --imu-config "$IMU_CFG" \
  --policy "$MODEL" \
  --ramp-s "$RAMP" --policy-blend-s "$BLEND" \
  --max-vx "$VX" --max-vy "$VY" --max-wz "$WZ" \
  --turn-vx-trim "$TURN_TRIM" \
  --head-rate-div 2 --max-tilt "$TILT" \
  "${EXTRA[@]}"
