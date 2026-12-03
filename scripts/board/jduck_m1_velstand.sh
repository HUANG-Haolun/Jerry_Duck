#!/usr/bin/env bash
# 真机启动：VelStand_M1_v2 单模型合一（走路 + 站立 + 摔倒全姿态自动爬起）
set -euo pipefail
BOARD_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$BOARD_DIR/../.." && pwd)"
cd "$REPO"
"$BOARD_DIR/jduck_bat_guard.sh" 7.45
LOG="/userdata/velstand_m1v2_$(date +%m%d_%H%M%S).npz"
echo ">>> 启动 VelStand_M1_v2 单模型合一（摔倒自动爬起） | 日志: $LOG"
exec ./jduck_tools/run_robot.sh \
  -m models/jduck_velstand_M1_v2_kp4.onnx \
  --imu-config jduck_tools/imu_spi_m1.yaml \
  --vx 0.11 --vy 0.05 --wz 0.42 --turn-vx-trim -0.032 \
  --ramp 5 --blend 1.5 --tilt 180 --heading-hold \
  --log "$LOG" "$@"
