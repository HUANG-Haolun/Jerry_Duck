#!/usr/bin/env bash
# 真机启动：M1_v2 主力键盘自由遥控（静立 + 前后走 + 原地配平转弯 + 横移 + 航向锁）
set -euo pipefail
BOARD_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$BOARD_DIR/../.." && pwd)"
cd "$REPO"
"$BOARD_DIR/jduck_bat_guard.sh" 7.35
LOG="/userdata/m1v2_free_$(date +%m%d_%H%M%S).npz"
echo ">>> 启动 M1_v2 键盘自由遥控 | 日志: $LOG"
exec ./jduck_tools/run_robot.sh \
  -m models/jduck_M1_v2_kp4.onnx \
  --imu-config jduck_tools/imu_spi_m1.yaml \
  --vx 0.11 --vy 0.05 --wz 0.42 --turn-vx-trim -0.032 \
  --ramp 5 --blend 1.5 --tilt 26 --heading-hold \
  --log "$LOG" "$@"
