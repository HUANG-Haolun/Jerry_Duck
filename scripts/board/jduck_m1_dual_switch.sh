#!/usr/bin/env bash
# 真机启动：M1_v2 走路 + KP=4 GetUp 起身专家（双模型切换对照）
set -euo pipefail
BOARD_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$BOARD_DIR/../.." && pwd)"
cd "$REPO"
"$BOARD_DIR/jduck_bat_guard.sh" 7.45
LOG="/userdata/dual_m1v2_$(date +%m%d_%H%M%S).npz"
echo ">>> 启动 M1_v2 + GetUp 双模型切换（>45° 切起身，<12° 切回走路） | 日志: $LOG"
exec ./jduck_tools/run_robot.sh \
  -m models/jduck_M1_v2_kp4.onnx \
  --imu-config jduck_tools/imu_spi_m1.yaml \
  --vx 0.11 --vy 0.05 --wz 0.42 --turn-vx-trim -0.032 \
  --ramp 5 --blend 1.5 --tilt 180 --heading-hold \
  --log "$LOG" \
  -- --getup-policy models/jduck_M1_getup_kp4.onnx "$@"
