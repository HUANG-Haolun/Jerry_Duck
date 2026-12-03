#!/usr/bin/env bash
# 本机 MuJoCo 键盘试玩 M1_v2 / VelStand_M1_v2（贴地碰撞场景，按 P 键随机方向推倒测试自起！）
# 用法：
#   scripts/m1/play_velstand.sh          # 单模型合一版 models/jduck_velstand_M1_v2_kp4.onnx
#   scripts/m1/play_velstand.sh --dual   # 双模型切换版 models/jduck_M1_v2_kp4.onnx + models/jduck_M1_getup_kp4.onnx
#   scripts/m1/play_velstand.sh --walk   # 纯走路版 models/jduck_M1_v2_kp4.onnx
set -euo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
cd "$REPO/third_party/microduck_rl"
PY="${JDUCK_RL_VENV:-$REPO/third_party/microduck_rl/.venv}/bin/python"

case "${1:-}" in
  --dual)
    shift
    exec env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
      "$PY" scripts/infer_policy.py \
      --robot jduck \
      --walking "$REPO/models/jduck_M1_v2_kp4.onnx" \
      --standing "$REPO/models/jduck_M1_getup_kp4.onnx" \
      --scene "$REPO/jduck_mjcf/scene_groundcontact_view.xml" \
      --jduck-fw 4,0,0 --jduck-torque 1.4 --jduck-noload 6.5 \
      --jduck-keys 0.11,0.06,0.35 --jduck-reverse 0.11 "$@"
    ;;
  --walk)
    shift
    exec env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
      "$PY" scripts/infer_policy.py \
      --robot jduck \
      --walking "$REPO/models/jduck_M1_v2_kp4.onnx" \
      --scene "$REPO/jduck_mjcf/scene_groundcontact_view.xml" \
      --jduck-fw 4,0,0 --jduck-torque 1.4 --jduck-noload 6.5 \
      --jduck-keys 0.11,0.06,0.35 --jduck-reverse 0.11 "$@"
    ;;
  *)
    exec env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
      "$PY" scripts/infer_policy.py \
      --robot jduck \
      --walking "$REPO/models/jduck_velstand_M1_v2_kp4.onnx" \
      --scene "$REPO/jduck_mjcf/scene_groundcontact_view.xml" \
      --jduck-fw 4,0,0 --jduck-torque 1.4 --jduck-noload 6.5 \
      --jduck-keys 0.11,0.06,0.35 --jduck-reverse 0.11 "$@"
    ;;
esac
