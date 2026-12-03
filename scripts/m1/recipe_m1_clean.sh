# M1 Clean: 100% pure Microduck reward set from scratch (adapted for low-IR 2S battery, KP=4 firmware)
M1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$M1_DIR/../.." && pwd)"
train_src="$REPO_ROOT/third_party/microduck_rl"
venv="${JDUCK_RL_VENV:-$train_src/.venv}"
export PATH="$venv/bin:$HOME/.local/bin:$PATH"
export PYTHONPATH="$train_src/src" JDUCK_MJCF_DIR="$REPO_ROOT/jduck_mjcf" WANDB_MODE=offline
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MICRODUCK_WARM_START=0

# 1. Real UBT-12HC KP=4 law + low-IR high-discharge 2S battery + step-test calibrated friction
export JDUCK_FW=4,0,0 JDUCK_TORQUE=1.4 JDUCK_TORQUE_DR=0.85,1.20 JDUCK_NOLOAD=6.5 JDUCK_ACT_DELAY=1,3
export JDUCK_KP_DR=0.85,1.15 JDUCK_SUPPLY_DR=0.88,1.08 JDUCK_BUS_SAG=0.002,0.006
export JDUCK_FRICTION=0.005 JDUCK_FRICTION_DR=0,2

# 2. Sensor quantization, 20ms lag, mild calibration offset & plastic-foot slip DR
export JDUCK_OBS_ADC=1 JDUCK_OBS_LAG=1 JDUCK_HOME=old
export JDUCK_ACTUATOR_BIAS=1 JDUCK_ENC_BIAS=0.025 JDUCK_GYRO_NOISE=0.15
export JDUCK_FOOT_MU=0.32,1.0 JDUCK_YAW_KICK=1.0

# 3. Pure Microduck rewards + tame head range (±14 deg) + zero-cmd quietness
export JDUCK_HEAD_CAPS=0.25,0.25,0.35,0.16
export JDUCK_ANG_EMA=0.5 JDUCK_CLEARANCE_H=0.024
export JDUCK_STAND=v2 JDUCK_STAND_QUIET=4 JDUCK_STAND_QUIET_S2=1
export JDUCK_SYMMETRY=0.5
export JDUCK_CAPS_S=18 JDUCK_CAPS_T=1.0 JDUCK_CAPS_WALK=0 JDUCK_CAPS_CALM=0.30 JDUCK_CAPS_START=800

# 4. Proven 3-stage command curriculum (wide std until iter 1500 to bootstrap strong gait, final stage at iter 2500)
export JDUCK_CMD=0.15,0.08,0.40 JDUCK_LIN_STD=0.06 JDUCK_ANG_STD=0.12
export JDUCK_CMD_CURR=1500 JDUCK_CMD_STAGED=1
