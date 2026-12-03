# M1_v2: Pure Microduck core rewards + hardware limit awareness + native head calm + crisp -0.05 backward/turning
M1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$M1_DIR/recipe_m1_clean.sh"

# 1. Cover 7.3V mid/low battery through 8.2V high battery + strong pitch/roll kicks
export JDUCK_SUPPLY_DR=0.78,1.08 JDUCK_BUS_SAG=0.004,0.012
export JDUCK_YAW_KICK=1.2 JDUCK_PITCH_KICK=0.65 JDUCK_ROLL_KICK=0.60
export JDUCK_ENC_BIAS=0.035

# 2. Real hardware joint limits + tight [-8 deg, +6 deg] head/neck bounds in target_limit_cost
export JDUCK_TARGET_LIMITS="$(cat "$M1_DIR/target_limits_m1v2.json")"
export JDUCK_LIMIT_COST=30 JDUCK_TRACKING_COST=2.5

# 3. Native two-sided head/neck calm
export JDUCK_HEAD_CAPS=0.08,0.08,0.10,0.08
export JDUCK_HEAD_TRACKING_COST=8 JDUCK_NECK_VEL_W=0.12 JDUCK_ANG_MOM_W=0.06

# 4. Crisp omnidirectional velocity & heading (tighter lin_std=0.068 eliminates the +/-0.05 deadband)
export JDUCK_CMD=0.15,0.08,0.40 JDUCK_CMD_CURR=0
export JDUCK_LIN_STD=0.068 JDUCK_ANG_STD=0.12
export JDUCK_LIN_REL_W=2.8 JDUCK_YAW_REL_W=2.2 JDUCK_HEADING_W=2.5
export JDUCK_WALK_STOP=0.65 JDUCK_KEYBOARD_MIX=1 JDUCK_SHORT_PULSE=0.22 JDUCK_ABRUPT_FRACTION=0.28 JDUCK_AXIS_FRACTION=0.34
