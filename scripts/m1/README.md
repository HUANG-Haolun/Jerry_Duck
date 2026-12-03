# M1_v2 与 VelStand_M1_v2 训练 / 蒸馏 / 保护图构建流水线

本目录整理了面向修改版 UBT-12HC 固件（`KP=4, FF=0, DB=0`）与低内阻 2S 锂电池的 **纯正 Microduck 奖励配方 `M1_v2`**、**KP=4 倒地自起专家 `GetUp`** 以及 **单模型合一 `VelStand_M1_v2`** 的完整脚本。

## 文件清单

| 脚本 | 作用 |
|---|---|
| `recipe_m1_clean.sh` | 从头训练 `M1` 基线的环境变量配方（纯 Microduck 奖励 + 2S 电源压降随机化 `JDUCK_SUPPLY_DR` + 母线内阻压降 `JDUCK_BUS_SAG` + 塑胶脚底打滑随机化） |
| `recipe_m1_v2.sh` / `target_limits_m1v2.json` | `M1_v2` 微调配方：将硬件限位与窄头颈范围（俯仰 `[-8°, +6°]`）直接写入 `target_limit_cost`，收紧 `JDUCK_LIN_STD=0.068` 消除 `±0.05 m/s` 小速后退死区，并强化横滚/俯仰冲击恢复 |
| `blend_swa.py` / `score_m1.py` | 沿训练轨迹做 SWA 权重平均（Model Soup），并综合 `eval_54`（平地 54 况）、地毯（36 况）、急停（48 况）与裸网体检排序选优 |
| `raw_sanity_audit.py` / `hard_raw_audit.py` | 检验导出 ONNX 在静止与大角度受扰（Pitch/Roll 偏斜 + 高陀螺角速度）下的裸输出头颈与腿部幅度 |
| `build_m1v2_protected.py` | 为 ONNX 计算图追加真机保护尾层：**矢状面抗积分饱和**（`hip_pitch/ankle ≤ 26°`、`knee ≤ 22°`，而侧向 `hip_roll/hip_yaw` 完全放开保证侧迈步救姿）+ **双向对称锁头**（俯仰 `[-7°, +4°]`、偏航/横滚 `[-5°, +5°]`）。对 `--mode velstand` 自动加倾角门控（`≤ 28°` 保护生效，`≥ 35°` 100% 放开不影响爬起） |
| `cem_k4.py` / `record_k4.py` / `dagger_getup_k4.py` / `pick_best_getup.py` | KP=4 固件下的倒地起身专家构建流水线：带噪多环境 CEM 搜趴/仰关键帧 → 录制成功轨迹 → DAgger 预训练 → `Mjlab-StandUp-Flat-JDuck` PPO 微调选优 |
| `distill_velstand_m1v2.py` | 在线 DAgger + 余弦退火精修：在 `Mjlab-VelStand-Flat-JDuck` 随机推倒与全躺姿出生环境里，将 `M1_v2` 走路教师 + `GetUp` 起身教师按 `PolicySwitch` 规则蒸馏进单个 61D→14D MLP |
| `play_velstand.sh` | 本机 MuJoCo 贴地碰撞场景交互试玩脚本（支持默认单模型、`--dual` 双模型切换、`--walk` 纯走路，按 `P` 键随机推倒测试爬起） |

## 常用命令

```bash
# 1. 本机交互试玩（MuJoCo 贴地碰撞场景，按 P 随机踹倒）
scripts/m1/play_velstand.sh          # 单模型合一 jduck_velstand_M1_v2_kp4.onnx
scripts/m1/play_velstand.sh --dual   # 双模型切换 jduck_M1_v2_kp4.onnx + jduck_M1_getup_kp4.onnx

# 2. 训练 M1_v2（在 third_party/microduck_rl 下）
source scripts/m1/recipe_m1_v2.sh
cd third_party/microduck_rl
uv run --frozen train Mjlab-Velocity-Flat-JDuck --env.scene.num-envs 4096 --agent.max_iterations 3000

# 3. 在线蒸馏单模型 VelStand_M1_v2
source scripts/m1/recipe_m1_v2.sh
python scripts/m1/distill_velstand_m1v2.py <walk.pt> <getup.pt> <velstand_out.pt> --rounds 10 --envs 2048

# 4. 生成真机抗饱和 + 双向锁头 ONNX
python scripts/m1/build_m1v2_protected.py raw_walk.onnx models/jduck_M1_v2_kp4.onnx --mode walk
python scripts/m1/build_m1v2_protected.py raw_velstand.onnx models/jduck_velstand_M1_v2_kp4.onnx --mode velstand
```
