# 模型与固件选型指南

每个 ONNX 模型都必须配**对应的舵机固件与参数**运行，配错控制律会立即振荡或摔倒。HOME 站姿与动作缩放已烘焙在各 ONNX 的 metadata 中，`jduck_run.py` 启动时会自动读取。

## 当前主力推荐模型（2026-12-03，修改版固件 `KP=4, FF=0, DB=0`）

| 模型文件 | 类型 | 舵机参数 & IMU 配置 | 适用场景与特点 |
|---|---|---|---|
| **`jduck_M1_v2_kp4.onnx`** | **主力全向走路（首选）** | `KP=4 FF=0 DB=0` + `imu_spi_m1.yaml` | **2026-12-03 真机实测主力**：纯正 Microduck 配方 `M1_v2` + 矢状面抗积分饱和 + 双向对称锁头。零速静立不退不抖，前进、小速后退（`6/6`）、左右原地转弯（`24/24`）、侧移与急停切换全通 |
| **`jduck_velstand_M1_v2_kp4.onnx`** | **单模型合一（走+站+自起）** | `KP=4 FF=0 DB=0` + `imu_spi_m1.yaml` + `--tilt 180` | **单网络全能版**：将 `M1_v2` 与 KP=4 起身专家在线蒸馏进单个 61D→14D MLP；直立时受抗饱和与双向锁头保护，倾角 `≥ 35°` 自动全放开，趴/仰/侧躺 `18/18` 自动爬起后无缝继续走 |
| **`jduck_M1_getup_kp4.onnx`** | **KP=4 专用起身专家** | `KP=4 FF=0 DB=0`（配 `--getup-policy`） | 专职倒地爬起（趴/仰/侧躺 100% 约 1.0 s 站起），可与 `jduck_M1_v2_kp4.onnx` 组成双模型状态机切换 |
| `jduck_M1_headlock_kp4.onnx` | 初代 M1 走路基线 | `KP=4 FF=0 DB=0` + `imu_spi_m1.yaml` | 初代纯 Microduck 配方 + 双向锁头（真机 800/800 步零摔基线；小速后退与转向已被 `M1_v2` 全面超越） |

### 历史里程碑与特定固件模型（归档参考）

| 模型文件 | 舵机固件 | 舵机参数 | 说明 |
|---|---|---|---|
| `jduck_N9d_kp4.onnx` | 修改版 | `KP=4 FF=0 DB=0`，`--stand-hold --stand-ankle-deg 3` | 2026-11-19 N 系滑地偏航强化版（需配 `imu_spi.yaml` 与 `--stand-hold`） |
| `jduck_N8s20c_kp4.onnx` / `N8r4c` | 修改版 | `KP=4 FF=0 DB=0`，`--stand-hold --stand-ankle-deg 3` | N9d 之前的 KP=4 校准仿真候选 |
| `jduck_N3k4a` / `N5k4a` / `N6home3k4a` | 修改版 | `KP=4 FF=0 DB=0` | 早期 5.5 rad/s 空载假设下的 KP=4 试验模型 |
| `jduck_N1_k8_calm0.3_caps5.onnx` | 修改版 | `KP=8 FF=0 DB=0` | 早期 K=8 走路模型（后退会自转） |
| `jduck_velstand_d1.onnx` / `getup_jsu14` / `kick_right_k8` | 修改版 | `KP=8 FF=0 DB=0` | 早期 K=8 单模型自起、起身专家与右脚踢球模型 |
| `jduck_O21b_orig.onnx` / `O23a_orig.onnx` | **原版固件** | 无需设置，加 `--stand-hold --wz-scale 0.8` | 无法刷修改版固件时的原版固件最佳模型 |
| `jduck_O18a` / `O15b` / `O8d` / `O1_orig_full` | **原版固件** | 无需设置 | 早期原版固件迭代归档 |

---

## 2026-12-03 主力体系详解：`M1_v2` 与 `VelStand_M1_v2`

### 1. 真机一键启动命令

在泰山派 `/root/Jerry_Duck` 下可直接运行带电池电压保护的启动脚本：

```bash
# 方案 A（日常遥控首选）：M1_v2 纯走路主力模型（倾角 >26° 安全卸力）
scripts/board/jduck_m1_v2_free_walk.sh

# 方案 B（单模型合一自起）：VelStand_M1_v2 单个 ONNX 同时负责走路 + 站立 + 摔倒爬起
scripts/board/jduck_m1_velstand.sh

# 方案 C（双模型状态机切换）：M1_v2 走路 + jduck_M1_getup_kp4.onnx 摔倒接管起身
scripts/board/jduck_m1_dual_switch.sh
```

**单模型（方案 B）与双模型切换（方案 C）怎么选？**
- **双模型切换（`M1_v2 + GetUp`）**：直立行走 100% 运行原汁原味的 `M1_v2`，仅当倾角 `> 45°` 确认摔倒后才由 `PolicySwitch` 切给 `GetUp`，站起回正 `< 12°` 稳定 `0.6 s` 后切回 `M1_v2`——走路手感零折损；
- **单模型合一（`VelStand_M1_v2`）**：单个 61D→14D 网络端到端覆盖“直立—受推大倾角踉跄—倒地爬起—继续行走”全状态空间，没有硬切换死区，在 `25°~45°` 半倒临界态也能连续发力自救。

### 2. 全套校准仿真与抗扰指标对比

在真机控制链路校准仿真（`KP=4, FF=0, DB=0`，含 2S 压降、母线内阻、塑胶脚打滑与延迟）下的定量成绩：

| 评测维度 | 初代 `M1` | **`jduck_M1_v2_kp4.onnx`** | **`jduck_velstand_M1_v2_kp4.onnx`** |
|---|---|---|---|
| **综合总分（Composite）** | `238.1` | **`272.8`** | **`271.2`** |
| **`eval_54`（9 指令 × 3 力矩 × 2 摩擦）** | `38 / 54` | **`44 / 54`** | **`43 / 54`** |
| **小速后退 `-0.05 m/s`** | `0 / 6`（死区不动） | **`6 / 6`（全满）** | **`6 / 6`（全满）** |
| **左右原地转 + 左右弧线走** | `18 / 24` | **`24 / 24`（全满）** | **`24 / 24`（全满）** |
| **前进 15 s 航向偏角** | `5.2°` | **`1.8°`** | **`5.8°`** |
| **高摩擦地毯（Carpet 36 况）** | `36 / 36` | **`36 / 36`** | **`36 / 36`** |
| **全向急停（Abrupt Stop 48 况）** | `48 / 48` | **`48 / 48`** | **`48 / 48`** |
| **趴 / 仰 / 侧躺倒地爬起（各 6 况）** | —（纯走路） | —（可配 `GetUp` 达 `18/18`） | **`6/6`、`6/6`、`6/6`（100%）** |
| **中低电 `1.08 N·m` 30s 连续猛踹恢复** | — | — | **摔倒 21 次自起 `21 / 21` 次** |

### 3. 真机实测解决的四项关键物理问题

1. **IMU 物理安装倾角配平（`jduck_tools/imu_spi_m1.yaml`）**：
   ICM-42688P PCB 相对躯干存在约 `2.4°` 前倾偏置，导致纯正 Microduck 模型在零速时误判前倾而不断后退半步；通过 `imu_spi_m1.yaml` 配置 `pitch_offset_deg: -1.8`，真机零速静立 `Pitch = +0.2°` 纹丝不动，无需 `--stand-hold` 硬切 HOME。
2. **矢状面抗积分饱和 + 放开侧向救姿（`scripts/m1/build_m1v2_protected.py`）**：
   在 `KP=4` 固件下 `|target - q| = 22.5°` 即达 `100% PWM` 满力矩；裸线性输出层在停步受扰时外推到 `88°~97°` 不会增加实际恢复力矩，反而使下一拍 `obs[34:48]`（`last_action`）严重积分饱和引发剧烈反向回摆并将 2S 电压拉跌至 `6.67 V`。保护图对矢状面 `hip_pitch/ankle ≤ 26°`、`knee ≤ 22°` 限幅，同时保留 `hip_roll/hip_yaw` 完全自由侧迈步，并对头颈做双向对称限幅（俯仰 `[-7°, +4°]`、偏航/横滚 `[-5°, +5°]`）。
3. **停步瞬间航向锁释放（`HeadingHold`）**：
   按空格急停时 `HeadingHold` 立即清零累积航向误差，刹车斜率提至 `stop_slew = (0.32, 0.25, 1.2)`，消除停步减速中途插入侧拧指令导致的侧摔。
4. **原地转弯防前移三件套（`--turn-vx-trim -0.032` + `--limit-margin-deg 2.5`）**：
   真机大头质心偏前，纯原地踏步转向时会带出前移分量，且 `hip_yaw` 外旋易撞上旧版 `5°` 软件余量；`jduck_run.py` 在纯原地转向（`goal_vx == 0` 且 `|wz| > 0.05`）时自动叠加 `-0.032 m/s` 微退配平（不影响边走边转），配合 `2.5°` 限位余量释放髋偏航行程，实现干净原地转向。

### 4. 模型文件 SHA-256 校验（前 16 位）

| 文件 | sha256 前 16 位 |
|---|---|
| `jduck_M1_v2_kp4.onnx` | `9805897c8ca916e6` |
| `jduck_velstand_M1_v2_kp4.onnx` | `cb7f15608e064c7b` |
| `jduck_M1_getup_kp4.onnx` | `e5e5c81c5ef2122b` |
| `jduck_M1_headlock_kp4.onnx` | `9f76717c48e21d4a` |
| `jduck_N9d_kp4.onnx` | `85e3de08b145d45e` |
| `jduck_N8s20c_kp4.onnx` | `77b3886e9e2cc3bb` |
| `jduck_N8r4c_kp4.onnx` | `9c1342dd209235bd` |
| `jduck_N6home3k4a_kp4.onnx` | `b8953cc8cae298f4` |
| `jduck_N5k4a_kp4.onnx` | `f0816397a97065f9` |
| `jduck_N3k4a_kp4.onnx` | `1a0035bc5602748c` |
| `jduck_N1_k8_calm0.3_caps5.onnx` | `819f5c276344e9ec` |
| `jduck_O21b_orig.onnx` | `3ad5a7c0b9a99c58` |
| `jduck_O8d_orig.onnx` | `9e79d28fe0273813` |
| `jduck_O1_orig_full.onnx` | `7420dbe752b462ee` |

---

## 历史模型评测记录归档（KP=4 N9d / K=8 VelStand / Kick / 原版固件 O21b）

### KP=4 固件早期推荐：`jduck_N9d_kp4.onnx`（2026-11-19）

```bash
cd /root/Jerry_Duck && jduck_tools/run_robot.sh -m models/jduck_N9d_kp4.onnx --imu-config jduck_tools/imu_spi.yaml --stand-hold --stand-ankle-deg 3
```
针对塑胶脚底打滑（`JDUCK_FOOT_MU=0.3,1.0`）与随机偏航冲击（`JDUCK_YAW_KICK=1.0`）训练；需开启 `--stand-hold --stand-ankle-deg 3` 保持零速站姿。

### 原版固件推荐：`jduck_O21b_orig.onnx`（2026-11-12）

```bash
cd /root/Jerry_Duck && jduck_tools/run_robot.sh -m models/jduck_O21b_orig.onnx --imu-config jduck_tools/imu_spi.yaml --stand-hold --wz-scale 0.8
```
适用于无法刷写修改版固件的原始舵机（`pwm = clamp(|err|, 48, 255)`，死区 2）；零速由 `--stand-hold` 接管回 HOME 消除死区极限环抖动。

### 右脚踢球仿真演示：`jduck_kick_right_k8.onnx`

```bash
cd third_party/microduck_rl
uv run --frozen scripts/infer_policy.py --robot jduck --walking ../../models/jduck_velstand_d1.onnx \
    --kick-right ../../models/jduck_kick_right_k8.onnx --jduck-fw 8,0,0
```
终端按 **L** 在右脚前生成 `70 mm / 15 g` 小球并完成射门，3 秒后自动切回行走策略。
