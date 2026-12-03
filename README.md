# Jerry Duck（jduck）

一只 Microduck 风格的小型双足机器人，基于强化学习实现全向行走与倒地自起。整机总重 1.37 kg，搭载 14 个 UBT-12HC 总线舵机（双腿各 5 个、颈部+头部 4 个，嘴巴为被动关节），背负泰山派 RK3566 开发板、SPI ICM-42688P IMU 与 2S 高倍率锂电池。

整体链路：SolidWorks 模型 → URDF → MuJoCo 模型 → 在 [mjlab](https://github.com/mujocolab/mjlab)（MuJoCo Warp + PPO）训练 / DAgger 在线蒸馏 → 导出抗积分饱和 ONNX → 在泰山派 RK3566 上以 50 Hz 闭环运行策略驱动舵机。训练框架改自 Pollen Robotics 的 [microduck_rl](https://github.com/pollen-robotics/microduck_rl)。

> **最新状态（2026-12-03）**：**Sim2Real 真机全闭环已跑通验证！**
> - **主力走路模型 `models/jduck_M1_v2_kp4.onnx`**：基于纯正 Microduck 奖励配方 `M1_v2`（适配修改版固件 `KP=4, FF=0, DB=0` 与低内阻 2S 电池），集成矢状面抗积分饱和与双向对称锁头；真机实测零速静立纹丝不动，前进、后退、原地配平转弯、侧移与急停切换全程稳健零摔。
> - **单模型合一 `models/jduck_velstand_M1_v2_kp4.onnx`**：将 `M1_v2` 全向走路与 KP=4 起身专家 `jduck_M1_getup_kp4.onnx` 在线蒸馏进单个 61D→14D 网络，同时具备全向行走与趴/仰/侧躺全姿态自动爬起能力（同步支持双模型切换对照）。

## 目录结构

```
Jerry_Duck/
├── jduck_description/   机器人模型（ROS 2 包）：URDF、STL 网格、RViz 启动文件
├── jduck_mjcf/          MuJoCo 模型（walk / groundcontact / ball），由 build_mjcf.py 从 URDF 生成（勿手改 XML）
├── models/              真机与仿真直接可用的 ONNX 模型及选型测评文档（见 models/README.md）
├── jduck_tools/         真机端运行时：UBT-12HC 协议、标定、SPI 200Hz 窗口 IMU、50 Hz 控制主循环、仿真替身
├── duck_hw/             板端 C 硬件测试与工具：ADS1115 电池电压监测、ICM42688P SPI、GPIO、舵机测试与 MicroDuck 语音播放
├── firmware/
│   ├── ubt12hc_pd/      修改版舵机固件（线性 P 控制律 KP·|err|+FF、EEPROM 参数在线配置、通信超时保护）
│   └── stock/           原版舵机固件（仅作对照参考）
├── scripts/
│   ├── m1/              M1 / M1_v2 训练配方、SWA 融合、抗饱和 ONNX 包装、KP=4 起身与 VelStand 在线蒸馏流水线
│   ├── board/           泰山派板端一键启动脚本（含 ADS1115 2S 低压自检保护：自由遥控 / 单模型自起 / 双模型切换）
│   ├── getup/           早期 K=8 起身与蒸馏实验脚本
│   ├── longrun/         早期 O 系 / N 系批量训练与评测队列脚本
│   └── view_urdf.py     独立 PyBullet URDF 关节滑块查看器（无需 ROS）
├── ros2_ws/             colcon 工作区（src/ 下为指向顶层 ROS 包的软链接）
└── third_party/         git 子模块
    ├── microduck_rl/    mjlab PPO 训练与 ONNX 导出仓库（jduck 分支）
    └── microduck/       Pollen 原版 Rust 运行时参考
```

## 快速开始

```bash
git clone --recurse-submodules https://github.com/HUANG-Haolun/Jerry_Duck.git rl_control
cd rl_control/third_party/microduck_rl && git checkout jduck
```

训练与仿真环境使用 [uv](https://docs.astral.sh/uv/) 管理，需 CUDA GPU（已在 RTX 5090 验证）。国内网络建议通过阿里云镜像安装额外包：`uv pip install --index-url https://mirrors.aliyun.com/pypi/simple/ <包名>`。在 `third_party/microduck_rl/` 下执行命令时请始终加 `--frozen`，避免重新解析依赖。

### 1. 在本机 MuJoCo 里用键盘试玩（含推倒自起）

直接运行封装好的交互试玩脚本（使用贴地碰撞场景 `scene_groundcontact_view.xml`，终端窗口接收按键）：

```bash
scripts/m1/play_velstand.sh          # 默认：单模型合一 VelStand_M1_v2（会走 + 被踹倒自动爬起）
scripts/m1/play_velstand.sh --dual   # 对照：M1_v2 走路 + GetUp 起身专家（双模型切换）
scripts/m1/play_velstand.sh --walk   # 纯走路：M1_v2 主力模型
```

- 在终端按 **方向键** 控制前后走与左右横移，**A / E** 左转/右转，**空格** 停步，按 **P** 施加随机方向水平冲量把鸭子踹倒观察自动爬起。

### 2. 查看三维模型（PyBullet / MuJoCo / RViz）

```bash
python3 scripts/view_urdf.py jduck_description/urdf/jduck_description.urdf   # PyBullet，无需 ROS
cd third_party/microduck_rl && uv run --frozen python -m mujoco.viewer --mjcf ../../jduck_mjcf/scene_view.xml

# RViz（系统 ROS 2 Jazzy）
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch jduck_description display.launch.py
```

## 上真机（泰山派 RK3566）

真机端代码全部位于 `jduck_tools/` 与 `scripts/board/`，运行在机器人背部的 **泰山派 RK3566（Debian 12）** 上，无需 ROS 和 uv。完整硬件与排障说明见 [`jduck_tools/README.md`](jduck_tools/README.md)，模型选型见 [`models/README.md`](models/README.md)。

### 标准上机流程

1. **连接泰山派**：
   - **Wi-Fi 热点 SSH（推荐）**：连接手机/路由器同一热点后 `ssh root@172.20.10.2`；
   - **USB 转串口调试口**：`python3 -m serial.tools.miniterm /dev/ttyUSB0 1500000`（`Ctrl+]` 退出）。
2. **首次初始化环境（只做一次）**：
   ```bash
   cd /root/Jerry_Duck && jduck_tools/setup_board.sh
   ```
   自动创建 `/userdata/jduck-venv`（离线安装 `numpy` / `onnxruntime` / `pyserial` / `pyyaml`），编译 200 Hz 窗口平均 SPI IMU 动态库 `libjduck_icm.so` 并自检。
3. **确认舵机固件参数（做一次，写入 EEPROM）**：
   ```bash
   /userdata/jduck-venv/bin/python jduck_tools/servo_params.py --port /dev/ttyS3 --baud 230460 set --all --kp 4 --ff 0 --db 0 --save
   ```
4. **一键启动（自带 ADS1115 2S 电池低压自检与自动 `.npz` 日志记录）**：
   ```bash
   cd /root/Jerry_Duck
   scripts/board/jduck_m1_v2_free_walk.sh    # 推荐日常遥控：M1_v2 主力走路模型（倾角 >26° 安全卸力）
   scripts/board/jduck_m1_velstand.sh        # 单模型合一：走路 + 站立 + 摔倒全姿态自动爬起（倾角保护放开至 180°）
   scripts/board/jduck_m1_dual_switch.sh     # 双模型切换：M1_v2 + KP=4 GetUp 起身专家
   ```
   也可直接调用底层 `jduck_tools/run_robot.sh`（默认已指向 `jduck_M1_v2_kp4.onnx` 与 `imu_spi_m1.yaml`，加 `-- --dry-run` 可不上电只测传感器与推理）。

### 真机键盘遥控键位

| 按键 | 功能 | 说明 |
|---|---|---|
| **`↑` / `↓`**（或 **`W` / `S`**） | **前进 / 后退** | 首次按下直接跨过死区跳至 `±0.08 m/s`，连按提速至 `±0.11 m/s`；反向按回中 `0.00` |
| **`←` / `→`** | **原地左转 / 右转** | 首档 `±0.30 rad/s`，二档 `±0.42 rad/s`；纯原地转向时自动叠加 `--turn-vx-trim -0.032` 抵消头部前倾带来的前移 |
| **`A` / `D`** | **左横移 / 右横移** | `±0.05 m/s` 侧向平移 |
| **`空格 (Space)`** | **急停站定** | 目标速度立即清零，释放航向锁积分并以平滑斜率刹停回稳 |
| **`Ctrl + C`** | **安全退出** | 立即发送全关节卸力（Relax）指令并落盘 `.npz` 遥测日志（已移除 `Q` 键防误触摔机） |

## 训练与蒸馏（`M1_v2` & `VelStand_M1_v2`）

最新训练、SWA 融合、防饱和图包装与在线蒸馏脚本整理在 [`scripts/m1/`](scripts/m1/README.md)：

1. **纯正 Microduck 配方 `M1_v2`（`Mjlab-Velocity-Flat-JDuck`）**：
   - 摒弃复杂补丁惩罚，回归纯净 Microduck 核心奖励；
   - 引入 **2S 电池压降随机化**（`JDUCK_SUPPLY_DR=0.78,1.08`）与 **母线内阻压降**（`JDUCK_BUS_SAG=0.004,0.012`），覆盖满电 8.2 V 到中低电 7.3 V；
   - 将真机硬件限位与窄头颈范围（俯仰 `[-8°, +6°]`）直接写入 `JDUCK_TARGET_LIMITS`，收紧 `JDUCK_LIN_STD=0.068` 彻底消除 `±0.05 m/s` 小速后退死区；
   ```bash
   source scripts/m1/recipe_m1_v2.sh
   cd third_party/microduck_rl
   uv run --frozen train Mjlab-Velocity-Flat-JDuck --env.scene.num-envs 4096 --agent.max_iterations 3000
   ```
2. **单模型合一 `VelStand_M1_v2` 在线蒸馏（`Mjlab-VelStand-Flat-JDuck`）**：
   - 先由带噪多环境 CEM + DAgger + `Mjlab-StandUp-Flat-JDuck` PPO 练出 KP=4 全姿态起身专家 `models/jduck_M1_getup_kp4.onnx`（趴/仰/侧躺 100% 约 1 s 站起）；
   - 再用 `scripts/m1/distill_velstand_m1v2.py` 在随机推倒与全躺姿出生环境中，把 `M1_v2` 与 `GetUp` 在线 DAgger + 余弦退火蒸馏为单个 61D→14D 策略。
3. **真机抗积分饱和与双向锁头图包装（`scripts/m1/build_m1v2_protected.py`）**：
   - 在 `KP=4` 下 `|target - q| = 22.5°` 即达 `100% PWM` 物理满力矩，裸线性层在受扰外推时输出 `80°~97°` 只会让 `obs[34:48]`（`last_action`）严重积分饱和回摆并拉垮母线电压；
   - 图尾层对矢状面关节（`hip_pitch/ankle ≤ 26°`、`knee ≤ 22°`）做抗积分饱和限幅，同时**完全放开侧向 `hip_roll/hip_yaw`** 保证瞬间侧迈步救姿，并对头颈做双向对称限幅（`VelStand` 版带倾角门控：`≤ 28°` 保护生效、`≥ 35°` 100% 放开不影响爬起）。

### 单元测试与离线验证

```bash
# 真机工具链离线单测（协议、标定、CRLF 写回、HeadingHold 航向锁、方向键无缓冲解析）
env -u PYTHONPATH python3 -m pytest jduck_tools/test_tools.py -q

# 训练配置与环境全量单测
cd third_party/microduck_rl
env -u PYTHONPATH -u AMENT_PREFIX_PATH uv run --frozen pytest tests/ -q -p no:launch_testing
```

## 重要约定

- **修改 URDF 后必须重新生成 MJCF**：`cd third_party/microduck_rl && uv run --frozen python ../../jduck_mjcf/build_mjcf.py`。
- **jduck 的 URDF 采用 CRLF 换行**：Python 读写时请传 `newline=''`，避免整文件换行污染 diff。
- **61 维观测与 14 关节顺序**严格遵循 `third_party/microduck_rl/AGENTS.md`：左腿 5 → 颈头 4 → 右腿 5；观测为 48 维本体感知 + 13 维指令，归一化层已烘焙进 ONNX。
- **固件控制律与模型严格配对**：当前主力模型均针对修改版固件 **`KP=4, FF=0, DB=0`** 训练；切勿在未配对固件上运行。
- **2S 电池安全红线**：上机请确保空载电压 `≥ 7.45 V`（大动态自起建议 `≥ 7.6 V`），避免负载瞬态跌穿 `6.5 V` 欠压线。
