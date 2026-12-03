# jduck_tools — 真机端：舵机总线、标定、SPI 窗口 IMU 与 50 Hz 控制主循环

UBT-12HC 总线舵机与机器人本体的全部真机端代码，直接运行在泰山派 RK3566（Debian 12）上，不需要 ROS 或 uv 环境。`sim_robot.py`、`hw_chain_eval.py`、`fall_chain_eval.py` 等仿真评测工具使用 MuJoCo，在开发机 `third_party/microduck_rl` 下通过 `uv run --frozen` 调用。

## 在泰山派上运行（2026-12-03 标准方式）

### 1. 连接开发板
- **Wi-Fi 热点 SSH（推荐）**：泰山派连入热点后直接 `ssh root@172.20.10.2`（支持多终端同时看日志与遥控）。
- **USB 转串口调试口**：接调试串口，`python3 -m serial.tools.miniterm /dev/ttyUSB0 1500000`（`Ctrl+]` 退出）。注意：串口一次粘贴大量文本可能触发 Rockchip FIQ 调试器（`debug>`），输入 `console` 回车再按两次 `Ctrl+C` 即可恢复。

### 2. 初始化板端环境（首次或重装系统后执行一次）
```bash
cd /root/Jerry_Duck
jduck_tools/setup_board.sh
```
自动完成：
- 创建 `/userdata/jduck-venv` 并离线安装 `numpy`、`onnxruntime`、`pyserial`、`pyyaml`、`smbus2`；
- 编译 `jduck_tools/icm42688/` 生成 200 Hz 后台环形缓冲窗口平均 SPI 驱动库 `libjduck_icm.so`，并执行一次 IMU 读数自检。

### 3. 启动机器人
板端一键脚本（位于 `scripts/board/`，启动前自动通过 `duck_hw/ads1115_bat` 检查 2S 电池电压并自动保存 `.npz` 遥测日志）：
```bash
cd /root/Jerry_Duck
scripts/board/jduck_m1_v2_free_walk.sh    # 日常首选：M1_v2 主力走路模型（倾角 >26° 安全卸力）
scripts/board/jduck_m1_velstand.sh        # 单模型合一：走路 + 站立 + 摔倒自动爬起（--tilt 180）
scripts/board/jduck_m1_dual_switch.sh     # 双模型切换：M1_v2 + KP=4 GetUp 起身专家
```

或直接使用 `jduck_tools/run_robot.sh` 自定义参数：
```bash
jduck_tools/run_robot.sh                                      # 默认运行 jduck_M1_v2_kp4.onnx + imu_spi_m1.yaml
jduck_tools/run_robot.sh -m models/jduck_velstand_M1_v2_kp4.onnx --tilt 180 --heading-hold
jduck_tools/run_robot.sh --hold-home                          # 只缓启动到 HOME 并保持（检查零位与姿态）
jduck_tools/run_robot.sh --log /userdata/test.npz             # 录制每拍遥测数据供离线回放诊断
jduck_tools/run_robot.sh -- --dry-run                         # 只读传感器和跑策略，舵机不上电
jduck_tools/run_robot.sh -h                                   # 查看全部选项
```

### 4. 键盘遥控键位（无缓冲解析，防转义序列串键）

- **`↑` / `↓`**（或 **`W` / `S`**）：跨死区前进 / 后退（首按跳至 `±0.08 m/s`，再按 `±0.11 m/s`，反向按立即归零）
- **`←` / `→`**：原地左转 / 右转（首按 `±0.30 rad/s`，再按 `±0.42 rad/s`；纯原地转弯时自动叠加 `--turn-vx-trim -0.032` 配平防前移，边走边转不触发）
- **`A` / `D`**：左横移 / 右横移（`±0.05 m/s`）
- **`空格 (Space)`**：全向速度清零急停（同时瞬时释放 `HeadingHold` 航向积分）
- **`Ctrl + C`**：安全退出并对全部 14 个舵机发送卸力指令

## 硬件接口与配置说明

- **舵机总线**：`/dev/ttyS3`，`230460` 8N1 半双工硬件自动收发；当前主力固件为 `firmware/ubt12hc_pd/`，运行参数 `KP=4, FF=0, DB=0`（用 `servo_params.py` 读写并存入 EEPROM）。
- **SPI IMU（ICM-42688P）**：`/dev/spidev3.0`，由 `icm42688/spi_adapter.c` 以 200 Hz 采样并在每个 50 Hz 控制拍内做窗口平均输出（消除高频步态冲击混叠），姿态互补滤波对 `>2g` 落地冲击尖峰自动降权抑制。
  - `imu_spi_m1.yaml`：`pitch_offset_deg: -1.8`，补偿 PCB 安装前倾，供 `M1` / `M1_v2` / `VelStand_M1_v2` 使用；
  - `imu_spi.yaml`：`pitch_offset_deg: 0.0`，供旧 N 系 / `--hold-home` 原始倾角对照使用。
- **电池监测**：ADS1115（I2C-2 `0x48`），`duck_hw/ads1115_bat --trace` 输出单调时钟 CSV 电压流。

## 目录文件清单

| 文件 | 作用 |
|---|---|
| `servo_bus.py` | UBT-12HC 协议编解码、单线回显过滤与半双工总线驱动（含瞬态超时重试） |
| `servo_params.py` | 在线读写修改版固件的 `KP / FF / DB / timeout` 并保存至 EEPROM |
| `calibration.py` / `calibrate.py` | ADC ↔ URDF 弧度换算、`calibration.yaml` 读写、写回 URDF（保留 CRLF）及交互标定 CLI |
| `servo_map.yaml` / `calibration.yaml` | 14 个关节到舵机 ID 的映射与实测零位/限位标定表（踝关节零位已精调配平） |
| `imu_spi_board.py` / `imu_spi_m1.yaml` / `imu_spi.yaml` / `icm42688/` | 泰山派 ICM-42688P SPI 200Hz 窗口平均驱动与轴向/俯仰配平配置 |
| `imu_lsm6dsv16x.py` / `imu.yaml` | LSM6DSV16X I2C 驱动及共用姿态重力互补滤波器（含 `>2g` 落地冲击门控） |
| `jduck_run.py` | **50 Hz 真机控制主程序**：缓启动至 HOME、策略渐入、无缓冲方向键遥控、`HeadingHold` 前后走航向锁、`--turn-vx-trim` 原地转向配平、`PolicySwitch` 摔倒起身切换、倾斜卸力与全量 `.npz` 遥测记录 |
| `run_robot.sh` / `setup_board.sh` | 板端通用启动入口与一次性离线环境构建脚本 |
| `sim_robot.py` / `hw_chain_eval.py` / `fall_chain_eval.py` | MuJoCo 1 kHz 舵机总线+IMU 仿真替身、真机控制链路行走评测与倒地爬起/抗推评测 |
| `real_calib.py` / `calib_stand_eval.py` / `stop_replay.py` | 基于真机 `.npz` 日志拟合舵机物理参数、多力矩校准仿真门槛测试与停步日志回放诊断 |
| `test_tools.py` | 离线单元测试（无需硬件）：`env -u PYTHONPATH python3 -m pytest jduck_tools/test_tools.py -q` |

## 关节标定公式与重标流程

```
q(rad, URDF) = sign × (adc − adc_zero) × k
```
**注意：任何拆装过舵盘的关节都必须重新标定零位与限位！**

```bash
python3 jduck_tools/calibrate.py --port /dev/ttyS3 --baud 230460 scan            # 1. 扫描确认 14 个舵机在线
python3 jduck_tools/calibrate.py --port /dev/ttyS3 --baud 230460 monitor         # 2. 卸力手掰核对 ID 与方向
python3 jduck_tools/calibrate.py --port /dev/ttyS3 --baud 230460 joint left_knee # 3. 标定单个或全部关节
python3 jduck_tools/calibrate.py report                                          # 4. 检查盲区与 50/950 边界余量
python3 jduck_tools/calibrate.py --port /dev/ttyS3 --baud 230460 verify left_knee # 5. 吊起单关节微动验证正方向
python3 jduck_tools/calibrate.py apply                                           # 6. 写回 URDF（自动备份 .precal.bak）
cd third_party/microduck_rl && uv run --frozen python ../../jduck_mjcf/build_mjcf.py
```
