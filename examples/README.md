# 本机实验数据与参数

## LX-824 串行舵机 · 2.5.27

[当前预设](lx824/studio_settings.json) 与 [20 秒回放](lx824/) 来自 Windows 便携版完整固件 SIL。将回放目录 lx824 复制到 runs 下并重命名为 20261217-230225-3a1ca。便携版已收录该记录。手动 0°、120°、240° 与停止命令的实际虚拟串口字节见[帧验证](lx824/serial2-frames.json)。

## 历史 PWM 舵机 · 2.5.26

以下记录由 2026-12-17 的飞控 2.5.26 完整软件在环生成，使用原 180° PWM 俯仰舵机模型。LX-824 使用不同的量程、通信和执行机构模型，需单独验证。这里的结果均为模拟数据。

## 抑振复验

[studio_settings.json](studio_settings.json) 是第三组的完整工作台配置。仅在全新工作区将其复制到 work/studio_settings.json 即可载入历史参数。将 damping 下的三个运行目录复制到 Studio 根目录的 runs 下，可在“测试记录”中打开回放并导出 CSV。运行快照已去掉本机编译目录，保留实验参数与构建标识。

| 测试记录 | 补偿 | 峰值 | 姿态 RMS | 持续进入 ±2° |
|---|---|---:|---:|---:|
| [原参数](damping/20261217-222316-22d5c/) | 关 | 37.05° | 24.115° | 20 s 内未达到 |
| [原参数](damping/20261217-222455-56499/) | 开 | 38.42° | 12.191° | 12.60 s |
| [抑振参数](damping/20261217-223319-4804e/) | 开 | 21.70° | 4.639° | 2.30 s |

## 补偿与盲估

[补偿实验报告](compensation/REPORT.md) 含 9° 和 12° 限幅的 24 条实验曲线、指标及四组盲估观测。逐帧 CSV 的 time 单位为秒，角度为度，thrust 为牛顿，throttle 为百分比。历史路径用于标识原始构建。复算盲估时请从仓库根目录运行以下命令。

```powershell
python examples/compensation/blind-estimation/score_blind.py --output score_result.json
```
