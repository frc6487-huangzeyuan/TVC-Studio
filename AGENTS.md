# TVC Studio

本仓库包含 Studio、desktop/tauri 和 firmware/TVC_Electronics 全部源码。飞控按普通文件跟踪，保留 Arduino 工程目录名。密钥仅在本地 NetworkSecrets.h 中设置，controllers/firmware_sil/NetworkSecrets.h 为虚拟网络占位。
完整固件 SIL 的补偿和盲估禁止读取配重指令或仿真真值。抑振预设与 9° / 12° 对比条件独立，启动实验保存参数。仿真指标与实物结果分开记录。

## 2.5.27
GPIO5 俯仰改用 LX-824 UART2，仅 TX，广播只接单舵机，实体 120° 为中位，自动控制保留逻辑 135° 与 ±25° 窗口。实物 Wi-Fi 密码不进仓库或便携包。examples/lx824 为串行舵机版本，examples/damping 和 examples/compensation 保留旧 PWM 版 SIL 数据。便携版 EXE 从自身目录定位后端，使用系统 WebView2 与 18768 端口。

## 2026-12-18 LX-824 输出层加固
- `MotorControl.ino` 用 `needsStop` 记录停止义务：`beginActuatorOutputs()` 后首次 `disablePulse(1)` 会发送 `55 55 FE 03 0C F2`，取消主控复位前可能残留的定时运动；写入前登记需求，部分写入时立即清 `enabled/moving` 并置 `actuatorBusFault`，`stopElevationBus()` 仍会尝试补发停止帧。`Serial2.begin(..., -1, 5)` 后用 `operator bool()` 检查 UART 驱动就绪，未就绪发送直接置 `SERVO_BUS`。
- `enableServosAtCenter()` 俯仰发送失败时同时关闭通道 0 和 1；`README_云台回中.md` 硬件表同步为 LX-824 UART2。
- 主机测试 `tests/motor-output.test.cpp`（102 次检查，含启动停止帧、去重、手动 800 ms/自动 10 ms、部分写入清理、UART 未就绪、LEDC 隔离）通过；原有 15 个 C++ 主机测试通过。使用解压的 0.1.2 便携工具链在可写工作目录完成 ESP32-S3 编译（程序 1,142,234 字节，RAM 53,708 字节）及完整固件 SIL 重编译；实物 UART2/LX-824 行为未验证。

## 2026-12-18 R3 验收
- 统一仓使用 frontend/src/App.tsx、app/ide_language.py 与 firmware/TVC_Electronics。IDE 便携包优先使用 runtime/clangd/bin/clangd.exe 及配套 lib，诊断通过 textDocument/codeAction 请求当前文件 quickfix。测试漏分号时检查行尾和下一行红线两处。
- 完整固件 SIL 使用 attitude_target，当前 swapped 映射下模型 Y 与飞控 Y 反号。每次离线 SIL 试验使用独立进程。目标默认双零，非零目标按误差计算收敛，比较时核对目标、时长和扰动。R3 完整固件仿真内核 d25cfb942d，20 s、8 s 施加 X 0.15 N·m 持续 150 ms，目标 (3,-2)° 时最终误差 0.050°，(-3,2)° 时 0.977°，均为软件仿真。实物未烧录验证。
