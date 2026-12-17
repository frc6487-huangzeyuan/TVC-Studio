# TVC Studio Windows 安装说明

运行 `TVC-Studio-0.1.2-Setup.exe`，按向导安装后从开始菜单启动 TVC Studio。安装包包含 Python、仿真与训练库、Tauri 2/WebView2 桌面壳、C++ 编译器、Arduino CLI、ESP32-S3 开发板包和所需 Arduino 库。USB 串口使用 WebView2 的 Web Serial 能力。

升级前请先在旧版关掉本地引擎。全新安装可直接运行仿真实验，内置的是 2.4.4-mount 完整 SIL，需要恢复时点击「使用随包仿真内核」。原 0.1.1 预训练策略与本版内核不匹配。「真实飞控」页默认提供 2.5.12 实物固件源码和编译入口。主控烧录 2.5.12 后，可在同页按 +X、−X、+Y、−Y 采集四向安装标定，再回正保存。运行记录保存在安装目录的 `runs`、`tuning` 和 `real_runs` 中。

安装包不包含开发者的 Wi-Fi 密码。随附示例 `NetworkSecrets.h` 只是占位配置，使用真实硬件前请在飞控工程中设置自己的密码。仿真模型参数和当前固件尚未经过实物安装方向、推力方向和闭环稳定性验证。
