# TVC Studio

本仓库包含 Studio、desktop/tauri 和 firmware/TVC_Electronics 全部源码。飞控按普通文件跟踪，保留 Arduino 工程目录名。密钥仅在本地 NetworkSecrets.h 中设置，controllers/firmware_sil/NetworkSecrets.h 为虚拟网络占位。
完整固件 SIL 的补偿和盲估禁止读取配重指令或仿真真值。抑振预设与 9° / 12° 对比条件独立，启动实验保存参数。仿真指标与实物结果分开记录。
