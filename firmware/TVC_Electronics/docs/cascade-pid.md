# 2.5.24 双环姿态控制

实际工程：旧飞控 `D:/Code/TVC_Electronics-legacy/TVC_Electronics`，配套旧 Studio `D:/Code/TVC-Studio-legacy`（18768）。协议仍为 10。默认关闭，原单环增益及已保存舵机标定保持原语义。用户自行编译和烧录，源代码版本不能代表板卡已更新。

## 控制结构与单位

```text
目标 X/Y 倾角 → 角度外环 P → 限幅后的目标倾角速度
                                      ↓ 与陀螺换算的倾角速度比较
                             角速度内环 PID → 云台纠偏向量
                                      ↓
                     喷气/吸气方向、配平、方位/俯仰分配、行程和限速
```

每轴公式：

- `rate_target = clamp(angle_kp * (target - angle - phase_lead_offset), ±max_rate_dps)`。外环为 P，避免两层积分竞争。
- `rate_error = rate_target - filtered_measured_rate`。速度为线性量，不做 360° 环绕。
- `output = clamp(rate_kp * rate_error + integral - rate_kd * filtered_measured_acceleration, ±correction_limit)`。
- 外环 P 单位 `1/s`；内环 P 为 `s`、I 无量纲、D 为 `s²`；速度单位 `°/s`，最终纠偏角单位 `°`。

内环速度来自当前选中 IMU 的 `bodyG`，已减零偏并经过安装矩阵。共享函数 `gimbalLeanRates` 用 `du/dt=-ω×u` 对当前 `gimbalLean` 求导，同步实物 X/Y 定义。直立处 X 速度为 `-bodyG[0]`，Y 为 `bodyG[1]`；倾斜后包含姿态耦合，不直接拿原始传感器 X/Y 轴。现有力矩模式复用这个等价换算，其控制律不改。

陀螺速度和其导数分别使用 `alpha=dt/(filterSeconds+dt)` 一阶低通。D 对测量速度求导，改变目标不会直接造成 D 冲击。双环期间 `attitude_target` 不清除内环滤波历史；停止、故障、切换来源和重建配置时统一复位。积分按有符号分配残差，禁止继续推大不可实现的纠偏，允许反向消除偏置；同时受独立积分限幅和输出限幅约束。

两环在现有约 100 Hz 控制任务中串联计算，IMU 约 200 Hz。没有把内环提速为 1 kHz，没有修改 I2C、MPU DLPF 或融合。两环带宽仍需实测整定，不能仅凭“双环”认定稳定。双环需要新鲜陀螺，超过既有 50 ms 新鲜度窗口触发 `CASCADE_IMU_STALE` 并停止输出，不沿用单环的长时间历史保持。

## 配置、互斥与回读

新增 `cascade_config` 使用现有会话、CRC、epoch 和时效检查。必须处于姿态模式，舵机、电调和 GPIO7 输出全部停止且没有进行校准。参数仅在当前设备启动期间保留，不写 NVS。

| 字段 | 默认 | 范围 |
| --- | --- | --- |
| `enabled` | false | 布尔 |
| `angle_kp_x/y` | 2 | >0，≤10 |
| `rate_kp_x/y` | 0.3 | >0，≤10 |
| `rate_ki_x/y` | 0 | 0～2 |
| `rate_kd_x/y` | 0 | 0～2 |
| `max_rate_dps` | 20 | 1～90 °/s |
| `filter_ms` | 30 | 5～200 ms |
| `integral_limit_deg` | 3 | 0～15°，还受实际输出上限限制 |

启用时 `control.algorithm` 和 `tilt_target_mode` 为 `CASCADE_PID`，原单环为 `VECTOR_PID`。模型换算与双环互斥；双环开启时 `esc_arm{thrust_torque:true}` 被 `CASCADE_TORQUE_CONFLICT` 拒绝。目标误差联动油门仍可独立启用，误差变化率使用当前控制器的倾角速度，仍是油门调度而非实测推力闭环。超前反馈如打开，作用于双环外环 P；初始仍关闭。

`control.cascade` 回读全部配置、`active`、X/Y 的 `target_rate_dps`、`measured_rate_dps`、`rate_error_dps` 和 `x/y` 内环 `p_deg/i_deg/d_deg/output_deg`。原 `control.pid` 保留单环参数和状态；双环期间不参与控制。Studio 显示实际内环项，单环表单六项增益不改变双环增益，映射/限幅/配平仍生效。

## 参考与验证边界

结构参考 [PX4 控制框图](https://docs.px4.io/v1.16/en/flight_stack/controller_diagrams) 的姿态 P 外环和角速度 PID 内环，以及 [PX4 rate_control.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/src/lib/rate_control/rate_control.cpp) 的测量侧 D 与受限积分思路。没有复制 PX4 代码、频率或增益，仍使用本项目方位/俯仰分配。

证据目录 `D:/Code/TVC-Build/cascade-pid-20261129`。`tests/cascade.test.cpp` 覆盖独立姿态积分对照、提前制动、目标无 D 冲击、线性速度、抗积分、复位和双向推力分配。当前源码宿主覆盖真实命令解析、目标到 PWM、原始陀螺反馈、停止、50 ms 过期、回读和互斥。宿主复用历史 Arduino 前置声明及硬件桩，不是 ESP32 构建。Studio 使用隔离浏览器及模拟设备，没有连接用户设备或刷新其会话。

没有为仿真实验页或自动调参器新增双环参数入口，没有用 MuJoCo 证明收敛。移动电机质量、重心变化和执行器滞后仍存在。双环不能消除 IMU2 的振动、供电或偏置问题；当前默认值属于软件验证起点，不是实测整定结果。未编译 ESP32、烧录或验证实物。
