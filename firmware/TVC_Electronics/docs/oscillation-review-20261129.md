# 2.5.22 振荡审计与移动质量影响

后续 2.5.23 已加入可配置的角度比例反馈超前环节，详见 [超前反馈说明](phase-lead-feedback.md)。下文 2.5.22 的审计结论保留其版本范围。

2026-11-29。对象是双轴被动轴承实验台。本轮依据源码、固定输入复现、数学导数核对和原始资料；没有连接实物，没有以仿真收敛作为实物结论。

## 已确认的问题与修正

1. **普通 PID 的小幅制动被清零。** 旧分配器在纠偏向量低于 1°进入/0.5°退出的方位回差阈值时，直接把俯仰归中，连非零 D 项和小配平量也被丢弃。这里的阈值是纠偏输出角，不是机体角度。固定输入从 −0.2°变成 0°，间隔 10 ms，Kd=0.12、滤波 0.03 s 时，D 已是 −0.6°，旧版仍发 1500 µs，新版为 1496 µs。现在回差只保持方位，俯仰保留沿该方向的有符号投影。
2. **力矩模式的阻尼轴错位。** 2.5.15 交换了 `gimbalLean` 的实物 X/Y，解析角速度没有同步交换。竖直时只给陀螺 X=4°/s，物理倾角 X 的导数应是 −4°/s；Kd=0.01 时，旧版把 +0.04 N·m 的 D 给了 Y，新版给 X。使用独立四元数积分后的倾角差分核对了竖直、倾斜姿态和三个陀螺轴。
3. **吸气模式抗积分坐标缺少推力符号。** 输出已乘 `thrustSign`，残差未乘，受阻时可能持续积累。固定阻塞输入下，10 秒积分由约 1.998°变为约 0.068°，剩余量对应原有半个 PWM 量化容差。默认 Ki=0 时此项不会积累，但开启积分后需要正确处理。
4. **收敛减油门可能切掉制动能力。** 旧目标油门公式允许负误差变化率把请求压至零；D 即便保留，也可能没有推力来制动。现在联动运行的请求下限为配置的基础油门，收敛仍可降低额外增量；起动仍从零限速上升，历史输入不能加油门，停止和故障保持停止语义。基础油门本身是否足够没有实测，25%不等于已确认的起转阈值或推力。
5. **转向中分配公式切换。** 旧版方位误差大于 5°才投影，其余情况使用最终目标俯仰。现在先限制本拍可发送方位指令，再统一投影，去除这一切换。PWM 指令仍不等于实测舵角。

前两项分别影响普通角度模式和推力力矩模式。没有同一振荡事件的实物录制，不能确定各项对现场振荡的占比。

## 算法选择与适用边界

采用**测量微分 PD + 受限向量投影分配 + 分配残差抗积分饱和**，保留既有低通、行程、限速和方位回差。默认 Kp=0.6、Ki=0、Kd=0.12 保持不变。

二维纠偏向量为 v，本拍受限方位的单位向量为 b，俯仰需求取 `dot(v,b)`。小纠偏冻结方位选择，但继续输出可实现的制动和配平分量。剩余向量供抗积分处理，吸气时也转回 PID 坐标。

这是现有机构的局部分配修正，不是 KPCA/MPC 复现，没有证明含回差、量化与限位的整个系统全局连续或稳定。弱向量的正交分量仍需超过回差阈值才会转向；实体舵机死区也可能大于几微秒的变化。

## 推力控制逻辑：姿态需求如何变成电调指令

以下是 **2.5.22 当前源码已经接入的逻辑**，不是待实现方案。普通模式的执行入口在 `TVC_Electronics.ino` 的 `safetyTask`，计算器为 [`TiltThrottle.h`](../TiltThrottle.h)；推力力矩模式使用 [`ThrustTorqueControl.h`](../ThrustTorqueControl.h)。两者互斥，独立手动调速也不能覆盖正在工作的自动推力。

### 普通姿态模式：目标误差联动油门

此模式的职责分开：角度 PID 决定二维纠偏向量和云台指令，`TiltThrottle` 决定油门幅度。油门本身没有方向；喷气/吸气通过 `thrustSign` 镜像云台分配，不通过负油门或电调反转实现。

每个控制周期先得到物理 X/Y 倾角误差和误差大小：

```text
e_x = target_x - measured_x
e_y = target_y - measured_y
E   = sqrt(e_x² + e_y²)                         [°]
```

`rate_x/rate_y` 来自两路角度 PID 的滤波后测量变化率，单位 °/s。当 `E > 0.15°` 时：

```text
E_rate = -(e_x*rate_x + e_y*rate_y) / E          [°/s]
```

`E <= 0.15°` 时把这一速率项设为 0，避免在零误差附近除以很小的数。固定目标下，`E_rate > 0` 表示偏离目标，`E_rate < 0` 表示接近目标；目标切换本身不会作为目标差分直接加入此项。

油门请求为：

```text
error_extra = max(E - deadband, 0)
request_pct = clamp(base + gain*error_extra + rate_gain*E_rate,
                    base, maximum)
```

增益单位分别为 `%/°` 和 `%/(°/s)`。误差增大可增加请求，接近目标可减少增量；请求最低保持配置的基础油门，以免在需要制动时先失去推力控制能力。这只是请求下限，不代表起动瞬间的输出已经达到基础值，也不代表该基础值一定产生足够实测推力。

Studio 表单当前初始值如下；它们要经参数命令成功写入后才成为本次设备配置，不能与 `TiltThrottleConfig` 的构造初始值混为一谈。

| 参数 | Studio 初始值 | 对应字段 |
|---|---:|---|
| 基础油门 | 25% | `base_pct` |
| 目标误差增益 | 0.5%/° | `gain_pct_deg` |
| 误差变化率增益 | 0.15%/(°/s) | `rate_gain_pct_dps` |
| 油门上限 | 60% | `max_pct` |
| 误差死区 | 1° | `deadband_deg` |
| 请求输出变化速度 | 20%/s | `ramp_pct_s` |

按这组表单数值，固定目标且 `E=10°` 时：误差大小不变的请求为 29.5%；误差以 10°/s 增大时为 31%；误差以 10°/s 缩小时为 28%。更快收敛时最低请求为 25%。这些是公式算出的油门请求，不是实测推力。

请求之后还经过两个限制：

1. `TiltThrottle` 从零状态开始，以 `ramp_pct_s * dt` 限制百分比变化。首个周期只建立时间基准；缺少新鲜 IMU 时，本周期目标最多等于已有输出，可以保持或降低，不能继续加油门。相邻调用间隔超过 50 ms 则返回无效，由主控处理故障。
2. 百分比换为正向电调脉宽目标：`esc_target_us = round(esc_stop_us + (esc_forward_max_us - esc_stop_us)*output_pct/100)`。最终输出任务还按每 10 ms 最多 5 µs 向该目标移动。

因此遥测 `target_pct`、`output_pct` 和实际发出的 `outputs.esc_us` 可能不同。此普通联动没有推力或转速传感器反馈，不是牛顿单位的推力闭环，也没有根据移动重心自动计算重力补偿。

### 推力力矩模式：由目标力矩联合分配舵角和油门

此模式先由目标倾角、测量角速度和 PID 得到 X/Y 请求力矩。可选配平与重力项仅使用用户提供的系数：

```text
tau_request = P + I + D + trim + gravity_matrix * measured_lean
```

目标在运行中按二维合成最大 4°/s 移动。D 使用与物理 X/Y 倾角对应的滤波角速度；此模式不再调用普通 `TiltThrottle`。

`fullTorqueNm` 的定义为正向 100%油门下的推力乘有效力臂，单位 N·m。它是模型系数，不是当前横向力矩。分配使用 `axial_capacity = fullTorqueNm*(throttle_pct/100)²`，再乘俯仰偏转的正弦得到横向力矩。

分配顺序是：

1. 在有效方位行程和正负俯仰能力内选等效方向，并限制本拍方位脉宽。
2. 将请求力矩投影到该方位方向。按照正、负俯仰各自可达的最大正弦量，求满足投影需求所需的油门；较小需求保持基础油门并改变俯仰，基础油门下偏转能力不足时再提高请求。
3. 方位尚在转向或回位时，油门请求上限限制为基础油门，不为当下尚不可实现的正交力矩额外升速。
4. 根据所选油门的模型容量反解有符号俯仰，再经过行程和脉宽变化限制。若本拍可发送俯仰仍与需求相反，暂将油门请求设为 0，已发出的 ESC 指令继续按限速下降。**这一换向撤油门规则属于力矩分配器，与普通联动的基础油门下限不是同一规则。**
5. `allocated_nm` 按本拍将发出的舵角、下一拍 ESC 脉宽及平方模型估算。不可实现的请求反馈给积分逻辑，阻止继续推大同方向残差的积分。

`allocated_nm` 仍是模型分配估计，不是力矩传感器读数；真实电机滞后、舵机带载延迟和移动质量耦合可能使它与实际力矩不同。当前可选固定配平和重力矩阵不能完整代替随云台角度变化的重心与惯性反作用。

### 软件启停、互斥与数据时效

- 仅勾选 Studio 的联动开关不会直接启动电调。源码仍要求姿态模式、有效姿态和标定、显式电机许可、已配置且完成解锁等待的 ESC，以及有效联动参数。
- 参数写入要求舵机、电调及校准输出停止；`auto_enable` 明确选择普通联动或推力力矩模式，不能同时启用。自动推力活动时拒绝独立 `esc` 调速覆盖。
- 普通联动以 50 ms 为 IMU 新鲜窗口，历史姿态期间不增加油门；当前普通模式连续 2 秒没有有效控制 IMU 才触发原有超时停止。力矩模式要求实时 IMU，超过 50 ms触发 `TORQUE_IMU_STALE`。不要把这两条模式描述成同一个超时策略。
- 当前普通模式 1 秒心跳超时为告警；力矩模式同样的心跳超时会触发 `TORQUE_HEARTBEAT`。这记录的是现有实现，不是新增或放宽策略。
- 停止、故障和取消电机许可均清除自动油门状态。已建立且配置有效的 ESC 信号回到配置的停止脉宽；没有已建立信号时关闭该通道。停止脉宽不能一概称为“PWM 已关闭”。

### 观察字段与实现位置

| 内容 | 当前来源 |
|---|---|
| 普通目标误差及其变化率 | `safetyTask`、`control.tilt_throttle.tilt_deg/rate_dps` |
| 普通请求及百分比限速后输出 | `TiltThrottle::updateMagnitude`、`target_pct/output_pct` |
| 最终电调指令 | `outputs.esc_us`，仍是已发出的指令 |
| 请求力矩、分配估计和油门请求 | `control.thrust_torque.requested_nm/allocated_nm/throttle_target_pct` |
| 模式、行程限制和回位 | `control.algorithm`、`thrust_torque.limited/travel_limited/azimuth_rewind` |

上述两种推力逻辑都已在飞控源码中执行。需要区分“已有算法接入”“已编译验证”“板卡已加载”“实物达到目标”四个事实；本轮补充说明不改变上一轮未验证实物收敛的结论。

## 电机和舵机移动为什么会影响振荡

此台架应绕轴承支点分析，不能直接照搬自由飞行器绕总重心的模型。云台运动会同时改变移动刚体的质心位置、重力矩、惯量与轴间耦合；加减速还向机体传递反作用。转子旋转时可能叠加依赖转速的陀螺效应。等效推力方向相同的两组舵角，不保证其重心与机械反作用相同。

在统一坐标系中，关于支点的重力矩为 `tau_g = sum(r_i(q) × m_i*g)`，总重心为 `r_c(q)=sum(m_i*r_i(q))/sum(m_i)`。完整动力学还有机体与云台加速度的耦合项，单个固定重心偏移不能代替全部效应。

仅作量级示例：移动质量 0.2 kg、其质心离转轴 30 mm、转动 20°，若总质量 1 kg，横向总重心变化约 2.05 mm，重力矩变化约 0.020 N·m。这些是假设数字，不是本机测量。

低油门会减小推力纠偏能力，移动质量引起的重力矩却不会按油门同比减小。因此有效控制效能应考虑 `d(tau_thrust+tau_gravity)/dq`，而不只是推力项。本轮通过减少零附近不必要转向、保留制动和基础油门处理明确的软件问题；没有填入猜测的重心前馈参数，也没有改用户已有标定、行程或非对称输出比例。

仍缺少移动机构质量/质心、实际舵角与跟随延迟、振荡频率及同期姿态/陀螺/PID/油门记录。没有这些证据，暂不能确定重心补偿系数、增益调度、加速度整形参数或陷波频率。

## 原始论文与其他项目参考

| 资料 | 阅读范围、采用与限制 |
|---|---|
| NASA，[Simulation-Based Analysis and Prediction of Thrust Vector Servoelastic Coupling](https://ntrs.nasa.gov/api/citations/20230009355/downloads/M20-7916_Paper.pdf) | 已读引言和耦合方程。移动发动机惯性载荷与执行器滞后能参与结构耦合；采用“执行器不能视作理想角度源”的要求。大型柔性火箭的特定共振没有被认定为本台架故障。 |
| Sasaki 等，2023，[Adaptive Thrust Vector Control for Deorbiting Space Debris Using a Gimbaled Thruster](https://www.jstage.jst.go.jp/article/jesa/1/0/1_52/_article/-char/en) | 已核对作者摘要：质量、惯量和推力点相对重心的位置影响控制效能。完整 PDF 未取得，未实现或声称复现其自适应控制器。 |
| [ADCS Design for a Sounding Rocket with Thrust Vectoring](https://link.springer.com/article/10.1007/s42496-023-00161-w) | 已读控制设计及执行器建模部分。采用将执行器动态纳入判断的原则，未复制其自由飞行增益。 |
| [KPCA for Thrust Vectoring Systems Exhibiting Singular Points](https://arxiv.org/html/2411.01944v2) | 已读分配映射和奇异点讨论。参考其对分配连续性的重视；其特定系统的稳定性证明不能直接用于本项目。 |
| Hueber、Huser，2025，[Experimental Validation of a Flexure-Based Gimbal](https://www.eucass.eu/component/docindexer/?id=7222&task=download) | 已读实际机构、振动及验证讨论。支持独立验证机械动态；未采用其频率和驱动参数作为本台架参数。 |
| PX4，[ControlAllocator.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/control_allocator/ControlAllocator.cpp) 与 [控制器结构](https://docs.px4.io/main/en/flight_stack/controller_diagrams) | 查阅分配、执行器限速和反馈状态，也核对了测量微分和抗饱和。采用职责划分思路，没有接入整套 PX4。 |
| ArduPilot，[AC_PID.cpp](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AC_PID/AC_PID.cpp) 与 [AP_Math/control.cpp](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Math/control.cpp) | 查阅滤波、饱和及输入整形。参考约束处理思想，没有直接复制 GPL 源码，也没有在缺少测量时增加整形参数。 |
| PREDICT-EPFL，[PolyMPC TVC 示例](https://github.com/PREDICT-EPFL/polympc/blob/master/docs/source/applications.rst) | 已核对其状态、惯量、力臂和舵角/舵速约束。其六自由度模型不等于被动轴承台架。示例链接的旧 `EPFLRocketTeam/tvc_drone` 仓库当前为 404，未声称访问成功。 |
| fdiwth，[TVC drone 控制说明](https://github.com/fdiwth/tvc-drone/blob/main/docs/en/Software.md) 与 [LQR 计算源码](https://github.com/fdiwth/tvc-drone/blob/main/apps/python/lqr_compute.py) | 核对了其质量、惯量、力臂和状态空间建模。参考以物理参数构造控制器的方式；其固定参数、自由飞行 LQI 增益不能直接套用，也不能据文档宣称 LQR 无需调试。 |

本轮选择 PD 加分配修正，因为已有可直接复现的反馈通路错误，而现有参数不足以支持可信的 LQR/MPC/自适应补偿。

## 回滚与验证

- 优化前飞控 `b6d6541dd69743daa41fb6c8d16fedc88ad572ad`，Studio `e835dc094e587412faf75bd36bedee9e045b68ec`，均在 GitHub `codex/oscillation-baseline-20261129`。
- 优化分支 `codex/oscillation-continuous-feedback-20261129`，实际目录仍是 `D:/Code/TVC_Electronics-legacy/TVC_Electronics` 与 `D:/Code/TVC-Studio-legacy`。
- 对照源 `tests/oscillation-probe.cpp`；结果在 `D:/Code/TVC-Build/oscillation-20261129`。这是固定输入软件复现，不是台架收敛曲线。
- 验证明细见该目录 `verification-summary.json`。宿主复用既有硬件桩及 Arduino 前置声明，函数体与头文件来自本轮源码，不等于正式 ESP32 构建。
- 旧 `servo-travel-routing.test.cpp` 依赖已删除的 `StartupPreposition.h`，无法编译；没有为了测试恢复已取消的预定位。有效行程由当前 `azimuth-half-turn.test.cpp` 检查。
- 未编译 ESP32 镜像、未烧录、未连接或驱动实物，没有声称实物振幅下降了某个百分比。
