# 水平等效重心盲估核心接口约定

实现文件：`D:\Code\TVC-Studio-legacy\app\cg_estimator.py`。验证脚本与结果均放在 `D:\Code\TVC-Build\compensation-1217\blind-estimation\`，接线由 Studio 集成代理负责。

## 输入

`CgOffsetEstimator.update(observation)` 接收一条扁平的实时遥测字典。只读取以下控制器可观测或命令量：

- `time_s`：单调递增仿真或设备时间，秒。
- `est_x_deg`、`est_y_deg`：固件姿态估计的机体 X/Y 倾角，已有 `lean_from_up` 轴序。
- `gyro_x_dps`、`gyro_y_dps`：机体系角速度，用于动力学判定。
- `throttle_pct`：飞控自身油门输出百分比。
- `pwm_azimuth_us`、`pwm_elevation_us`：实际发送的物理 PWM。
- `servo_center_azimuth_us`、`servo_center_elevation_us`、`servo_direction_azimuth`、`servo_direction_elevation`：现有舵机标定；若内层遥测未扁平提供，调用方可用 `normalize_observation()` 提取，或将这些值作为同名字段放入观测。
- `limited`：当前控制受限标记，可选但建议提供。

实现明确禁止读取或依赖配重舵机指令/位置、注入的 `cg_offset_mm`/`body_overrides`、仿真真值 `x/y/tilt/pose`、推力真值或补偿模式 `estimate_deg`。若输入缺项、非有限、时间倒退或舵机方向/中位与冻结名义标定不兼容，返回 `available=false` 或 `state="uncalibrated"`，并给出原因。

## 冻结名义模型

模块运行时只依赖 Python 标准库，不导入 `app.simulation`、不读取工作台设置或 MuJoCo 真值。离线从 CAD 名义模型冻结：

- 参与重力力矩的完整活动质量：`outer_frame + rocket_body + azimuth_stage + thrust_unit`，总质量约 `2.5928097 kg`。
- 名义质心与推力矢量几何随方位/俯仰角变化的查表；表由名义质量和 CAD 几何离线生成。
- 名义推力曲线由自身油门换算 `12 N × (throttle_pct/100)^2`，并用约 `0.08 s` 一阶响应估计当前自身推力。
- 重力 `g=9.80665 m/s²`。由 IMU 估计倾角重建世界竖直在机体系的方向 `u`。

物理关系为：当前自身推力产生名义控制力矩 `tau_control(T, 云台输出)`，加上名义活动质量在 IMU 倾角下的重力矩 `tau_gravity_nominal`，得到准静态力矩残差；当前残差减去首个稳定基线残差，除 `m*g*u_z` 得总装等效水平重心变化。输出为**完整活动总装等效重心偏移 mm**，不是某个单独刚体的局部偏移；数据标签若记录的是仅移动某刚体的配置值，评分器需乘该刚体名义质量占总活动质量的比例换算真实总装偏移。

## 状态与返回值

返回扁平字典，字段与现有 `CgEstimatePanel.tsx` 兼容：

```json
{
  "available": true,
  "calibrated": true,
  "valid": true,
  "frozen": false,
  "state": "valid",
  "reason": "",
  "x_mm": 0.0,
  "y_mm": 0.0,
  "window_s": 1.5,
  "updated_at": "2026-12-17T21:50:00+08:00",
  "source": "frozen_nominal_model"
}
```

状态定义：

- `calibrating`：正在等待首个近静态基线；尚无可比较零点，`x_mm/y_mm=null`。
- `valid`：窗口足够长、低速、低姿态变化、低指令变化且未受限；输出相对初稳态的估计。
- `frozen_dynamic`：出现角速度、姿态或控制指令动态变化；冻结上一有效值，`valid=false,frozen=true`。
- `frozen_limited`：控制受限；冻结上一有效值。
- `frozen_insufficient_thrust`：自身推力低于可观测门限；冻结上一有效值。
- `uncalibrated` / `unavailable`：标定元数据缺失、输入缺项/非有限/时间倒退或云台超出名义模型范围；返回明确原因，不用假值代替。

准静态窗口默认约 1.5 s。低动态门限与限制集中定义在模块的 `EstimatorTuning`，可通过构造器参数收紧/放宽，但默认值无需调用方传入。

## 调用方式

```python
from app.cg_estimator import CgOffsetEstimator, observe, reset, status

estimator = CgOffsetEstimator()
result = estimator.update(observation)

# 实时设备遥测管线使用模块单例：
result = observe(observation)
api_status = status()
reset()  # 新会话、重连、切换控制模式或标定变化时调用
```

集成方把 `result` 放入实时遥测的 `control.cg_estimate` 即可驱动现有面板。`status()` 始终返回最近一次 `observe()` 的输出，包含不可用原因。离线批量复核可调用 `estimate_sequence(rows, estimator=None)`。

## 盲测

- 输入目录：`D:\Code\TVC-Build\compensation-1217\blind-estimation\case_{a,b,c,d}_observations.jsonl`。
- 算法只读取观测文件；标签文件 `ground_truth.json` 由独立评分脚本在运行结束后读取。
- 评分先检查 0–35 s 未受扰稳态估计接近零，再检查 36 s 后准静态窗口相对初稳态变化；动态过渡区应显示冻结状态。

## 盲测结果（2026-12-17）

验证脚本：`blind-estimation/score_blind.py`；结果：`blind-estimation/score_result.json`。脚本先只向估算器传四份观测文件，全部估算结束后才读取 `ground_truth.json` 评分。

- 全部 4 例通过。0–35 s 无偏移段最大虚偏约 0.022 mm；动态过渡/饱和时实际出现 `frozen_limited`、`frozen_dynamic` 与 `stabilizing`，不是持续输出旧值冒充有效。
- 输出是完整活动总装等效重心偏移。配置移动 `rocket_body` 的 ±2 mm 标签乘名义质量比例 0.48233648 后，总装真实等效为 ±0.965 mm。
- 55–60 s 稳态估计：`case_a` +1.037/+0.009 mm，`case_b` −1.055/+0.027 mm，`case_c` +1.038/+1.056 mm，`case_d` −1.054/−1.201 mm；最大绝对误差 0.236 mm，方向全部正确。
- 估算核心只依赖标准库和冻结的名义刚体/云台几何，未导入仿真模块或读取配重、注入值、真值、补偿估计。
