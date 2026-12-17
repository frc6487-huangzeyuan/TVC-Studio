# 补偿回正完整固件 SIL 对比与水平重心盲估报告

## 结论

- 9° 修正限幅下，−2 mm 静态外来重心偏移会持续受控饱和。原模式受扰后受限 97.8%，末段 RMS 3.444°且未回正。补偿模式受限 98.8%，末段 RMS 3.444°，没有有效改善。
- 仅把两模式共同参数从 9° 调到 12°（不改飞控硬限制）后，受扰后限幅帧都降为 0%。补偿模式把 −2 mm 静态工况从原模式全段 RMS 2.259°、末段 2.223°、未回正，改善到全段 1.213°、末段 0.998°、1.30 s 回到 ±2°。−对角 2 mm 从全段 2.527°、末段 2.289°、未回正，改善到全段 1.518°、末段 0.977°、1.48 s 回正。
- 12° 下 +2 mm 静态和 +对角静态在回正初期略有收益，但末段 RMS 分别从 0.028°增至 0.037°、0.016°增至 0.047°，存在小幅稳态退化。动态 ±X 每 8 s 的全段 RMS 从 2.263°降至 2.056°，但末段角速度 RMS 从 0.329°/s增至 0.409°/s，不能写成全面优于原模式。
- 水平等效重心盲估核心四例全部通过检验。无偏移段最大虚偏约 0.022 mm，稳态最大绝对误差 0.236 mm，方向全部正确。动态过渡、初始受限与不足窗口均有明确冻结或等待状态，没有把旧值冒充有效更新。
- 所有结果均为 Windows 宿主完整固件 software-in-the-loop 与确定性 SIL 观测结果，不能替代实物运动、结构弹性、真实 IMU 安装误差或 ESP32 实时调度验证。

## 可复现实验环境与重跑检查

- 飞控源码：`D:\Code\TVC_Electronics-legacy\TVC_Electronics`，版本 2.5.26。
- 实际 Arduino 草图：`D:\Code\TVC-Studio-legacy\work\firmware-build\comp-1217\sketch\TVC_Electronics.ino.cpp`。该构建于 2026-12-17 21:33:02 启动、21:36:40 完成，包含 21:32:57 之后的飞控修复。
- 实际运行固件 DLL：`D:\Code\TVC-Studio-legacy\work\controllers\20261217-214104-sil-3bf269\controller.dll`。同目录 `manifest.json` 记录源码与宿主观测层，已写入 Studio `work\studio_project.json`。
- 交付前只读核对：`sil_build_is_current(manifest)` 为 `True`，DLL 存在，Studio 当前构建 ID 与该 manifest 一致。本次没有重新调参。9° 与 12° 两套交付数据均由该同一构建实际跑完，因此报告中的重跑入口与当前构建一致。
- 两模式使用相同初始 X/Y=5°/0°、相同增益 `Kp=0.15, Ki=0.25, Kd=0.10`、配平 `X=-6°, Y=4°`、相同噪声种子与相同物理扰动。每工况 60 s，前 36 s 无外部重心偏移且姿态与估计器完成预收敛，36 s 后施加 ±2 mm 扰动。
- 扰动直接移动 MuJoCo `rocket_body` 体质心，两模式使用完全相同的分段向量。控制器未读取该真值。脚本调用 `mj_setConst` 时使用独立临时 `MjData`，因为实测直接传入活体 `MjData` 会清零其 `qpos`。

对照脚本为 [compare_compensation_sil.py](../../tools/compare_compensation_sil.py)。在仓库根目录配置好 Studio 的 Python 环境、模型和完整 SIL 构建后，将 `$manifest` 设为该构建的 manifest.json 路径。历史结果取自 2.5.26，切换舵机型号后需重新测试。

```powershell
python tools/compare_compensation_sil.py --manifest $manifest --seconds 60 --event-s 36 --offset-mm 2 --tail-s 4 --output work/limit9 --correction-limit 9 --workers 3

python tools/compare_compensation_sil.py --manifest $manifest --seconds 60 --event-s 36 --offset-mm 2 --tail-s 4 --output work/limit12 --correction-limit 12 --workers 3
```

盲估评分可独立重跑。脚本先只读取观测文件并完成全部估算，最后才读取标签：

```powershell
python examples/compensation/blind-estimation/score_blind.py --output score_result.json
```

## 补偿回正关键对比

| 限幅与工况 | 原模式全段 / 末段 RMS（°） | 补偿模式全段 / 末段 RMS（°） | 原模式 → 补偿模式回正时间（s） | 原模式 → 补偿模式受扰后限幅帧 |
| --- | ---: | ---: | ---: | ---: |
| 9° / −2 mm 静态 | 3.549 / 3.444 | 3.553 / 3.444 | 未回正 → 未回正 | 97.8% → 98.8% |
| 12° / −2 mm 静态 | 2.259 / 2.223 | 1.213 / 0.998 | 未回正 → 1.30 | 0% → 0% |
| 12° / −对角 2 mm | 2.527 / 2.289 | 1.518 / 0.977 | 未回正 → 1.48 | 0% → 0% |
| 12° / +2 mm 静态 | 0.799 / 0.028 | 0.719 / 0.037 | 1.40 → 1.32 | 0% → 0% |
| 12° / +对角 2 mm | 1.281 / 0.016 | 1.150 / 0.047 | 1.80 → 1.46 | 0% → 0% |
| 12° / 动态 ±X 每 8 s | 2.263 / 0.485 | 2.056 / 0.389 | 18.86 → 18.86 | 0% → 0% |

12° 动态分段全段 RMS 为：+2 mm 段 1.381→1.242°，−2 mm 段 3.086→2.509°且段末 2.227→1.006°，最后 +2 mm 段 1.979→2.196°。最后一段补偿模式略差。

## 补偿模式实际执行证据

- 两种模式均由 Studio 官方 `Experiment` 和 `SILPlant.prepare` 入口运行。原模式发送 `compensation_config(enabled=false)`，补偿模式发送 `enabled=true` 及实际参数，飞控回执 `ok=true, reason=COMPENSATION_CONFIGURED`。
- 60 s 每组 3000 帧中，补偿模式 2996 帧 `estimate_deg` 非零，`active` 从 false 进入 true。原模式始终 `enabled=false`、`active=false`、估计为 `[0, 0]`。
- 12° 负静态末值估计约 `[-0.781°, 0.027°]`，负对角组约 `[-0.644°, 0.364°]`，说明开关、状态与输出结果均已实际进入飞控执行路径。

## 水平等效重心盲估方法与接口

核心：[cg_estimator.py](../../app/cg_estimator.py)。接口契约：[cg_notes.md](./cg_notes.md)。估算核心只依赖 Python 标准库及冻结 CAD 名义几何，不导入 MuJoCo 或仿真设置，不读取配重舵机、注入偏移、真实姿态、推力真值和补偿估计 `estimate_deg`。

1. 使用 IMU 固件倾角 `est_x_deg/est_y_deg` 重建世界竖直方向在机体系的方向 `u`。
2. 使用飞控自身油门输出和冻结名义推力模型 `12 N × (throttle_pct/100)²`，加 `0.08 s` 一阶推力响应，估计自身推力。它不使用模拟器推力真值。
3. 用实际物理 PWM、舵机中位与方向，通过冻结的云台几何计算单位推力在名义机体坐标中的控制力矩。
4. 用冻结活动总装质量分布计算名义重力矩。控制力矩加名义重力矩得到准静态力矩残差。
5. 把首个连续准静态窗口的残差均值记为初稳态零点。之后的残差变化除以活动总装重力 `m g u_z`，得到相对初稳态的完整活动总装等效水平重心偏移。
6. 每 1.5 s 窗口计算更新。油门下探、角速度或姿态/云台变化过大时清除窗口并冻结上一有效值。控制器受限、推力不足、缺字段、时间不连续或舵机标定不匹配时分别返回 `frozen_limited`、`frozen_insufficient_thrust`、`unavailable` 或 `uncalibrated`。等待动态过程结束后的完整新窗口时返回 `stabilizing`。

### 冻结名义质量与物理活动组件核对

MuJoCo 运动链中 `stand_outer` 关节驱动 `outer_frame`，`stand_inner` 关节驱动 `rocket_body`，其后悬挂 `azimuth_stage` 与 `thrust_unit`。因此重力与运动等效质量的分母是四者之和。`base` 固定在地面，不计入活动总装。`rocket_body` 的局部子树质量（1.785024 kg）排除了会随外层关节运动的 `outer_frame`，不能作为本估算的分母。

| 物理组件 | 名义质量 kg | 是否计入活动总装 |
| --- | ---: | --- |
| `base` | 1.669680 | 否，固定基座 |
| `outer_frame` | 0.807785 | 是，由 `stand_outer` 旋转 |
| `rocket_body` | 1.250607 | 是 |
| `azimuth_stage` | 0.192077 | 是 |
| `thrust_unit` | 0.342341 | 是 |
| 活动总装合计 | 2.592810 | 是 |

`body_subtreemass[outer_frame]`、四刚体质量直接求和以及估算器冻结常量均为 `2.592809717897627 kg`。各 `outer_frame`、`rocket_body`、后两级部件的冻结质心和姿态来自 CAD 与已声明装配质量，不含本次外部扰动或任何真值偏移。

### ±2 mm 标签口径与真实总装等效值

SIL 生成数据时的 ±2 mm 配置只移动 `rocket_body` 的质心，采用零位机体坐标系 X/Y。它不是整个活动总装的 2 mm 等效偏移。其余三个活动组件的质量和质心未改变，所以完整总装质心变化为：

`Δr_total = (m_rocket_body / m_moving_assembly) × Δr_rocket_body = (1.250606712674929 / 2.592809717897627) × 2 mm = 0.96467296 mm`

名义质量比例为 `0.48233648`。因此本报告评分口径为：配置 ±2 mm 的 `rocket_body` 偏移，对应完整活动总装等效重心 ±0.965 mm。盲估输出采用后者。两个口径在报告中均明确区分，隐藏标签 `offset_mm_zero_pose_body` 不进入估算器。

### 盲估结果

数据由 SIL 的 12° 原始记录投影为只含 IMU、自身油门、PWM、舵机标定、PID 项和限幅标记的观测。每条为 60 s、20 ms、3000 帧。四个评分用例分别对应 `rocket_body` 配置偏移 +2X、−2X、+2X+2Y、−2X−2Y mm。评分窗口为受扰前稳态段与 55–60 s 受扰后稳态段，验收阈值为本组测试设定的 0.35 mm，不代表所有工况的精度保证。

| 盲例 | 配置 `rocket_body` 偏移 mm | 期望总装等效 mm | 55–60 s 盲估均值 mm | 估算误差 mm | 受扰前最大虚偏 mm | `frozen_dynamic` 帧 | `stabilizing` 帧 | 事件至重新有效 s |
| --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: |
| case_a | +2.000, 0.000 | +0.965, 0.000 | +1.037, +0.009 | +0.073, +0.009 | 0.022 | 364 | 267 | 5.00 |
| case_b | −2.000, 0.000 | −0.965, 0.000 | −1.055, +0.027 | −0.090, +0.027 | 0.022 | 345 | 191 | 4.76 |
| case_c | +2.000, +2.000 | +0.965, +0.965 | +1.038, +1.056 | +0.073, +0.091 | 0.022 | 378 | 172 | 5.02 |
| case_d | −2.000, −2.000 | −0.965, −0.965 | −1.054, −1.201 | −0.090, −0.236 | 0.022 | 348 | 184 | 4.66 |

- 四例均在 7.32 s 完成初始准静态基线捕获。受扰前稳态段的最大绝对估计为 0.022 mm。
- 四例的稳态总装等效偏移方向全部正确，最大绝对误差为 0.236 mm，四例均通过评分阈值。`case_d` 的 Y 轴误差最大，反映当前模型对受扰后残余倾角、实际舵机位置和名义推力近似的敏感度。
- 初始启动段每例出现 65 帧 `frozen_limited`，估计尚未建立时输出空值。36 s 施加偏移后出现数百帧 `frozen_dynamic` 与后续 `stabilizing`，全段没有在这些帧中宣称为有效更新。事件后约 4.66–5.02 s 才重新出现 `valid`，其中包含实际恢复时间和一个完整 1.5 s 准静态窗口。
- 稳态段每例有约 2385–2403 帧 `valid`。动态快速变化期间只保留上一有效值供界面显示，并将 `valid=false, frozen=true` 与原因一并返回。

### 盲估限制

- 输出是相对初始稳态零点的总装等效水平重心变化，不是绝对重心坐标，也不是单个 `rocket_body` 的局部质心覆盖值。无法分辨初稳态之前已经存在的固有重心偏置。
- 估算基于准静态小角度等效模型。输入 PWM 是发送指令，不是机械关节角测量，自身推力来自油门与名义曲线的估计，也不是推力传感器测量。SIL 未覆盖舵机间隙、结构弯曲、连杆弹性、真实 IMU 安装角误差和带载漂移。
- 动态期间算法冻结，不跟踪快速重心运动。事件后需要先结束受限和动态，再积累完整准静态窗口，因此重新有效有数秒延迟。低推力与初始未稳定段不输出伪造数值。
- 当前检验仅覆盖四条 SIL 静态 ±2 mm 偏移观测，未做实物标定或测量精度保证。若后续质量分布、舵机中位/方向或推力曲线改变，冻结名义模型必须重新声明并重做盲测，不能继续沿用本报告数值。

## 数据与相对链接

- 9° 完整报告：[limit9/report.md](./limit9/report.md)，数值汇总：[limit9/comparison.json](./limit9/comparison.json)，逐帧主要通道 CSV：[limit9/runs](./limit9/runs)。
- 12° 完整报告：[limit12/report.md](./limit12/report.md)，数值汇总：[limit12/comparison.json](./limit12/comparison.json)，逐帧主要通道 CSV：[limit12/runs](./limit12/runs)。
- 盲估契约：[cg_notes.md](./cg_notes.md)，评分结果：[blind-estimation/score_result.json](./blind-estimation/score_result.json)，独立评分脚本：[blind-estimation/score_blind.py](./blind-estimation/score_blind.py)。
- 盲估输入（中性命名，不含标签）：[case_a JSONL](./blind-estimation/case_a_observations.jsonl)、[case_b JSONL](./blind-estimation/case_b_observations.jsonl)、[case_c JSONL](./blind-estimation/case_c_observations.jsonl)、[case_d JSONL](./blind-estimation/case_d_observations.jsonl)。CSV 副本位于同目录。
- 隐藏标签仅由评分器读取：[ground_truth.json](./blind-estimation/ground_truth.json)。
- `limit9` 与 `limit12` 每份 `runs` 均含 12 条逐帧 CSV，含姿态、估计姿态、推力、油门、限幅及等效配平角，`comparison.json` 包含完整性检查、动态分段、数值与执行证据摘要。
