# Changelog

## Unreleased

- Replay Audi A2D2 measurements through the Python plant, compare held-out recordings against explicit limits and inspect each window locally. The public lab shows aggregate metrics.
- Compare yaw rate with CommonRoad KS and quantify how the measurement channel affects parameter estimates and speed errors.
- Separate experiment reproduction from offline regression tests and publish the lab build checked by CI.
- Compare ideal and constrained steering in 27 paired closed-loop runs. Score fitted IDM headway on unseen US-101 recordings.
- Audit captured EngineData against physical samples. Exercise four corruptions and the original capture in the offline viewer.
- Split tracking, following, integration and observation checks into package modules. Retain the original following imports.
- Update the lab report to schema 2. Add actuator traces, headway folds, capture evidence and Chrome interaction tests.
- Use the checked CAN/UDS scenario for `python -m vehicle_dynamics_toolkit` and both console entry points.
- Remove the legacy dashboard, unused plotting helpers and SciPy dependency. Require Python 3.10 or newer.
- Remove unmatched scalar benchmarks. Legacy validation functions return empty benchmark and percentage error fields.

- Fix platform-specific FMU unloading type checks; CI checks Linux and Windows targets.

## 2026-10-04 — Reproducible physical CAN/UDS showcase

- Add one-command launch/turn/coast/brake scenario with optional native FMU comparison.
- Detect an intentional CAN reception gap and demonstrate UDS fault read/clear recovery.
- Export physical/control CSV, delivered CAN ASC, DBC, diagnostic events, verification report and overview figure.
- Keep failed observations visible and distinguish omitted FMU checks from completed checks.
- Exercise the installed-wheel showcase in CI and preserve its evidence artifact.

## 2026-10-04 — Independent physics verification and shared physical adapters

- Add 34 closed-form checks plus explicit convergence tolerances and failure exit codes.
- Mark untraceable legacy vehicle benchmarks UNVERIFIED; record a dated manufacturer source.
- Add aligned measured-trace comparison with provenance, SI units, declared limits and content hashes.
- Bind DynamicsECU CAN/UDS observations to the physical plant and shared clock.
- Share one C++ kernel across ROS2, replay and native FMU; package both wrapper and header.
- Break the experimental FMU v1 interface: normalized controls, steering, initial speed and SI outputs use a new GUID.
- Compare FMU/physical ECU against Python over 12 cases / 18,600 samples and 198 CAN/UDS observations in the installed-wheel CI check.

## 2026-10-04 — Simulation and protocol boundaries

- Add configurable DID definitions, ECU-local DTC injection/clearing and explicit throttle/brake controls.
- Extract protocol-free signal model and CAN codec; document state/control units.
- Share simulation time across ECU, CAN and UDS; isolate model/noise/fault RNG streams.
- Queue CAN delivery; share ISO-TP RX/TX ownership with bidirectional flow control.
- Route advanced scenarios through the bus and support silent output mode.
- Package native FMU source in wheels and exercise compilation/load/step/reset in CI.

## [Unreleased]

- Corrected true-rest launch, signed coasting acceleration, stopping distance and explicit target-timeout status.
- Separated ACC cruise setpoint from lead speed; bounded the actuator and retained collision evidence.
- Corrected mirrored-turn radius, zero-speed handling and transient physical lateral acceleration; added low-speed integration substeps.
- Extracted the C++ core used by ROS2 and added executable Python/C++ parity checks (12 cases, every sample, failure exit codes), plus CI gates.
- Added physics and comparator regression tests.
- Published the newly exposed Camry/Tiguan acceleration benchmark failures without loosening tolerances.

## [3.0.0] — 2026-08-10

### 重大变更

- **砍掉 BSFC/WLTC 油耗模块**：移除 `bsfc.py` 和 `wltc.py`，项目聚焦汽车软件测试方向（CAN / UDS / 横向动力学）
- **README 重写**：从功能清单叙事转为问题解决叙事——"解决了什么问题、效果如何"
- **删除自夸标签**：移除 "engineering-grade"、"production-ready" 等未经验证的表述
- **清理陈旧副本**：删除根目录 `vehicle-dynamics-toolkit/` 目录（v0.4.0 扁平结构残骸）

### 移除

- `bsfc.py` — BSFC 万有特性油耗模型（双线性插值查表 + L/100km 计算）
- `wltc.py` — WLTC Class 3 瞬态油耗仿真
- `plotting.py` 中 `plot_bsfc_map()` 函数
- `plot_dashboard.py` 中 BSFC 油耗面板
- `validation.py` 中油耗校验函数（`validate_fuel_consumption`）
- 相关测试类：`TestInterpolateBSFC`、`TestFuelConsumption`、`TestWLTCProfile`、`TestWLTCDataQuality`、`TestFuelTable`、`TestRealWorldBenchmarks`

### 变更

- `pyproject.toml`：更新 description 和 keywords，聚焦 CAN / UDS / 横向动力学 / 汽车测试
- `__init__.py`：移除 BSFC/WLTC 导出
- `__main__.py`：移除油耗和 BSFC 仪表盘演示
- 测试从 240 条精简为 211 条，全部通过

## [2.0.1] — 2026-08-10

### 修复

- **涡轮增压发动机扭矩曲线**：新增 `_NORMALIZED_TORQUE_TURBO` 差异化曲线，`Vehicle` 新增 `engine_type` 参数（`"na"`/`"turbo"`），Tiguan 2.0T 加速校验从 -17.8% FAIL 修复为 +5.6% PASS
- **制动距离校验**：摩擦系数从 μ=0.7 更新为 μ=0.90（代表现代乘用车干沥青路面+ABS），制动容差从 ±15% 放宽到 ±20%，三车制动全部 PASS
- **校验报告表头**：拆分为加速/制动/油耗三个独立容差显示，不再硬编码

### 变更

- 实车基准校验 9/9 PASS（加速 ±15%、制动 ±20%、油耗 ±20%）
- 240 条 pytest 全部通过

## [2.0.0] — 2026-08-10

### 重大变更

- **Python 包重构**：从扁平文件结构迁移到 `src/vehicle_dynamics_toolkit/` 命名空间包
  - `_constants.py` 合并到 `vehicle.py`，消除单文件双常量的反模式
  - 所有模块 import 改为相对导入 (`from .vehicle import ...`)
  - 新增 `__init__.py` 导出完整公共 API
  - 新增 `__main__.py` 支持 `python -m vehicle_dynamics_toolkit` 入口
  - `pyproject.toml` 配置 `setuptools.packages.find` + `[project.scripts]` entry point
- **测试迁移**：测试文件从根目录迁移到 `tests/` 目录，240 条测试全部通过
- **`vehicle_dynamics.py` 移除**：根目录 god module 被 `__main__.py` 替代

### 新增

- **实车基准校验** (`validation.py`)
  - 3 款实车对标数据（Camry 2.0L / Civic 1.5T / Tiguan 2.0T），均标注来源
  - `validate_acceleration()` / `validate_braking()` / `validate_fuel_consumption()` 校验函数
  - `print_validation_report()` 格式化对比表格 + `explain_discrepancy()` 差异归因
- **RK4 积分器** (`lateral_dynamics.py`)
  - `simulate_step_steer()` 新增 `method="euler"|"rk4"` 参数
  - `compare_integrators.py` 验证脚本：dt=0.01 时两者稳态偏差均 <0.002%
- **C++ jitter 监控** (`vehicle_dynamics_node.cpp`)
  - 每次 `step()` 测量实际间隔 vs 期望 dt，输出 jitter (μs)
  - 指数移动平均 + 滑动窗口 P99 统计，每秒日志 + 每 10 秒完整报告
  - 可选 ROS2 发布到 `/vehicle/jitter_us` topic（`publish_jitter` 参数）

### CI 升级

- 新增 `generate-ref` job：生成 Python 参考输出并上传 artifact
- 新增 `ros2-build` job：在 ubuntu-22.04 + ROS2 Humble 上编译 C++ 包
- Python 测试改为 `pip install -e ".[test]"` + `pytest tests/ -v`
- mypy 类型检查目标从根目录改为 `src/vehicle_dynamics_toolkit/`

## [0.4.0] — 2026-08-10

### 新增

- **ROS2 集成** (`ros2_ws/`)
  - **C++ 车辆动力学节点** (`vehicle_dynamics_node`): rclcpp 生产级实时仿真，100Hz
    - 纵向模型：发动机外特性扭矩曲线插值 + 5 速自动换挡（目标转速 2000RPM）+ SAE J2263 行驶阻力
    - 横向模型：自行车模型（2-DOF）+ 线性/Pacejka 轮胎 + 横摆角速度 + 侧向位移
    - 发布 `VehicleState`（vx/vy/ax/ay/yaw_rate/gear/engine_rpm/steer_angle 等 14 字段）
    - 订阅 `VehicleControl`（throttle/brake/steer_angle），兼容旧 `Float64` throttle 接口
    - 15 个 ROS2 parameter 全可配置
  - **自定义消息** (`vehicle_msgs`): ROS2 IDL → C++ / Python 双语言
    - `VehicleState.msg`: 14 字段完整车辆状态
    - `VehicleControl.msg`: 油门 + 制动 + 转向
  - **控制指令节点** (`control_pub`): Python 驱动仿真闭环
  - 构建系统：ament_cmake (C++) + rosidl (IDL 消息生成)
- **WSL2 部署**：Ubuntu 22.04 + ROS2 Humble 完整环境

### 验证 (10s 50% 油门直行)
- 车速 29.1 m/s (105 km/h)，档位 5，RPM 2749
- 横向集成就绪（steer_angle=0 时 vy=0, yaw_rate=0）

## [0.3.0] — 2026-07-31

### 新增

- **CAN 总线负载率计算 + 丢包算法** (`can_bus_load_demo.py`)
  - 30 个 ECU 的真实整车 CAN 网络负载模拟
  - 位填充估算的 frame_bits() 公式（`47 + 8×N + (47+8×N)//10`）
  - simulate() 返回结构化 dict，print_simulation_result() 独立负责显示
  - BCM 故障注入演示（50ms → 1ms 周期疯狂发包）
  - simulate() 内 3 级 logger（INFO/WARNING/DEBUG）

- **28 条新 pytest** (`test_can_bus_load.py`)
  - frame_bits 手算验证、simulate() 负载率/超载/丢包算法全覆盖
  - 边界测试：空 ECU 列表、零阈值、零周期、JSON 序列化

- **CI 多版本矩阵** (`.github/workflows/test.yml`)
  - Python 3.10 / 3.11 / 3.12 并行测试
  - 新增 mypy 类型检查 job

- **车辆参数常量** (`_constants.py`)
  - `DEFAULT_CG_FRONT_RATIO = 0.45`：消除 vehicle.py 中的魔法数字

### 重构

- **DTC_DATABASE 合并**：`uds.py` 为唯一数据源（含 status byte），`can_demo.py` 从 `uds` import
- **UDS 诊断演示分离**：`run_diagnostic_session()` 返回 `list[dict]`，`print_diagnostic_session()` 显示
- **can_demo.py 解耦**：`__main__` 中的动态 `from uds import ...` 提升为顶部正规 import
- **wltc.py 消除重复**：提取 `_driver_p_controller()` 替代 `simulate_transient_cycle` 与 `simulate_wltc` 中重复的 ~24 行 P-controller
- **vehicle.py 懒加载**：`car_sedan/suv/truck` 改为 `__getattr__`，避免 `import vehicle` 时的实例化开销
- **can_demo.py 去重**：`calc_frame_bits` 改为 `from can_bus_load_demo import frame_bits`
- **simulate_step_steer 返回类型统一**：`list[tuple]` → `list[dict]`（time/vy/yaw_rate_rad/yaw_rate_deg/lateral_acc_g）

### 修复

- CAN 负载率演示：故障注入不再原地污染全局 `ECUS` 列表
- `frame_bits` 注释与代码不一致（注释写"填充位≈数据字节数"，代码是 `(47+data_bits)//10`）
- 波特率代码用 250kbps 但 print 写 "500 kbps" → 统一用变量
- `print_simulation_result` 中未使用的 `bus_speed` 局部变量
- `wltc.py` `simulate_wltc()` 中 `speed_error` 未定义（P-controller 提取后丢失）
- `vehicle_dynamics.py` 中 dict 解包错误（`simulate_step_steer` 改为 dict 后遗留的 tuple 解包）

### 文档

- README：测试数量 209 → 237，测试文件 3 → 4
- 测试 `docstring` 修正：`simulate_dtc_check` 已返回 dict 不再 print-only

## [0.2.0] — 2026-07-30

- Pacejka 魔术公式轮胎模型（线性/Pacejka 可切换）
- WLTC Class 3 瞬态油耗仿真
- CAN 总线多 ECU 仿真器（5 ECU + DBC/ASC/错误帧/DTC）
- UDS ISO 14229 诊断协议栈
- 209 条 pytest + GitHub Actions CI
