# 动力学修复与跨语言验证

## 修复范围

物理模型已修复起步、滑行、停车、ACC 和横向输出。当前新增独立解析基准验证，并通过 DynamicsECU 和原生 FMU 接通物理状态、控制输入与 CAN/UDS。C++ 核心由 ROS2、回放器和 FMU 共用。

- `calc_wheel_force`：静止给油时，一挡使用怠速扭矩；这是简化滑动离合器假设，未模拟真实离合器或变矩器。
- `calc_acceleration`：行驶时保留负加速度，静止时阻力不能导致倒车；新增 `brake` 参数，最大制动输入对应 0.8g。
- `simulate_acceleration`：从 0 开始，包含 t=0 状态；返回 `reached_target` 和 `status`，120 秒超时不能冒充达标时间。最终时间步截断到目标速度事件。
- ACC：巡航设定速度独立于前车速度；IDM 仍是控制律，实际执行加速度限制在默认 [-8, 1.4] m/s²。`acc_ms2` 为当前采样点之后的指令，速度不再瞬间归零。碰撞以负间距和 `collision_s` 保留。
- 稳态转向：半径始终为非负大小，方向由横摆角速度符号表示；停车半径为无穷大，临界失稳速度及以上拒绝稳定解。
- 瞬态侧向加速度：`ay = dvy/dt + vx*r = (Fyf+Fyr)/m`。`vx*r` 单独使用只适合稳态；`dvy/dt` 单独使用不是实际侧向加速度。
- 转角为前轮转角，不是方向盘转角；长度 m、时间 s、速度 m/s、角度 rad（名称包含 deg/kmh 的接口除外）。

## 自动对比的运行方式

在仓库根目录安装 `python -m pip install -e ".[test]"`，并准备 C++17 编译器。

```bash
python -m pytest tests -q
python scripts/compare_py_cpp.py --check
```

Windows 可以使用 MinGW/Clang，或 `--compiler` 指向 Zig 的 `zig.exe`。带空格的路径需要引号。编译器及依赖不包含在 Git 源码中。

```bash
python scripts/compare_py_cpp.py --check --compiler "path/to/zig.exe"
```

也可以使用 ROS2 包构建出来的可执行文件：

```bash
colcon build --base-paths ros2_ws/src --packages-up-to vehicle_dynamics_node uds_server
python scripts/compare_py_cpp.py --check --runner install/vehicle_dynamics_node/lib/vehicle_dynamics_node/dynamics_runner
```

输出在 `build/parity/`：`inputs.csv` 是共同输入，`python.csv` 和 `cpp.csv` 是逐步状态，`report.json` 包含最大绝对误差和首批失败位置。

若只比较已有结果：

```bash
python scripts/compare_py_cpp.py --compare build/parity/cpp.csv --ref build/parity/python.csv
```

旧脚本打印的 `--parse-bag` 从未实现，现不再建议使用。`--generate --output` 接受输出目录并生成 CSV，而非旧版 JSON 文件。

## 计算与时间约定

Python 参考是 `simulation.py`，调用修复后的纵向和横向函数。C++ 实现在 `native/dynamics_core.hpp`，ROS2 节点与回放器共同包含这个头文件，节点中不再保留第二套公式。

每个控制样本作用于一个固定步长，输出记录是推进后的状态，首条时间是 dt。纵向在停车发生于步长内部时按停车时间计算距离；`ax` 为该步速度变化除以 dt。位置采用世界坐标，转向时 x/y 都进行坐标变换。

The current linear bicycle plant uses 16 backward Euler substeps per held input up to 0.5 m/s, solving for lateral speed and yaw rate normalized by forward speed. From 0.5 to 1 m/s it linearly interpolates between the implicit and substepped explicit solutions of the same equations. Above this interval it uses only the explicit solution. At a stop the plant sets lateral speed and yaw rate to zero and integrates the incoming curvature over the distance traveled. These numerical thresholds control stiffness and have no tire calibration significance.

For Python step steering, the default linear Euler path shares that solver. RK4 and Pacejka retain their separate substep integration. In calc_step_steer_response the default record lasts three seconds. Set duration_s to extend it. The last 0.5 seconds must have both |dvy/dt| at most 0.001 m/s^2 and |dr/dt| at most 0.001 rad/s^2 for tail_settled. For Pacejka, steady_state_source is numerical_tail only when this screen passes. Otherwise the steady values are None and the transient final values remain available. For linear tires, the analytical equilibrium is independent of transient settling. The screen does not prove asymptotic stability or validate measured tire behavior.

The [R3 regression protocol](validation-r3.md) separates numerical error from historical data fit. At 0.5 m/s an instantaneous 0.1 rad steering step initially requests 8,000 N through the linear front tire. The resulting 5.33 m/s^2 is the zero-time limit of this model. A 100 ms ramp produces a much lower peak. With substeps, endpoint ay uses the final axle forces, while the change in vy divided by the whole step is an interval average.

For a Python step response, first_slip_warning_s marks the first sample above 5 degrees of absolute linearized axle slip. first_lateral_dominance_s marks the first sample with |vy| greater than vx. Both may be None. These checks remain separate from tail_settled. At large angles the slip proxy may even exceed 180 degrees and cannot be interpreted as a physical angle. The returned state is not clipped. Explicit lateral integration requiring more than 100,000 substeps in a single call raises ValueError before the loop. Shorter steps can reduce work per call but do not necessarily reduce total work.

测试六种工况，每种 dt=0.01 和 0.005 秒，共 12 组、18,600 个样本：静止起步、滑行、制动、左转、右转、转弯制动至停止。相对容差为 0.1%，绝对容差为 1e-6（各字段 SI 单位），判定使用 `abs(actual-reference) <= atol + rtol*abs(reference)`；挡位必须完全一致，时间误差不超过 1e-9 秒。

空结果、缺列、缺样本、重复/错序样本、NaN/Inf、超差均不能通过。CI 同时构建 ROS2 动力学及 UDS 包，并使用 ROS2 包构建的回放器再做一次对比。

## 独立物理基准

`python scripts/validate_physics.py` 输出 `build/physics/report.json`，34 项检查
记录单位、预期值、实际值、误差和固定容差。预期值不调用生产代码的受力或积分函数：

- 无阻力匀速：v=v0，x=v0*t。
- 仅滚阻滑行/停车：a=μg，v=max(v0-a*t,0)，距离按实际运动时间积分。
- 仅空气阻力：k=ρ*Cd*A/(2m)，v=v0/(1+k*v0*t)，x=ln(1+k*v0*t)/k。
- 仅制动：a=0.8g*brake，停车距离 v0²/(2a)，包含步长内停车。
- 线性自行车稳态：r=v*δ/[L+(m/L)*(b/Cf-a/Cr)*v²]，
  vy=b*r-m*v²*r*a/(L*Cr)，ay=v*r；三个速度、左右两个方向。
- 空阻积分步长 .02/.01/.005 s，误差随步长减半呈一阶收敛。

使用模型约定 g=9.8 m/s²、ρ=1.225 kg/m³。匀速/恒减速度容差只允许浮点误差；
空阻容差允许显式欧拉截断误差；稳态转向在无纵向阻力、小转角下持续 10 s。
这些验证只适用于上述假设，不代表轮胎非线性、急转或实车标定精度。

## 停车步界与浮点融合回归

`scripts/check_stop_boundaries.py` 以同一组输入分别运行 Python、独立 C++ 核心和 FMI 2.0 动态库。无需 ROS 或第三方 Python 包。每个运行目录保存输入、原生输出和 `report.json`，失败时进程返回非零。使用支持下列选项的 GCC 或 Clang，Windows 也可以将编译器路径指向 Zig 0.13 的 zig.exe。

~~~powershell
$run = Join-Path 'D:\Codex-Output\Builds' ('vdt-stops-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $run | Out-Null
$env:TEMP = $env:TMP = $run
$env:ZIG_GLOBAL_CACHE_DIR = Join-Path $run 'zig-global'
$env:ZIG_LOCAL_CACHE_DIR = Join-Path $run 'zig-local'
$compiler = 'zig.exe'
foreach ($mode in 'off', 'fast') {
    python scripts/check_stop_boundaries.py --compiler $compiler --mode $mode --output "$run\$mode"
    if ($LASTEXITCODE -ne 0) { throw "stop check failed ($mode)" }
}
~~~

Linux 例子为 `python3 scripts/check_stop_boundaries.py --compiler g++ --mode fast --output build/stops-fast`，另用 `--mode off` 和独立目录复核。CI 的 `stop-boundaries` 作业对两个平台分别执行两种配置。`off` 使用 -O2 -ffp-contract=off，`fast` 使用 -O3 -march=native -ffp-contract=fast。后者允许编译器融合乘加，未开启全局 fast-math。实际是否融合取决于目标 CPU 和编译器。两个配置同时改变优化级别，定位原因需在相同优化级别下单独切换融合。

默认车零油门直线制动。6 个步长、100 个制动量，每组取单步停车边界及上下相邻的二进制浮点值，共 1800 例。参考计算独立按双精度依次舍入滚阻、风阻和制动力，再以有理数计算步首速度减去减速度与步长的乘积。逐例精确检查末速、挡位及转速，负余速按禁止倒车约束取零。R8 中即使末速差约 1e-16 m/s，也会改变空挡和一挡的判定。此专项比常规轨迹容差严格，不改变原有门槛。FMI 动态库接口检查不代替打包、标准符合性或实车验证。

## 分段续算、重新初始化与观测值

- 连续分段应保留原模型、命令次序和步长。Python 整模型 deepcopy、同版本本机自有对象的 pickle 往返及 C++ 完整模型值复制可保留积分低位。测试仅说明当前实现的行为，不提供跨版本存档格式。不要反序列化不可信的 pickle。
- `DynamicsModel.step` 的返回值、`DynamicsState` 和 ECU 的 snapshot 是观测数据。用其中的 vx 创建新模型会从该舍入值重新积分，时间、位置和补偿重新初始化。示例为关闭滚阻及风阻、半制动、步长 1/64 s，初速取计算的减速度数值。第一步后按公开速度重启，随后 63 步的正确参考以该公开速度为初值；连续模型的正确参考以最初速度为初值。两者可能在零速边界给出不同挡位。回归分别对照各自初始条件，不要求出现差异。
- `FMUPlant.initialize` 调用 fmi2Reset 并按指定初速和起始时间重建模型，适合开始新工况。暂停后直接在同一实例继续 doStep 可保留状态。模型描述的 canGetAndSetFMUstate 和 canSerializeFMUstate 均为 false，未提供 FMI 状态保存、恢复和跨进程回滚。UDS 的应答也不代表物理模型重置。

## 物理状态与协议/FMUs 联调

```bash
python scripts/check_fmu_install.py --compiler c++ --output build/fmu/report.json
```

相同六种工况、两种步长共 18,600 个样本，逐字段对照 DynamicsModel、DynamicsECU
和原生 FMU；每组首步及每 100 步进行 CAN/UDS 读取，共 198 次。车速 CAN/UDS
编码精度为 0.01 km/h；RPM 的 CAN 精度为 0.25、UDS 精度为 1。量化误差不当成
物理模型误差。其他状态沿用上述 0.1% + 1e-6 容差，挡位精确相等、时间误差
不超过 1e-9 s。FMI 非法输入、错时、未初始化推进、终止后推进和重置同时检查。

FMU 是默认参考车辆，不支持任意 Python Vehicle 参数导出。新版控制输入 0..1，
新增转角、初速度和 SI 状态，旧版 FMU 需重建。温度/SOC/噪声轮速等仍是辅助信号。
CAN 延时期间物理 ECU 在下次观察或推进时持有上一控制追赶共享时钟，详见架构说明。

## 实车数据与来源

The former Camry, Civic and Tiguan comparisons lacked matching trim, source and test conditions. The scalar summaries now leave benchmarks and percentage errors empty. Only aligned measurements can support an accuracy claim.

`validation.PUBLISHED_SPECIFICATIONS` 记录 [大众官方技术规格](https://www.volkswagen-newsroom.com/en/the-new-tiguan-allspace-test-drives-7543/technical-data-7556)
中的 2021 Tiguan Allspace 1.5 TSI 110 kW 六挡手动版本、发布日期和核验日期。
其中 0–100 km/h 为 10.3 s；该页没有完整传动比、外特性扭矩曲线及轮胎参数，
缺失项显式列出。厂商规格不能替代连续实测日志，不能据此宣称车型已标定。

实测对照入口：

```bash
python scripts/compare_measured_trace.py --reference measured.csv --actual simulated.csv --metadata measurement.json
```

两个 CSV 都含 `t`（秒）和要核验的 SI 字段，时间严格递增、样本数相同，
时间差不超过 1e-9 s。拒绝空文件、缺列、重复/错序时间、NaN/Inf，禁止隐式删样本
或插值。JSON 需提供以下结构，数值阈值由试验要求预先确定：

```json
{
  "kind": "measured",
  "source": "试验报告编号、实测日志路径或来源链接",
  "vehicle": "年份、车型、配置",
  "configuration": {"mass_kg": 1500, "input_log": "试验控制输入日志"},
  "conditions": {"road": "实测路面", "payload_kg": 0, "tire": "型号/压力", "temperature_degC": 20},
  "units": {"vx": "m/s", "yaw_rate": "rad/s"},
  "limits": {
    "vx": {"max_abs_error": 0.5, "rmse": 0.2},
    "yaw_rate": {"max_abs_error": 0.02, "rmse": 0.01}
  }
}
```

上面只是字段格式和阈值示例，不是实际车辆记录或项目达标要求。报告计算最大绝对误差、
RMSE、逐字段判定和两个 CSV 的 SHA-256，保留来源声明。来源由调用者提供，程序
不会自动认证其真实性；模型必须复用相同车型参数、工况和控制时间线。
[NGSIM trajectories](../lab/README.md) evaluate following behavior only. The [Audi A2D2 road test](road-test.md) exercises the integrated Python plant on independent recordings and feeds aligned CSVs through this comparator. Both test recordings exceed the speed and yaw-rate peak limits. Full vehicle accuracy remains `NOT_VALIDATED`.

## 证据的边界

独立解析基准说明约定的物理方程和数值方法满足这些受控工况；跨语言及适配器一致性
说明物理结果经不同接口读取时没有被另一套信号公式替换。它们都不是实车验证。

本地 Windows 已执行 pytest、mypy、C++ 核心回放和原生 FMU/CAN/UDS 联调；
报告存放在 build 下，不提交编译产物。完整 ROS2 节点构建、话题通信、ROS bag、
调度截止时间、非默认车型与真实试验精度仍需各自的验证。

## Reproducing the historical Audi tests and testing the current plant

From the checkout root, use a Python environment with the project test dependencies. The historical command needs the Git object for cf12bbbc69e0c5b50a623492683471523f6c927e. It creates a new directory, copies the unmodified protocol files and tests, verifies the imported package location and runs the original tests with the pinned plant. It never regenerates locks. See [P0](p0.md) and [Blind5](blind5.md) for the original cached inputs and optional dependencies.

~~~powershell
$run = Join-Path D:\Codex-Output\Builds ("vdt-" + [guid]::NewGuid())
New-Item -ItemType Directory $run | Out-Null
$env:TMP = $env:TEMP = $run
$env:PYTHONDONTWRITEBYTECODE = "1"
$env:ZIG_GLOBAL_CACHE_DIR = Join-Path $run "zig"
$env:ZIG_LOCAL_CACHE_DIR = Join-Path $run "local"
$env:PYTHONPATH = "$PWD\src;$PWD"
python scripts/check_frozen_audi.py "$run\audi"
# Optional raw replay with verified Audi caches from the two linked documents.
# Set $semantic, $a2d2 and $blind5 to the three respective cache directories.
if ($LASTEXITCODE -ne 0) { throw "Frozen verification failed" }
if ($semantic -and $a2d2 -and $blind5) {
    Push-Location "$run\audi" -ErrorAction Stop
    try {
        $env:PYTHONPATH = "$PWD\src;$PWD"
        python -m lab.p0 blind --cache $semantic --output "$run\blind.json"
        python -m lab.p0 development --cache $a2d2 --output "$run\dev.json"
        python -m lab.blind5 --cache $blind5 --output "$run\fresh-blind5.json"
    } finally {
        Pop-Location
        $env:PYTHONPATH = "$PWD\src;$PWD"
    }
}
# Current plant. The example uses a C++17 compiler on PATH.
python -m pytest -p no:cacheprovider -q tests/test_plant_limits.py tests/test_dynamics_regressions.py
python scripts/compare_py_cpp.py --check --output "$run\parity"
python scripts/check_fmu_install.py --output "$run\fmu.json"
python -m pytest -p no:cacheprovider -ra
~~~

The last command deliberately includes the original protocol tests. On a changed plant, test_frozen_source_and_original_origins and test_device_split_and_lock reject the changed source fingerprint. Keep these failures visible. Passing the frozen tests in the historical environment provides no empirical validation of the new plant.
