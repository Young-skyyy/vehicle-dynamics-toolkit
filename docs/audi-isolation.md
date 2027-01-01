# Audi 离线回归的两套版本

本地分支 `delivery/vdt-frozen-current-20270101` 保存 225 文件交付快照和后续测试隔离修复。两个版本共用原评估口径。没有更改车辆、仿真、模型参数、协议源码或旧锁，也没有重新评分原始实车数据。

| 用途 | 内核 | 协议和用例 |
|---|---|---|
| 历史复验 | cf12bbbc69e0c5b50a623492683471523f6c927e 的完整 src/vehicle_dynamics_toolkit | 978531eb9c1a158962afd87fce00c2dbfb0cff2a 的协议、原锁、汇总及原 7 项测试 |
| 当前行为回归 | 当前分支的 60 个包文件（快照后仅修复类型与 ECU 适配） | 当前分支的测试、原协议、独立源码清单 lab/data/current-audi-source.json |

旧内核提交本身没有后来的 P0 与 Blind5 协议。历史复验需要上述两个对象。只取其中一个检出，不能单独组成完整历史测试目录。请保留完整本地 Git 克隆。缺对象、浅克隆或只有源码 ZIP 时，历史提取会失败，不能回落到已安装的当前版本。

## 在独立目录检出和安装

以下 PowerShell 例子从原本地仓库运行，要求 Git、标准 Windows x64 CPython 3.14 和上次交付的离线 wheels。其他平台按 pyproject.toml 安装 test 和 experiment 依赖。请在 D 盘使用新目录，避免覆盖已有工作树。若上次交付包已另行解压，仅需替换 wheels 路径。

~~~powershell
$wheels = 'D:\Codex-Output\Builds\vdt-handover-1798791949375\VDT\wheels'
$d = "D:\Codex-Output\Builds\vdt-audit-$([guid]::NewGuid().ToString('N').Substring(0,8))"
New-Item -ItemType Directory $d | Out-Null
$env:TMP = $env:TEMP = $d
$env:MPLCONFIGDIR = "$d\mpl"
$env:PYTHONPATH = ""
$env:PYTHONDONTWRITEBYTECODE = "1"
$env:PIP_NO_CACHE_DIR = "1"
$env:PIP_NO_INDEX = "1"
git clone --no-hardlinks --single-branch -b delivery/vdt-frozen-current-20270101 . "$d\current"
Set-Location "$d\current"
python -m venv "$d\env"
$py = "$d\env\Scripts\python.exe"
& $py -m pip install --no-index --find-links $wheels setuptools
& $py -m pip install --no-index --find-links $wheels --no-build-isolation ".[test,experiment]"
& $py -m pip check
~~~

## 检出历史组合并运行

~~~powershell
& $py scripts/check_frozen_audi.py "$d\historical"
~~~

指定一个不存在的目录。程序用 git archive 从固定对象分别检出历史包和原协议、测试，在全新解释器中优先导入该组合，逐一检查已加载的 lab 和车辆模块来源，执行两项锁校验及全部七项原测试。七项都必须通过。历史目录由命令生成，不要在普通已安装环境里直接从此目录裸跑 pytest，以免错误导入其他版本。重跑请指定另一个新目录。

## 运行当前检出

~~~powershell
& $py -m pytest -q -s tests/test_p0.py::test_frozen_source_and_original_origins tests/test_blind5.py::test_device_split_and_lock
& $py -m pytest -q tests/test_audi_isolation.py
& $py -m pytest -q -rfEs
& $py -m pytest -q -rfEs reproduction
& "$d\env\Scripts\vdt.exe" physics
& "$d\env\Scripts\vdt.exe" steer
& "$d\env\Scripts\vdt.exe" replay --controls examples/paired-yaw.csv --config examples/paired-yaw.json --output "$d\yaw.json"
~~~

每个原目标独立执行一次完整历史验证。主进程检查当前源码集合、内容和已导入模块，并核对 P0 非源码字段、成员划分和当前源码指纹。独立清单按原协议归一化 CRLF 后计算 SHA-256，覆盖包源码、协议、旧锁和发布汇总。清单摘要固定在校验脚本。篡改用例使用临时副本。清单用于检测版本漂移，无法替代可信提交或签名。

当前版必须继续拒绝原历史锁。三个原内核文件 vehicle.py、simulation.py、lateral_dynamics.py 与历史版不同。当前测试另执行滑窗起点、踏板历史、回放误差、设备选择、有效方向及缺帧行为断言。历史原测试的通过与当前版行为回归分别记录，均不能据此声称当前版已获历史盲测认证或实车精度提升。旧 docs/p0.md 和 docs/blind5.md 的原始数据评分命令不属于此离线验收。
