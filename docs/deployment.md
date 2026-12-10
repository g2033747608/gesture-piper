# Ubuntu 部署与日常遥操

本手册适用于统一启动版本，历史复盘中的旧命令不再用于日常操作。

## 网络与 SSH

Ubuntu 与笔记本接入校园网并认证，能实际 SSH 互通即可。在笔记本 PowerShell 运行：

```powershell
ssh -L 127.0.0.1:8014:127.0.0.1:8014 -o ExitOnForwardFailure=yes agilex@172.28.137.66
```

这是之前使用的校园网 IP；若变化，以 Ubuntu 的 `hostname -I` 为准。终端输入密码后保持窗口打开，该窗口同时提供 Ubuntu 命令行和网页转发。

若保留原直连网线配置，笔记本为 `192.168.50.1`、Ubuntu 为 `192.168.50.2`，可将目标地址换成 `192.168.50.2`。网页地址始终为笔记本上的 `http://127.0.0.1:8014/`。

日常笔记本与控制器直连时，建议直接使用 `ssh -L 127.0.0.1:8014:127.0.0.1:8014 -o ExitOnForwardFailure=yes agilex@192.168.50.2`。校园网地址可能变化：2026-11-24 晚上实测为 `172.28.142.149`，并非永久地址。台式机远程维护使用 Ubuntu 当前的校园网地址；更换校园网地址不需要修改工程中的 CAN 或相机配置。

## 首次部署新版本

工程目录为 `/home/agilex/piper`，不要再套一层同名目录。正常退出旧服务，备份旧代码与配置，再替换源码；保留 Ubuntu 的 `.venv`、`datasets`、`logs` 和 `.local`。不从 Windows 覆盖虚拟环境或现场相机配置。

部署范围：`collection/`、`config/`、`web/`（含模型）、`tasks/`、`scripts/`、`tools/`、`docs/`、`requirements.txt`、`README.md`；`tests/` 仅离线验证需要。必须同时移除已迁走的旧源码，避免旧命令仍然可执行。合并 `station.json` 中现场设备路径，并按参数文档迁入控制参数。

已有环境继续使用；仅在缺少环境或依赖时执行安装：

```bash
cd /home/agilex/piper
# 仅在 .venv 不存在时创建：
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
npm --prefix web ci
```

Conda 用户也可用安装了同样依赖的环境执行完整启动命令；快捷脚本固定使用项目 `.venv`。

## 每次准备与启动

主臂断电，从臂空爪、基座固定，确认从当前位置到目标初态的整臂、夹爪、相机和线缆经过的空间畅通。未使能时需有稳固支撑。程序不要求当前角度与旧停放姿态相同。

完整六关节目标来自此前真实初始化成功的记录，保存在 `config/control.json` 的 `startup.target_joint_deg`。程序读取当前六关节角度，必要时使能，然后以 `startup.sdk_speed_percent` 规定的速度、`startup.step_deg` 规定的小步插值回到目标；夹爪不主动开合。已经到目标且保持使能时不重复移动。返回途中可按 Esc 暂停并请求保持。

这是现场已清空路径上的关节插值，不是自动避障规划；末端经过的轨迹不一定是直线，也不保证全程竖直。目标角度在关节自身范围内，不能证明途中不会碰桌面、自身或周围物体。停止故障仍不自动复位。

```bash
cd /home/agilex/piper
bash scripts/start.sh
```

**重启 Ubuntu 后的 CAN 准备已包含在此命令内。** 程序先读取 `config/station.json` 中的 CAN 名称（当前为 `can1`），检查接口是否已启用：

- 已是 UP、1 Mbps 且不是只监听模式：打印 `[CAN就绪]`，直接继续，不重新配置接口。
- 接口存在但为 DOWN：打印 `[CAN准备]`，通过 sudo 配置为1 Mbps并启用。按提示输入 Ubuntu 账号密码，密码字符不显示；成功后继续使能和回初态。
- 接口不存在、已启用但配置不符或总线处于 BUS-OFF：显示具体原因并退出，不盲目重置接口或更换 CAN 编号。

这是同一个启动命令里的准备步骤，不需要每次再手动执行 CAN 命令。sudo 只用于准备系统通信接口，采集服务仍以普通 `agilex` 用户运行。若没有交互终端且 sudo 不能直接使用，程序会说明需要在 SSH 终端输入密码，而不会挂起等待不可见的输入。

等价命令：

```bash
.venv/bin/python -B -u -m collection \
  --mode live --engineering --operator operator01 --prepare-can \
  --sdk-python /home/agilex/piper/.venv/bin/python --port 8014
```

该命令主动使能并初始化。无需分别 inspect、使能、prepare，也不用手工保存参考。程序连接设备和相机后开放网页，自动显示检查→使能→控制模式→起身进度→就绪。

启动自动调用一次回初态流程，终端逐步打印进度；看到 `[初始化完成] 已到配置初态并保持使能` 才表示返回完成。若打印 `[启动未完成]`，后面会给出具体原因。现场需确认到位稳定、线缆正常，网页显示就绪。本次六关节返回方式须单独进行真机验收，不能把旧二三关节起身测试当作本次路径已验证。

2026-11-24 本次真机验证已完成：首次使能成功，但第5关节一帧约0.502°偏差触发旧0.5°路径容差，程序请求保持；将该容差改为1°并补充具体关节报错后，从当前实测位置以SDK 1%完成25个小步返回，反馈显示使能、就绪且无驱动故障。操作员确认现场稳定、网页和两路画面正常。该结果验证本次工位与路径，不代表任意姿态自动避障。网页返回按钮及其与启动流程的衔接通过离线测试，没有为测试按钮额外执行往返运动。台式机证据：`.local/checks/joint-home/accepted-result.json`，Ubuntu 会话：`20261124_000002_f8fede69`。

2026-11-24 晚上修补：启动命令加入 CAN 准备；同时发现第4关节反馈为0°时，0.162°～0.244°的小步目标会被原0.15°到位门槛卡住。当前 `startup.arrival_tolerance_deg` 与 `startup.ready_tolerance_deg` 均为0.5°，超时信息显示具体关节、实测、目标和误差；目标角度、SDK 1%初始化速度及遥操速度保持原配置。此处是到位精度容差，不是修改关节自身活动范围。

## 网页操作

在笔记本 Chrome 打开 `http://127.0.0.1:8014/`，点击“启动人手摄像头”，张掌绑定，切换原控制手势后点击“启用遥操”。

- ILoveYou 控制 XY 平移。
- 张掌或握拳控制 Z 升降；当前夹爪固定，不自动开合。
- 无有效手势时沿用 paperA 的保持与恢复逻辑。
- Esc 或“停止并保持”撤销遥操，正常情况下请求使能保持，再次移动需手动启用。
- 遥操结束先按 Esc，若有录制先保存或放弃本条，再点击“回初态（会运动）”。它复用启动时的六关节返回流程；已有使能不会重复开关，到位后等待你重新启用遥操。无需退出或重新运行程序。

页面显示启动进度、实测/目标 XYZ、传输延迟、反馈年龄和具体暂停原因。正式录制尚未验收解锁，不以改 `commissioned` 代替功能验收。

## 修改参数与结束

```bash
cd /home/agilex/piper
nano config/control.json
.venv/bin/python -B -m json.tool config/control.json >/dev/null
```

修改后正常退出并重启加载，网页显示配置版本。只改台式机文件不会改变 Ubuntu 正在使用的参数。

结束时先暂停，再点击“退出采集”或终端 Ctrl+C。程序关闭通信，不主动失能、清除故障或回零；保持依赖驱动和供电。“回初态”返回的是任务准备姿态，不是最低停放姿态；断电前仍应放到稳定承托位置，本版本没有自动回停放功能。

## 按需排查

如果遇到旧版的 `['can1' Interface __init__ ERROR]`，先看最新 `bridge.log` 的具体原因。2026-11-24 的实际原因是 Ubuntu 重启后 `can1` 为 DOWN；这与笔记本已成功登录 SSH 是两个独立环节。新版会在启动前准备 CAN，并在 SDK 报错时保留具体原因。

仅检查 CAN（不使能、不运动）：

```bash
cd /home/agilex/piper
.venv/bin/python -B -m collection.can_setup
```

仅准备 CAN（可能提示 sudo 密码，仍不使能、不运动）：

```bash
.venv/bin/python -B -m collection.can_setup --activate
```

应看到接口 UP、速率1000000。`ERROR-ACTIVE` 是 CAN 正常参与通信的状态名称，并不等于机械臂故障。不要把 `can1` 随意改成 `can0`，也不要在采集程序运行时直接把接口设为 DOWN。USB 接口或接线改变后，应重新核对接口与实物的对应关系。

网页 HTTP `200` 是成功，静态文件 `304` 是正常缓存；相机 `503` 表示当时没有可用画面，需结合网页相机状态判断，不能据此认为 SSH 或 CAN 初始化失败。

服务运行时，在另一终端查看状态，不另开 CAN 控制器：

```bash
cd /home/agilex/piper
.venv/bin/python -B -m tools.inspect
```

服务未运行时可加 `--standalone` 单独读取。独占锁报错时先正常退出旧服务，不删除锁。`tools/` 的原使能、恢复和小步测试仅用于专门调试，不参与正常启动。

工程练习日志：`.local/checks/logs/<会话>/`。会话资料和本次 `runtime_reference.json`：`.local/checks/datasets/single_pick/<会话>/`。

## 2026-11-27 本地平滑版本的新增依赖

本次源码已准备同步Ubuntu，保持现场初态和其他调参。实际控制桥使用的Python环境需要：

```bash
python -m pip install -r requirements-motion.txt
```

此文件固定`ruckig==0.12.2`，不能只拷贝control.json；collection、web及配置必须配套。本地下载目录的startup.target_joint_deg仍是该下载文件原值，不能覆盖真机另行保存的初态；迁移时保留真机现场初态和station.json。

依赖缺失时控制桥会在连接CAN前报错，不自动回退到无jerk的旧控制器。离线测试环境与真实Piper环境分开，不运行live启动来验证代码。新算法及68°反馈触限保持仍需现场验证响应与停止距离。
