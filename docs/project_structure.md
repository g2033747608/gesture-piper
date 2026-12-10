# 实际项目目录与职责

日常只执行 scripts/start.sh；tests 和 tools 中的专项检查不随启动运行。所有路径相对 Piper 工程根目录。

| 文件 | 一句话职责 |
|---|---|
| `.gitignore` | 排除环境、日志和数据等生成内容。 |
| `README.md` | 说明项目入口与当前验收状态。 |
| `collection/__init__.py` | 声明 Python 包。 |
| `collection/__main__.py` | 唯一启动入口，打开网页并发起统一初始化。 |
| `collection/cameras.py` | 读取场景相机并保留 MJPG 和首帧恢复处理。 |
| `collection/following.py` | 保留连续目标跟随、平滑和停滞监测。 |
| `collection/mock_robot.py` | 模拟机器人反馈，供无硬件运行。 |
| `collection/motion_guard.py` | 按配置检查输入和运动条件。 |
| `collection/piper_robot.py` | 封装实际 SDK、反馈解析、位置发送及原始 CAN 记录。 |
| `collection/recorder.py` | 保存视频、状态、动作、事件和数据完整性结果。 |
| `collection/recording_gate.py` | 检查录制起点，与日常初始化分开。 |
| `collection/robot_bridge.py` | 独占 CAN 并衔接初始化、遥操、暂停和进程退出。 |
| `collection/routes.py` | 处理网页资源、预览和操作请求。 |
| `collection/runtime_state.py` | 区分电机使能、控制模式、初始化和遥操状态。 |
| `collection/sdk_contract.py` | 保留已核对的 SDK 版本和发送结果接口。 |
| `collection/service.py` | 管理设备、摄像头、运行会话与录制。 |
| `collection/settings.py` | 读取唯一控制配置并转换成现有控制模块的内部字段。 |
| `collection/startup.py` | 在同一 CAN 进程内从当前六关节角度完成使能、回初态及保持，供开机和网页复用。 |
| `collection/can_setup.py` | 启动前检查并按需启用 Linux CAN，保留已有正常配置，不发送机械臂指令。 |
| `tests/test_can_setup.py` | 验证重启后 CAN 恢复、正常接口不重置、配置异常和占用时不写入。 |
| `collection/stop.py` | 统一位置保持与明确的故障停止后备。 |
| `collection/timeline.py` | 提供时钟、数值和文件读写工具。 |
| `collection/workspace.py` | 计算工作范围、桌面下限及参考位置合法性。 |
| `config/control.json` | 统一保存所有控制、启动和检查参数。 |
| `config/station.json` | 保存设备、相机路径及采集格式。 |
| `docs/debugging_history.md` | 保留此前真机调试经验，旧命令不作为当前步骤。 |
| `docs/deployment.md` | 提供网络、部署、启动、遥操和退出步骤。 |
| `docs/initialization_evidence.json` | 保存真实成功初态与重构前配置的追溯依据。 |
| `docs/parameters.md` | 列出控制参数路径、单位和当前值。 |
| `docs/project_structure.md` | 列出实际源码目录和每个文件职责。 |
| `docs/refactor.md` | 解释本次改动与现场验证边界。 |
| `requirements.txt` | 声明 Python 和 SDK 依赖。 |
| `scripts/start.sh` | 在 Ubuntu 使用项目环境启动日常系统。 |
| `tasks/single_pick/task.json` | 定义单臂抓取任务及数据字段。 |
| `tests/control-transport.test.mjs` | 验证发送积压、位移合并和过期输入处理。 |
| `tests/fixtures/papera_gesture_cases.json` | 保存 paperA 预期交互结果，使部署验证不依赖相邻 paperA 目录。 |
| `tests/fixtures/stationary_speed_20261122.json` | 保存实机静止速度回包作为回归输入。 |
| `tests/gesture-parity.test.mjs` | 验证 paperA 交互一致性。 |
| `tests/startup-ui.test.mjs` | 验证初始化状态不会提前解锁遥操。 |
| `tests/stop-ui.test.mjs` | 验证暂停操作和状态显示。 |
| `tests/test_camera_startup.py` | 验证首帧恢复与相机异常。 |
| `tests/test_commissioning.py` | 验证保留的独立使能恢复工具。 |
| `tests/test_gripper_check.py` | 验证独立夹爪检查。 |
| `tests/test_motion_guard.py` | 验证输入时效、权限和运动参数。 |
| `tests/test_recording.py` | 验证数据和视频保存完整性。 |
| `tests/test_recording_gate.py` | 验证录制起点检查。 |
| `tests/test_reference_policy.py` | 验证参考绑定与姿态约束，保留旧试控场景回归。 |
| `tests/test_reviewed_prepare.py` | 验证历史长观察初始化行为不被迁移破坏。 |
| `tests/test_robot_bridge.py` | 验证真机接口发送、反馈和保持。 |
| `tests/test_runtime_state.py` | 验证使能/模式/就绪区分和具体停止原因。 |
| `tests/test_sdk_contract.py` | 验证 SDK 协议适配。 |
| `tests/test_service_startup.py` | 验证网页服务只发起一次 live 初始化并阻止提前遥操。 |
| `tests/test_settings.py` | 验证参数一致性和配置校验。 |
| `tests/test_speed_profiles.py` | 保留历史速度档与提速问题回归。 |
| `tests/test_startup.py` | 验证起身路径、一次使能、取消、异常和稳定条件。 |
| `tests/test_startup_bridge.py` | 验证同一控制进程完成初始化并交接新参考。 |
| `tests/test_stop_behavior.py` | 验证控制进程暂停、失联和故障后备。 |
| `tests/test_stop_service.py` | 验证网页暂停优先级与请求竞态。 |
| `tests/test_supported_hold.py` | 验证保留的小步测试工具。 |
| `tests/test_target_following.py` | 验证连续跟随、速度与位移保存。 |
| `tests/test_workspace_mode.py` | 验证范围、桌面下限和限幅行为。 |
| `tools/__init__.py` | 声明 Python 包。 |
| `tools/commissioning.py` | 保留现场验证的使能/恢复工具，日常不调用。 |
| `tools/gripper_check.py` | 保留独立夹爪测试工具。 |
| `tools/inspect.py` | 读取运行中服务状态或在服务关闭时独立只读检查。 |
| `tools/offline_check.py` | 运行不访问硬件的全部离线回归。 |
| `tools/prepare_reviewed.py` | 保留旧长观察初始化作为历史对照工具。 |
| `tools/supported_hold.py` | 保留现场验证的单次小步与长保持测试。 |
| `web/app.js` | 连接网页操作、手势处理和服务请求。 |
| `web/base.css` | 定义页面基础样式。 |
| `web/collection.css` | 定义双画面和状态面板布局。 |
| `web/control-config.js` | 接收后台生效参数，不维护第二套阈值。 |
| `web/gesture-worker.js` | 运行原手势识别工作线程。 |
| `web/hand-measurement.js` | 保留 paperA 手部测量和手势判定。 |
| `web/hand-video.js` | 录制并上传笔记本人手视频。 |
| `web/measurement-journal.js` | 独立保存和上传识别记录。 |
| `web/models/gesture_recognizer.task` | 本地手势识别模型。 |
| `web/package-lock.json` | 锁定前端依赖版本。 |
| `web/package.json` | 声明前端依赖和项目类型。 |
| `web/single-interaction-state.js` | 保留 paperA 绑定、死区、模式与恢复逻辑。 |
| `web/single_pick.html` | 提供场景与人手两个画面和控制面板。 |
| `web/status-panel.js` | 生成启动阶段和电机/控制状态显示。 |
| `web/transport.js` | 封装 HTTP 请求与控制传输延迟预算。 |

生成目录：`datasets/` 为正式数据，`logs/` 为正式日志；工程练习使用 `.local/checks/datasets/` 和 `.local/checks/logs/`；`.local/runtime/` 放本机任务参考，`.local/cache/`、`.local/tmp/` 为缓存与临时文件。`.venv/` 和 `web/node_modules/` 是运行依赖，不跨系统覆盖。

初始化、手势遥操和停止共用一个 CAN 控制进程；只读工具默认查询服务，不另开控制器。历史 CAN 独占锁仍位于系统运行目录，用于阻止其他工程副本同时占用设备。
