# 控制参数位置

全部可调控制、检查和数据质量阈值集中在 `config/control.json`，修改后重启。`settings.py` 将分组配置转换成现有真机模块使用的内部字段，不维护另一份参数文件。

| JSON 路径 | 当前值/单位 | 作用 |
|---|---|---|
| `motion.command_send_hz` | 50 Hz | 定时目标下发频率；不同于手势识别和反馈频率。 |
| `motion.control_policy.command_jerk_m_s3` | 0.7 m/s³ | 普通运动段的目标jerk向量上限；HOLD、模式切换和安全停止优先。 |
| `motion.speed_m_s` | 0.075 m/s | 末端目标速度上限，即 75 mm/s。 |
| `motion.max_step_m` | 0.008 m | 每条机器人目标的最大位移，即 8 mm。 |
| `motion.sdk_speed_percent` | 8% | 遥操 SDK 速度比例。 |
| `motion.control_policy.command_accel_m_s2` | 0.5 m/s² | 目标加速度。 |
| `motion.control_policy.target_lead_m` | 0.009 m | 目标允许领先实测位置的量。 |
| `motion.max_tracking_error_m` | 0.012 m | 实测与目标的硬跟踪误差上限。 |
| `motion.speed_presets` | 60% / 80% / 100%（映射增益1.0） | 网页手腕映射速度档，不是实际运动速度保证值。 |
| `gesture.motion_gain` | 见配置 | 手腕位移映射增益。 |
| `gesture.max_step_m` | 0.008 m | 手势输入/合并帧最大位移，与机器人目标步长分别生效。 |
| `startup.sdk_speed_percent` | 4% | 初始化速度，不受网页速度档影响。 |
| `startup.target_joint_deg` | 六关节角度，度 | 来自真实成功记录的初态。 |
| `startup.step_deg` | 2° | 每个普通返回目标与上一个目标间，各关节的最大角度变化；实际速度仍由 SDK 和驱动控制。 |
| `startup.start_limit_tolerance_deg` | 3° | 兼容停放时近零处略超名义限位的实测读数；首步只向限位内返回，所有发送的目标仍在自身范围内。 |
| `startup.arrival_tolerance_deg` | 0.5° | 初始化小步到位的关节误差容差；超时会显示具体关节、目标和误差。 |
| `startup.ready_tolerance_deg` | 0.5° | 判断是否已经到达六关节目标。 |
| `startup.path_margin_deg` | 1° | 运动反馈偏离当前小步角度区间的容差，超过后请求保持；不扩大关节自身范围。 |
| `startup.preflight_s` | 2 s | 开始时一次状态与控制来源观察。 |
| `startup.settle_s` | 0.5 s | 最终到位后的新鲜反馈稳定时间。 |
| `startup.auto_initialize` | true | live 启动自动回初态；false 等待网页点击“回初态”，不能绕过初始化直接遥操。 |
| `workspace.workspace_mode` | table_floor_only | 当前无以初态为中心的 XYZ 小盒子。 |
| `workspace.workspace_min_m` / `workspace_max_m` | 米 | 仅 bounded 模式使用的 XYZ 边界。 |
| `workspace.table_z_m` | 0 m | 桌面在基座坐标系中的高度。 |
| `workspace.tool_drop_below_flange_m` | 0.082061 m | 已登记的工具/相机下伸量估计。 |
| `workspace.table_clearance_m` | 0.02 m | 桌面保留距离。 |
| `joints.joint_limits_rad` | 弧度 | 六关节自身范围。 |
| `joints.max_orientation_error_rad` | 弧度 | 相对本次实测参考的朝向容差。 |
| `joints.max_joint_delta_rad` | null | 当前不额外限制相对初态的关节变化，仍检查自身限位。 |
| `motion.control_policy.speed_soft_mrad_s` / `speed_hard_mrad_s` | 400 / 800 mrad/s | 关节持续/硬超速阈值。 |
| `motion.control_policy.speed_confirm_s` | 0.08 s | 持续超速确认时间。 |
| `motion.control_policy.stall_timeout_s` | 1.2 s | 目标领先但实测无进展的判定时间。 |
| `stop.max_command_age_s` | 0.15 s | 控制输入最大年龄。 |
| `stop.watchdog_s` | 0.25 s | 控制输入中断期限。 |
| `stop.max_feedback_age_s` | 0.15 s | 机器人反馈最大年龄。 |

当前最低反馈参考点 Z 为 `0 + 0.082061 + 0.02 = 0.102061 m`，不是夹指离桌面的直接测量。本次没有降低桌面下限或重新标定工具。

手势、目标速度、单条步长、SDK 比例分别限制不同环节，调大一个不保证实际速度同比提高。本次保留重构前选择的 75 mm/s、8 mm、SDK 8%，仍需现场短距离验证。

其余分组：`gesture` 为手势门槛和恢复，其中 `shape_*` 和 `rock_*` 为几何手形判断与 rock 暂停参数（见 hand_shape.md）；`transport` 为请求、队列与延迟记录；`gripper` 为夹爪参数，当前启用约40毫米木块试控，详见gripper_grasp.md；`recording` 为录制质量和验收开关，当前正式录制关闭；`diagnostics` 为独立现场调试工具参数；`mock` 仅用于离线模拟。

`metadata` 保存配置适用的设备和工具身份，用来核对 `station.json`，不是实时位置。`diagnostics.reference` 保留历史工具与回归样本所需的参考；正常启动后用本次实际反馈自动建立遥操参考并写入会话，不将历史参考当作当前位置。

场景相机路径、MJPG 格式、分辨率、CAN 等设备设置在 `config/station.json`。普通暂停优先保持，驱动故障或无法可靠保持时保留阻尼停止后备；断电不能由软件保证承重。

本地平滑版本：J5上限为68°（1.1868238913561442 rad），下限仍为−70°；诊断初始化范围同步更新。startup.target_joint_deg保留Ubuntu原值；加速度按最新要求设为0.5m/s²。

150ms采集年龄过期先请求保持、丢弃旧运动；只有保持后采集的新鲜运动输入可恢复。250ms有效输入断流才撤销遥操。已经HOLD时不因采集年龄再退出，接收看门狗仍工作。见command_stream.md。

2026-11-27第二轮：映射系数为0.6/0.8/1.0，默认0.8，motion_gain统一为1.0；jerk从1.0降为0.7，目标领先量从4mm增为6mm。加速度仍为0.5，50Hz、8mm步长、75mm/s、SDK8%、12mm硬误差、68°关节限位保持不变。手停后可能多跟随一小段，抖动和响应需再次实测。

2026-11-27第三轮：目标领先量6→9mm，用于改善连续跟随速度；回初态SDK速度调为4%。jerk仍为0.7、加速度仍为0.5、映射档位仍为0.6/0.8/1.0。XY使用二维位移门槛并共同更新两轴，Z沿用原门槛。初始化保持最终配置目标，到位0.5°要求和稳定观察保留。手停后可能增加剩余行程，实际速度提升需实测。
