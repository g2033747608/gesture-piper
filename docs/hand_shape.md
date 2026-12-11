# 几何手形判断与 rock 暂停（2026-12-10）

手势策略移植自 gesture-system 采集工程（`collection/common/web/hand-shape.js`、`rock-pause.js`、`gesture-modes.js`；提交 `0cc6b3e`、`0e6b75b`）。真机原有的斜向合并死区、XY 平滑、单臂 2 倍和双臂 4 倍增益、🤟 短暂丢识别 70 ms 等待、配置化阈值全部保留。

## 控制方式

- 网页改为由 21 个关键点自己判断手形。MediaPipe 的类别和分数仍会记录，但不再决定动作。优先使用模型给出的世界坐标，缺失时退回图像坐标。
- 绑定：识别为张掌（`palm`）并保持 2 秒。
- 动作：🤟 `ILoveYou` 平移，`palm` 张掌升降或开爪，`fist` 握拳升降或合爪。`like`、数字手形和判不出的 `Unknown` 只保持。
- rock 🤘：食指和小指伸直，中指、无名指弯曲，拇指收起。保持 `rock_confirm_ms`（100 ms）即进入暂停，并且暂停会一直保持。暂停期间发送中性保持，遥操资格不撤销，夹持目标不放松。换任意一种可识别手形，保持同样时长后恢复；恢复后从当前手腕位置重新起算，并重新确认手势，机械臂不会跳动。
- 🤟 和 rock 的四指形态相同，只靠拇指张开程度区分：`spread ≥ 0.22` 为 🤟，`≤ 0.10` 为 rock，两者之间判为 `Unknown`。若做 🤟 时拇指张得不够，就会触发 rock 暂停。

## 参数（`config/control.json` 的 `gesture` 分组）

| 参数 | 值 | 含义 |
|---|---|---|
| shape_extended_straightness_min / shape_extended_reach_min | 0.85 / 0.12 | 判定手指伸直 |
| shape_flexed_straightness_max / shape_flexed_reach_max | 0.78 / 0.03 | 判定手指弯曲。伸直、弯曲之间留有空档，空档内判为 Unknown |
| shape_thumb_spread_min / shape_thumb_tucked_max | 0.22 / 0.10 | 拇指张开 / 收起 |
| shape_fist_thumb_clearance_max | 0.50 | 握拳时，拇指尖到弯曲指关节的距离上限 |
| shape_like_thumb_clearance_min / shape_like_thumb_straightness_min | 0.70 / 0.90 | 竖拇指 |
| rock_confirm_ms | 100 | rock 进入暂停、换手形恢复的确认时间 |
| rock_max_gap_ms | 250 | 采样间隔超过此值，确认计时重新开始 |

上表中的距离类参数都是相对掌宽（5 号到 17 号关键点）的比例。`collection/settings.py` 会检查各对阈值之间是否留有空档。这些阈值沿用仿真中的取值；真机人手相机角度不同，需要现场核对。

## 录制

- 测量记录：每只手写入 `shape`、`shape_id`、`shape_source`、`shape_reason`，以及 `shape_detail`（四指伸展模式、各指直度和伸展量、拇指张开程度）。手形编号方案为 `piper-hand-shape-id-v1`。
- 控制记录：写入 `shape` 和 `rock_pause`（是否暂停、开始或结束事件）。
- 示范元数据：`hand_parameters.gesture_strategy` 为 `geometric-shape-rock-pause-v1`。

## 验证与未验证

- 本地验证：`node --test tests/*.test.mjs` 全部通过，其中新增 `tests/hand-shape.test.mjs`。Python 测试与改动前相同，仍有 3 个与手势无关的旧错误。模拟模式网页加载正常。
- 未验证：真机相机下的阈值、握拳判定（拇指须贴近弯曲的指节）、🤟 与 rock 的区分、双臂各侧独立暂停的实际操作。第一次上真机应先低位短距离试，再看录制中的 `shape_detail`，确认阈值是否合适。
