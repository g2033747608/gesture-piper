# PiPER 单臂手势遥操

双臂手势遥操的代码、配置和使用说明见 [piper-dual/README.md](piper-dual/README.md)。录像、采集数据、运行日志和工作站历史备份保留在本地。

Ubuntu 连接机械臂和场景相机，笔记本 Chrome 提供人手摄像头并通过 SSH 转发访问网页。手势由关键点几何判断手形（移植自 gesture-system），rock 🤘 暂停并保持，换任一手形恢复。

- [几何手形判断与 rock 暂停](docs/hand_shape.md)
- [部署与日常操作](docs/deployment.md)
- [参数位置与单位](docs/parameters.md)
- [40毫米木块夹取与接触保持](docs/gripper_grasp.md)
- [50Hz、jerk平滑轨迹与限位保持](docs/command_stream.md)
- [目录与模块职责](docs/project_structure.md)
- [本次重构说明](docs/refactor.md)
- [历史真机调试复盘](docs/debugging_history.md)
- **唯一控制参数文件：[config/control.json](config/control.json)**，修改后重启生效。
- [config/station.json](config/station.json)保留设备/相机信息；Ubuntu工程目录为 `/home/agilex/piper`。

日常只运行一个入口：自动连接、使能、进入已验证初态，随后保持并等待网页手动启用遥操。刷新网页不重复初始化，暂停后不自动恢复。旧 `collection.prepare`、`--trial-profile` 和 `teleop_following.json` 不再用于日常启动。

当前目标速度上限75 mm/s、输入与输出步长上限8 mm、SDK8%；以50Hz连续规划，目标加速度上限0.5 m/s²、jerk上限0.7 m/s³（本地验证，真机尚待实测）；X/Y无初态小范围，Z保留桌面下限102.061 mm（反馈参考点高度，不是夹指离桌面距离），六关节自身范围仍检查，第5关节上限为68°，触限请求保持并锁存遥操，成功回初态后才能重新启用。普通停止优先请求使能保持；失电、故障或失联时软件无法保证承重。

现场已准备好后，在 Ubuntu 启动（该命令会主动使能和起身）：

```bash
cd /home/agilex/piper
bash scripts/start.sh
```

先在所用Python环境执行 `python -m pip install -r requirements-motion.txt` 安装新增的Ruckig轨迹依赖；没有安装时程序明确报错，不回退到旧插值。

本地离线检查：`python -B -m tools.offline_check`。模拟网页：`python -B -m collection --mode mock --operator offline`。测试不访问 CAN 或真实摄像头，不属于日常启动流程。

当前开启约40毫米木块的手势夹爪工程试控，实物夹持尚待现场验证，正式录制仍关闭。握拳原地夹取。显示“保持夹持”后，握拳升降，I Love You手势平移。木块落在圆盘上后持续张掌半秒开始松开，张开到位后可以张掌升降。普通暂停、输入中断时保持夹持。网页确认回初态并张爪前，先放稳物体并清空回程路径。检测到夹持时会先原地张爪。驱动故障或失电时无法保证夹持。统一启动第一版已同步 Ubuntu；后续六关节回初态修改的备份和验证证据在 `.local/checks/joint-home/`。启动和网页“回初态”复用同一流程，目标与速度集中在 `config/control.json` 的 `startup` 分组。

2026-11-27斜向优化：XY两轴共同判断位移并共同更新目标；轨迹目标未变时复用原轨迹，可行时采用相位同步。目标领先量9mm；回初态SDK速度4%，保持配置终点直到到位稳定，不以接近终点的反馈替换终点。

本次修正小幅侧向修正被误当作整体反向的问题：二维总方向仍向前时保留尚未走完的目标，真正整体反向才取消旧目标。手势丢失和输入过期仍请求保持。
