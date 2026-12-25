# AGENTS.md — PiPER 独立实验工作区

- 当前阶段只做 PiPER 独立封装与遥操；Tita 整机启动、档位联动与自动任务分别留在后续阶段。不要改 `/home/robot/piper_test` 或 `/home/robot/tita_ros2_open` 来完成本阶段。
- 现役实验代码在 `src/piper_titati/piper_titati/`，独立入口是 `src/piper_titati/launch/piper.launch.py`。`reference/piper_test/` 是原始迁移资料，不参与构建、启动或测试；不要运行其中的历史硬件脚本来验证安装。
- 默认只做离线检查。未经明确授权，不启动实机接口、不打开 CAN、不发布运动目标、不下发使能/失能或写入硬件参数。默认 launch 不启动任何硬件进程。`auto_enable_on_mode:=false` 不是只读；新包尚无真正只读硬件模式。
- 本机迁移期间，新接口与旧接口必须共用 `/home/robot/piper_test/.piper_interface.lock`；不要删锁文件或并行启动未经同一锁保护的 SDK 控制脚本。新故障记录放用户状态目录，不写入源码或安装目录。
- 保留回中、模式确认、限位、反馈新鲜度、超时和硬件状态检查。不把停发目标视为急停，也不要把 SDK 主机发送成功视为机械臂执行成功。当前迁移不修改遥操控制算法。
- 验证入口见 `src/piper_titati/README.md`。报告明确区分离线构建/回归、被动实机观察和实机运动验证。参考目录的旧 AGENTS.md/README 只代表原实验环境。
