# PiPER 通信对照实验 B 组 · pyAgxArm 1.0.0

工作区为 `/home/ltt/piper_tita_pyagxarm`，只加载 ROS 2 Humble 和本目录的安装环境。A、B 都提供 `piper_titati`，禁止混用 overlay 或同时控臂。默认 launch 不启动节点。观察、键盘发布和实机控制须另行授权。MOVE_J 使能后会实际运动回零，不会写入机械零点。

- [通信差异与离线结果](docs/AGX_OFFLINE.md)
- [独立遥操与离线验证](src/piper_titati/README.md)
- [控制方式对照与测试记录](docs/control-comparison.md)
- [本机键盘控制与实机启动](docs/LOCAL_KEYBOARD_TEST.md)
- [键盘测试接口与振荡复现](docs/KEYBOARD_TEST_INTERFACE.md)
