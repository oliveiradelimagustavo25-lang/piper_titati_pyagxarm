# PiPER B 组通信对照与离线验收

2026-12-19，工作区 `/home/ltt/piper_tita_pyagxarm`。A 组只读，B 独立复制现役源码、配置、测试、键盘工具和文档。未从 A 复制构建目录或缓存，项目文件没有指向 A 的链接。两组都提供 `piper_titati`，不得叠加加载或同时控臂。

**本报告只覆盖离线行为。** 未打开 CAN、启动硬件节点、访问实际控制锁、发布 ROS 目标或操作机械臂。实机观察、控制和键盘发布都须另行授权。默认 launch 返回空节点列表。控制入口沿用 A 的锁路径选择逻辑，旧目录存在时共用 `/home/robot/piper_test/.piper_interface.lock`，否则共用当前用户状态目录的锁。不要删除锁。关闭自动使能无法保证只读，六轴已使能时进入档位仍会自动回零。回零会实际运动，不改机械零点。

## 独立复现

使用未加载 A 的新终端。系统 Python 3.10 已安装 pyAgxArm 1.0.0、python-can 4.6.1、piper_sdk 0.7.0a1、NumPy 和 Ruckig 0.12.2。本次用 `env -i` 隔离已有 overlay，在 B 下存放临时文件与 ROS 日志。

```bash
cd /home/ltt/piper_tita_pyagxarm
source /opt/ros/humble/setup.bash
colcon build --packages-select piper_titati
source install/local_setup.bash
ros2 pkg prefix piper_titati
ros2 pkg executables piper_titati
ros2 launch piper_titati piper.launch.py --show-args
colcon test --packages-select piper_titati --return-code-on-test-failure
colcon test-result --verbose
```

最终独立构建 1 个包成功，**85 项通过，0 错误、0 失败、0 跳过**。其中遥操 35 项、适配 28 项、Ruckig 14 项、启动策略 6 项、运行路径 2 项。已核实 Ruckig 加载本机编译的 0.12.2 扩展。测试明细见 `build/piper_titati/pytest.xml` 和 `log/latest_test/piper_titati/stdout.log`。覆盖缺失和无效限位帧、使能丢失、模式与回零门禁、驱动故障、过期和未来时间戳、异常反馈族记录、非活动总线、发送异常及隐式模式帧拦截。

实测包前缀为 `/home/ltt/piper_tita_pyagxarm/install/piper_titati`，适配模块位于此前缀下的 `lib/python3.10/site-packages/piper_titati/agx_adapter.py`。已逐字节比对安装后的适配器和接口节点与 B 源码，并检查 PYTHONPATH、AMENT_PREFIX_PATH、COLCON_PREFIX_PATH 均无 A。三个可执行入口、话题、launch、键盘和 YAML 保持原样。首轮采用 MOVE_J + direct，指令与状态各 50 Hz，速度默认 80%，授权后首次实机应另行确认低速及运动空间。可选 Ruckig、MOVE_P 与原轨迹 Action 的互斥规则不变。

## 本机源码核对与适配

- 驱动入口见 [agx_adapter.py](../src/piper_titati/piper_titati/agx_adapter.py)。本机 `pyAgxArm/api/firmware.py` 将 `S-V1.9-1` 解析为 `PiperFW.V189`，沿用 SDK 参数拼写 `firmeware_version`。V189 继承 V188 的协议类。使用 PiPER、SocketCAN、1 Mbps，关闭自动连接及接口探测，显式连接才打开总线。未改系统或厂家 SDK。
- A 的 `C_PiperInterface_V3` 由 pyAgxArm 驱动替换。仅沿用 `piper_sdk.kinematics.C_PiperForwardKinematics(1)` 做纯本地 FK。Python 加载父包时其初始化文件也导入接口类，B 未实例化或调用旧通信驱动。IK、加速度限制、跟踪、回中、超时和硬限位逻辑未改。按 A 的 `piper_param/piper_param_manager.py` 固定六轴弧度窗口并与原角度限位相交，J6 保留 ±2.09439 rad，未扩大到新版预设 ±170°。
- `drivers/piper/default/driver.py` 的 `move_j` 使用 rad，`move_p` 使用法兰 XYZ 米和 RPY 弧度，旋转顺序为 Rz·Ry·Rx。适配器与节点之间继续用 µm 和毫度，双向换算并舍入到协议整数。保留基坐标系、原 ROS 欧拉角 mm/°、PoseStamped 米与四元数、JointState 弧度。未引入 TCP 偏移或新运动模式。
- A 的 `PiperInit` 会先发六条角度/速度和六条加速度查询 `0x472`，再发固件查询 `0x4AF`。B 显式匹配这 13 帧，SDK 的单字节固件查询补零至 DLC 8。固件档位预选，未据此核实实机版本。进档时独立新建原始监听并重发 12 条查询，逐轴校验 `0x473/0x47C`，不使用连接阶段结果或 SDK 聚合缓存。
- `enable(255)` 编码为 `0x471 07 02 00 00 00 00 00 00`。其返回值来自缓存，不触发 READY。六个驱动反馈均确认使能后进入 HOMING。未确认 CAN MOVE_J 时每个指令周期重试 `0x151`，不发关节目标。已在该模式时可在刷新模式的同一周期发零目标。六轴反馈均在 ±0.2° 内持续 0.5 s 才进入 READY，15 s 回零超时锁定，进入 READY 仍须回中。
- SDK 默认自动设模式，`set_speed_percent` 和 `set_installation_pos` 也会单独发帧，`drivers/core/driver_context.py` 默认对相同 `0x151` 去重 0.1 s。B 关闭自动设模式及该 ID 去重，用 SDK 的模式消息一次编码控制源、运动方式、速度、普通位置模式、驻留和安装方向。回零在需要刷新时先模式再目标，正常连续 MOVE_J 每周期先 `0x155–157`，满 0.1 s 后追加模式。MOVE_P 维持原模式优先及可配置间隔。
- 反馈按 `0x2A1` 状态、`0x2A2–4` 法兰、`0x2A5–7` 关节、`0x261–6` 驱动映射。SDK 会就地更新缓存且允许部分组，B 加锁读取并逐 ID 检查 SocketCAN 墙钟秒时间戳，以最旧帧计龄，状态/位姿/关节上限 0.5 s，驱动 1 s。保留独立单调时钟监听、异常 `0x3A*` 组合检测与 JSON 证据。模式取 `mode_feedback`，错误码为 16 位，驱动字节 5 的位 6 表示使能，位 2、3、4、5、7 仍检查故障。
- `comms/can_comm.py` 会吞掉 ENOBUFS/ENETDOWN，且接收可清除最后错误。B 在该驱动实例的发送入口核对预期 ID 和总线活动状态，调用 SDK 建立的 python-can 总线并记录结果，发送异常中止后续帧。主机发送无异常只表示主机调用返回，执行结果仍依赖独立反馈。

## 离线证据与局限

[适配测试](../src/piper_titati/test/test_sdk_comparison.py) 将 python-can 总线替换为内存对象，禁止创建 socket，关闭读线程，向真实 V189 接收回调注入标准帧。旧 V2/V3 发送端比较改为使用原目标和预期字节检验 B，不实例化旧通信驱动。模拟 1 秒的 50 个 READY 周期，每周期一组三帧目标，模式刷新在从零开始的第 0、5、10、16、22、27、33、39、45 拍。浮点数与 20 ms 采样使原有 ≥0.1 s 判定有时延后一拍。这是虚拟时钟结果，不能据此推断实机抖动。

约束与差异包括 SDK 私有消息类型、发送入口和回调依赖 1.0.0，升级须重新核对。安装方向 1 水平、2 左侧、3 右侧，0 保留协议无效值语义，A 支持的倒装 4 在该 SDK 不受支持，B 在连接前拒绝。超出 SDK 法兰 RPY ±180°/±90°/±180° 的目标会被拒绝以避免隐式截断。SDK 反馈检查更严格，状态文本中的 Hz 来自新版计数器。尚未验证真实总线收发、六轴使能与模式切换、实际回零轨迹、跟踪和停发后的行为，不能据离线测试判定振荡是否改善。停发不等于急停。
