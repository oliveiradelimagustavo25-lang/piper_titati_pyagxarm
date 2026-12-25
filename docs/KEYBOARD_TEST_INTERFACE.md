# PiPER MOVE_P 控制振荡复现与键盘测试接口说明

> B 组仅完成离线验证。实机、监听及键盘发布须另行授权。A/B 禁止同时控臂，两终端都只加载 Humble 和 B 的安装环境。MOVE_J 回零会实际运动，不写零点。

本文档记录 A 组 PiPER 手柄遥控中出现的回弹/振荡问题，并给出在没有实体手柄的机器上，只使用键盘和 ROS 话题复现、对照测试的接口说明。

适用环境：

```text
工作区：/home/ltt/piper_tita_pyagxarm
ROS 2：Humble
SDK：pyAgxArm 1.0.0，piper_sdk 仅用于本地 FK
固件：S-V1.9-1（V189）
默认控制节点：piper_end_pose_node + piper_joy_pose_node
```

> 注意：本文档描述的键盘发布器只是测试工具，不能替代正式急停。任何实机运动测试前都必须确认机械臂可靠支撑、周围无人、现场急停/断电手段可用。

## 1. 当前控制问题

现象：使用实体手柄控制机械臂时，执行端出现类似 PID 的回弹和振荡，低速时尤其容易观察到；同时松杆后可能感觉机械臂仍有短暂跟随/回弹。

当前控制链：

```text
/joy (sensor_msgs/Joy)
    ├── piper_joy_pose_node
    │       └── 速度斜坡、目标积分、抗超前限幅
    │               └── /piper/teleop_target_pose_euler
    │               └── /piper/teleop_stop
    └── piper_end_pose_node（读取档位/摇杆中位状态）
            └── 检查模式、限位、反馈、目标、超时
                    └── MOVE_P 模式下发送：
                        MotionCtrl_2(1, 0x00, speed_percent, 0, 0, installation_pos)
                        EndPoseCtrl(X, Y, Z, RX, RY, RZ)
```

以下为历史 MOVE_P 复现参数，B 组默认值以 `config/teleop.yaml` 为准，首轮使用 MOVE_J + direct。

```yaml
piper_joy_pose_node:
  axes: [2, 0, 1, 3]                  # 摇杆原始轴 -> X, Y, Z, RZ
  signs: [-1.0, 1.0, -1.0, 1.0]
  speeds: [25.0, 25.0, 25.0, 5.0]     # mm/s, mm/s, mm/s, deg/s
  accelerations: [50.0, 50.0, 50.0, 30.0]
  limit_relative_xyz: false # B 组不限制相对 XYZ 行程；改为 true 恢复 ±100 mm
  travel: [100.0, 100.0, 100.0, 30.0] # RZ 仍限制在 ±30°
  timeout: 0.3
```

```yaml
piper_end_pose_node:
  control_backend: move_p             # 实机复现时启动参数指定
  speed_percent: 20                   # 低速复现时示例值，可通过启动参数修改
  command_rate: 50.0
  command_timeout: 0.3
  move_p_tracking_mm: 2.0
  move_p_tracking_deg: 2.0
  move_p_settle_timeout: 2.0
```

摇杆节点每 `20 ms` 运行一次，当前控制逻辑是：

```text
摇杆输入 -> 死区处理 -> 速度加速度斜坡 -> 目标积分 -> 目标领先实测限幅 -> 50 Hz 发布
```

其中摇杆目标最多领先实测约 `1.7 mm / 1.7°`，松杆时程序停止发布新目标，但最后已经发给固件的目标仍可能领先当前位置，机械臂可能继续走到最后的已发目标。

### 当前怀疑的原因

按优先级列出，需要通过对照实验区分：

1. **手柄积分与 MOVE_P 流式发送耦合**
   - 目标积分、抗饱和减速、加速度斜坡和 50 Hz 连续重发可能形成额外闭环。
   - 松杆后最后目标与实测之间有最多约 1.7 mm 的领先，可能造成“回弹/继续走一点”的观感。
   - 目标领先时摇杆节点主动减速，机械臂追上后又加速，可能形成周期性振荡。

2. **低速大力伺服振荡**
   - `speed_percent=20` 且重力负载较大时，PiPER 电机低速位置环可能出现 hunting、齿槽或摩擦造成的爬行。
   - 流式目标每周期更新，可能反复触发固件内部规划/加减速。

3. **固件或固件内部规划/PID**
   - 旧 `S-V1.8-2` 的已知问题是主从状态复发、`0x3A*` 反馈和限位 Flash 损坏，没有直接证据表明它导致本现象。
   - 当前已升级到 `1.9-1`，若振荡仍存在，应优先检查控制链和低速伺服特性；但固件内部 IK、轨迹规划和电机位置环仍可能是来源。

## 2. 手柄话题接口摘要

现有节点都使用 `sensor_msgs/msg/Joy`，消息中至少需要 8 个轴：

```text
axes[0]  原始 Y 轴
axes[1]  原始 Z 轴
axes[2]  原始 X 轴
axes[3]  原始 RZ 轴
axes[4]  idle/暂停轴：等于 1.0 时退出活动状态
axes[5]  height 轴：必须等于 0.0（容差 0.1）才允许活动
axes[6]  未使用，保持 0.0
axes[7]  模式轴：requested = (axes[7] == -1.0)
```

两个节点对 `/joy` 的要求：

### `piper_end_pose_node`

- `len(axes) >= 8` 且所有值有限；
- `mode_sticks_neutral`：`abs(axes[0..3]) <= 0.05`；
- 进入/保持机械臂档位：
  - `axes[5] == 0.0`
  - `axes[7] == -1.0`
  - `axes[4] != 1.0`
- 首次进入档位前，必须先收到一条“非模式请求”的有效 Joy 消息，例如 `axes[7] = 0.0`，让 `mode_armed` 置位；
- `/joy` 超时时间为 `0.3 s`，发布频率应至少保持 `10 Hz`，推荐 `50 Hz`。

### `piper_joy_pose_node`

- 活动条件：
  - `abs(axes[7] - (-1.0)) < 0.1`
  - `abs(axes[5] - 0.0) < 0.1`
  - `axes[4] != 1.0`
- 方向映射：`axes: [2, 0, 1, 3]` 对应坐标 `X, Y, Z, RZ`；
- 死区：`0.05`；小于等于死区的轴视为 0；
- 速度上限：
  - X/Y/Z：`25 mm/s`
  - RZ：`5 deg/s`

## 3. 键盘替代方案：直接发布 `/joy`

推荐优先使用这种方式。它完全复用现有的 `piper_joy_pose_node` 和 `piper_end_pose_node`，因此能够复现真实手柄控制链路中的积分、斜坡和流式发送行为。

### 3.1 地址与消息格式

发布话题：

```text
/joy
```

消息类型：

```text
sensor_msgs/msg/Joy
```

字段：

```yaml
axes: [float32, ...]   # 至少 8 个
buttons: []            # 不使用，可为空或全 0
header: 可选
```

### 3.2 建议键盘状态机

键盘程序应持续以 `50 Hz` 发布当前 Joy 状态，不能只在按键时发一次。

| 阶段 | `axes[0..3]` | `axes[4]` | `axes[5]` | `axes[7]` | 说明 |
|---|---|---:|---:|---:|---|
| 上电/初始 | `[0,0,0,0]` | `0` | `0` | `0` | 先发一条非模式请求，置 `mode_armed` |
| 准备进入档位 | `[0,0,0,0]` | `0` | `0` | `-1` | 进入机械臂档位；保持摇杆中位直到 READY |
| 档位内中位 | `[0,0,0,0]` | `0` | `0` | `-1` | 松杆状态，不要改 `axes[7]` |
| 档位内移动 | 见下表 | `0` | `0` | `-1` | 按方向键后至少持续发布几十毫秒 |
| 退出档位 | `[0,0,0,0]` | `0` | `0` | `0` | 退出机械臂档位并停止运动 |

关键注意点：

- **松杆时不能把所有轴都设为 0 而不保留 `axes[7] = -1.0`**，否则会退出机械臂档位；松杆只把 `axes[0..3]` 清零。
- `axes[5]` 必须保持 `0.0`，`axes[4]` 必须不是 `1.0`。
- 发布频率建议 `50 Hz`，最低不要超过 `100 ms` 不更新，否则会触发 `0.3 s` 超时停止。
- 机械臂进入 READY 之前，必须先保持 `axes[0..3] = 0` 的中位状态，再按方向键。
- 一次只按一个方向键，首次测试使用短按、小幅度。

### 3.3 方向键与 `axes` 值的对应关系

由于当前 `signs: [-1.0, 1.0, -1.0, 1.0]`，键盘要产生“正向运动”时的原始轴值如下。设按键强度 `u` 在 `[0.05, 1.0]` 内；首次测试建议 `u = 0.2` 或 `0.3`，不要直接满值。

| 目标运动 | `axes[0]`（Y） | `axes[1]`（Z） | `axes[2]`（X） | `axes[3]`（RZ） | 其他 |
|---|---:|---:|---:|---:|---|
| `+X` | 0 | 0 | `-u` | 0 | `axes[4]=0, axes[5]=0, axes[7]=-1` |
| `-X` | 0 | 0 | `+u` | 0 | 同上 |
| `+Y` | `+u` | 0 | 0 | 0 | 同上 |
| `-Y` | `-u` | 0 | 0 | 0 | 同上 |
| `+Z` | 0 | `-u` | 0 | 0 | 同上 |
| `-Z` | 0 | `+u` | 0 | 0 | 同上 |
| `+RZ` | 0 | 0 | 0 | `+u` | 同上 |
| `-RZ` | 0 | 0 | 0 | `-u` | 同上 |

> 该表故意按“期望的基座坐标正方向”列出；如果只关心复现振荡，可以固定一个方向反复短按。

### 3.4 直接用 `ros2 topic pub` 验证

在另一台机器上确认接口名后，先发初始非请求状态：

```bash
ros2 topic pub -r 50 /joy sensor_msgs/msg/Joy \
  "{axes: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], buttons: []}"
```

再发进入档位、保持中位：

```bash
ros2 topic pub -r 50 /joy sensor_msgs/msg/Joy \
  "{axes: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0], buttons: []}"
```

在档位内按 `+X`，强度 `u=0.2`：

```bash
ros2 topic pub -r 50 /joy sensor_msgs/msg/Joy \
  "{axes: [0.0, 0.0, -0.2, 0.0, 0.0, 0.0, 0.0, -1.0], buttons: []}"
```

停止移动但继续保持档位：

```bash
ros2 topic pub -r 50 /joy sensor_msgs/msg/Joy \
  "{axes: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0], buttons: []}"
```

退出档位：

```bash
ros2 topic pub -r 50 /joy sensor_msgs/msg/Joy \
  "{axes: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], buttons: []}"
```

> `ros2 topic pub` 每次按键都重新启动命令不够实时；正式键盘测试建议使用下面的 Python 键盘桥接器，保持一个进程持续发布 50 Hz。

### 3.5 键盘桥接器（在另一台机器运行）

直接使用工作区内的 `tools/keyboard_joy_bridge.py`；它只发布 `/joy`，不直接向控制目标发包，因此完整复用现有手柄控制链。按 `w/s/a/d/q/e/c/z` 运动，空格松杆，`x` 退出档位，`m` 进入档位，`Ctrl-C` 退出并显式退出档位。

```bash
python3 tools/keyboard_joy_bridge.py
```

默认强度 `0.2`、固定 `0.3 s` 短按脉宽（避免终端没有 key-up 导致持续运动）、发布频率 `50 Hz`；可用 `--strength`、`--pulse`、`--rate`、`--joy-topic`、`--mode pulse|latch` 调整。`latch` 模式下运动键切换持续运动，再按同键或空格停止。

## 4. 另一台机器的启动与检查

1. 确认 CAN 接口名（不同机器可能是 `can0`，不要盲用 `can1`）：

```bash
ip -details -statistics link show type can
```

2. 如果使用本工作区，按该机器的 CAN 接口修改 `src/piper_titati/config/teleop.yaml` 里的 `can_name`，并重新构建：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select piper_titati
source install/local_setup.bash
```

3. 启动 MOVE_P 测试（示例，速度 `20%`）：

```bash
ros2 launch piper_titati piper.launch.py \
  start_hardware:=true enable_teleop:=true auto_enable_on_mode:=true \
  control_backend:=move_p speed_percent:=20 enable_timeout:=15.0
```

4. 启动后确认节点实际参数：

```bash
ros2 param get /piper_end_pose_node control_backend
ros2 param get /piper_end_pose_node speed_percent
ros2 param get /piper_end_pose_node enable_timeout
```

应分别看到 `move_p`、`20`、`15.0`。如果参数仍显示 `move_j` 或 `80`，说明启动命令/参数未生效，不要推动目标。

5. 查看就绪和当前状态：

```bash
ros2 topic echo /piper/teleop_ready
ros2 topic echo /piper/current_pose_euler
ros2 topic echo /piper/teleop_target_pose_euler
```

先运行键盘桥接器，保持中位并进入档位，确认 `teleop_ready` 为 `true`；只有中位就绪后再按方向键。

## 5. 振荡复现实验建议

为了避免把“手柄积分链路问题”和“PiPER 固件/伺服问题”混在一起，建议按以下顺序做对照。

### 实验 A：手柄完整链路（键盘替代）

运行 `piper_joy_pose_node`，使用第 3 节键盘桥接器发布 `/joy`。

记录：

```text
/piper/teleop_target_pose_euler   目标位姿（mm/deg）
/piper/current_pose_euler          实测位姿（mm/deg）
/piper/joint_states                关节反馈（rad）
/piper/teleop_stop                 停止信号
/piper/teleop_ready                就绪状态
```

重点观察：

- 松杆后是否继续运动、回弹或滞后；
- 目标是先超过实测还是目标平滑跟随；
- 振荡周期和幅值；
- 单方向短按和连续按住是否都能复现。

### 实验 B：固定目标 / 静态保持

为排除摇杆积分和 50 Hz 重发的影响，建议在另一台机器使用单独的测试 launch：

- **不启动** `piper_joy_pose_node`；
- 只启动 `piper_end_pose_node`，通过显式参数启用控制；
- 用 `/joy` 发布中位/档位消息保持模式状态；
- 直接向 `/piper/teleop_target_pose_euler` 发送一次固定目标，随后观察实测位姿是否需要继续发送。

直接运行接口节点（不启动 `piper_joy_pose_node`）的示例：

```bash
source install/local_setup.bash
ros2 run piper_titati piper_end_pose_node --ros-args \
  --params-file install/piper_titati/share/piper_titati/config/teleop.yaml \
  -p control_enabled:=true -p auto_enable_on_mode:=true \
  -p control_backend:=move_p -p speed_percent:=20 -p enable_timeout:=15.0
```

这种直连目标测试中，节点进入 `READY` 前 `teleop_blocked` 为 `true`；需要先通过 `/joy` 保持档位中位，并在就绪后发布 `/piper/teleop_stop`（`std_msgs/msg/Bool`）的 `data: false`，再发布目标。正式复现仍建议先用第 3 节的键盘桥接器走完整手柄链路。

如果固定目标下仍出现振荡，问题更偏向固件/伺服/负载，而不是手柄积分；如果只有连续重发或摇杆目标下才振荡，则更像目标流和规划耦合。

> 直接目标话题类型为 `std_msgs/msg/Float64MultiArray`，六个值顺序为 `[X, Y, Z, RX, RY, RZ]`，单位 `mm/deg`。进入目标流程前必须确保 `/piper/teleop_ready` 为 `true`，并按照当前节点逻辑处理 `/piper/teleop_stop`；不要绕过使能、限位和反馈检查。

### 实验 C：发送频率和速度对照

在确认安全的前提下分别测试：

| 变量 | 建议对照 |
|---|---|
| 速度 | `speed_percent` 20 / 40 / 60 |
| 发送频率 | 50 Hz / 20 Hz / 10 Hz（通过测试发布器控制，不要改正式节点默认值） |
| 运动方向 | X / Z / RZ 单轴分别短按 |
| 负载 | 空载 vs 实际末端负载（如安全允许） |
| 控制后端 | `move_j` vs `move_p` 对照 |

### 实验结论判读

- **固定目标 MOVE_P 也振荡，且负载越大力矩相关振荡越明显**：优先怀疑伺服低速/负载或固件内部 PID/规划。
- **固定目标稳定，只有摇杆积分/50 Hz 流式发送时振荡**：优先怀疑目标积分、抗饱和减速、加速度斜坡和流式目标重发。
- **松杆后固定前冲约 1.7 mm**：说明最后已发目标领先实测；这是当前摇杆节点目标领先上限的直接结果，不是急停失效。
- **MOVE_J 固定关节目标稳定、MOVE_P 固定末端目标不稳定**：偏向 MOVE_P 固件 IK/规划路径。
- **切换 `1.9-1` + V189 后仍出现 `0x3A*`、`0xFFFF` 限位或反馈中断**：这是通信/固件异常，不是正常 PID 振荡，应单独记录 CAN 抓包和日志。

## 6. 安全边界

- 不要把停止发布新目标当作急停；停止发布后，最后下发的目标仍可能被执行。
- 不要通过放宽限位、忽略反馈或关闭异常锁定来复现振荡。
- 首次每个方向只做短按、小幅度测试，并保持现场急停/断电手段可用。
- 实机测试前记录固件版本、CAN 接口名、控制后端、速度百分比和启动参数。
- 测试日志和故障记录写入用户状态目录，不写入源码或安装目录。
