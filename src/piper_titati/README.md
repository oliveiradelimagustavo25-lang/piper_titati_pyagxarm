# piper_titati

`/home/ltt/piper_tita_pyagxarm` 是独立 ROS 2 Humble 遥操工作区，只包含 PiPER 独立封装与遥操作，不接整机 launch 或自动任务接口。旧目录与 Tita 工作区保持不变。

```text
piper_titati/             # 节点、反馈监视与运行路径
launch/piper.launch.py    # 独立启动入口
config/teleop.yaml        # 迁移的 baseline 参数
test/                     # 离线回归，不依赖 Tita 源码
```

## 离线构建与验证

请在未加载 A 组的新终端中使用系统 Python 3、ROS 2 Humble、NumPy、`ruckig==0.12.2` 和本机已安装的 `pyAgxArm==1.0.0`。PiPER 固件 `S-V1.9-1` 采用 V189。为保持本地 FK/IK 一致，仅使用 `piper_sdk==0.7.0a1` 的 `C_PiperForwardKinematics(1)`。适配器保留原控制调用名，通信全部经 pyAgxArm 和独立原始帧监听。[对照记录](../../docs/AGX_OFFLINE.md) 列出帧序、单位与版本限制。

**禁止 A/B 同时控臂**。被动监听、发布和实机操作均须另行授权。回零会实际运动，不改零点。不要通过 `auto_enable_on_mode:=false` 尝试只读观察，六轴已使能时仍可触发回零。

```bash
cd /home/ltt/piper_tita_pyagxarm
source /opt/ros/humble/setup.bash
colcon build --packages-select piper_titati
source install/local_setup.bash
ros2 pkg prefix piper_titati  # 应位于 B/install/piper_titati
ros2 pkg executables piper_titati
ros2 launch piper_titati piper.launch.py --show-args
colcon test --packages-select piper_titati --return-code-on-test-failure
colcon test-result --verbose
```

离线回归覆盖遥操、启动许可、故障后重新进入模式、被动监听路径和真实 `ruckig` 规划器，不依赖其他工作区。构建、查看启动参数和离线回归无需 CAN。Ruckig 测试直接使用正式依赖的真实库运行，缺失时不会跳过，也不使用替代实现冒充实测。

## B 组连续遥操对照

`move_j_planner:=ruckig_position` 使用 Ruckig 原生 Position 接口（`DurationDiscretization.Continuous`，默认 `Synchronization.Time`，可经 `ruckig_synchronization` 切换），基于规划器连续参考状态求微分 IK（仍校验实测 FK 偏差并受限于 `safe_joint_window` 与 `max_joint_lead_deg`），避免逐拍 0.5° 滞后反馈限幅导致的限速与阶梯脉动；默认以 `200 Hz` 细化下发（`0x151` 模式帧仍保持 `0.1 s` 周期刷新），当前配置已整体提速 `1.5x`（`speeds=[150,150,150,30]`、`ruckig_max_velocity_deg_s=[37.5,37.5,37.5,33,33,33]`），对带负载敏感的 J5 保持更低加速度/加加速度（`45 °/s²`、`112.5 °/s³`），配合 `tracking_lead=6.5 mm`（`max_tracking_mm=8.5 mm`、`max_joint_lead_deg=3.5°`）与快停松手减速度以在提速的同时抑制松手滑移。`move_j_planner:=ruckig_velocity` 与 `direct` 均保留用于对照。`test_ruckig_joint_planner.py` 的连续 ±X/+Z 回归使用模拟反馈延迟，不代表实机测得延迟，也不解决 `0x3A*` 故障。B 组配置已取消 XYZ 相对行程限制，仍需现场确认防碰撞空间。

本地 MOVE_J 遥操进入 READY 后，若 J2 短暂负偏（最多 0.05°，不超过原配置容差），暂停发布、清空目标，保持使能状态不变。必须在 0.2 s 内观测到非负反馈，之后持续正常至少 0.1 s，并收到新的中位输入才重新就绪。负偏扩大、恢复期间再次越界、超时或失去使能等仍锁定。上述时间为软件观察条件，不是对机械零位的校准；不得发送负角目标。停发不等于急停。

## 官方 MOVE_P 对照（需实机授权）

先确认 J2 机械零位与固件限位没有冲突，并确认没有其他进程占用接口锁。以下命令会打开 CAN；默认参数不会自动使能。先使用远低于示例的速度，并单次、小幅推动摇杆：

```bash
cd /home/ltt/piper_tita_pyagxarm
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch piper_titati piper.launch.py \
  start_hardware:=true enable_teleop:=true auto_enable_on_mode:=true \
  control_backend:=move_p speed_percent:=20 enable_timeout:=15.0
```

首次验证记录：使能前 J2 反馈与限位、进入的 MOVE 模式、首次 MOVE_P 目标、末端跟踪、停止发布目标后的实际行为。出现异常立即停止输入，按现场急停流程处理；不要通过放宽限位绕过检查。实机对照稳定前，默认 `control_backend` 保持为 `move_j`。

## 启动边界

- **默认**：所有实机开关为 `false`，不启动节点、不打开 CAN。`params_file` 指向随包安装的 YAML。
- **被动观察**：经实机授权后，单独设置 `start_observer:=true`。观察节点只通过 SocketCAN 接收，既不用 PiPER SDK，也不查询限位、不发布控制目标。`/piper/can_feedback_health`（`std_msgs/msg/String`，JSON）每秒报告监听进程状态和各反馈帧的计数与年龄。观察节点与本 launch 的遥操入口互斥。
- **独立遥操**：经实机授权后，同时设置 `start_hardware:=true enable_teleop:=true`。直接运行接口节点也需要显式设置 `control_enabled=true`。`auto_enable_on_mode` 默认关闭；只有显式开启，并通过模式、反馈/驱动健康与固件限位检查后才走自动使能流程（`move_j` 使能后自动回零，`move_p` 仍先保持/回中并等待模式反馈）。接口只订阅遥操目标，不再开放 `/piper/target_pose` 和 `/piper/target_pose_euler`。
- `/joy` 由外部输入驱动提供。关节限位、反馈新鲜度和超时检查保留；遥操积分、逆运动学和默认 CAN MOVE_J 算法沿用原实现。
- `control_backend` 可选 `mit`（默认，V189 MIT 阻抗模式 + 解析重力补偿）、`move_j` 或 `move_p`。`mit` 先沿用 `MOVE_J` 与 `speed_percent` 完成回零与就绪姿态抬升；静止稳定后在切入 MIT 前自动读取 `0x251–0x256` 实测静态力矩并与官方 URDF（可选夹爪 `mit_include_gripper` + 标定负载）逐轴核对符号（符号相反立即锁定拒绝切入），核对通过后切换 `0x151 (mode=0x06, mit=0xAD)`，以当前实测姿态作为锁位目标并在 `mit_ramp_duration_s` 内缓升稳态（带 `0.03°` 位置积分死区消除 1-LSB 高频切换、点击无扰切换与静止 `0.5 s` 后自动降增益待机以降低摩擦声与 J5 温升），同时持续监控各轴漂移不超过 `mit_max_entry_drift_deg`（默认 `5.0°`），超限立即锁定停发；确认稳态后才发布 `/piper/teleop_ready=true`。另提供纯只读被动监听标定工具 `piper_gravity_calibrator`（不发送任何 CAN 帧），可在安全 `MOVE_J` 下依次验证裸臂、裸臂+官方夹爪并最小二乘拟合相机负载参数。`move_j` 启动采用官方顺序：进入档位且 `auto_enable_on_mode` 开启时，要求初始关节反馈完整新鲜，暂不检查其是否在遥操窗口内（例如 J2 略小于 `0°` 不再在使能前被拒），保留基本反馈/驱动健康检查与固件限位回读，直接 `EnableArm(7,0x02)`；六轴使能确认后切到 `MOVE_J`，确认控制器反馈后先持续发送 `JointCtrl(0,0,0,0,0,0)` 回零。回零到位并在 `move_j_homing_tolerance_deg`（默认 `0.2°`）内保持 `move_j_homing_settle_time`（默认 `0.5 s`）后，若 `move_j_ready_joints_deg` 非全零（默认 `[0.0, 3.0, -5.0, 0.0, 2.0, 0.0]`，零位上方约 `+23.4 mm`，远离 J2/J3 `0°` 限位边界），则继续以 `speed_percent` 移动到该就绪姿态并在同样容差与稳定时间确认后进入 READY，`last_joint_command` 同步为该姿态；将 `move_j_ready_joints_deg` 设为全零可仅停在零位。回零与就绪姿态移动均为实际运动，每阶段超时（`move_j_homing_timeout`，默认 `15 s`）、反馈丢失、使能丢失或错误状态都会锁定并报告。两阶段期间均不接受运动目标；进入 READY 后原有硬限位（正常遥操仍不允许 J2 负角）、跟踪、反馈新鲜度、模式、错误状态和超时保护全部生效。首次实机先用低速（如 `speed_percent:=20`）并确认周围与上方空间。
- `move_p` 使用官方 `MotionCtrl_2(1, 0x00, ...)` 加 `EndPoseCtrl`，由主控完成 IK；不再执行上位机 IK 或 `0.501°` 关节目标检查。模式必须反馈为 MOVE_P，并使用 `move_p_tracking_mm`、`move_p_tracking_deg` 和 `move_p_settle_timeout` 检查末端跟踪。关节轨迹 Action 仅支持 `move_j`。`move_p` 启动流程保持原样：仍校验初始反馈并在使能前保持当前位姿，不执行 MOVE_J 自动回零。
- `move_j_planner` 可选 `direct`（默认，保持原逐周期 IK 与加速度限幅路径）、`ruckig_velocity`（Ruckig Velocity 在线关节规划）或 `ruckig_position`（Ruckig 原生 Position 接口 + 连续参考 IK，平滑性更优，依赖正式项目依赖 `ruckig==0.12.2`）。Ruckig 模式只支持 `control_backend=move_j`，不能与 `trajectory_action` 同时使用；支持 `ruckig_synchronization`（`time`/`time_if_necessary`/`phase`/`none`，默认 `time`）、`ruckig_max_velocity_deg_s`、`ruckig_max_acceleration_deg_s2`、`ruckig_max_jerk_deg_s3`。跟踪范围、关节窗口和限位仍在发送前检查；停止、超时、拒收或故障会清空规划状态，每个 command tick 仍只发送一次 `JointCtrl`。
- **MOVE_P 停止语义尚未经过实机确认**：停止发布目标不等于机械臂停止，固件可能继续执行最后的末端目标。首次实机验证必须使用低速、小位移，并保持急停/失能手段可用。
- 遥操回零/就绪后，反馈丢失、使能丢失、硬件状态异常或发送失败会锁定本轮遥操并清除目标。恢复需要观察到有效的退出模式输入，再重新进入模式、重新使能回零并通过反馈检查。停止发布目标不等同于急停，也不会自动使能或失能驱动器。
- 实机控制接口使用与旧接口共用的排他锁，优先使用 `/home/robot/piper_test/.piper_interface.lock`，若旧目录不存在则与 A 一样使用 `~/.local/state/piper_titati/.piper_interface.lock`。该锁不保护绕过接口的历史实机工具。新故障记录写入 `$XDG_STATE_HOME/piper_titati`，未设置绝对路径时写入 `~/.local/state/piper_titati`。
