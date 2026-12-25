# 本机键盘控制与实机启动

> B 组仅完成离线验证。实机、监听及键盘发布须另行授权。A/B 禁止同时控臂，两终端都只加载 Humble 和 B 的安装环境。MOVE_J 回零会实际运动，不写零点。

工作区：`/home/ltt/piper_tita_pyagxarm`。现役只保留 PiPER 独立遥操组件，不包含旧固件恢复工具或离线假反馈节点。

## 启动前检查

- 机械臂固定牢靠、周围无障碍，急停可用。
- `move_j` 启动会在使能后自动发送零位关节目标回零，这是实际运动；首次实机先确认回零路径空间充足，并用低速启动。
- `move_j` 启动不再要求初始关节值/`J2` 位于 `0~180°`（例如 `J2` 略小于 `0°` 也可先使能回零）；回零完成进入 READY 后仍按原有硬限位检查，正常遥操不允许 `J2` 负角。
- 使用 `move_p` 时流程保持原样：仍需先确认 J2 机械零位与固件限位无冲突。
- `can0` 已由用户配置为 1 Mbps 并 UP，且没有残留 piper 进程。
- 当前固件 `S-V1.9-1`，确认 `0x2A1~0x2A8` 正常；若停留在 `0x3A*` 先失能并恢复为输出臂再启动。
- 启动前记录 `ip -details -statistics link show can0` 的错误计数基线。

```bash
cd /home/ltt/piper_tita_pyagxarm
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

## 启动遥操作

终端 1，默认 `move_j` + `direct`。首次实机先用低速（配置默认 `80`，首次建议 `20`），确认自动回零方向、范围和周围空间后再按需提高：

```bash
ros2 launch piper_titati piper.launch.py \
  start_hardware:=true enable_teleop:=true auto_enable_on_mode:=true \
  control_backend:=move_j move_j_planner:=direct \
  speed_percent:=20 enable_timeout:=15.0
```

可用 Ruckig 在线关节规划替换 `direct`：

```bash
move_j_planner:=ruckig_velocity
```

终端 2，键盘 `/joy` 发布器（推荐锁存模式）：

```bash
python3 tools/keyboard_joy_bridge.py --mode latch --strength 0.6
```

按键：`m` 进入档位，`x` 退出档位，空格停止/松杆，`w/s` ±X，`a/d` ±Y，`q/e` ±Z，`c/z` ±RZ，`Ctrl-C` 退出。锁存模式下按方向键开始持续运动，再按方向键或空格停止。`--mode pulse --pulse 0.15` 可切换为脉冲模式。

## 运行边界

- 档位使能后 `move_j` 会先自动发送 `JointCtrl(0,0,0,0,0,0)` 回零；回零完成前不会进入 READY，也不接受遥操作目标。回零超时（默认 `15 s`）、反馈丢失、使能丢失或错误状态会锁定并报告。
- 回零期间使用 `speed_percent`；首次实机低速启动并留意机械臂实际运动范围。进入 READY 后原有硬限位生效，正常遥操不允许 `J2` 负角。
- 首次启动使用低速、小幅运动；反馈异常或出现 `3A*` 时节点会锁定并停止下发目标，这是保护行为，不要绕过。
- 停止发目标不等同于急停，也不等于失能电机。
- 故障证据保存在 `~/.local/state/piper_titati/`，排查时保留。
- 详细接口见 `docs/KEYBOARD_TEST_INTERFACE.md`。
