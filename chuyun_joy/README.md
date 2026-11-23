# chuyun_joy

该节点通过 Linux evdev 读取 USB Xbox 360 兼容接收器（045e:028e），发布 ROS 2 `sensor_msgs/msg/Joy` 到 `/joy`。驱动只发布手柄状态，不控制机器人或发布速度指令。

## 启动

```bash
source /opt/ros/humble/setup.bash
source /root/chuyun_ws/install/setup.bash
ros2 launch chuyun_joy gamepad.launch.py
ros2 topic echo /joy
```

设备路径可用 `device:=/dev/input/by-id/...` 覆盖。默认发布 50 Hz；手柄中心设置 5% 死区，断开 USB 时发布一次中立状态并自动等待重连。

axes 的顺序：左摇杆 X、左摇杆 Y、右摇杆 X、右摇杆 Y、左扳机、右扳机、方向键 X、方向键 Y。摇杆和方向键向左/上为正，扳机松开为 +1、按到底为 -1。

buttons 的顺序：A、B、Y、X、LB、RB、Back、Start、Guide、左摇杆按下、右摇杆按下、左扳机按键、右扳机按键（具体按键存在与否取决于设备）。

节点能检测 USB 接收器断开，但并非所有接收器都能上报无线手柄断联。任何消费 `/joy` 以控制运动的节点都应自行实现超时和安全停止机制。

默认设备路径 `/dev/input/chuyun-gamepad` 由 udev 按 USB 型号 045e:028e 识别，避免序列号变化导致无法连接。多台相同型号设备同时连接时，应通过 `device` 参数指定所需设备。
