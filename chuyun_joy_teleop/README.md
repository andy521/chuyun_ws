# chuyun_joy_teleop

订阅 `/joy`（sensor_msgs/msg/Joy），发布 `/cmd_vel`（geometry_msgs/msg/Twist）。启动此节点后可以控制真实底盘；启动和测试前应确保周围安全。

按住 LB 启用：左摇杆前后控制前进/后退，左摇杆左右控制侧移，右摇杆左右控制旋转。摇杆按比例无级调速，平移合速度限制为 0.25 m/s，角速度限制为 ±1 rad/s。松开 LB 或 `/joy` 超过 0.3 秒无消息时，立即发送零速度并结束控制；节点不会在未启用时持续覆盖其他速度发布者。启动后及输入超时后，需先松开 LB 再按下才能重新启用。

启动：

```bash
source /opt/ros/humble/setup.bash
source /root/chuyun_ws/install/setup.bash
ros2 launch chuyun_joy_teleop teleop.launch.py
```

该包不负责速度仲裁。导航或网页等其他来源同时发布 `/cmd_vel` 时会互相影响，应避免同时控制。

安全限制：USB 接收器若在无线手柄断联时继续报告最后一次按键状态，手柄驱动仍可能持续发布旧状态，消息超时无法识别这种情况；须实测接收器断联行为并使用可靠的底盘急停/通信超时保护，不能仅依赖软件 LB 使能。
