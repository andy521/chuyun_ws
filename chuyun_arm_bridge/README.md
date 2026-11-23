# chuyun_arm_bridge

C++17 / rclcpp node with a persistent `leap_interfaces/srv/SetArmPose` client.
Boost.Beast/Asio serves asynchronous HTTP on loopback; there is no Python
runtime or per-command ROS CLI process in this package.

```text
ros2-web :3000 -> 127.0.0.1:18081 -> persistent /set_arm_pose client -> MCU
```

`chuyun-arm-bridge.service` is a separate systemd service, enabled at boot.
It is managed with the rest of the robot services through
`/root/ros_service_ctl.sh`. There is no `20-arm-bridge.conf` dependency on the
web service.

```bash
/root/ros_service_ctl.sh status chuyun-arm-bridge
/root/ros_service_ctl.sh restart chuyun-arm-bridge
/root/ros_service_ctl.sh start all
/root/ros_service_ctl.sh stop all
/root/ros_service_ctl.sh enable all
journalctl -u chuyun-arm-bridge.service -f
curl -s http://127.0.0.1:3000/api/arm/health
```

Build:

```bash
source /opt/ros/humble/setup.bash
source /root/chuyun_ws/install/setup.bash
cd /root/chuyun_ws
colcon build --packages-select chuyun_arm_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The service reads `services.set_arm_pose` from `/root/ros2_web/ros_config.json`
at startup. Restart it after changing the service name.
ROS parameters: `config_path`, `service_name`, `http_port` (18081),
`response_timeout` (2.0 seconds, valid range greater than 0 and at most 2).

`GET /health` reports `ready` (DDS discovery) and `busy`.
`POST /pose` accepts JSON numbers `x`, `y`, `z`, `pitch_deg`, plus an optional
`service` name. The web console continues to use `/api/arm/pose`.
Responses: 200 accepted, 400 invalid request, 409 service configuration mismatch,
422 controller rejection, 429 busy, 503 controller unavailable, 504 timeout.

Only one ROS request may be outstanding. New targets are rejected while busy,
not queued. Neither the node nor the web proxy automatically retries.
A timeout removes the local pending result but cannot cancel a command already
sent to the MCU. `success=true` means accepted, not motion completed.
This reduces overhead without guaranteeing hard real-time scheduling.
Individual servo and homing commands use the existing Foxglove `/servo_cmd` path.

Integration tests use a C++ mock controller and Node.js HTTP test runner, in
isolated ROS domain 89 with ports 13000 and 18082. They do not move the real arm.
After building with `BUILD_TESTING=ON`:

```bash
source /root/chuyun_ws/install/setup.bash
ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1 /opt/node-v20/bin/node \
  /root/chuyun_ws/src/chuyun_arm_bridge/test/integration.mjs \
  /root/chuyun_ws/install/chuyun_arm_bridge/lib/chuyun_arm_bridge/arm_bridge \
  /root/chuyun_ws/install/chuyun_arm_bridge/lib/chuyun_arm_bridge/test/arm_bridge_mock_controller
```
