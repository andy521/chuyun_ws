# RK3588 三维建图

`chuyun_mapping_3d` 在 ROS 2 Humble 上运行 RTAB-Map。它把 Astra Pro 的深度图和相机内参投影成点云，用底盘融合里程计提供位姿初值，再用 ICP 匹配邻近扫描。地图保留三维几何，位姿优化采用轮式底盘的平面运动约束。当前配置不采集 RGB 纹理。

## 在目标板上建图

确认 Astra Pro 和底盘已连接，然后运行：

```bash
systemctl start chuyun-mapping-3d
journalctl -fu chuyun-mapping-3d
```

退出日志跟随后，服务会继续建图。手动驾驶底盘缓慢移动，转弯时让前后视野保留重叠。完成后停止服务，等待数据库写入，再导出点云：

```bash
systemctl stop chuyun-mapping-3d
source /root/chuyun_ws/install/setup.bash
rtabmap-export --scan --cloud --voxel 0.04 --opt 2 /root/maps_3d/work/current/map.db
```

每次启动服务都会新建地图。当前工作数据库为 `/root/maps_3d/work/current/map.db`，工作区另保留上一轮供恢复。在网页三维视图点击“保存地图”，可在建图中或停止后保存当前轮次。命名快照保存在 `/root/maps_3d/saved/`，数据库和导出的 PLY 可从网页下载。

要为一次采集单独命名，先停掉服务，然后在前台运行：

```bash
source /root/chuyun_ws/install/setup.bash
ros2 launch chuyun_mapping_3d mapping.launch.py database:=/root/maps_3d/room_a.db
```

按 Ctrl+C 并等待进程退出后，即可用上面的导出命令处理该数据库。服务和前台启动方式选其一。

## 数据与坐标

- 深度输入为 `/camera/depth/image_raw` 和 `/camera/depth/camera_info`。投影节点使用相同时间戳的图像与内参，保留 0.45 至 5 米内的有效深度。
- 位姿使用采集时刻的 `odom → base_footprint` 变换。相机安装位置沿用机器人描述中的 `base_link → camera_link`。如果改变支架高度或俯仰角，需要同步更新实物外参。
- 建图输入为 `/mapping_3d/depth_points`，累计点云为 `/mapping_3d/cloud_map`。使用 ROS 2 RViz 查看时，将 Fixed Frame 设为 `map_3d`，添加 PointCloud2 并选择累计点云话题。
- `/mapping_3d/robot_pose` 发布 `map_3d` 中的底盘位姿。建图和网页标记使用 EKF 的 `/odometry/filtered`。节点通过当前 ROS 域读取底盘位姿，再应用 RTAB-Map 位姿图的地图校正；里程计过期时暂停更新。
- 网页三维地图默认将相邻的深度点连接成局部表面。橙色标记指向底盘前方，底栏显示 X、Y、Z（米）及相对地图 +X 的偏航角（度）。“定位机器人”将视图中心移到底盘，“实景对照”显示当前彩色相机画面。
- 默认目标建图频率为 2 Hz，保留关键帧的移动阈值为 0.12 米、转角阈值为 0.12 弧度。点云体素为 4 厘米，地图网格为 5 厘米。三维建图使用独立的地图坐标名，也不会接管二维导航的 `map → odom`。
- 设备实测为静止单视角采集。长路线的漂移和闭环效果取决于底盘里程计、相机外参、场景几何与视野重叠。

## 重新部署

在目标板准备好 ROS 2 Humble、Astra Pro 和底盘服务后，将本目录放入 `/root/chuyun_ws/src/`。安装并构建：

```bash
apt-get install ros-humble-rtabmap-slam ros-humble-rtabmap-util python3-colcon-ros python3-colcon-package-selection python3-colcon-recursive-crawl
source /opt/ros/humble/setup.bash
cd /root/chuyun_ws
colcon build --base-paths src/chuyun_mapping_3d --packages-select chuyun_mapping_3d
install -m 644 src/chuyun_mapping_3d/systemd/chuyun-mapping-3d.service /etc/systemd/system/
systemctl daemon-reload
```
