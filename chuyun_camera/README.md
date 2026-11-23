# chuyun_camera

ROS 2 node for an HTTP multipart MJPEG stream. By default it forwards original JPEG frames from the local stream `http://127.0.0.1:8080/stream` as `sensor_msgs/msg/CompressedImage` on `/camera/image_raw/compressed` using `camera_link`. The stream uses best-effort QoS; configure viewers to match. `fps: 0.0` follows the source rate. Uncompressed images require substantial CPU and network bandwidth.

```bash
cd ~/chuyun_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select chuyun_camera
source install/setup.bash
ros2 launch chuyun_camera http_video_publisher.launch.py
```

Parameters are in `config/http_video_publisher.yaml`. To publish only uncompressed images instead:

```bash
ros2 launch chuyun_camera http_video_publisher.launch.py publish_raw:=true publish_compressed:=false
```

Override `url` to use another source. The stream must provide a multipart boundary and Content-Length for each frame.
