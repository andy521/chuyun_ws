from array import array
import threading
import time
from urllib.request import ProxyHandler, build_opener

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Header


MAX_FRAME_BYTES = 20 * 1024 * 1024
MAX_LINE_BYTES = 8192


class HttpVideoPublisher(Node):
    def __init__(self):
        super().__init__('http_video_publisher')
        self.declare_parameter('url', 'http://127.0.0.1:8080/stream')
        self.declare_parameter('topic', '/camera/image_raw/compressed')
        self.declare_parameter('raw_topic', '/camera/image_raw')
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('fps', 0.0)
        self.declare_parameter('reconnect_delay', 2.0)
        self.declare_parameter('publish_raw', True)
        self.declare_parameter('publish_compressed', False)
        self.url = self.get_parameter('url').value
        self.frame_id = self.get_parameter('frame_id').value
        fps = self.get_parameter('fps').value
        self.period = 1.0 / fps if fps > 0 else 0.0
        self.reconnect_delay = max(0.1, self.get_parameter('reconnect_delay').value)
        self.publish_raw = self.get_parameter('publish_raw').value
        self.publish_compressed = self.get_parameter('publish_compressed').value
        self.video_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = (self.create_publisher(
            CompressedImage, self.get_parameter('topic').value, self.video_qos)
            if self.publish_compressed else None)
        self.raw_publisher = None
        if self.publish_raw:
            import cv2
            import numpy
            self.cv2, self.numpy = cv2, numpy
            self.raw_publisher = self.create_publisher(
                Image, self.get_parameter('raw_topic').value, self.video_qos)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.capture_loop, daemon=True)
        self.thread.start()
        self.get_logger().info(f'Publishing stream from {self.url}: raw={self.publish_raw}, compressed={self.publish_compressed}')

    def capture_loop(self):
        opener = build_opener(ProxyHandler({}))
        while rclpy.ok() and not self.stop_event.is_set():
            try:
                with opener.open(self.url, timeout=5) as response:
                    content_type = response.headers.get_content_type()
                    boundary = response.headers.get_param('boundary')
                    if content_type != 'multipart/x-mixed-replace' or not boundary:
                        raise ValueError('Expected a multipart MJPEG stream with a boundary')
                    delimiter = b'--' + boundary.encode('ascii')
                    self.get_logger().info('Connected to video stream: ' + self.url)
                    last_publish = 0.0
                    while not self.stop_event.is_set():
                        line = response.readline(MAX_LINE_BYTES + 1)
                        if not line:
                            raise EOFError('Stream ended')
                        if len(line) > MAX_LINE_BYTES:
                            raise ValueError('Multipart boundary line too long')
                        if line.strip() == delimiter + b'--':
                            raise EOFError('Stream ended')
                        if line.strip() != delimiter:
                            continue
                        headers = {}
                        while True:
                            line = response.readline(MAX_LINE_BYTES + 1)
                            if not line:
                                raise EOFError('Stream ended in headers')
                            if len(line) > MAX_LINE_BYTES:
                                raise ValueError('Multipart header line too long')
                            if line in (b'\r\n', b'\n'):
                                break
                            name, sep, value = line.partition(b':')
                            if sep:
                                headers[name.strip().lower()] = value.strip()
                        size = int(headers.get(b'content-length', b'0'))
                        if size <= 0 or size > MAX_FRAME_BYTES:
                            raise ValueError('Invalid or missing JPEG Content-Length')
                        jpeg = response.read(size)
                        if len(jpeg) != size:
                            raise EOFError('Incomplete JPEG frame')
                        now = time.monotonic()
                        if self.period and now - last_publish < self.period:
                            continue
                        if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
                            self.get_logger().warning('Skipping invalid JPEG frame')
                            continue
                        header = Header()
                        header.stamp = self.get_clock().now().to_msg()
                        header.frame_id = self.frame_id
                        if self.publisher is not None:
                            msg = CompressedImage()
                            msg.header = header
                            msg.format = 'jpeg'
                            msg.data = array('B', jpeg)
                            self.publisher.publish(msg)
                        if self.raw_publisher is not None:
                            frame = self.cv2.imdecode(self.numpy.frombuffer(jpeg, dtype=self.numpy.uint8), self.cv2.IMREAD_COLOR)
                            if frame is not None:
                                raw = Image()
                                raw.header = header
                                raw.height, raw.width = frame.shape[:2]
                                raw.encoding = 'bgr8'
                                raw.is_bigendian = False
                                raw.step = raw.width * 3
                                raw.data = array('B', frame.tobytes())
                                self.raw_publisher.publish(raw)
                        last_publish = now
            except Exception as exc:
                if not self.stop_event.is_set():
                    self.get_logger().warning(f'Video stream error: {exc}; retrying in {self.reconnect_delay:.1f}s')
                    self.stop_event.wait(self.reconnect_delay)

    def destroy_node(self):
        self.stop_event.set()
        self.thread.join(timeout=6.0)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HttpVideoPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
