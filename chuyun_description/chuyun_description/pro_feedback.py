"""Convert board-reported PWM angles into the PRO display model's joint coordinates."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from leap_interfaces.msg import ServoAngles
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState


class ProJointFeedback:
    def __init__(self, node, output_topic):
        self.node = node
        share = Path(get_package_share_directory('chuyun_description'))
        config = yaml.safe_load((share / 'config/leap_ros_pro_servos.yaml').read_text())
        self.names = config['joints']
        self.calibration = list(zip(config['reference_servo_deg'], config['reference_model_deg'],
                                    config['servo_per_model_degree'], config['live_min_deg'],
                                    config['live_max_deg'], strict=True))
        if len(self.names) != 5 or len(self.calibration) != 5:
            raise ValueError('PRO feedback requires five calibrated channels')
        robot = ET.parse(share / 'urdf/leap_ros_pro/leap_ros_pro.urdf')
        self.mimics = []
        for joint in robot.findall('joint'):
            mimic = joint.find('mimic')
            if mimic is not None:
                self.mimics.append((joint.get('name'), mimic.get('joint'),
                                    float(mimic.get('multiplier', '1')), float(mimic.get('offset', '0'))))
        self.publisher = node.create_publisher(JointState, output_topic, 1)
        self.subscription = None

    def refresh(self):
        if self.publisher.get_subscription_count():
            if self.subscription is None:
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                self.subscription = self.node.create_subscription(ServoAngles, '/servo_angles', self.receive, qos)
        elif self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
            self.subscription = None

    def receive(self, message):
        values = message.angles_deg
        if len(values) != 5 or not all(math.isfinite(v) and -0.01 <= v <= 180.01 for v in values):
            return
        positions = {}
        for name, servo, (zero, reference, ratio, low, high) in zip(self.names, values, self.calibration):
            # Saturate the display at the calibrated mechanical travel (notably the gripper).
            positions[name] = math.radians(reference + (min(high, max(low, servo)) - zero) / ratio)
        for name, master, multiplier, offset in self.mimics:
            positions[name] = positions[master] * multiplier + offset
        state = JointState()
        state.header.stamp = self.node.get_clock().now().to_msg()
        state.name = list(positions)
        state.position = list(positions.values())
        self.publisher.publish(state)


def main():
    rclpy.init()
    node = Node('pro_servo_joint_states')
    feedback = ProJointFeedback(node, '/leap_ros_pro/display_joint_states')
    node.create_timer(0.5, feedback.refresh)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
