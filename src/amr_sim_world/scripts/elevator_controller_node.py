#!/usr/bin/env python3
"""Elevator state-machine controller and floor static TF publisher for hospital_3floor."""

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, UInt8
from tf2_ros import StaticTransformBroadcaster

FLOOR_Z = {1: 0.0, 2: 4.0, 3: 8.0}
DOOR_OPEN_POS = 1.85
DOOR_CLOSED_POS = 0.0


class ElevatorControllerNode(Node):
    """Controls the Gazebo prismatic elevator cabin + sliding door with door interlock."""

    def __init__(self) -> None:
        super().__init__('elevator_controller_node')

        self._lift_pos = 0.0
        self._door_pos = 0.0
        self._have_joint_state = False

        self._target_floor = 1
        self._desired_door_open = False
        # State: IDLE | CLOSING_BEFORE_MOVE | MOVING | OPENING_AT_FLOOR
        self._state = 'IDLE'

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self._lift_cmd_pub = self.create_publisher(Float64, '/elevator/lift/cmd_pos', 10)
        self._door_cmd_pub = self.create_publisher(Float64, '/elevator/door/cmd_pos', 10)
        self._floor_pub = self.create_publisher(UInt8, '/elevator/current_floor', latched_qos)
        self._height_pub = self.create_publisher(Float64, '/elevator/height', 10)
        self._door_open_pub = self.create_publisher(Bool, '/elevator/door_is_open', latched_qos)

        self.create_subscription(JointState, '/elevator/joint_states', self._joint_cb, 10)
        self.create_subscription(UInt8, '/elevator/target_floor', self._target_floor_cb, 10)
        self.create_subscription(Bool, '/elevator/door_cmd', self._door_cmd_cb, 10)

        self._publish_floor_tfs()
        self.create_timer(0.1, self._control_loop)
        self.get_logger().info('Elevator controller ready (floors 1/2/3 at z=0.0/4.0/8.0 m)')

    def _publish_floor_tfs(self) -> None:
        broadcaster = StaticTransformBroadcaster(self)
        transforms = []
        now = self.get_clock().now().to_msg()
        for floor_id, z_val in FLOOR_Z.items():
            tf = TransformStamped()
            tf.header.stamp = now
            tf.header.frame_id = 'world'
            tf.child_frame_id = f'floor_{floor_id}'
            tf.transform.translation.z = float(z_val)
            tf.transform.rotation.w = 1.0
            transforms.append(tf)
        broadcaster.sendTransform(transforms)

    def _joint_cb(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            if name == 'lift_joint':
                self._lift_pos = float(pos)
                self._have_joint_state = True
            elif name == 'door_joint':
                self._door_pos = float(pos)

    def _target_floor_cb(self, msg: UInt8) -> None:
        floor = int(msg.data)
        if floor not in FLOOR_Z:
            self.get_logger().warn(f'Invalid target_floor={floor}; valid floors are 1, 2, 3')
            return
        self._target_floor = floor
        target_z = FLOOR_Z[floor]
        if abs(self._lift_pos - target_z) < 0.04:
            self._desired_door_open = True
            self._state = 'OPENING_AT_FLOOR'
        else:
            self._desired_door_open = False
            self._state = 'CLOSING_BEFORE_MOVE'
        self.get_logger().info(f'Elevator command: go to Floor {floor} (z={target_z:.1f} m)')

    def _door_cmd_cb(self, msg: Bool) -> None:
        if self._state in ('CLOSING_BEFORE_MOVE', 'MOVING'):
            self.get_logger().warn('Ignoring door_cmd while elevator is in transit')
            return
        self._desired_door_open = bool(msg.data)
        self._state = 'IDLE'

    def _control_loop(self) -> None:
        target_z = FLOOR_Z[self._target_floor]

        if self._state == 'CLOSING_BEFORE_MOVE':
            self._publish_door(DOOR_CLOSED_POS)
            if self._door_pos < 0.08:
                self._state = 'MOVING'
        elif self._state == 'MOVING':
            self._publish_door(DOOR_CLOSED_POS)
            self._publish_lift(target_z)
            if abs(self._lift_pos - target_z) < 0.04:
                self._desired_door_open = True
                self._state = 'OPENING_AT_FLOOR'
        elif self._state == 'OPENING_AT_FLOOR':
            self._publish_lift(target_z)
            self._publish_door(DOOR_OPEN_POS)
            if self._door_pos > (DOOR_OPEN_POS - 0.12):
                self._state = 'IDLE'
        else:
            self._publish_lift(target_z)
            self._publish_door(DOOR_OPEN_POS if self._desired_door_open else DOOR_CLOSED_POS)

        nearest_floor = min(FLOOR_Z.keys(), key=lambda f: abs(self._lift_pos - FLOOR_Z[f]))
        in_level = abs(self._lift_pos - FLOOR_Z[nearest_floor]) < 0.08

        floor_msg = UInt8()
        floor_msg.data = nearest_floor if in_level else 0
        self._floor_pub.publish(floor_msg)

        height_msg = Float64()
        height_msg.data = self._lift_pos
        self._height_pub.publish(height_msg)

        door_msg = Bool()
        door_msg.data = self._door_pos > (DOOR_OPEN_POS - 0.15)
        self._door_open_pub.publish(door_msg)

    def _publish_lift(self, target_z: float) -> None:
        msg = Float64()
        msg.data = float(target_z)
        self._lift_cmd_pub.publish(msg)

    def _publish_door(self, target_pos: float) -> None:
        msg = Float64()
        msg.data = float(target_pos)
        self._door_cmd_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ElevatorControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
