"""Relay SO-101 JointTrajectory commands between projects.

This node lets an external project publish direct joint targets on one topic,
while this package republishes those targets with the joint names and output
topic expected by the local simulation/controller setup.
"""

from __future__ import annotations

from typing import Sequence

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


DEFAULT_INPUT_JOINT_NAMES = [
    'joint1',
    'joint2',
    'joint3',
    'joint4',
    'joint5',
    'gripper',
]

DEFAULT_OUTPUT_JOINT_NAMES = [
    'shoulder_pan',
    'shoulder_lift',
    'elbow_flex',
    'wrist_flex',
    'wrist_roll',
    'gripper',
]


class SO101CommandRelay(Node):
    """Relay and remap incoming JointTrajectory commands."""

    def __init__(self) -> None:
        super().__init__('so101_command_relay')

        self.declare_parameter('input_topic', '/so101/joint_cmd')
        self.declare_parameter(
            'output_topic',
            '/joint_trajectory_controller/joint_trajectory',
        )
        self.declare_parameter('input_joint_names', DEFAULT_INPUT_JOINT_NAMES)
        self.declare_parameter('output_joint_names', DEFAULT_OUTPUT_JOINT_NAMES)
        self.declare_parameter('queue_size', 10)

        input_topic = self.get_parameter('input_topic').get_parameter_value().string_value
        output_topic = self.get_parameter('output_topic').get_parameter_value().string_value
        queue_size = int(self.get_parameter('queue_size').get_parameter_value().integer_value)

        input_joint_names = self.get_parameter('input_joint_names').get_parameter_value().string_array_value
        output_joint_names = self.get_parameter('output_joint_names').get_parameter_value().string_array_value

        self._input_joint_names = list(input_joint_names)
        self._output_joint_names = list(output_joint_names)

        if len(self._input_joint_names) != len(self._output_joint_names):
            raise ValueError(
                'input_joint_names and output_joint_names must have the same length'
            )

        self._name_map = dict(zip(self._input_joint_names, self._output_joint_names))
        self._reverse_name_map = {value: key for key, value in self._name_map.items()}

        self._publisher = self.create_publisher(JointTrajectory, output_topic, queue_size)
        self._subscription = self.create_subscription(
            JointTrajectory,
            input_topic,
            self._on_trajectory,
            queue_size,
        )

        self.get_logger().info(f'Relay active: {input_topic} -> {output_topic}')
        self.get_logger().info(f'Joint mapping: {self._name_map}')

    def _on_trajectory(self, msg: JointTrajectory) -> None:
        incoming_names = list(msg.joint_names) if msg.joint_names else self._input_joint_names

        if len(incoming_names) != len(self._input_joint_names):
            self.get_logger().warning(
                'Ignoring message: expected '
                f'{len(self._input_joint_names)} joints, got {len(incoming_names)}'
            )
            return

        try:
            mapped_names = [self._name_map[name] for name in incoming_names]
        except KeyError as error:
            self.get_logger().warning(
                f'Ignoring message with unknown joint name: {error}'
            )
            return

        relay_msg = JointTrajectory()
        relay_msg.header = msg.header
        relay_msg.joint_names = mapped_names
        relay_msg.points = [
            self._map_point(point, incoming_names, mapped_names) for point in msg.points
        ]

        self._publisher.publish(relay_msg)

    def _map_point(
        self,
        point: JointTrajectoryPoint,
        incoming_names: Sequence[str],
        mapped_names: Sequence[str],
    ) -> JointTrajectoryPoint:
        index_map = {name: idx for idx, name in enumerate(incoming_names)}
        mapped_point = JointTrajectoryPoint()

        mapped_point.positions = self._reorder_field(point.positions, mapped_names, index_map)
        mapped_point.velocities = self._reorder_field(point.velocities, mapped_names, index_map)
        mapped_point.accelerations = self._reorder_field(
            point.accelerations,
            mapped_names,
            index_map,
        )
        mapped_point.effort = self._reorder_field(point.effort, mapped_names, index_map)
        mapped_point.time_from_start = point.time_from_start
        return mapped_point

    def _reorder_field(
        self,
        values: Sequence[float],
        mapped_names: Sequence[str],
        index_map: dict[str, int],
    ) -> list[float]:
        if not values:
            return []

        reordered: list[float] = []
        for output_name in mapped_names:
            input_name = self._reverse_name_map.get(output_name)
            idx = index_map.get(input_name)
            reordered.append(values[idx] if idx is not None and idx < len(values) else 0.0)

        return reordered


def main() -> None:
    rclpy.init()
    node = SO101CommandRelay()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
