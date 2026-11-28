#!/usr/bin/env python3
"""下游速度适配器：/cmd_vel -> /omni_base_controller/cmd_vel（计划任务 1.4）。

为什么要它：Nav2 速度链最后一段（velocity_smoother -> collision_monitor）发的是
geometry_msgs/Twist，而 omni_wheel_drive_controller 只收 **TwistStamped**，并且按
消息头时间戳判断命令是否陈旧（cmd_vel_timeout 到期即停车）。适配器只做两件事：

  1. 改消息类型（Twist -> TwistStamped）；
  2. 给时间戳：上游本来就是 TwistStamped 时**原样沿用**它的 header.stamp；上游是
     Twist 时用本节点收到时刻的仿真时间。

速度数值一律不加工（不裁剪、不平滑、不加权），安全限速属于 collision_monitor 的职责，
放在这里会把"最终底盘指令"和"安全层输出"混成同一个来源。

它是速度链的**最后一段**，因此在 omni 分支里 /cmd_vel 不再桥接进 Gazebo：
唯一进底盘的通路是 /cmd_vel -> 适配器 -> omni_base_controller。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from geometry_msgs.msg import Twist, TwistStamped


class OmniCmdAdapter(Node):
    def __init__(self):
        super().__init__('omni_cmd_adapter')
        self.declare_parameter('input_type', 'twist')      # twist | stamped
        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter('output_topic', '/omni_base_controller/cmd_vel')

        input_type = self.get_parameter('input_type').value
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value

        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self._pub = self.create_publisher(TwistStamped, output_topic, qos)
        self._stamped = input_type == 'stamped'
        if self._stamped:
            self.create_subscription(TwistStamped, input_topic, self._on_stamped, qos)
        else:
            self.create_subscription(Twist, input_topic, self._on_twist, qos)

        self._fwd = 0
        self.create_timer(5.0, self._report)
        self.get_logger().info(
            'omni_cmd_adapter: %s(%s) -> %s(%s)'
            % (input_topic, 'TwistStamped' if self._stamped else 'Twist',
               output_topic, 'TwistStamped'))

    def _report(self):
        self.get_logger().info('omni_cmd_adapter: forwarded %d commands' % self._fwd)

    def _publish(self, lin_x, lin_y, ang_z, stamp):
        out = TwistStamped()
        out.header.stamp = stamp
        out.header.frame_id = 'base_footprint'
        out.twist.linear.x = float(lin_x)
        out.twist.linear.y = float(lin_y)
        out.twist.angular.z = float(ang_z)
        self._pub.publish(out)
        self._fwd += 1

    def _on_twist(self, msg: Twist):
        self._publish(msg.linear.x, msg.linear.y, msg.angular.z,
                      self.get_clock().now().to_msg())

    def _on_stamped(self, msg: TwistStamped):
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()
        self._publish(msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z, stamp)


def main():
    rclpy.init()
    node = OmniCmdAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()