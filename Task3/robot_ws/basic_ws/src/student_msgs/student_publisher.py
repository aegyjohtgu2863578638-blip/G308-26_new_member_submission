#!/usr/bin/env python3
"""
发布者节点：每隔 1 秒在话题 student_info 上发布一条 StudentInfo 消息。

话题：
    student_info (StudentInfo) — 发布学号和姓名的自定义消息话题

消息字段：
    student_id   — 学号
    student_name — 姓名

运行方式：
    ros2 run student_msgs student_publisher.py
"""

import rclpy
from rclpy.node import Node
from student_msgs.msg import StudentInfo  # 导入自定义消息类型


class StudentPublisher(Node):
    """发布者节点类：创建定时器，周期性地发布 StudentInfo 消息。"""

    def __init__(self):
        """初始化发布者节点。

        创建 publisher 对象（话题名 student_info，队列长度 10），
        并设置 1 秒周期的定时器，到期时调用 timer_callback 发布消息。
        """
        super().__init__('student_publisher')  # 节点名称

        # 创建发布者：话题名 'student_info'，消息类型 StudentInfo，队列长度 10
        self.publisher_ = self.create_publisher(StudentInfo, 'student_info', 10)

        # 创建定时器：每隔 1.0 秒调用一次 timer_callback 函数
        timer_period = 1.0  # 定时器周期，单位：秒
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info('Student Publisher Node 已启动')

    def timer_callback(self):
        """定时器回调函数：构造 StudentInfo 消息并发布。

        每次被定时器触发时，创建一条 StudentInfo 消息，
        填入学号和姓名，然后发布到 student_info 话题。
        """
        # 构造消息对象
        msg = StudentInfo()
        msg.student_id = '2025115959'      # 学号
        msg.student_name = '周卓立'        # 姓名

        # 发布消息到话题
        self.publisher_.publish(msg)

        # 日志输出已发布的内容
        self.get_logger().info(
            f'发布 -> 学号: {msg.student_id}, 姓名: {msg.student_name}'
        )


def main(args=None):
    """主函数：初始化 ROS2，创建节点，进入事件循环。"""
    rclpy.init(args=args)                  # 初始化 rclpy 客户端库
    node = StudentPublisher()              # 创建发布者节点实例
    try:
        rclpy.spin(node)                   # 进入事件循环，等待定时器触发
    except KeyboardInterrupt:
        pass                               # 用户按 Ctrl+C，正常退出
    finally:
        node.destroy_node()                # 销毁节点
        rclpy.shutdown()                   # 关闭 rclpy


if __name__ == '__main__':
    main()
