import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from my_interfaces.action import MyInterfaces


class MyClient(Node):

    def __init__(self):
        super().__init__('my_client')
        self._action_client = ActionClient(self, MyInterfaces, 'ServerTest')

    def send_goal(self, order):
        goal_msg = MyInterfaces.Goal()
        goal_msg.order = order

        self._action_client.wait_for_server()

        return self._action_client.send_goal_async(goal_msg)


def main(args=None):
    rclpy.init(args=args)

    my_client = MyClient()

    future = my_client.send_goal(10)

    rclpy.spin_until_future_complete(my_client, future)


if __name__ == '__main__':
    main()