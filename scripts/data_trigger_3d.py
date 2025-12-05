#!/usr/bin/env python3

from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
import rclpy
from rclpy.time import Time
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from std_srvs.srv import Trigger
from rclpy.executors import MultiThreadedExecutor


class DataTrigger3D(Node):
    def __init__(self):
        super().__init__('data_trigger_3d')

        # Declare parameters
        self.declare_parameter('sync_time', 1.0)
        self.declare_parameter('msg_sync_time', 0.1)

        # Retrieve parameters
        self.sync_time = self.get_parameter('sync_time').get_parameter_value().double_value
        self.msg_sync_time = self.get_parameter('msg_sync_time').get_parameter_value().double_value

        self.last_image = None
        self.last_cloud = None
        self.last_stamp = None

        # Set up image subscriber
        self.cvb = CvBridge()
        self.img_sub = Subscriber(self, Image, 'image')
        self.pc_sub = Subscriber(self, PointCloud2, 'cloud')
        self.ts = ApproximateTimeSynchronizer(
            fs=[self.img_sub, self.pc_sub],
            queue_size=10,
            slop=self.msg_sync_time,
            allow_headerless=True)
        self.ts.registerCallback(self.sync_cb)

        # Set up publishers
        self.img_pub = self.create_publisher(Image, 'image_out', 10)
        self.pc_pub = self.create_publisher(PointCloud2, 'cloud_out', 10)

        # Set up server
        self.server = self.create_service(Trigger, 'trigger', self.trigger_cb)

    def sync_cb(self,
                img_msg: Image,
                pc_msg: PointCloud2) -> None:
        self.last_image = img_msg
        self.last_cloud = pc_msg
        self.last_stamp = img_msg.header.stamp

    def trigger_cb(self,
                   _req: Trigger.Request,
                   res: Trigger.Response) -> Trigger.Response:
        try:
            if self.last_image is None or self.last_cloud is None:
                raise RuntimeError('No synchronized image/cloud data acquired yet')
            else:
                # Convert header msg to rclpy Time object
                lf_time = Time().from_msg(self.last_stamp)

                # Find difference between now and last frame time (Makes duration object which holds ns only)
                diff = self.get_clock().now() - lf_time

                # Convert nanoseconds to seconds
                diff_sec = float(diff.nanoseconds) / 1e9

                if diff_sec > self.sync_time:
                    raise RuntimeError(f'Last acquired data is {diff_sec - self.sync_time:0.4f} seconds too old')

                self.img_pub.publish(self.last_image)
                self.pc_pub.publish(self.last_cloud)
                self.get_logger().info("Published image and point cloud")

                res.success = True
                res.message = 'Successfully triggered publish'
        except Exception as e:
            res.success = False
            res.message = f'{e}'

        return res


def main(args=None):
    rclpy.init(args=args)
    node = DataTrigger3D()
    node.get_logger().info('Started 3D data trigger node...')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
