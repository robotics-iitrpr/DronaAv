import threading

from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class LatestFrameCamera:

    def __init__(
        self,
        node,
        topic="/camera/image_raw"
    ):

        self.node = node

        self.bridge = CvBridge()

        self.lock = threading.Lock()

        self.frame = None
        self.new = False

        self.cap_count = 0

        self.subscription = node.create_subscription(
            Image,
            topic,
            self.image_callback,
            qos_profile_sensor_data
        )

    def image_callback(self, msg):

        try:

            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8"
            )

            with self.lock:

                self.frame = frame
                self.new = True
                self.cap_count += 1

        except Exception as e:

            self.node.get_logger().error(
                f"Camera frame conversion failed: {e}"
            )

    def opened(self):

        with self.lock:
            return self.frame is not None

    def start(self):
        pass

    def read(self):

        with self.lock:

            if not self.new:
                return None

            self.new = False

            return self.frame.copy()

    def release(self):

        self.node.destroy_subscription(
            self.subscription
        )