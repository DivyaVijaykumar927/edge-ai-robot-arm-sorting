import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np
import json


class ColourDetector(Node):

    def __init__(self):
        super().__init__('colour_detector')

        self.bridge = CvBridge()

        # Subscriber to Gazebo camera feed
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        # Publisher for the annotated image with bounding boxes
        self.image_pub = self.create_publisher(
            Image,
            '/camera/detected_image',
            10
        )

        # Publisher for detected object positions
        self.detection_pub = self.create_publisher(
            String,
            '/detected_objects',
            10
        )

        # HSV Threshold Ranges
        self.colour_ranges = {
            'RED': {
                'lower': np.array([0, 100, 100]),
                'upper': np.array([10, 255, 255]),
                'box_color': (0, 0, 255)
            },
            'GREEN': {
                'lower': np.array([35, 100, 100]),
                'upper': np.array([85, 255, 255]),
                'box_color': (0, 255, 0)
            },
            'BLUE': {
                'lower': np.array([100, 100, 100]),
                'upper': np.array([140, 255, 255]),
                'box_color': (255, 0, 0)
            }
        }

        self.get_logger().info('Colour Detector Node has been initialized.')

    def image_callback(self, msg):
        try:
            # Convert ROS 2 Image to OpenCV BGR
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge conversion error: {e}')
            return

        # Convert to HSV color space
        hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        detections = []

        for color_name, params in self.colour_ranges.items():
            mask = cv2.inRange(hsv_image, params['lower'], params['upper'])

            # Find contours
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for cnt in contours:
                area = cv2.contourArea(cnt)
                # Filter out small noise
                if area > 100:
                    x, y, w, h = cv2.boundingRect(cnt)
                    cx = x + w // 2
                    cy = y + h // 2

                    # Convert pixel coords to estimated tabletop coords (in metres)
                    # Camera center is u=320 -> x=0.0m, resolution scale = 0.000825 m/pixel
                    table_x = (cx - 320) * 0.000825
                    table_y = -0.20  # Target pickup distance on table

                    detections.append({
                        'color': color_name,
                        'pixel_x': cx,
                        'pixel_y': cy,
                        'table_x': round(table_x, 3),
                        'table_y': round(table_y, 3)
                    })

                    # Draw rectangle and centroid
                    cv2.rectangle(cv_image, (x, y), (x + w, y + h), params['box_color'], 2)
                    cv2.circle(cv_image, (cx, cy), 4, (0, 255, 255), -1)

                    # Put text label
                    label = f'{color_name} ({cx},{cy})'
                    cv2.putText(
                        cv_image, label, (x - 10, y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, params['box_color'], 2
                    )

        # Publish the annotated image
        annotated_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
        self.image_pub.publish(annotated_msg)

        # Publish detection data if cubes are found
        if detections:
            data_str = json.dumps(detections)
            msg_out = String()
            msg_out.data = data_str
            self.detection_pub.publish(msg_out)


def main(args=None):
    rclpy.init(args=args)
    node = ColourDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
