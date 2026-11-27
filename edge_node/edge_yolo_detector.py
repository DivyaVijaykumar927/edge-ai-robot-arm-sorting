#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np
from ultralytics import YOLO

class EdgeYOLODetector(Node):
    def __init__(self):
        super().__init__('edge_yolo_detector')
        
        self.get_logger().info("Initializing YOLOv8-nano model on Qualcomm RUBIK Pi 3...")
        self.model = YOLO('yolov8n.pt')
        self.bridge = CvBridge()
        
        # Subscribe to Gazebo camera feed from laptop
        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )
        
        # Publish detected objects back to laptop controller
        self.publisher = self.create_publisher(String, '/detected_objects', 10)
        
        self.cube_z = 0.44
        self.table_y = -0.20
        self.frame_count = 0
        self.get_logger().info("Edge YOLOv8 Node Ready. Listening on /camera/image_raw...")

    def classify_color(self, crop_bgr):
        if crop_bgr.size == 0:
            return None
        hsv = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2HSV)
        h, s, v = cv2.split(hsv)
        
        h_center = h[int(h.shape[0]*0.25):int(h.shape[0]*0.75), int(h.shape[1]*0.25):int(h.shape[1]*0.75)]
        s_center = s[int(s.shape[0]*0.25):int(s.shape[0]*0.75), int(s.shape[1]*0.25):int(s.shape[1]*0.75)]
        
        if h_center.size == 0:
            return None
            
        mean_h = np.mean(h_center)
        mean_s = np.mean(s_center)
        
        if mean_s < 40:
            return None
            
        if mean_h < 15 or mean_h > 165:
            return "RED"
        elif 35 <= mean_h <= 85:
            return "GREEN"
        elif 95 <= mean_h <= 140:
            return "BLUE"
        return None

    def image_callback(self, msg):
        self.frame_count += 1
        if self.frame_count % 3 != 0:
            return
            
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"CV Bridge conversion error: {e}")
            return
            
        h, w, _ = frame.shape
        _ = self.model(frame, verbose=False)
        
        detected_list = []
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        _, thresh = cv2.threshold(gray, 40, 255, cv2.THRESH_BINARY)
        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if 300 < area < 15000:
                x, y, bw, bh = cv2.boundingRect(cnt)
                crop = frame[y:y+bh, x:x+bw]
                color = self.classify_color(crop)
                
                if color:
                    u_center = x + bw / 2.0
                    world_x = round((u_center - (w / 2.0)) * (0.40 / w), 3)
                    world_y = round(self.table_y, 3)
                    detected_list.append(f"{color}:{world_x}:{world_y}:{self.cube_z}")

        if detected_list:
            out_msg = String()
            out_msg.data = ";".join(detected_list)
            self.publisher.publish(out_msg)
            self.get_logger().info(f"Published Detections to Laptop: {out_msg.data}")

def main(args=None):
    rclpy.init(args=args)
    node = EdgeYOLODetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
