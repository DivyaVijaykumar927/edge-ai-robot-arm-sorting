import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import String
import json
import time


class PickAndPlaceNode(Node):

    def __init__(self):
        super().__init__('pick_and_place_node')

        self.arm_pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )
        self.gripper_pub = self.create_publisher(
            JointTrajectory,
            '/gripper_controller/joint_trajectory',
            10
        )

        self.detection_sub = self.create_subscription(
            String,
            '/detected_objects',
            self.detection_callback,
            10
        )

        # Exact calculated trajectories to grasp cubes and place in bins
        self.motion_targets = {
            'GREEN': {
                'approach': [-1.5708, 0.9025, 1.5701, 0.6689],
                'grasp':    [-1.5708, 1.2704, 1.4673, 0.4039],
                'lift':     [-1.5708, 0.7656, 1.5389, 0.8371],
                'bin':      [ 1.5708, 1.0021, 1.7535, 0.3861]
            },
            'RED': {
                'approach': [-1.9075, 0.9510, 1.4421, 0.7484],
                'grasp':    [-1.9075, 1.3034, 1.3377, 0.5005],
                'lift':     [-1.9075, 0.8228, 1.4106, 0.9082],
                'bin':      [-4.1244, 1.1147, 1.3762, 0.6507]
            },
            'BLUE': {
                'approach': [-1.2341, 0.9510, 1.4421, 0.7484],
                'grasp':    [-1.2341, 1.3034, 1.3377, 0.5005],
                'lift':     [-1.2341, 0.8228, 1.4106, 0.9082],
                'bin':      [ 0.9828, 1.1147, 1.3762, 0.6507]
            }
        }

        self.arm_joints = ['joint1_base', 'joint2_shoulder', 'joint3_elbow', 'joint4_wrist']
        self.gripper_joints = ['left_finger_joint', 'right_finger_joint']

        self.sorted_colors = set()
        self.is_busy = False

        self.get_logger().info('Pick-and-Place Sequencer Node is ready!')

    def send_arm(self, positions, duration=2.0):
        msg = JointTrajectory()
        msg.joint_names = self.arm_joints
        pt = JointTrajectoryPoint()
        pt.positions = positions
        pt.time_from_start.sec = int(duration)
        pt.time_from_start.nanosec = int((duration - int(duration)) * 1e9)
        msg.points.append(pt)
        self.arm_pub.publish(msg)
        time.sleep(duration + 0.5)

    def send_gripper(self, pos, duration=1.0):
        msg = JointTrajectory()
        msg.joint_names = self.gripper_joints
        pt = JointTrajectoryPoint()
        pt.positions = [pos, pos]
        pt.time_from_start.sec = int(duration)
        msg.points.append(pt)
        self.gripper_pub.publish(msg)
        time.sleep(duration + 0.5)

    def sort_cube(self, color):
        self.is_busy = True
        self.get_logger().info(f'>>> Starting Pick-and-Place for {color} cube! <<<')

        targets = self.motion_targets[color]

        # 1. Open gripper wide
        self.get_logger().info('1. Opening gripper...')
        self.send_gripper(0.012)

        # 2. Hover directly above the cube (first orient base high, then descend to approach)
        self.get_logger().info(f'2. Moving above {color} cube...')
        q1 = targets['approach'][0]
        self.send_arm([q1, 0.0, 0.0, 0.0], duration=1.0)
        self.send_arm(targets['approach'], duration=1.5)

        # 3. Descend to touch and grasp the cube
        self.get_logger().info('3. Descending to grasp position...')
        self.send_arm(targets['grasp'], duration=2.0)

        # 4. Clamp gripper fingers tightly around the cube
        self.get_logger().info('4. Clamping gripper fingers on cube...')
        self.send_gripper(-0.006)

        # 5. Lift cube
        self.get_logger().info('5. Lifting cube from table...')
        self.send_arm(targets['lift'], duration=2.0)

        # 6. Swing to matching bin
        self.get_logger().info(f'6. Transferring to {color} bin...')
        self.send_arm(targets['bin'], duration=3.0)

        # 7. Release cube into bin
        self.get_logger().info('7. Releasing cube into bin...')
        self.send_gripper(0.012)

        # 8. Return home
        self.get_logger().info('8. Returning arm to home...')
        self.send_arm([0.0, 0.0, 0.0, 0.0], duration=2.5)

        self.get_logger().info(f'*** Successfully sorted {color} cube! ***\n')
        self.sorted_colors.add(color)
        self.is_busy = False

    def detection_callback(self, msg):
        if self.is_busy:
            return

        try:
            detections = json.loads(msg.data)
        except Exception:
            return

        for obj in detections:
            color = obj.get('color')
            if color in self.motion_targets and color not in self.sorted_colors:
                self.sort_cube(color)
                break


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
