#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from eyantrasim_msgs.msg import Pose
import math

# Full coordinates for each robot
glacio_coords = [
    (570, 350), (566, 359), (556, 367), (540, 374), (518, 379),
    (491, 380), (460, 378), (426, 373), (391, 364), (356, 352),
    (322, 337), (290, 319), (261, 300), (236, 279), (216, 259),
    (202, 239), (193, 222), (190, 207), (192, 197), (199, 191),
    (211, 190), (226, 195), (244, 205), (264, 221), (284, 242),
    (305, 268), (324, 297), (341, 330), (356, 365), (367, 400),
    (375, 435), (379, 468), (380, 498), (378, 524), (373, 544),
    (365, 559), (356, 568), (347, 569), (338, 564), (330, 552),
    (324, 535), (320, 511), (319, 483), (322, 452), (328, 418),
    (337, 382), (350, 347), (366, 314), (385, 282), (404, 254)
]

crystal_coords = [
    (404, 254), (425, 231), (445, 212), (464, 199), (481, 192),
    (495, 190), (504, 193), (509, 202), (508, 214), (502, 230),
    (491, 249), (473, 269), (451, 289), (424, 310), (394, 328),
    (360, 345), (325, 359), (290, 369), (256, 376), (223, 380),
    (194, 380), (170, 377), (150, 371), (137, 363), (130, 354),
    (130, 345), (137, 336), (150, 328), (170, 322), (194, 319),
    (223, 319), (256, 323), (290, 330), (325, 340), (360, 354),
    (394, 371), (424, 389), (451, 410), (473, 430), (491, 450),
    (502, 469), (508, 485), (509, 497), (504, 506), (495, 509),
    (481, 507), (464, 500), (445, 487), (425, 468), (405, 445)
]

frostbite_coords = [
    (405, 445), (385, 417), (366, 385), (350, 352), (337, 317),
    (328, 281), (322, 247), (319, 216), (320, 188), (324, 164),
    (330, 147), (338, 135), (347, 130), (356, 131), (365, 140),
    (373, 155), (378, 175), (380, 201), (379, 231), (375, 264),
    (367, 299), (356, 334), (341, 369), (324, 402), (305, 431),
    (284, 457), (264, 478), (244, 494), (226, 504), (211, 509),
    (199, 508), (192, 502), (190, 492), (193, 477), (202, 460),
    (216, 440), (236, 420), (261, 399), (290, 380), (322, 362),
    (356, 347), (391, 335), (426, 326), (460, 321), (491, 319),
    (518, 320), (540, 325), (556, 332), (566, 340), (570, 349)
]

class FlowerFollower(Node):
    def __init__(self):
        super().__init__('flower_follower')

        self.pubs = {
            'glacio': self.create_publisher(Twist, '/eyantrasim/glacio/cmd_vel', 10),
            'crystal': self.create_publisher(Twist, '/eyantrasim/crystal/cmd_vel', 10),
            'frostbite': self.create_publisher(Twist, '/eyantrasim/frostbite/cmd_vel', 10)
        }

        self.paths = {
            'glacio': glacio_coords,
            'crystal': crystal_coords,
            'frostbite': frostbite_coords
        }

        self.indices = {'glacio': 0, 'crystal': 0, 'frostbite': 0}
        self.current_poses = {'glacio':[0,0,0], 'crystal':[0,0,0], 'frostbite':[0,0,0]}

        # Subscribe to robot poses
        for robot in self.current_poses.keys():
            self.create_subscription(Pose, f'/eyantrasim/{robot}/pose',
                                     lambda msg, r=robot: self.update_pose(r, msg), 10)

        self.timer = self.create_timer(0.05, self.move_robots)

    def update_pose(self, robot, msg: Pose):
        self.current_poses[robot] = [msg.x, msg.y, msg.theta]

    def move_robots(self):
        for robot, pub in self.pubs.items():
            idx = self.indices[robot]
            path = self.paths[robot]
            x, y, theta = self.current_poses[robot]

            if idx >= len(path):
                continue

            target_x, target_y = path[idx]
            dx = target_x - x
            dy = target_y - y
            distance = math.hypot(dx, dy)
            target_angle = math.atan2(dy, dx)
            angle_diff = self.normalize_angle(target_angle - theta)

            cmd = Twist()
            if abs(angle_diff) > 0.05:
                cmd.angular.z = 2.0 * angle_diff
                cmd.linear.x = 0.0
            else:
                cmd.angular.z = 0.0
                cmd.linear.x = min(0.5, 0.5 * distance)

            pub.publish(cmd)

            if distance < 2.0:
                self.indices[robot] += 1

        if all(idx >= len(self.paths[r]) for r, idx in self.indices.items()):
            self.get_logger().info("All robots completed flower pattern!")
            self.destroy_timer(self.timer)

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2*math.pi
        while angle < -math.pi:
            angle += 2*math.pi
        return angle

def main(args=None):
    rclpy.init(args=args)
    node = FlowerFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
