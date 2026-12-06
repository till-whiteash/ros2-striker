"""A small 2D soccer field simulator with a rendered robot camera.

No Gazebo needed: the robot is an omnidirectional walker (like a humanoid's
walk engine), the ball rolls with friction, and the robot's camera image is
drawn with the same pinhole model the ball detector uses.

Subscribes:  /cmd_vel  (geometry_msgs/Twist: linear.x, linear.y, angular.z in the robot frame)
             /kick     (std_msgs/Empty)
Publishes:   /camera/image_raw (sensor_msgs/Image)   what the robot sees
             /robot_pose       (geometry_msgs/Pose2D) robot pose on the field (stand-in for localisation)
             /field_view       (sensor_msgs/Image)   top-down debug view
             /goals            (std_msgs/Int32)      goals scored so far
Field frame: origin at the centre spot, +x towards the goal we attack, +y left.
"""
import math
import os
import random

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose2D, Twist
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, Int32

from striker_vision.camera_model import Camera

GRASS = (40, 125, 45)
SKY = (215, 190, 150)
LINE = (240, 240, 240)
BALL = (0, 130, 255)  # orange, BGR


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def to_robot(px, py, rx, ry, rth):
    """Field point -> robot frame."""
    dx, dy = px - rx, py - ry
    c, s = math.cos(rth), math.sin(rth)
    return c * dx + s * dy, -s * dx + c * dy


class FieldSim(Node):
    def __init__(self):
        super().__init__('field_sim')
        p = self.declare_parameter
        self.L = p('field_length', 9.0).value
        self.W = p('field_width', 6.0).value
        self.goal_w = p('goal_width', 2.6).value
        self.R = p('ball_radius', 0.11).value
        self.robot_r = p('robot_radius', 0.2).value
        self.max_v = p('max_speed', 0.6).value
        self.max_w = p('max_turn', 1.6).value
        self.kick_speed = p('kick_speed', 3.2).value
        self.friction = p('ball_friction', 0.7).value
        self.dt = 1.0 / p('rate', 30.0).value
        self.record_dir = p('record_dir', '').value
        self.record_every = p('record_every', 3).value
        self.rng = random.Random(p('seed', 7).value)
        self.camera = Camera(
            width=p('camera.width', 320).value,
            height=p('camera.height', 240).value,
            hfov_deg=p('camera.hfov_deg', 70.0).value,
            mount_height=p('camera.mount_height', 0.55).value,
            tilt_deg=p('camera.tilt_deg', 25.0).value,
        )

        self.rx, self.ry, self.rth = -3.0, 0.0, 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.bvx = self.bvy = 0.0
        self.goals = 0
        self.frame = 0
        self.reset_ball()

        self.bridge = CvBridge()
        self.cam_pub = self.create_publisher(Image, 'camera/image_raw', 2)
        self.view_pub = self.create_publisher(Image, 'field_view', 2)
        self.pose_pub = self.create_publisher(Pose2D, 'robot_pose', 10)
        self.goal_pub = self.create_publisher(Int32, 'goals', 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(Empty, 'kick', self.on_kick, 10)
        self.create_timer(self.dt, self.step)
        if self.record_dir:
            os.makedirs(self.record_dir, exist_ok=True)
        self.get_logger().info('Field simulator running')

    # ---- inputs -------------------------------------------------------
    def on_cmd(self, msg):
        self.cmd = (clamp(msg.linear.x, -self.max_v, self.max_v),
                    clamp(msg.linear.y, -self.max_v, self.max_v),
                    clamp(msg.angular.z, -self.max_w, self.max_w))

    def on_kick(self, _msg):
        bx, by = to_robot(self.bx, self.by, self.rx, self.ry, self.rth)
        if 0.0 < bx < self.robot_r + self.R + 0.2 and abs(by) < 0.18:
            self.bvx = self.kick_speed * math.cos(self.rth)
            self.bvy = self.kick_speed * math.sin(self.rth)
            self.get_logger().info('Kick!')

    # ---- physics ------------------------------------------------------
    def reset_ball(self):
        self.bx = self.rng.uniform(-1.0, 2.5)
        self.by = self.rng.uniform(-2.0, 2.0)
        self.bvx = self.bvy = 0.0

    def step(self):
        dt = self.dt
        vx, vy, w = self.cmd
        c, s = math.cos(self.rth), math.sin(self.rth)
        self.rx = clamp(self.rx + (c * vx - s * vy) * dt, -self.L / 2 - 0.5, self.L / 2 + 0.5)
        self.ry = clamp(self.ry + (s * vx + c * vy) * dt, -self.W / 2 - 0.5, self.W / 2 + 0.5)
        self.rth = math.atan2(math.sin(self.rth + w * dt), math.cos(self.rth + w * dt))

        speed = math.hypot(self.bvx, self.bvy)
        if speed > 0:
            new = max(0.0, speed - self.friction * dt)
            self.bvx, self.bvy = self.bvx * new / speed, self.bvy * new / speed
        self.bx += self.bvx * dt
        self.by += self.bvy * dt

        # The robot body pushes the ball (dribbling).
        dx, dy = self.bx - self.rx, self.by - self.ry
        dist, touch = math.hypot(dx, dy), self.robot_r + self.R
        if 1e-6 < dist < touch:
            self.bx, self.by = self.rx + dx / dist * touch, self.ry + dy / dist * touch

        if self.bx > self.L / 2 and abs(self.by) < self.goal_w / 2:
            self.goals += 1
            self.get_logger().info(f'GOAL! total {self.goals}')
            self.goal_pub.publish(Int32(data=self.goals))
            self.reset_ball()
        elif abs(self.bx) > self.L / 2 or abs(self.by) > self.W / 2:
            self.get_logger().info('Ball out of play, resetting')
            self.reset_ball()

        stamp = self.get_clock().now().to_msg()
        self.pose_pub.publish(Pose2D(x=self.rx, y=self.ry, theta=self.rth))
        img = self.bridge.cv2_to_imgmsg(self.render_camera(), 'bgr8')
        img.header.stamp, img.header.frame_id = stamp, 'camera'
        self.cam_pub.publish(img)

        self.frame += 1
        recording = self.record_dir and self.frame % self.record_every == 0
        if self.view_pub.get_subscription_count() or recording:
            view = self.render_field()
            if self.view_pub.get_subscription_count():
                self.view_pub.publish(self.bridge.cv2_to_imgmsg(view, 'bgr8'))
            if recording:
                cv2.imwrite(os.path.join(self.record_dir, f'frame_{self.frame:05d}.png'), view)

    # ---- rendering ----------------------------------------------------
    def render_camera(self):
        cam = self.camera
        img = np.empty((cam.height, cam.width, 3), np.uint8)
        img[:] = GRASS
        horizon = int(cam.cy - cam.focal * math.tan(math.radians(cam.tilt_deg)))
        if horizon > 0:
            img[:horizon] = SKY

        # Opponent goal posts, so the image is not just grass.
        for side in (-1, 1):
            gx, gy = to_robot(self.L / 2, side * self.goal_w / 2, self.rx, self.ry, self.rth)
            base, top = cam.project(gx, gy, 0.0), cam.project(gx, gy, 0.9)
            if base and top:
                thick = max(1, int(cam.focal * 0.05 / base[2]))
                cv2.line(img, (int(base[0]), int(base[1])), (int(top[0]), int(top[1])), LINE, thick)

        bx, by = to_robot(self.bx, self.by, self.rx, self.ry, self.rth)
        proj = cam.project(bx, by, self.R)
        if proj:
            u, v, depth = proj
            r = cam.focal * self.R / depth
            if -r < u < cam.width + r and -r < v < cam.height + r:
                cv2.circle(img, (int(round(u)), int(round(v))), max(1, int(round(r))), BALL, -1,
                           lineType=cv2.LINE_AA)
        return img

    def render_field(self, scale=60, margin=30):
        L, W = self.L, self.W
        h, w = int(W * scale + 2 * margin), int(L * scale + 2 * margin)
        img = np.empty((h, w, 3), np.uint8)
        img[:] = GRASS

        def px(x, y):
            return int(margin + (x + L / 2) * scale), int(margin + (W / 2 - y) * scale)

        cv2.rectangle(img, px(-L / 2, W / 2), px(L / 2, -W / 2), LINE, 2)
        cv2.line(img, px(0, W / 2), px(0, -W / 2), LINE, 2)
        cv2.circle(img, px(0, 0), int(0.75 * scale), LINE, 2)
        for gx in (-L / 2, L / 2):
            d = 0.4 if gx > 0 else -0.4
            cv2.rectangle(img, px(gx, self.goal_w / 2), px(gx + d, -self.goal_w / 2), (200, 200, 200), 2)

        cv2.circle(img, px(self.bx, self.by), max(3, int(self.R * scale)), BALL, -1, cv2.LINE_AA)
        cv2.circle(img, px(self.rx, self.ry), int(self.robot_r * scale), (230, 80, 30), -1, cv2.LINE_AA)
        hx, hy = self.rx + 0.35 * math.cos(self.rth), self.ry + 0.35 * math.sin(self.rth)
        cv2.line(img, px(self.rx, self.ry), px(hx, hy), (255, 255, 255), 2, cv2.LINE_AA)
        # Camera field of view.
        half = math.radians(self.camera.hfov_deg) / 2
        for a in (-half, half):
            ex, ey = self.rx + 2.5 * math.cos(self.rth + a), self.ry + 2.5 * math.sin(self.rth + a)
            cv2.line(img, px(self.rx, self.ry), px(ex, ey), (180, 220, 180), 1, cv2.LINE_AA)
        cv2.putText(img, f'Goals: {self.goals}', (margin, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 2)
        return img


def main():
    rclpy.init()
    node = FieldSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
