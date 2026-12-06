"""Pinhole camera on a robot, looking forward and tilted down at the ground.

Frames
------
Robot frame: x forward, y left, z up, origin on the ground under the camera.
Camera frame (OpenCV): x right, y down, z out of the lens.

Both the simulator (to draw what the robot sees) and the ball detector (to turn
a pixel back into a position on the field) use this one model, so the two
always agree.
"""
from dataclasses import dataclass
import math


@dataclass
class Camera:
    width: int = 320
    height: int = 240
    hfov_deg: float = 70.0      # horizontal field of view
    mount_height: float = 0.55  # metres above the ground
    tilt_deg: float = 25.0      # pitched down from horizontal

    @property
    def focal(self) -> float:
        return (self.width / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)

    @property
    def cx(self) -> float:
        return self.width / 2.0

    @property
    def cy(self) -> float:
        return self.height / 2.0

    def robot_to_camera(self, x, y, z):
        """Point in the robot frame -> point in the camera frame."""
        # Optical axis in the robot frame is (cos t, 0, -sin t); image "down"
        # is (-sin t, 0, -cos t); image "right" is (0, -1, 0).
        t = math.radians(self.tilt_deg)
        dz = z - self.mount_height
        xc = -y
        yc = -x * math.sin(t) - dz * math.cos(t)
        zc = x * math.cos(t) - dz * math.sin(t)
        return xc, yc, zc

    def project(self, x, y, z):
        """Robot-frame point -> (u, v, depth). None if behind the camera."""
        xc, yc, zc = self.robot_to_camera(x, y, z)
        if zc <= 1e-6:
            return None
        f = self.focal
        return self.cx + f * xc / zc, self.cy + f * yc / zc, zc

    def pixel_to_ground(self, u, v, plane_z=0.0):
        """Intersect the ray through pixel (u, v) with the plane z = plane_z.

        Returns (x, y) in the robot frame, or None if the ray points above the
        horizon and never reaches the plane.
        """
        f = self.focal
        t = math.radians(self.tilt_deg)
        # Ray direction in the camera frame.
        dxc, dyc, dzc = (u - self.cx) / f, (v - self.cy) / f, 1.0
        # Rotate back into the robot frame (inverse of robot_to_camera).
        dx = dzc * math.cos(t) - dyc * math.sin(t)
        dy = -dxc
        dz = -dyc * math.cos(t) - dzc * math.sin(t)
        if dz >= -1e-9:
            return None
        s = (plane_z - self.mount_height) / dz
        if s <= 0:
            return None
        return s * dx, s * dy
