"""Reactive driver. Sensor joint commands are absolute angular positions."""
from time import monotonic
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as sensor_qos
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, LaserScan, JointState
from std_msgs.msg import Float64MultiArray
from .policy import camera_heading, command, wheels, Steering, StuckMonitor, scan_valid, FinishDetector


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def decide(scan, lidar_yaw, camera, camera_yaw, camera_fresh, steering=None):
    angles, ranges = scan
    angles = wrap(angles + lidar_yaw)
    front = np.abs(angles) < .30
    # A missing forward view must not be interpreted as free space.
    if np.count_nonzero(front) < 20 or not (
            np.any((angles > -.10) & (angles < 0)) and
            np.any((angles > 0) & (angles < .10))):
        return 0., 0., 'WAIT_FORWARD_SCAN'
    if not scan_valid(angles, ranges):
        return 0., 0., 'WAIT_SCAN'
    hint, confidence = camera
    if not camera_fresh or abs(camera_yaw) > .65:
        confidence = 0.
    v, w = (steering.command if steering is not None else command)(angles, ranges, float(wrap(hint + camera_yaw)), confidence)
    if not np.isfinite(v) or not np.isfinite(w):
        return 0., 0., 'INVALID_COMMAND'
    return v, w, (steering.mode if steering is not None else 'DRIVE') if abs(v) + abs(w) > 1e-5 else 'BLOCKED_BY_SCAN'


class Driver(Node):
    def __init__(self):
        super().__init__('driver')
        self.bridge = CvBridge()
        self.steering = Steering()
        self.finish = FinishDetector()
        self.last_report = -1e9
        self.turn_hint = (0., 0.)
        self.scan_data = (np.array([]), np.array([]))
        self.joints = {}
        self.measured = {}
        self.last_wheels = None
        self.times = {}
        self.out = self.create_publisher(Float64MultiArray, '/velocity_controller/commands', 10)
        self.sensor_out = self.create_publisher(Float64MultiArray, '/sensor_orientation_controller/commands', 10)
        self.create_subscription(Image, '/camera/image_raw', self.image, sensor_qos)
        self.create_subscription(LaserScan, '/diff_drive/scan', self.scan, sensor_qos)
        self.create_subscription(JointState, '/joint_states', self.pose, sensor_qos)
        self.create_timer(.05, self.tick)
        self.get_logger().info('ROBOT V11: corridor centering, measured corner width, footprint check')

    def fresh(self, key, now):
        return now - self.times.get(key, -1e9) < (.35 if key == 'lidar' else .75)

    def image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.finish.observe(frame, monotonic())
            self.times['camera'] = monotonic()
        except Exception as exc:
            self.get_logger().warning(f'Camera conversion failed: {exc}', throttle_duration_sec=5.)

    def pose(self, msg):
        now = monotonic()
        for name, pos in zip(msg.name, msg.position):
            if np.isfinite(pos):
                self.joints[name] = float(pos)
                self.times[name] = now
        positions = dict(zip(msg.name, msg.position))
        names = ("wheel_left_joint", "wheel_right_joint")
        if all(n in positions and np.isfinite(positions[n]) for n in names):
            pair = np.array([positions[n] for n in names])
            if self.last_wheels is not None:
                delta = pair-self.last_wheels
                if np.all(abs(delta) < 10.):
                    self.finish.advance(float(.10*np.mean(delta)))
            self.last_wheels = pair
        for name, vel in zip(msg.name, msg.velocity):
            if np.isfinite(vel):
                self.measured[name] = float(vel)

    def scan(self, msg):
        data = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(data.size) * msg.angle_increment
        valid = (data >= msg.range_min) & ((data <= msg.range_max) | np.isposinf(data))
        self.scan_data = angles, np.where(valid, np.minimum(data, msg.range_max), 0.)
        if data.size:
            self.times['lidar'] = monotonic()

    def tick(self):
        now = monotonic()
        # Send position commands even before receiving joint or camera data.
        self.sensor_out.publish(Float64MultiArray(data=[0., 0.]))
        lidar_yaw = float(wrap(self.joints.get('lidar_joint', 0.)))
        camera_yaw = float(wrap(self.joints.get('camera_joint', 0.)))
        camera_fresh = self.fresh('camera', now) and self.fresh('camera_joint', now)
        wheel_subs = self.out.get_subscription_count()
        sensor_subs = self.sensor_out.get_subscription_count()
        v = w = 0.
        if not wheel_subs or not sensor_subs:
            reason = 'WAIT_CONTROLLER'
        elif not self.fresh('lidar', now) or not self.fresh('lidar_joint', now):
            reason = 'WAIT_LIDAR_OR_JOINT'
        else:
            v, w, reason = decide(self.scan_data, lidar_yaw, self.turn_hint, camera_yaw, camera_fresh, self.steering)
        limit = self.finish.limit(now)
        if self.finish.finished:
            v = w = 0.
            reason = 'FINISHED'
        elif not camera_fresh or (self.finish.brake_since is not None and not all(self.fresh(n, now) for n in ('wheel_left_joint', 'wheel_right_joint'))):
            v = w = 0.
            reason = 'WAIT_FINISH_SENSOR'
        elif self.finish.brake_since is not None:
            if v > limit:
                w *= limit / v
                v = limit
            reason = 'FINISH_PASS' if self.finish.passing else 'FINISH_APPROACH'
        elif not camera_fresh:
            v = w = 0.
            reason = 'WAIT_CAMERA'
        cmd = wheels(v, w)
        self.out.publish(Float64MultiArray(data=cmd))
        if now - self.last_report >= 1.:
            actual = [round(self.measured.get(j, float('nan')), 2) for j in ('wheel_left_joint', 'wheel_right_joint')]
            self.get_logger().info(
                f'{reason} armed={self.finish.armed} green={self.finish.score:.4f} remaining={None if self.finish.target is None else round(self.finish.target-self.finish.travel,2)} v={v:.2f} w={w:.2f} camera={camera_yaw:.2f} lidar={lidar_yaw:.2f} '
                f'visual={self.turn_hint[1]:.2f} cmd={[round(c, 2) for c in cmd]} '
                f'actual={actual} subs={wheel_subs}/{sensor_subs}')
            self.last_report = now


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    driver = Driver()
    try:
        rclpy.spin(driver)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            for _ in range(3):
                driver.out.publish(Float64MultiArray(data=[0., 0.]))
                driver.sensor_out.publish(Float64MultiArray(data=[0., 0.]))
            driver.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
