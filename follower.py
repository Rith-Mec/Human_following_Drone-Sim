#!/usr/bin/env python3
"""
Vision follower for PX4 + MAVROS (simulation and real drone).

YOLO11 detects people, ByteTrack keeps a stable ID on one of them, and this
node sends body-frame velocity + yaw-rate setpoints to
/mavros/setpoint_raw/local.

Image source (pick ONE with parameters):
  * image_topic:='/drone/image_raw'  -> ROS image topic (Gazebo camera, closed loop)
  * video_file:='/path/video.mp4'    -> video file (looped)
  * otherwise                         -> webcam camera_index

Setpoints are ALWAYS published at 20 Hz (zeros when there is no target),
because PX4 only accepts and keeps Offboard mode while a setpoint stream exists.

MAVROS body-frame convention used here (FLU):
    velocity.x > 0  -> forward
    yaw_rate   > 0  -> turn LEFT (counter-clockwise seen from above)

Note: cv_bridge is deliberately NOT used (it can clash with the numpy version
inside the venv). Images are converted with numpy instead.
"""
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget
from sensor_msgs.msg import Image
from ultralytics import YOLO


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Follower(Node):
    def __init__(self):
        super().__init__('follower')

        # ---------------- parameters ----------------
        self.declare_parameter('model', 'yolo11n.pt')
        self.declare_parameter('image_topic', '')     # ROS image topic (sim camera)
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('video_file', '')      # use a video instead of a webcam
        self.declare_parameter('imgsz', 320)
        self.declare_parameter('conf', 0.25)          # detection confidence threshold
        self.declare_parameter('target_class', 0)     # 0 = person (COCO)
        self.declare_parameter('desired_height', 0.45)  # target fills 45% of image height
        self.declare_parameter('k_yaw', 1.2)
        self.declare_parameter('k_fwd', 2.0)
        self.declare_parameter('max_yaw', 0.5)        # rad/s
        self.declare_parameter('max_fwd', 0.8)        # m/s
        self.declare_parameter('deadband', 0.05)
        self.declare_parameter('k_z', 0.8)            # vertical centering gain (0 = off)
        self.declare_parameter('max_z', 0.3)          # m/s climb / descent limit
        self.declare_parameter('target_cy', 0.5)      # keep target at this image height (0 top, 1 bottom)
        self.declare_parameter('min_alt', 1.0)        # m above takeoff point: never descend below
        self.declare_parameter('max_alt', 6.0)        # m above takeoff point: never climb above
        self.declare_parameter('lost_timeout', 0.5)   # s without target -> hover
        self.declare_parameter('show', True)          # preview window
        self.declare_parameter('enable_motion', True)  # False = always send zeros

        g = lambda name: self.get_parameter(name).value
        self.target_class = g('target_class')
        self.desired_height = g('desired_height')
        self.k_yaw = g('k_yaw')
        self.k_fwd = g('k_fwd')
        self.max_yaw = g('max_yaw')
        self.max_fwd = g('max_fwd')
        self.deadband = g('deadband')
        self.k_z = g('k_z')
        self.max_z = g('max_z')
        self.target_cy = g('target_cy')
        self.min_alt = g('min_alt')
        self.max_alt = g('max_alt')
        self.lost_timeout = g('lost_timeout')
        self.imgsz = g('imgsz')
        self.conf = g('conf')
        self.show = g('show')
        self.enable_motion = g('enable_motion')
        self.image_topic = g('image_topic')

        # ---------------- image source ----------------
        self.cap = None
        self.is_file = False
        self.latest = None
        self.frame_lock = threading.Lock()
        self.last_image_time = time.time()
        self.warned_encoding = False

        if self.image_topic:
            self.create_subscription(
                Image, self.image_topic, self.image_cb, qos_profile_sensor_data)
            self.get_logger().info(f'Image source: ROS topic {self.image_topic}')
        else:
            video = g('video_file')
            self.is_file = bool(video)
            self.cap = cv2.VideoCapture(video if video else g('camera_index'))
            if not self.is_file:
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            if not self.cap.isOpened():
                self.get_logger().error('Cannot open camera / video source')
            self.get_logger().info('Image source: webcam / video file')

        self.model = YOLO(g('model'), task='detect')

        # ---------------- state ----------------
        self.target = None        # {'cx': .., 'cy': .., 'h': .., 'stamp': ..}
        self.locked_id = None
        self.altitude = None      # from /mavros/local_position/pose
        self.alt_stamp = 0.0
        self.cmd_text = ''

        # ---------------- ROS ----------------
        self.pub = self.create_publisher(
            PositionTarget, '/mavros/setpoint_raw/local', 10)
        self.create_subscription(
            PoseStamped, '/mavros/local_position/pose', self.pose_cb,
            qos_profile_sensor_data)
        self.create_timer(0.05, self.control_loop)    # 20 Hz
        self.get_logger().info(
            f'Follower ready. enable_motion={self.enable_motion}')

    # ------------------------------------------------------------
    def image_cb(self, msg):
        """Store the newest ROS image as a BGR numpy array (no cv_bridge)."""
        enc = msg.encoding
        channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4,
                    'bgra8': 4, 'mono8': 1}.get(enc)
        if channels is None:
            if not self.warned_encoding:
                self.get_logger().error(f'Unsupported image encoding: {enc}')
                self.warned_encoding = True
            return

        buf = np.asarray(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        img = buf[:, :msg.width * channels].reshape(msg.height, msg.width, channels)

        if enc == 'rgb8':
            frame = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif enc == 'rgba8':
            frame = cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
        elif enc == 'bgra8':
            frame = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
        elif enc == 'mono8':
            frame = cv2.cvtColor(np.ascontiguousarray(img[:, :, 0]),
                                 cv2.COLOR_GRAY2BGR)
        else:                                          # bgr8
            frame = np.ascontiguousarray(img)

        with self.frame_lock:
            self.latest = frame
        self.last_image_time = time.time()

    # ------------------------------------------------------------
    def pose_cb(self, msg):
        self.altitude = msg.pose.position.z       # m above takeoff point (ENU: up)
        self.alt_stamp = time.time()

    # ------------------------------------------------------------
    def get_frame(self):
        if self.image_topic:
            with self.frame_lock:
                frame, self.latest = self.latest, None
            if frame is None:
                time.sleep(0.005)
            return frame
        ok, frame = self.cap.read()
        if not ok:
            if self.is_file:                          # loop the video
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            else:
                time.sleep(0.05)
            return None
        return frame

    # ------------------------------------------------------------
    def vision_step(self):
        """Grab one frame, detect + track, update self.target.
        Returns an annotated frame for the preview window (or None)."""
        frame = self.get_frame()
        if frame is None:
            return None

        res = self.model.track(
            frame, persist=True, tracker='bytetrack.yaml',
            classes=[self.target_class], imgsz=self.imgsz,
            conf=self.conf, verbose=False)[0]

        boxes = res.boxes
        if boxes is not None and len(boxes) > 0 and boxes.id is not None:
            ids = boxes.id.int().tolist()
            xywhn = boxes.xywhn.tolist()          # normalized cx, cy, w, h
            # (Re)lock on the largest person if we have no lock
            if self.locked_id not in ids:
                biggest = max(range(len(ids)),
                              key=lambda i: xywhn[i][2] * xywhn[i][3])
                self.locked_id = ids[biggest]
            i = ids.index(self.locked_id)
            self.target = {'cx': xywhn[i][0], 'cy': xywhn[i][1],
                           'h': xywhn[i][3], 'stamp': time.time()}

        if not self.show:
            return None
        annotated = res.plot()
        h, w = annotated.shape[:2]
        cv2.line(annotated, (w // 2, 0), (w // 2, h), (255, 255, 0), 1)
        cv2.putText(annotated, self.cmd_text, (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        return annotated

    # ------------------------------------------------------------
    def control_loop(self):
        msg = PositionTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.coordinate_frame = PositionTarget.FRAME_BODY_NED
        # Ignore position, acceleration and yaw angle; use velocity + yaw rate
        msg.type_mask = 1479

        vx, vz, yaw_rate = 0.0, 0.0, 0.0
        t = self.target
        if t and time.time() - t['stamp'] < self.lost_timeout:
            err_x = t['cx'] - 0.5                    # + = target right of center
            err_size = self.desired_height - t['h']  # + = target too far away
            if abs(err_x) > self.deadband:
                # target on the right -> turn right (negative yaw rate)
                yaw_rate = clamp(-self.k_yaw * err_x, -self.max_yaw, self.max_yaw)
            if abs(err_size) > self.deadband:
                vx = clamp(self.k_fwd * err_size, -self.max_fwd, self.max_fwd)
            err_y = t['cy'] - self.target_cy         # + = target below the center
            if self.k_z > 0.0 and abs(err_y) > self.deadband:
                # target low in the image -> descend (FLU: +z is up)
                vz = clamp(-self.k_z * err_y, -self.max_z, self.max_z)
            # altitude safety: move vertically only if altitude is known and within limits
            if vz != 0.0:
                alt_ok = (self.altitude is not None
                          and time.time() - self.alt_stamp < 1.0)
                if not alt_ok:
                    vz = 0.0
                elif vz < 0.0 and self.altitude <= self.min_alt:
                    vz = 0.0
                elif vz > 0.0 and self.altitude >= self.max_alt:
                    vz = 0.0
            status = (f'TRACKING id={self.locked_id} cx={t["cx"]:.2f} '
                      f'cy={t["cy"]:.2f} h={t["h"]:.2f}')
        else:
            self.locked_id = None                    # lost -> hover, re-acquire
            status = 'NO TARGET (hover)'

        if not self.enable_motion:
            vx, vz, yaw_rate = 0.0, 0.0, 0.0
            status += ' [motion disabled]'

        msg.velocity.x = vx
        msg.velocity.y = 0.0
        msg.velocity.z = vz                          # 0 = hold altitude
        msg.yaw_rate = yaw_rate
        self.pub.publish(msg)

        if self.image_topic and time.time() - self.last_image_time > 3.0:
            self.get_logger().warn(
                f'No images received on {self.image_topic} - is the bridge running?',
                throttle_duration_sec=3.0)

        self.cmd_text = (f'{status}  vx={vx:+.2f}  vz={vz:+.2f}  '
                         f'yaw_rate={yaw_rate:+.2f}')
        self.get_logger().info(self.cmd_text, throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = Follower()
    # ROS spins in a background thread; vision + preview window run in the
    # main thread (OpenCV windows are happiest there).
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        while rclpy.ok():
            frame = node.vision_step()
            if node.show and frame is not None:
                cv2.imshow('follower (press q to quit)', frame)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if node.cap is not None:
            node.cap.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()