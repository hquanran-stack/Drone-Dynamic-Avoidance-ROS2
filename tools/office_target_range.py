import argparse
import math
import sys
from collections import OrderedDict
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Vector3Stamped
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from sim_robot.sensor_mounts import downward_camera_offset, mounts


WINDOW_NAME = 'FAST-LIVO2 Office | RGB-D Target Range'
TOOLS_DIR = Path(__file__).resolve().parent
DEFAULT_MIN_CONFIDENCE = 0.50
DEFAULT_DRONE_WEIGHTS = TOOLS_DIR / 'office-drone-v3.onnx'
if not DEFAULT_DRONE_WEIGHTS.is_file():
    DEFAULT_DRONE_WEIGHTS = TOOLS_DIR / 'office-drone-yolo.onnx'


class DroneDetector:
    def __init__(self, weights):
        if not weights.is_file():
            raise FileNotFoundError(f'YOLO drone weights not found: {weights}')
        try:
            import onnxruntime as ort
        except ModuleNotFoundError:
            sys.path.append(str(TOOLS_DIR.parent / 'deps' / 'uast_runtime'))
            import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        options.inter_op_num_threads = 1
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')
        self.session = ort.InferenceSession(str(weights), sess_options=options,
                                            providers=['CPUExecutionProvider'])
        model_input = self.session.get_inputs()[0]
        self.input_name = model_input.name
        self.size = model_input.shape[-1]

    def detect(self, frame):
        height, width = frame.shape[:2]
        scale = self.size / max(width, height)
        resized_width, resized_height = round(width * scale), round(height * scale)
        pad_x = (self.size - resized_width) // 2
        pad_y = (self.size - resized_height) // 2
        padded = np.full((self.size, self.size, 3), 114, dtype='uint8')
        padded[pad_y:pad_y + resized_height, pad_x:pad_x + resized_width] = cv2.resize(
            frame, (resized_width, resized_height), interpolation=cv2.INTER_LINEAR,
        )
        blob = cv2.dnn.blobFromImage(padded, 1.0 / 255, swapRB=True)
        predictions = self.session.run(None, {self.input_name: blob})[0][0]
        best = int(np.argmax(predictions[4]))
        cx, cy, w, h, confidence = predictions[:, best]
        if confidence < 0.28:
            return None
        x0 = max(0, math.floor((cx - w / 2 - pad_x) / scale))
        y0 = max(0, math.floor((cy - h / 2 - pad_y) / scale))
        x1 = min(width, math.ceil((cx + w / 2 - pad_x) / scale))
        y1 = min(height, math.ceil((cy + h / 2 - pad_y) / scale))
        if x1 - x0 < 8 or y1 - y0 < 8:
            return None
        return (x0, y0, x1, y1), float(confidence)


class ColorDroneDetector:
    """Camera-only fallback for the red target when YOLO weights are unavailable.

    The Office target is the only saturated red object in the scene.  A red
    connected component supplies the bounding box; the existing red-body and
    depth-consistency check in ``drone_depth`` still validates the measurement.
    """

    def detect(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        # Tight red only: the orange boxes/cone sit around Hue 20-23 deg (OpenCV 10-11).
        red = cv2.inRange(hsv, (0, 150, 60), (7, 255, 255))
        red |= cv2.inRange(hsv, (173, 150, 60), (179, 255, 255))
        red = cv2.morphologyEx(red, cv2.MORPH_CLOSE, np.ones((3, 3), dtype='uint8'))
        _, _, stats, _ = cv2.connectedComponentsWithStats(red)
        if len(stats) < 2:
            return None
        target = int(np.argmax(stats[1:, cv2.CC_STAT_AREA])) + 1
        x, y, width, height, area = stats[target]
        if area < 24 or width < 4 or height < 4:
            return None
        # Reject thin red lines (e.g. signs or trim); the drone body is compact.
        if max(width, height) > 8 * min(width, height):
            return None
        # A shape score for the bearing hint, not a learned probability.
        score = min(.95, .55 + .45 * area / (width * height))
        return (int(x), int(y), int(x + width), int(y + height)), float(score)

    def confirm(self, bounds, measurement, intrinsics, stamp):
        if measurement is None:
            return False
        _, point, _ = measurement
        left, top, right, bottom = bounds
        fx, fy = intrinsics[:2]
        width, height = (right-left)*point[2]/fx, (bottom-top)*point[2]/fy
        if not (.045 <= width <= .58 and .025 <= height <= .42):
            return False
        previous = getattr(self, 'candidate', None)
        self.candidate = (stamp, point)
        if previous is None:
            return False
        dt = stamp-previous[0]
        return 0. < dt < .18 and np.linalg.norm(point-previous[1]) < .17 + (4.+2.*point[2])*dt


class TargetRange(Node):
    def __init__(self, *, render=True, target='box', vehicle='rover',
                 drone_weights=DEFAULT_DRONE_WEIGHTS, downward=False, reliable_rgbd=False, uast_mask=False,
                 min_confidence=DEFAULT_MIN_CONFIDENCE):
        super().__init__('office_target_range_down' if downward else 'office_target_range')
        self.render = render
        self.target = target
        self.downward = downward
        self.min_confidence = float(min_confidence)
        self.camera_offset = downward_camera_offset() if downward else mounts(vehicle)['camera_link']
        if target == 'drone':
            try:
                self.detector = DroneDetector(drone_weights)
                self.detector_label = 'YOLO DRONE'
                self.get_logger().info(f'YOLO drone detector loaded from {drone_weights}')
            except FileNotFoundError:
                self.detector = ColorDroneDetector()
                self.detector_label = 'COLOR DRONE'
                self.get_logger().warning(
                    f'YOLO weights not found at {drone_weights}; using the red-body RGB-D detector')
        self.mask_publisher = (self.create_publisher(Image, '/office_demo/uast_mask', 5)
                               if uast_mask and target == 'drone' and not downward else None)
        self.image_target = (self.create_publisher(Vector3Stamped, '/office_demo/uast_image_target', 5)
                             if self.mask_publisher is not None else None)
        self.pending = OrderedDict()
        self.intrinsics = None
        self.display_frame = None
        self.save_frames = None
        self.gate_status = ''
        self.mission_state = ''
        camera = '/camera_down' if downward else '/camera'
        measurement = '/office_demo/target_below' if downward else '/office_demo/target_relative'
        self.measurement = self.create_publisher(PointStamped, measurement, 10)
        rgbd_qos = QoSProfile(depth=5) if reliable_rgbd else qos_profile_sensor_data
        self.create_subscription(CameraInfo, f'{camera}/camera_info', self.calibrate, rgbd_qos)
        self.create_subscription(Image, f'{camera}/image', lambda m: self.frame('color', m), rgbd_qos)
        self.create_subscription(Image, f'{camera}/depth_image', lambda m: self.frame('depth', m), rgbd_qos)
        self.create_subscription(String, '/office_demo/gate_status', self.update_gate_status,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/office_demo/mission_state', self.update_mission_state,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def update_gate_status(self, message):
        self.gate_status = '' if message.data == 'CLEAR' else message.data

    def update_mission_state(self, message):
        self.mission_state = message.data.replace('_', ' ')

    def calibrate(self, msg):
        if msg.k[0] > 0 and msg.k[4] > 0:
            self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def frame(self, kind, msg):
        if self.downward and self.mission_state not in ('TARGET LANDING', 'WAITING FOR LANDING VIEW'):
            return
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        pair = self.pending.setdefault(key, {})
        pair[kind] = msg
        if len(pair) == 2:
            del self.pending[key]
            self.show(pair['color'], pair['depth'])
        while len(self.pending) > 10:
            self.pending.popitem(last=False)

    def back_project(self, u, v, depth):
        fx, fy, cx, cy = self.intrinsics
        return np.column_stack(((u - cx) * depth / fx, (v - cy) * depth / fy, depth))

    def valid_depth_pixels(self, mask, depth):
        max_range = 14.5 if self.target == 'drone' and not self.downward else 8.0
        return np.nonzero(mask & np.isfinite(depth) & (depth > 0.15) & (depth < max_range))

    def locate_box(self, frame, depth):
        mask = cv2.inRange(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), (39, 120, 25), (87, 255, 255))
        _, components, stats, _ = cv2.connectedComponentsWithStats(mask)
        if len(stats) < 2:
            return None
        target = int(np.argmax(stats[1:, cv2.CC_STAT_AREA])) + 1
        x, y, width, height, area = stats[target]
        if area <= 45:
            return None
        interior = cv2.erode((components == target).astype('uint8'), np.ones((5, 5), 'uint8'))
        yy, xx = self.valid_depth_pixels(interior.astype(bool), depth)
        if len(yy) <= 25:
            return None
        point = np.median(self.back_project(xx, yy, depth[yy, xx]), axis=0)
        outline = np.array([[x, y], [x + width, y], [x + width, y + height], [x, y + height]])
        return 'TARGET 01', outline, (int(np.median(xx)), int(np.median(yy))), point

    def drone_depth(self, frame, depth, bounds):
        x0, y0, x1, y1 = bounds
        box_w, box_h = x1 - x0, y1 - y0
        # Sample the fuselage inside the YOLO box to exclude depth through the rotor openings.
        margin_x = box_w // 6 if box_w < 24 else box_w // 5
        margin_y = box_h // 10 if box_h < 20 else box_h // 8
        rx0, ry0 = x0 + margin_x, y0 + margin_y
        rx1, ry1 = max(rx0 + 1, x1 - margin_x), max(ry0 + 1, y1 - margin_y)
        tile = depth[ry0:ry1, rx0:rx1]
        if isinstance(self.detector, ColorDroneDetector):
            hsv = cv2.cvtColor(frame[ry0:ry1, rx0:rx1], cv2.COLOR_BGR2HSV)
            red = cv2.inRange(hsv, (0, 120, 55), (11, 255, 255))
            red |= cv2.inRange(hsv, (170, 120, 55), (179, 255, 255))
            mask = red.astype(bool)
        else:
            # Reject background that would imply a target wider than the
            # simulated vehicle, allowing for rotors, perspective and box jitter.
            fx, fy = self.intrinsics[:2]
            mask = tile < min(1.15 * fx / box_w, 1.15 * fy / box_h)
        yy, xx = self.valid_depth_pixels(mask, tile)
        min_pixels = 4 if box_w * box_h < 900 else 8
        min_inliers = 3 if box_w * box_h < 900 else 6
        if len(yy) < min_pixels:
            return None
        depths = tile[yy, xx]
        if isinstance(self.detector, ColorDroneDetector):
            reference = np.median(depths)
        else:
            # The fuselage is near the centre, while gaps between the rotors
            # often expose more background pixels than vehicle pixels.
            central = ((np.abs(xx + .5 - tile.shape[1] / 2) <= .15 * box_w) &
                       (np.abs(yy + .5 - tile.shape[0] / 2) <= .20 * box_h))
            samples = depths[central]
            if len(samples) < min_inliers:
                return None
            # Pick the dominant 24 cm depth interval before refining with the
            # median. A narrow foreground occluder should not set the range.
            bins = np.floor(samples / .08).astype(int)
            support = np.convolve(np.bincount(bins), [1, 1, 1], mode='full')
            peak = int(support.argmax())
            if support[peak] < max(min_inliers, .35 * len(samples)):
                return None
            reference = np.median(samples[(bins >= peak - 2) & (bins <= peak)])
        inliers = np.abs(depths - reference) < 0.16
        if np.count_nonzero(inliers) < min_inliers:
            return None
        xx, yy = xx[inliers] + rx0, yy[inliers] + ry0
        points = self.back_project(xx, yy, depths[inliers])
        surface = np.median(points, axis=0)
        if self.downward:
            # From above, the visible shell is about 7 cm above the target origin.
            center = surface + np.array([0.0, 0.0, 0.07])
        else:
            # Approximate the center from the visible side of the shell.
            center = surface + 0.10 * surface / np.linalg.norm(surface)
        return (int(np.median(xx)), int(np.median(yy))), center, (yy, xx)

    def show(self, color, depth):
        if self.intrinsics is None or color.encoding != 'rgb8' or depth.encoding != '32FC1':
            return
        rgb = np.ndarray((color.height, color.width, 3), dtype='u1', buffer=color.data,
                         strides=(color.step, 3, 1))
        depth_map = np.ndarray((depth.height, depth.width), dtype='>f4' if depth.is_bigendian else '<f4',
                               buffer=depth.data, strides=(depth.step, 4))
        if rgb.shape[:2] != depth_map.shape:
            return
        frame = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        pixels = None
        if self.target == 'drone':
            observation = None
            message, secondary = self.detector_label + '   |   NO FIX', 'Waiting for a drone in the RGB image'
            raw = self.detector.detect(frame)
            distance = self.drone_depth(frame, depth_map, raw[0]) if raw else None
            confirmed = raw
            if raw and isinstance(self.detector, ColorDroneDetector):
                stamp = color.header.stamp.sec + 1e-9*color.header.stamp.nanosec
                if not self.detector.confirm(raw[0], distance, self.intrinsics, stamp):
                    confirmed = None
            low_confidence = (confirmed[1] if confirmed is not None
                              and confirmed[1] < self.min_confidence else None)
            detection = None if low_confidence is not None else confirmed
            if low_confidence is not None:
                # Below the threshold the box is ignored completely: no
                # position, mask or bearing hint.  A weak false positive must
                # not pull the camera or the tracker away from the target.
                message = f'{self.detector_label} {low_confidence:.0%}   |   LOW CONFIDENCE — ignored'
            if self.image_target is not None:
                hint = Vector3Stamped(header=color.header)
                if confirmed is not None and confirmed[1] >= self.min_confidence:
                    (left, top, right, bottom), confidence = confirmed
                    fx, fy, cx, cy = self.intrinsics
                    hint.vector.x = math.atan2(cx - (left + right) / 2, fx)
                    hint.vector.y = math.atan2(cy - (top + bottom) / 2, fy)
                    hint.vector.z = confidence
                self.image_target.publish(hint)
            if detection is not None:
                bounds, confidence = detection
                x0, y0, x1, y1 = bounds
                outline = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
                label = (f'{self.detector_label} {confidence:.0%}' if isinstance(self.detector, DroneDetector)
                         else 'COLOR + RGB-D')
                if distance is not None:
                    pixel, point, pixels = distance
                    observation = label, outline, pixel, point
                elif self.render:
                    cv2.polylines(frame, [outline.astype('int32')], True, (38, 183, 255), 2)
                    message, secondary = label, 'Waiting for reliable depth inside the detection'
        else:
            observation = self.locate_box(frame, depth_map)
            message, secondary = 'TARGET 01   |   NO FIX', 'Waiting for the green box and depth'
        if self.mask_publisher is not None:
            mask = np.zeros((24, 40), dtype=np.uint8)
            if pixels is not None:
                yy, xx = pixels
                mask[yy * 24 // depth.height, xx * 40 // depth.width] = 255
            self.mask_publisher.publish(Image(header=depth.header, height=24, width=40,
                                              encoding='mono8', step=40, data=mask.tobytes()))
        if observation is not None:
            label, outline, pixel, (cam_x, cam_y, cam_z) = observation
            # Convert from the camera optical axes using the shared sensor mount.
            offset_x, offset_y, offset_z = self.camera_offset
            if self.downward:
                forward, left, up = offset_x - cam_y, offset_y - cam_x, offset_z - cam_z
            else:
                forward, left, up = offset_x + cam_z, offset_y - cam_x, offset_z - cam_y
            obs = PointStamped()
            obs.header.stamp = depth.header.stamp
            obs.header.frame_id = 'base_link'
            obs.point.x, obs.point.y, obs.point.z = float(forward), float(left), float(up)
            if rclpy.ok():
                self.measurement.publish(obs)
            if not self.render:
                return
            cv2.polylines(frame, [np.rint(outline).astype('int32')], True, (114, 236, 104), 2)
            cv2.drawMarker(frame, pixel, (242, 247, 255), cv2.MARKER_CROSS, 17, 2)
            message = f'{label}   |   {math.hypot(forward, left, up):.2f} m'
            secondary = f'X {forward:+.2f} m    Y {left:+.2f} m    Z {up:+.2f} m'
        if not self.render:
            return
        cv2.rectangle(frame,(14,14),(515,104 if self.gate_status else 82),(23,31,47),-1)
        cv2.putText(frame,message,(25,43),cv2.FONT_HERSHEY_SIMPLEX,.78,(166,249,160),2,cv2.LINE_AA)
        cv2.putText(frame,secondary,(25,69),cv2.FONT_HERSHEY_SIMPLEX,.53,(224,232,242),1,cv2.LINE_AA)
        if self.gate_status:
            cv2.putText(frame, self.gate_status, (25, 94), cv2.FONT_HERSHEY_SIMPLEX, .50,
                        (165, 212, 255), 1, cv2.LINE_AA)
        if self.mission_state:
            height = frame.shape[0]
            cv2.rectangle(frame, (14, height - 48), (298, height - 14), (23, 31, 47), -1)
            cv2.putText(frame, self.mission_state, (25, height - 24), cv2.FONT_HERSHEY_SIMPLEX, .61,
                        (165, 212, 255), 2, cv2.LINE_AA)
        if self.save_frames:
            stamp = color.header.stamp
            path = self.save_frames / f'{stamp.sec:06d}_{stamp.nanosec:09d}.jpg'
            if not cv2.imwrite(str(path), frame):
                raise OSError(path)
        self.display_frame = frame


def main():
    parser = argparse.ArgumentParser(description='Measure the Office target from synchronized RGB-D images.')
    parser.add_argument('--save-frames', type=Path)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--target', choices=('box', 'drone'), default='box')
    parser.add_argument('--vehicle', choices=('drone', 'rover'), default='rover')
    parser.add_argument('--drone-weights', type=Path, default=DEFAULT_DRONE_WEIGHTS)
    parser.add_argument('--uast-mask', action='store_true')
    parser.add_argument('--downward', action='store_true', help='Observe touchdown with the downward RGB-D camera.')
    parser.add_argument('--reliable-rgbd', action='store_true',
                        help='Request reliable RGB-D delivery from the Gazebo bridge.')
    parser.add_argument('--min-confidence', type=float, default=DEFAULT_MIN_CONFIDENCE,
                        help='Ignore target boxes below this confidence for measurements/masks.')
    args, ros_args = parser.parse_known_args(sys.argv[1:])
    cv2.setNumThreads(1)
    rclpy.init(args=ros_args)
    node = TargetRange(render=not args.headless, target=args.target, vehicle=args.vehicle,
                       drone_weights=args.drone_weights, downward=args.downward,
                       reliable_rgbd=args.reliable_rgbd, uast_mask=args.uast_mask,
                       min_confidence=args.min_confidence)
    if args.save_frames:
        args.save_frames.mkdir(parents=True, exist_ok=False)
        node.save_frames = args.save_frames
        node.render = True
    if args.headless:
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
        return
    app = QtWidgets.QApplication([])
    # Closing the optional display should allow Nav2 to keep receiving detections.
    app.setQuitOnLastWindowClosed(False)
    window = QtWidgets.QMainWindow()
    window.setWindowTitle(WINDOW_NAME)
    window.resize(966, 724)
    image_label = QtWidgets.QLabel('Waiting for synchronized RGB-D frames')
    image_label.setAlignment(QtCore.Qt.AlignCenter)
    image_label.setMinimumSize(320, 240)
    image_label.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Ignored)
    image_label.setStyleSheet('background: #171f2f; color: #e0e8f2;')
    window.setCentralWidget(image_label)
    status_bar = window.statusBar()
    shortcuts = [QtWidgets.QShortcut(QtGui.QKeySequence(key), window) for key in ('Q', 'Escape')]
    for shortcut in shortcuts:
        shortcut.activated.connect(window.close)

    last_display = None

    def update():
        nonlocal last_display
        if not rclpy.ok():
            app.quit()
            return
        node.render = window.isVisible() or node.save_frames is not None
        for _ in range(3):
            rclpy.spin_once(node, timeout_sec=0)
        frame = node.display_frame
        if frame is None:
            if last_display is not None and monotonic() - last_display > 1.0:
                status_bar.showMessage('No recent RGB-D pair. Showing the last frame.')
                last_display = None
            return
        if last_display is None:
            status_bar.clearMessage()
        last_display = monotonic()
        node.display_frame = None
        height, width = frame.shape[:2]
        image = QtGui.QImage(frame.data, width, height, frame.strides[0], QtGui.QImage.Format_BGR888)
        image_label.setPixmap(QtGui.QPixmap.fromImage(image).scaled(
            image_label.size(), QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation))

    timer = QtCore.QTimer(window)
    timer.timeout.connect(update)
    window.show()
    timer.start(16)
    try:
        app.exec_()
    finally:
        timer.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
