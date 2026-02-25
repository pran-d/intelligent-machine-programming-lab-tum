"""
Board Field-of-View (FoV) Monitor Node.

This ROS 2 node continuously monitors the camera feed to detect the task board
and verify that it remains within the camera's field of view. It is designed to
be used between task executions — after the robot completes one task (e.g.,
pressing a button), the arm retracts and this node confirms that the board is
still visible before the perception pipeline re-localizes the next target.

Detection approach:
  1. Convert the colour image to grayscale and threshold it to isolate the dark
     task board from the lighter background.
  2. Find the largest contour that exceeds a minimum area threshold.
  3. Compute the bounding box of that contour and evaluate two criteria:
     a. The board is *detected* (area exceeds threshold).
     b. The board is *fully inside* the image with a configurable margin, i.e.
        no edge of the bounding box is too close to the frame boundary.
  4. Publish a Bool on ``board_in_fov`` and a debug image with the bounding box
     and status text drawn on it.

Published topics:
  - ``board_in_fov``          (std_msgs/Bool)   – True when the board is
    detected and fully within the FoV margin.
  - ``board_fov_debug_image`` (sensor_msgs/Image) – Annotated debug image.

Subscribed topics:
  - ``/camera/camera/color/image_raw`` (sensor_msgs/Image) – RGB camera feed.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np


class BoardFoVMonitor(Node):
    """Detects the task board and checks it is within the camera FoV."""

    # ------------------------------------------------------------------ #
    #  Tuneable constants (could be turned into ROS parameters later)
    # ------------------------------------------------------------------ #
    BOARD_AREA_MIN = 5000       # Minimum contour area (px²) to count as "board"
    GRAY_THRESHOLD = 60         # Threshold for binary‑inverse binarisation
    FOV_MARGIN_FRACTION = 0.02  # 2 % of image width/height as safety margin
    PUBLISH_RATE_HZ = 10.0      # Rate-limit for status publication

    def __init__(self):
        super().__init__('board_fov_monitor')
        self.get_logger().info('Board FoV Monitor Node started')

        # ---- ROS parameters ---- #
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('board_area_min', self.BOARD_AREA_MIN)
        self.declare_parameter('gray_threshold', self.GRAY_THRESHOLD)
        self.declare_parameter('fov_margin_fraction', self.FOV_MARGIN_FRACTION)

        image_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        self.board_area_min = self.get_parameter('board_area_min').get_parameter_value().integer_value
        self.gray_threshold = self.get_parameter('gray_threshold').get_parameter_value().integer_value
        self.fov_margin_frac = self.get_parameter('fov_margin_fraction').get_parameter_value().double_value

        # ---- CV Bridge ---- #
        self.bridge = CvBridge()

        # ---- Subscribers ---- #
        self.image_sub = self.create_subscription(
            Image, image_topic, self._image_cb, 10
        )

        # ---- Publishers ---- #
        self.fov_pub = self.create_publisher(Bool, 'board_in_fov', 10)
        self.debug_pub = self.create_publisher(Image, 'board_fov_debug_image', 10)

        # ---- Internal state ---- #
        self._board_in_fov = False

    # ------------------------------------------------------------------ #
    #  Image callback
    # ------------------------------------------------------------------ #
    def _image_cb(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except CvBridgeError as exc:
            self.get_logger().error(f'CvBridge error: {exc}')
            return

        detected, bbox, debug_frame = self._detect_board(frame)

        if detected:
            in_fov = self._is_within_fov(frame.shape, bbox)
        else:
            in_fov = False

        self._board_in_fov = in_fov

        # Annotate the debug frame
        self._annotate(debug_frame, detected, in_fov, bbox)

        # Publish Bool status
        status_msg = Bool()
        status_msg.data = in_fov
        self.fov_pub.publish(status_msg)

        # Publish debug image
        try:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_frame, 'bgr8')
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)
        except CvBridgeError as exc:
            self.get_logger().error(f'Debug image publish error: {exc}')

    # ------------------------------------------------------------------ #
    #  Board detection
    # ------------------------------------------------------------------ #
    def _detect_board(self, frame: np.ndarray):
        """Detect the task board as the largest dark region in the frame.

        Returns:
            detected (bool): True if a valid board contour was found.
            bbox (tuple | None): (x, y, w, h) bounding box if detected.
            debug_frame (np.ndarray): Copy of the frame for annotation.
        """
        debug_frame = frame.copy()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Apply Gaussian blur to reduce noise before thresholding
        blurred = cv2.GaussianBlur(gray, (7, 7), 0)
        _, thresh = cv2.threshold(
            blurred, self.gray_threshold, 255, cv2.THRESH_BINARY_INV
        )

        # Morphological cleanup
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (9, 9))
        thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)
        thresh = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(
            thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        if not contours:
            return False, None, debug_frame

        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)

        if area < self.board_area_min:
            return False, None, debug_frame

        bbox = cv2.boundingRect(largest)
        return True, bbox, debug_frame

    # ------------------------------------------------------------------ #
    #  FoV margin check
    # ------------------------------------------------------------------ #
    def _is_within_fov(self, shape, bbox) -> bool:
        """Return True if the board bounding box is fully inside the image
        with the configured safety margin.

        Args:
            shape: (H, W, C) shape of the image.
            bbox: (x, y, w, h) bounding rect of the detected board.
        """
        img_h, img_w = shape[:2]
        margin_x = int(img_w * self.fov_margin_frac)
        margin_y = int(img_h * self.fov_margin_frac)

        x, y, w, h = bbox

        if x < margin_x:
            return False
        if y < margin_y:
            return False
        if (x + w) > (img_w - margin_x):
            return False
        if (y + h) > (img_h - margin_y):
            return False

        return True

    # ------------------------------------------------------------------ #
    #  Debug annotation
    # ------------------------------------------------------------------ #
    def _annotate(self, frame, detected, in_fov, bbox):
        """Draw bounding box, margin overlay, and status text onto *frame*."""
        img_h, img_w = frame.shape[:2]
        margin_x = int(img_w * self.fov_margin_frac)
        margin_y = int(img_h * self.fov_margin_frac)

        # Draw the safe-zone rectangle (green dashed feel via thin line)
        cv2.rectangle(
            frame,
            (margin_x, margin_y),
            (img_w - margin_x, img_h - margin_y),
            (0, 200, 0), 1
        )

        if detected and bbox is not None:
            x, y, w, h = bbox
            colour = (0, 255, 0) if in_fov else (0, 0, 255)
            cv2.rectangle(frame, (x, y), (x + w, y + h), colour, 3)
            label = 'BOARD IN FOV' if in_fov else 'BOARD NEAR EDGE'
            cv2.putText(
                frame, label, (x, y - 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2
            )
        else:
            cv2.putText(
                frame, 'BOARD NOT DETECTED', (30, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2
            )

        # Small status indicator in the top-right corner
        status_text = 'FoV: OK' if in_fov else 'FoV: NOT OK'
        status_colour = (0, 255, 0) if in_fov else (0, 0, 255)
        cv2.putText(
            frame, status_text, (img_w - 180, 35),
            cv2.FONT_HERSHEY_SIMPLEX, 0.8, status_colour, 2
        )

    # ------------------------------------------------------------------ #
    #  Public helpers (for use from other nodes / composition)
    # ------------------------------------------------------------------ #
    @property
    def board_in_fov(self) -> bool:
        """Return the latest FoV status (non-blocking)."""
        return self._board_in_fov


def main(args=None):
    rclpy.init(args=args)
    node = BoardFoVMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
