"""Blue-button detector node.

Subscribes to the RealSense colour and depth feeds, detects blue buttons
via HSV masking, and broadcasts the detected button position as a TF frame
(``blue_button_frame``) in the robot's base frame.

Published topics:
  - ``simple_perception/debug_image`` (sensor_msgs/Image) – annotated BGR image.

Broadcast TF:
  - ``blue_button_frame`` relative to ``base``.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped, TransformStamped
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import TransformBroadcaster
import tf2_geometry_msgs
import pyrealsense2 as rs2

class RectangleDetector(Node):
    """Detect blue buttons and publish their 3-D position in the robot base frame."""

    # HSV range for blue button detection
    LOWER_BLUE = np.array([90, 100, 100])
    UPPER_BLUE = np.array([130, 255, 255])
    MIN_CONTOUR_AREA = 500  # px²

    def __init__(self):
        super().__init__('rectangle_detector')
        self.get_logger().info('Rectangle Detector Node started (Blue Button Mode)')
        
        # Initialize CV Bridge
        self.bridge = CvBridge()
        
        # Initialize TF Buffer and Listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Initialize TF Broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Camera Intrinsics
        self.intrinsics = rs2.intrinsics()
        self.intrinsics.width = 1920
        self.intrinsics.height = 1080
        self.intrinsics.ppx = 954.6
        self.intrinsics.ppy = 538.992
        self.intrinsics.fx = 957.6
        self.intrinsics.fy = 957.6
        # self.camera_info_sub = self.create_subscription(
        #     CameraInfo,
        #     '/camera/camera/aligned_depth_to_color/camera_info',
        #     self.camera_info_callback,
        #     10
        # )
        
        # Subscribe to camera image
        image_topic = '/camera/camera/color/image_raw'
        self.image_sub = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            10
        )
        
        # Publisher for debug image
        self.debug_pub = self.create_publisher(Image, 'simple_perception/debug_image', 10)
        
        # Subscribe to depth image
        self.latest_depth_image = None
        depth_topic = '/camera/camera/depth/image_rect_raw'
        self.depth_sub = self.create_subscription(
            Image,
            depth_topic,
            self.depth_callback,
            10
        )

    def camera_info_callback(self, msg: CameraInfo):
        """Store camera intrinsics from a CameraInfo message."""
        self.intrinsics = msg

    def depth_callback(self, msg: Image):
        """Cache the latest depth frame for 3-D projection."""
        try:
            self.latest_depth_image = self.bridge.imgmsg_to_cv2(msg, "16UC1")
        except CvBridgeError as e:
            self.get_logger().error(f'CV Bridge Depth Error: {e}')

    def image_callback(self, msg: Image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f'CV Bridge Error: {e}')
            return

        # Processing to find blue buttons
        processed_image = self.process_image(cv_image)
        
        # Show images live
        cv2.imshow("Raw Image", cv_image)
        cv2.imshow("Processed Image", processed_image)
        cv2.waitKey(1)
        
        # Publish debug image
        try:
            debug_msg = self.bridge.cv2_to_imgmsg(processed_image, "bgr8")
            self.debug_pub.publish(debug_msg)
        except CvBridgeError as e:
            self.get_logger().error(f'CV Bridge Publish Error: {e}')

    def process_image(self, image: np.ndarray) -> np.ndarray:
        """Detect blue buttons in *image* and attempt a 3-D transform.

        Returns an annotated copy of the input image.
        """
        # Convert to HSV
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # Create mask using class-level HSV range
        mask = cv2.inRange(hsv, self.LOWER_BLUE, self.UPPER_BLUE)
        
        # Clean up mask
        kernel = np.ones((5,5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        output_image = image.copy()
        
        for contour in contours:
            # Filter small contours
            area = cv2.contourArea(contour)
            if area < self.MIN_CONTOUR_AREA:
                continue
            
            # Draw contour
            cv2.drawContours(output_image, [contour], -1, (255, 0, 0), 2)
            
            # Calculate center
            M = cv2.moments(contour)
            if M["m00"] != 0:
                cX = int(M["m10"] / M["m00"])
                cY = int(M["m01"] / M["m00"])
                
                # Draw center
                cv2.circle(output_image, (cX, cY), 7, (255, 255, 255), -1)
                
                text = f"Blue ({cX}, {cY})"
                if self.latest_depth_image is not None:
                    # Check bounds
                    h, w = self.latest_depth_image.shape
                    if 0 <= cY < h and 0 <= cX < w:
                        depth = self.latest_depth_image[cY, cX]
                        text += f" d={depth}mm"
                        
                        # Calculate 3D position and transform
                        if self.intrinsics:
                            z = depth / 1000.0
                            if z > 0:
                                fx = self.intrinsics.fx
                                fy = self.intrinsics.fy
                                cx = self.intrinsics.ppx
                                cy = self.intrinsics.ppy
                                
                                x = (cX - cx) * z / fx
                                y = (cY - cy) * z / fy
                                
                                point_cam = PointStamped()
                                point_cam.header.frame_id = "camera_color_optical_frame"
                                point_cam.header.stamp = rclpy.time.Time(seconds=0).to_msg()
                                point_cam.point.x = x
                                point_cam.point.y = y
                                point_cam.point.z = z
                                
                                target_frame = "base"
                                point_base = self.tf_buffer.transform(point_cam, target_frame)
                                        
                                # Broadcast transform
                                t = TransformStamped()
                                t.header.stamp = self.get_clock().now().to_msg()
                                t.header.frame_id = target_frame
                                t.child_frame_id = "blue_button_frame"
                                t.transform.translation.x = point_base.point.x
                                t.transform.translation.y = point_base.point.y
                                t.transform.translation.z = point_base.point.z
                                t.transform.rotation.x = 0.0
                                t.transform.rotation.y = 0.0
                                t.transform.rotation.z = 0.0
                                t.transform.rotation.w = 1.0

                                try:
                                    if self.tf_buffer.can_transform(target_frame, point_cam.header.frame_id, rclpy.time.Time()):                                        
                                        self.tf_broadcaster.sendTransform(t)
                                        self.get_logger().info(f"Blue Circle Transformation to {target_frame}: x={point_base.point.x:.4f}, y={point_base.point.y:.4f}, z={point_base.point.z:.4f}")
                                    else:
                                        self.get_logger().info(f"Waiting for transform to {target_frame}...")
                                except Exception as e:
                                    self.get_logger().error(f"Transform error: {e}")

                        # self.get_logger().info(f'Blue button found at x={cX}, y={cY}, depth={depth}mm')
                    else:
                        self.get_logger().info(f'Blue button found at x={cX}, y={cY} (out of depth bounds)')
                else:
                    self.get_logger().info(f'Blue button found at x={cX}, y={cY} (no depth)')

                cv2.putText(output_image, text, (cX - 20, cY - 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

        return output_image

def main(args=None):
    rclpy.init(args=args)
    node = RectangleDetector()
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
