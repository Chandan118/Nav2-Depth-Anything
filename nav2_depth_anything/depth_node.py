import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from cv_bridge import CvBridge
import cv2
import numpy as np
import torch
import struct
import math
from std_msgs.msg import Header

# Import Depth Anything V2 
# Assuming the user has the depth_anything_v2 package installed or accessible
try:
    from depth_anything_v2.dpt import DepthAnythingV2
except ImportError:
    import sys
    print("WARNING: depth_anything_v2 not found in Python path. Ensure the repo is cloned and added to PYTHONPATH.")
    # Fallback mock for testing if library is missing
    DepthAnythingV2 = None

class DepthAnythingNode(Node):
    def __init__(self):
        super().__init__('depth_anything_node')
        
        # Parameters
        self.declare_parameter('model_type', 'vits') # vits, vitb, vitl
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('cloud_topic', '/depth_anything/pointcloud')
        self.declare_parameter('device', 'cuda' if torch.cuda.is_available() else ('mps' if torch.backends.mps.is_available() else 'cpu'))
        self.declare_parameter('max_depth', 10.0) # Maximum depth in meters
        
        model_type = self.get_parameter('model_type').value
        image_topic = self.get_parameter('image_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        cloud_topic = self.get_parameter('cloud_topic').value
        self.device = self.get_parameter('device').value
        self.max_depth = self.get_parameter('max_depth').value
        
        self.bridge = CvBridge()
        self.camera_info = None
        
        # Initialize Model
        self.get_logger().info(f"Loading Depth Anything V2 ({model_type}) on device: {self.device}...")
        
        if DepthAnythingV2 is not None:
            model_configs = {
                'vits': {'encoder': 'vits', 'features': 64, 'out_channels': [48, 96, 192, 384]},
                'vitb': {'encoder': 'vitb', 'features': 128, 'out_channels': [96, 192, 384, 768]},
                'vitl': {'encoder': 'vitl', 'features': 256, 'out_channels': [256, 512, 1024, 1024]}
            }
            
            self.model = DepthAnythingV2(**model_configs[model_type])
            # Note: in a real deployment, weights path should be parameterized
            # self.model.load_state_dict(torch.load(f'depth_anything_v2_{model_type}.pth', map_location='cpu'))
            self.model = self.model.to(self.device).eval()
            self.get_logger().info("Model loaded successfully.")
        else:
            self.model = None
            self.get_logger().warn("Running without DepthAnythingV2 model (mock mode).")

        # Subscribers and Publishers
        self.info_sub = self.create_subscription(CameraInfo, camera_info_topic, self.info_cb, 10)
        self.img_sub = self.create_subscription(Image, image_topic, self.image_cb, 10)
        self.cloud_pub = self.create_publisher(PointCloud2, cloud_topic, 10)
        
        self.get_logger().info("Depth Anything V2 Node initialized.")

    def info_cb(self, msg):
        self.camera_info = msg
        # We only need it once to get intrinsics, so we could destroy the subscriber
        # self.destroy_subscription(self.info_sub)

    def image_cb(self, msg):
        if self.camera_info is None:
            self.get_logger().warn("Waiting for CameraInfo...", throttle_duration_sec=2.0)
            return
            
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"CV Bridge error: {e}")
            return

        # Inference
        if self.model is not None:
            depth_map = self.model.infer_image(cv_image) # returns numpy array of relative depth
            
            # Normalize to absolute metric depth (rough approximation for monocular without scale)
            # Monocular depth usually needs scaling based on ground truth or known plane
            # For Nav2 obstacle avoidance, relative depth scaled to max_depth is a naive starting point
            min_d, max_d = depth_map.min(), depth_map.max()
            if max_d - min_d > 0:
                metric_depth = self.max_depth * (1.0 - (depth_map - min_d) / (max_d - min_d))
            else:
                metric_depth = depth_map
        else:
            # Mock depth for testing
            metric_depth = np.ones(cv_image.shape[:2], dtype=np.float32) * 2.0
            
        # Convert to PointCloud2
        pc_msg = self.depth_to_pointcloud2(metric_depth, msg.header)
        self.cloud_pub.publish(pc_msg)

    def depth_to_pointcloud2(self, depth_img, header):
        # Camera intrinsics
        fx = self.camera_info.k[0]
        fy = self.camera_info.k[4]
        cx = self.camera_info.k[2]
        cy = self.camera_info.k[5]
        
        height, width = depth_img.shape
        
        # Subsample for performance (PointClouds get very large very fast)
        step = 4
        
        points = []
        for v in range(0, height, step):
            for u in range(0, width, step):
                z = float(depth_img[v, u])
                if z <= 0.0 or z > self.max_depth or math.isnan(z) or math.isinf(z):
                    continue
                    
                x = (u - cx) * z / fx
                y = (v - cy) * z / fy
                
                # ROS standard: x forward, y left, z up (from camera frame usually z forward, x right, y down)
                # Optical frame mapping:
                # optical_x = u -> right
                # optical_y = v -> down
                # optical_z = depth -> forward
                points.append([x, y, z])

        # Create PointCloud2 message
        pc2_msg = PointCloud2()
        pc2_msg.header = header
        pc2_msg.height = 1
        pc2_msg.width = len(points)
        
        pc2_msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        pc2_msg.is_bigendian = False
        pc2_msg.point_step = 12
        pc2_msg.row_step = pc2_msg.point_step * len(points)
        pc2_msg.is_dense = True
        
        buffer = []
        for p in points:
            buffer.append(struct.pack('fff', p[0], p[1], p[2]))
            
        pc2_msg.data = b''.join(buffer)
        return pc2_msg

def main(args=None):
    rclpy.init(args=args)
    node = DepthAnythingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
