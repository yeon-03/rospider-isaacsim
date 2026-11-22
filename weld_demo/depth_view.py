"""Publishes /depth_cam/depth_view (bgr8): colour image | coloured depth (0.15-0.6 m, black = no depth)."""
import numpy as np, cv2, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
class V(Node):
    def __init__(s):
        super().__init__('depth_view'); s.rgb = None
        s.pub = s.create_publisher(Image, '/depth_cam/depth_view', 1)
        s.create_subscription(Image, '/depth_cam/rgb/image_raw', s.on_rgb, 1)
        s.create_subscription(Image, '/depth_cam/depth/image_raw', s.on_depth, 1)
    def on_rgb(s, m):
        s.rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    def on_depth(s, m):
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width).astype(np.float32)
        v = cv2.applyColorMap(np.clip((d - 150) / 450 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_JET)
        v[d <= 0] = 0
        cv2.putText(v, f'{np.mean(d > 0) * 100:.0f}% depth  (blue 15cm .. red 60cm)', (8, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        if s.rgb is not None and s.rgb.shape[:2] == v.shape[:2]:
            v = np.hstack([s.rgb, v])
        o = Image(header=m.header, height=v.shape[0], width=v.shape[1], encoding='bgr8', step=v.shape[1] * 3)
        o.data = v.tobytes(); s.pub.publish(o)
rclpy.init(); rclpy.spin(V())
