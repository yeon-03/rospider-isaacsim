"""카메라 한 장 찍고 AprilTag 36h11 찾기 -> /tmp/snap.jpg (태그 테두리 그림). 로봇 안 움직임."""
import rclpy, cv2, numpy as np
from sensor_msgs.msg import Image
rclpy.init(); n=rclpy.create_node("snap"); got={}
n.create_subscription(Image,"/depth_cam/rgb/image_raw",lambda m: got.setdefault("m",m),1)
while "m" not in got: rclpy.spin_once(n,timeout_sec=0.5)
m=got["m"]; a=np.frombuffer(m.data,np.uint8).reshape(m.height,m.width,-1)
img=cv2.cvtColor(a,cv2.COLOR_RGB2BGR) if m.encoding.lower().startswith("rgb") else a.copy()
d=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
c,ids,_=d.detectMarkers(cv2.cvtColor(img,cv2.COLOR_BGR2GRAY))
print("ids:", None if ids is None else ids.ravel().tolist())
if ids is not None: cv2.aruco.drawDetectedMarkers(img,c,ids)
cv2.imwrite("/tmp/snap.jpg",img)
