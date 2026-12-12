# 카메라가 꺼져 있으면 켜고(zsh -ic 필요: need_compile 환경변수), snap.py 로 한 장 찍기
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
ok(){ timeout 5 ros2 topic echo --once --no-arr /depth_cam/rgb/image_raw >/dev/null 2>&1; }
if ! ok; then echo "카메라 켜는 중"; setsid zsh -ic "ros2 launch peripherals depth_camera.launch.py" > /tmp/cam.log 2>&1 < /dev/null & for i in $(seq 1 8); do ok && break; done; fi
timeout 15 python3 ~/laser/snap.py
