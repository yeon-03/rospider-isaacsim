#!/bin/bash
# cam_keep.sh - 카메라와 실시간 영상(http://<로봇IP>:8080/stream_viewer?topic=/weld_view, 원본은 topic=/depth_cam/rgb/image_raw)을 계속 켜 둔다.
# walk.sh setup(~/.stop_ros.sh)이 ros2 프로세스를 다 죽여서 화면이 끊겼음 -> 꺼진 게 두 번 연속 보이면 다시 켬
# (한 번만 보고 켜면 cam_snap.sh / run_full3.sh 가 켜는 중인 카메라와 겹칠 수 있음)
# 켜기: setsid bash ~/laser/cam_keep.sh > /tmp/cam_keep.log 2>&1 < /dev/null &   끄기: pkill -f "cam_kee[p]"
# 이 파일 이름·명령줄에 r-o-s-2 를 넣지 말 것: stop_ros 가 그 글자로 찾아 죽임
miss_cam=0; miss_web=0
while true; do
  if pgrep -f "depth_camera.launch" >/dev/null; then miss_cam=0; else miss_cam=$((miss_cam + 1)); fi
  if ss -ltn | grep -q ":8080 "; then miss_web=0; else miss_web=$((miss_web + 1)); fi
  if [ $miss_cam -ge 2 ]; then
    echo "$(date +%T) 카메라 다시 켬"
    setsid zsh -ic "ros2 launch peripherals depth_camera.launch.py" > /tmp/cam.log 2>&1 < /dev/null &
    miss_cam=-3     # 켜지는 데 시간이 걸림
  fi
  if [ $miss_web -ge 2 ]; then
    echo "$(date +%T) 영상 서버 다시 켬"
    setsid bash -c "source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10; exec ros2 run web_video_server web_video_server --ros-args -p port:=8080" > /tmp/wvs.log 2>&1 < /dev/null &
    miss_web=-2
  fi
  if ! pgrep -f "weld_vie[w].py" >/dev/null; then   # 태그 사각형 + 용접선 그린 화면 (/weld_view)
    setsid bash -c "source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10; exec python3 ~/laser/weld_view.py" > /tmp/weld_view.log 2>&1 < /dev/null &
  fi
  sleep 3
done
