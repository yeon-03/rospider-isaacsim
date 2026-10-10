# RoSpider를 Isaac Sim 5.1에 올리고 걷게 하기

처음 따라 하는 팀원용. 아래 버전으로, 아래 순서대로 하면 된다.
"확인함"은 실제로 돌려서 본 것, "(미확인)"은 아직 검증하지 않은 것이다.

## 1. 필요한 버전

| 항목 | 버전 |
|---|---|
| OS | Ubuntu 22.04 |
| NVIDIA 드라이버 | 580 계열 (확인한 버전: 580.178.04) |
| ROS2 | Humble |
| Python | 3.11 (uv가 venv 만들 때 받아 옴) |
| Isaac Sim | 5.1.0 (pip) |
| PyTorch | 2.7.0+cu128 (torchvision 0.22.0+cu128) |
| numpy | 1.26.0 |
| GPU 최소 사양 | RTX 4060 8GB |

드라이버는 580 계열로 맞춘다. 595에서는 Isaac Sim 5.1이 시작 직후 죽는다.

```bash
sudo apt install nvidia-driver-580
# 재부팅 후
nvidia-smi
```

## 2. ROS2 Humble과 simulations 패키지 빌드

준비물: 팀에서 공유받은 `simulations.zip` (홈 폴더 `~`에 둔다).

```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools
sudo apt install -y ros-humble-urdf ros-humble-xacro ros-humble-moveit ros-humble-gazebo-ros-pkgs ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-gazebo-ros2-control
```

```bash
mkdir -p ~/ros2_ws/src
cd ~ && unzip ~/simulations.zip
mv ~/simulations ~/ros2_ws/src/simulations
source /opt/ros/humble/setup.bash
cd ~/ros2_ws && colcon build --symlink-install
```

빌드 확인 (RViz에 로봇이 뜨면 됨):

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot_moveit_config demo.launch.py
```

ROS는 `.bashrc`에 넣지 않는다. Isaac Sim을 실행하는 터미널에서는 ROS를 source하지 않는다 (시스템 ROS는 Python 3.10, Isaac Sim 5.1은 3.11이라 충돌).

## 3. xacro → URDF 변환과 메시 경로 정리

ROS를 source한 터미널에서 한다.

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
mkdir -p ~/rospider
cd ~/ros2_ws/src/simulations/rospider_description/urdf
xacro rospider.xacro > ~/rospider/rospider.urdf
```

메시를 복사하고, URDF 안의 절대경로를 상대경로 `meshes/...`로 바꾼다.

```bash
cp -rL ~/ros2_ws/install/rospider_description/share/rospider_description/meshes ~/rospider/
sed -i "s#file://$HOME/ros2_ws/install/rospider_description/share/rospider_description/meshes#meshes#g" ~/rospider/rospider.urdf
```

확인 (`없음:` 줄이 안 나오고 `검사끝`만 나오면 정상):

```bash
cd ~/rospider
grep -o 'filename="[^"]*"' rospider.urdf | head -3      # filename="meshes/body/base_link.STL" 형태
grep -o 'filename="[^"]*"' rospider.urdf | sed 's/filename="//;s/"$//' | sort -u | while read f; do [ -f "$f" ] || echo "없음: $f"; done; echo 검사끝
```

관절 이름의 `tibla`(예: `tibla_LF_joint`)는 원본 오타다. 고치지 않고 그대로 쓴다. 스크립트도 이 이름을 찾는다.

## 4. Isaac Sim 5.1 환경 만들기

여기부터는 ROS를 source하지 않은 새 터미널에서 한다.

uv 설치:

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
source $HOME/.local/bin/env
uv --version
```

이 PC에는 아래 라이브러리를 미리 깔아 둔 상태였다 (없어도 되는지는 미확인).

```bash
sudo apt install -y libgl1-mesa-dev libx11-dev libxcursor-dev libxi-dev libxinerama-dev libxrandr-dev curl
```

env_isaacsim51 만들기 (동작한 순서 그대로):

```bash
cd ~/rospider
uv venv --python 3.11 --seed env_isaacsim51
source env_isaacsim51/bin/activate
uv pip install --upgrade pip
uv pip install "isaacsim[all,extscache]==5.1.0" --extra-index-url https://pypi.nvidia.com
uv pip install -U torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128
uv pip install "numpy==1.26.0" "pillow==11.3.0" "typing-extensions==4.12.2" "sympy==1.13.3" "networkx==3.3" "filelock==3.13.1" "fsspec==2024.6.1" "markupsafe==2.1.3"
uv pip check
```

- torch 줄의 `-U`가 numpy 등을 최신으로 올리기 때문에, 바로 다음 줄에서 Isaac Sim 고정 버전으로 되돌린다. 이 두 줄은 반드시 이 순서로 같이 실행한다.
- `uv pip check` 결과가 아래 1개만 나오면 정상이다.
  ```
  The package `wheel` requires `packaging>=24.0`, but `23.0` is installed
  ```
- sudo로 설치하지 않는다 (venv 안 파일 소유자가 root가 되면 Isaac Sim이 쓰기 실패함).

버전 확인:

```bash
python --version      # Python 3.11.x
python -c "import torch, numpy; print(torch.__version__, torch.cuda.is_available(), numpy.__version__)"
# 2.7.0+cu128 True 1.26.0
```

## 5. 실행과 걷기 확인

### Isaac Sim 첫 실행 (확인함)

```bash
cd ~/rospider
source env_isaacsim51/bin/activate
isaacsim
```

첫 실행은 오래 걸린다. 창이 "응답 없음"으로 뜨면 강제 종료하지 말고 Wait(기다리기)를 누르고 기다린다.

### 걷기 (확인함)

준비물: 걷기 스크립트 `rospider_urdf_ready/rospider_wasd.py`는 레포에 있다. 로봇 USD 폴더 `rospider_urdf_ready/rospider/`는 용량 때문에 git에 없으니 팀에서 공유받아 같은 위치에 둔다.

```bash
cd ~/rospider
source env_isaacsim51/bin/activate
python rospider_urdf_ready/rospider_wasd.py ~/rospider/rospider_urdf_ready/rospider/rospider.usd
```

- USD 경로는 반드시 인자로 넘긴다 (스크립트 안 기본 경로는 Windows 경로).
- 터미널에 `조종: W/S 전진/후진, A/D 좌/우 회전`이 나오면 뷰포트를 한 번 클릭한 뒤 조작한다.

| 키 | 동작 |
|---|---|
| W / S | 전진 / 후진 |
| A / D | 좌회전 / 우회전 |

- 격자 바닥은 인터넷에서 받아 온다. 못 받으면 기본 바닥으로 자동 대체된다.
- 로봇 앞(+x)에 계단, 오른쪽에 경사로가 생긴다. 스크립트 위쪽 `STAIRS`, `RAMP`로 끌 수 있다.
- 걸음과 게인 값(`GAIT_HZ`, `COXA_AMP`, `KP=1.0`, `KD=0.02`, `MAX_TORQUE=2.0`)과 좌우 coxa 부호는 바꾸지 않는다.

## 6. 알려진 동작

- **mimic은 스크립트가 실행할 때 제거한다.** 이 USD(`rospider_urdf_ready/rospider/rospider.usd`)는 Ignore Mimic으로 import한 것이 아니라서 그리퍼 관절 5개(`l_joint`, `l_in_joint`, `l_out_joint`, `r_in_joint`, `r_out_joint`)에 mimic이 남아 있다. `rospider_wasd.py`가 로봇을 불러온 뒤 실행 중인 stage에서만 지운다. USD 파일은 바뀌지 않는다. 터미널에 `[알림] mimic 조인트 제거: [...]`가 나오면 정상.
- **그리퍼 관절 6개는 스크립트가 fixed joint로 고정한다.** `r_joint`, `l_joint`, `r_in_joint`, `r_out_joint`, `l_in_joint`, `l_out_joint`. 걷기 중 그리퍼 떨림 없음 (확인함). 터미널에 `[알림] 집게 관절을 fixed joint로 바꿈: [...]`가 나온다. 이 스크립트로는 그리퍼를 움직일 수 없다.

## 7. 뎁스 카메라

- 로봇 USD의 `depth_cam_frame`은 빈 프레임(Xform)이다. USD 파일 안에는 Camera prim이 없다.
- `scripts/capture_rgbd.py`가 실행 중에만 `depth_cam_frame` 아래에 Camera prim(`depth_camera`)을 만든다. USD 파일은 바뀌지 않는다.

```bash
cd ~/rospider
source env_isaacsim51/bin/activate
OMNI_KIT_ACCEPT_EULA=YES python scripts/import_urdf.py      # rospider.urdf → usd51/rospider.usd
OMNI_KIT_ACCEPT_EULA=YES python scripts/capture_rgbd.py     # 기본 입력: usd51/rospider.usd
```

- 둘 다 headless(창 없이)로 돈다. 결과는 `out/capture_rgbd/`에 `rgb.png`, `depth_mm.png`(16bit, mm), `depth_vis.png`로 저장된다.
- 다른 USD를 쓰려면 `capture_rgbd.py` 뒤에 경로를 인자로 준다.
- 카메라 설정값: Aurora930 Pro 사양표 기준(해상도 640x400, 화각 74°x51°, 측정 거리 15~300cm, 12fps). `depth_vis.png`는 0.15~3 m 범위만 표시하고, `depth_mm.png`는 원본 그대로다.

용접봉(weld_stick / weld_tip)과 ㄴ자 판 + 용접선은 `scripts/weld_scene.py`가 실행 중에 만든다. 스크립트 목록과 현재 상태는 [README.md](README.md) 참고.

## 8. 문제 해결

- 시점이 로봇을 따라다녀 불편하면 `rospider_wasd.py` 위쪽을 `FOLLOW_CAM = False`로 둔다 (자유 시점. 현재 파일은 False).
- Stop 후 Play를 누르면 로봇이 안 움직인다. 창을 닫고 스크립트를 다시 실행한다.
