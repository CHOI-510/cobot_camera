# B-1 Camera Bringup

카메라 입력을 한 번 캡처해 ROS 2 발행과 H.264 UDP 송출에 사용합니다.
손목 RealSense 한 대의 RGB·Depth와 탑뷰·측면뷰·노트북 웹캠을 합쳐 최대 5개 스트림을 구성합니다.
각 장치는 독립 캡처 작업으로 실행됩니다. ROS와 UDP는 최신 프레임만 읽고, 네트워크 송출이 밀려도 캡처를 기다리게 하지 않습니다.

## ms-05 설정

Ubuntu 24.04와 ROS 2 Jazzy를 기준으로 합니다.

```bash
sudo apt install python3-opencv python3-numpy python3-gi gir1.2-gst-plugins-base-1.0 \
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-ugly v4l-utils
```

RealSense는 ROS 노드와 같은 Python에서 `pyrealsense2`를 불러올 수 있어야 합니다.
설치가 필요하면 [librealsense Python 설치 안내](https://github.com/realsenseai/librealsense/tree/master/wrappers/python)를 따릅니다.
이 패키지에서 RealSense를 직접 열 때 기존 RealSense 드라이버와 같은 장치를 열던 앱을 먼저 종료합니다.
기존 V4L2 드라이버도 해당 웹캠을 사용하는 경우 종료합니다.

이 폴더 전체를 `~/cobot2_ws/src/cobot_camera`에 둡니다.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/cobot2_ws
colcon build --base-paths src/cobot_camera --packages-select cobot_camera
source install/setup.bash
cp -n src/cobot_camera/config/streaming.yaml ~/camera-streaming.yaml
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id /dev/v4l/by-path
```

`~/camera-streaming.yaml`의 `capture.side_device`, `capture.top_device`, `capture.notebook_device`에 실제 캡처 장치 경로를 입력합니다.
모델과 일련번호가 같은 웹캠은 고정 USB 포트에 꽂고 `by-path`를 사용합니다.
노트북 카메라는 **ms-05에서 접근 가능한 로컬 장치**를 뜻합니다.
일반 웹캠의 장치 값이 비어 있으면 해당 입력을 끕니다.
RealSense의 udev 링크를 쓰는 환경은 `capture.robot_view_device`와 `capture.robot_depth_device`에 각각 RGB와 Depth 경로를 넣습니다.
지정한 링크를 USB 시리얼로 확인한 후 SDK가 RealSense를 한 번 열어 두 스트림을 함께 읽습니다.
링크가 아직 없으면 RealSense만 재시도합니다. RealSense 링크 값을 비워 두면 기존 시리얼 선택 방식으로 동작합니다.
`udp.targets`에는 수신 노트북 IP와 시작 포트를 입력합니다. 예를 들어 `["172.24.2.192:5000"]`입니다.
대상 목록이 비어 있으면 UDP 송출 없이 ROS 발행을 사용할 수 있습니다.

## 실행

```bash
export ROS_DOMAIN_ID=50
ros2 launch cobot_camera camera_bringup.launch.py config:="$HOME/camera-streaming.yaml"
```

ROS만 사용하려면 `enable_udp:=false`, UDP만 사용하려면 `enable_ros:=false`를 추가합니다.
UDP 송출은 ROS 이미지 토픽이나 구독이 없어도 작동합니다. UDP-only를 ROS launch로 실행하는 경우 Jazzy 런타임은 사용합니다.
실제 동작 중인 카메라의 ROS 토픽을 확인하려면 `ros2 topic hz /camera/robot_view/image_raw` 등을 실행합니다.

| 입력 | ROS 토픽 | 형식 | Individual 기본 포트 |
| --- | --- | --- | --- |
| Side RGB | `/camera/side_view/image_raw` | `bgr8` | 5000 |
| Robot Depth | `/camera/robot_depth/image_raw` | `16UC1` | 5001 |
| Robot RGB | `/camera/robot_view/image_raw` | `bgr8` | 5002 |
| Top RGB | `/camera/top_view/image_raw` | `bgr8` | 5003 |
| Notebook RGB | `/camera/notebook_camera/image_raw` | `bgr8` | 5004 |

ROS 이미지는 `BEST_EFFORT / KEEP_LAST 1`입니다. 발행기는 구독자가 있을 때 최신 프레임을 보냅니다.
RealSense의 RGB·Depth는 동일 frameset에 동일한 호스트 ROS 수신 시각을 붙입니다.
Depth의 저장값은 센서 단위이며 미터 환산은 설정 시 출력하는 `m/unit`을 곱합니다.
기본 Depth는 정렬하지 않은 원본입니다. RGB 픽셀에 맞추려면 `realsense.align_depth: true`를 선택합니다.
RealSense는 각 영상과 일치하는 `/camera/robot_view/camera_info`, `/camera/robot_depth/camera_info`를 발행합니다.
두 토픽은 `sensor_msgs/msg/CameraInfo`이고 영상과 동일한 타임스탬프·프레임 ID를 사용합니다.
`k[0]`, `k[4]`, `k[2]`, `k[5]`는 각각 fx, fy, cx, cy입니다. 보정값은 SDK의 실제 스트림 프로파일에서 읽습니다.
정렬된 Depth는 RGB 캘리브레이션을 사용합니다. ROS 표준과 바로 호환되지 않는 왜곡 모델은 `realsense_` 접두사를 붙여 구분합니다.

고정 웹캠은 별도 보정이 필요하며 이 패키지는 해당 웹캠의 CameraInfo를 발행하지 않습니다.
고정 카메라 간 촬영 동기화와 로봇 TF·IMU는 별도 입력이 필요합니다.
기존 Core 설정에서 손목·측면·비전 입력을 연결할 때는 사용하는 launch의 `camera_topic`, `side_image_topic`, `vision_camera_topic`을 실제 목적에 맞춰 지정합니다.

## 팀원 노트북에서 수신

기존 `camera_udp_h264.py`의 H.264 뷰어를 사용합니다. 이미 H.264를 수신하던 환경이라면 같은 뷰어에서 포트만 맞춥니다.

```bash
python3 ~/Downloads/camera_udp_h264.py view --unicast --codec h264 --port 5000
```

`udp.layout: mosaic`는 대상별 지정 포트 하나에 3×2 모니터링 영상을 보냅니다.
`individual`은 대상별 시작 포트부터 표의 순서대로 5개 포트를 씁니다. 예를 들어 시작 포트가 6000이면 Top RGB는 6003입니다.
Depth의 UDP 화면은 표시를 위해 색상화한 미리보기입니다. 수치 계산에는 ROS Depth를 사용합니다.
`udp.bitrate`는 출력 스트림 하나당 kbps입니다. 여러 화면을 단순 확인할 때는 mosaic가 인코더 하나만 사용합니다.
