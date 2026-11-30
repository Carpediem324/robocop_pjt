# RoboCop · ROS 2 로봇 순찰 시뮬레이션

Gazebo Classic에서 여러 로봇의 **순찰, 목적지 이동, 복귀, 수동 조작**을 실험한 ROS 2 프로젝트입니다. GPS를 UTM 좌표로 변환하고, 미리 작성한 경로 그래프에서 A*로 길을 찾은 뒤, Pure Pursuit 제어기가 속도 명령을 발행합니다. TurtleBot3 기반 순찰 스택과 Unitree Go1 기반 실험 워크스페이스가 함께 들어 있습니다.

![Gazebo에서 여러 로봇을 실행한 프로젝트 데모](GAZEBO_SIM/ssafy_ws/videos/fastvideo/eight.webp)

기존 시연 기록 · [3D LiDAR SLAM](GAZEBO_SIM/ssafy_ws/videos/fastvideo/3dslam.webp) · [주행 시연](GAZEBO_SIM/ssafy_ws/videos/fastvideo/realreal.webp)

[워크스페이스와 패키지](#워크스페이스와-패키지) · [빌드와 실행](#빌드와-실행) · [ROS 인터페이스](#ros-인터페이스) · [현재 문제와 개선 우선순위](#현재-문제와-개선-우선순위) · [대용량 자산](#대용량-자산)

## 워크스페이스와 패키지

| 워크스페이스 | 역할 |
| --- | --- |
| [`GAZEBO_SIM/ssafy_ws`](GAZEBO_SIM/ssafy_ws) | TurtleBot3 오피스 환경에서 여러 로봇을 제어하는 메인 스택. 상태 관리, UTM 경로 계획, 경로 추종, 센서 처리와 외부 시스템 연동을 포함합니다. |
| [`GAZEBO_SIM/ros2_ws`](GAZEBO_SIM/ros2_ws) | Unitree Go1 시뮬레이션과 별도로 실행할 수 있는 키보드 조작, 속도 추정, 경로 기록 실험을 담고 있습니다. |

### `ssafy_ws` 프로젝트 패키지

| 패키지 | 실행 대상과 역할 |
| --- | --- |
| [`robot_custom_interfaces`](GAZEBO_SIM/ssafy_ws/src/robot_custom_interfaces) | `Status.msg`와 제어 서비스 6종을 정의합니다. 서비스 이름을 달리해 `Estop` 타입을 정지, 일시 정지, 재개에 공통 사용합니다. |
| [`robot_status_publisher`](GAZEBO_SIM/ssafy_ws/src/robot_status_publisher) | `robot_status_publisher`가 GPS를 UTM으로 변환하고 IMU 자세에서 진행 방향을 계산합니다. 로봇 상태와 모드 전환 서비스를 제공하며 이동 요청을 플래너에 전달합니다. 같은 패키지의 `imu_velocity_node`는 IMU와 GPS로 속력을 추정합니다. |
| [`robot_planning_pkg`](GAZEBO_SIM/ssafy_ws/src/robot_planning_pkg) | `global_path_planner`가 현재 위치와 목표를 경로 그래프의 가까운 노드에 대응시킨 뒤 A*로 경로를 계산합니다. 순찰에서는 순찰 경로에 진입하기 위한 접근 경로도 계산합니다. |
| [`robot_control_pkg`](GAZEBO_SIM/ssafy_ws/src/robot_control_pkg) | `robot_patrol`이 UTM 위치와 진행 방향을 이용해 경로를 추종합니다. `key_publisher`와 `middle_teleop_node`는 수동 모드의 키보드 조작을 담당합니다. `joystick_control`은 `/joy`를 받아 별도로 구동합니다. |
| [`robot_vision_pkg`](GAZEBO_SIM/ssafy_ws/src/robot_vision_pkg) | `velodyne_detection`이 3D LiDAR 포인트 클라우드를 필터링하고 클러스터링합니다. 전방 감지 결과를 시각화하고 일시 정지와 재개를 요청합니다. 별도 실행이 필요합니다. |
| [`robot_ai_pkg`](GAZEBO_SIM/ssafy_ws/src/robot_ai_pkg) | `ai_process`가 외부 인식 시스템의 TCP 메시지를 받아 `ai_info`에 발행합니다. 정의된 메시지에 따라 일시 정지 또는 재개 서비스를 호출합니다. |
| [`gps_hz_pkg`](GAZEBO_SIM/ssafy_ws/src/gps_hz_pkg) | `gps_hz_node`가 최신 UTM 위치와 상태를 1 Hz로 재발행합니다. |
| [`total_launch_pkg`](GAZEBO_SIM/ssafy_ws/src/total_launch_pkg) | `ssafy_robot_launch.py`가 로봇 한 대의 상태, 계획, 경로 추종, 수동 제어, TCP 연동, 속력 추정 및 1 Hz 재발행 노드를 시작합니다. |
| [`map_maker_pkg`](GAZEBO_SIM/ssafy_ws/src/map_maker_pkg) | `map_maker`가 터미널에서 입력한 좌표 사이를 약 0.1 m 간격으로 보간해 `map/`에 CSV를 기록합니다. 통합 런치와 별도로 쓰는 도구입니다. |
| [`ukf_ros2`](GAZEBO_SIM/ssafy_ws/src/ukf_ros2) | IMU와 GNSS로 위치와 속도를 추정하는 UKF 실험입니다. `ukf.launch.py`는 `/ukf/*` 토픽을 사용하며 기본 순찰 스택과 별도로 실행합니다. |

[`ssafy_ws/map`](GAZEBO_SIM/ssafy_ws/map)의 `global_map.json`이 순찰 플래너의 입력입니다. 현재 그래프에는 UTM 좌표로 기록한 **정점 679개와 간선 1,415개**가 들어 있습니다. `global_map_maker.py`는 ROS 위치 데이터를 이용해 그래프를 만들고, `json_viewer.py`와 `robot_plot.py`는 그래프와 주행 상태를 시각화합니다. `path_to_png.py`는 경로 표시용 이미지를 생성합니다.

이 워크스페이스는 [TurtleBot3](GAZEBO_SIM/ssafy_ws/src/turtlebot3_simulations), [Velodyne Gazebo 플러그인](GAZEBO_SIM/ssafy_ws/src/velodyne_simulator), [CHAMP](GAZEBO_SIM/ssafy_ws/src/quadruped_with_imu_gps_3dlidar), [LiDAR SLAM](GAZEBO_SIM/ssafy_ws/src/lidarslam_ros2), [rosbridge](GAZEBO_SIM/ssafy_ws/src/rosbridge_suite), [`teleop_twist_keyboard`](GAZEBO_SIM/ssafy_ws/src/teleop_twist_keyboard) 소스도 포함합니다. CHAMP, LiDAR SLAM 및 rosbridge는 아래 오피스 순찰 절차에서 따로 시작하지 않습니다.

### `ros2_ws` 프로젝트 패키지

| 패키지 | 실행 대상과 역할 |
| --- | --- |
| [`keyboard_input`](GAZEBO_SIM/ros2_ws/src/keyboard_input) | `key_publisher`가 터미널의 방향키, 스페이스, 대각선 조작 키를 문자열로 변환해 `/<name>/key_publisher`에 발행합니다. |
| [`middle_teleop`](GAZEBO_SIM/ros2_ws/src/middle_teleop) | `middle_teleop_node`가 키 입력을 받아 가속, 감속, 제동을 계산하고 `/<name>/cmd_vel`에 `Twist`를 발행합니다. |
| [`imu_velocity`](GAZEBO_SIM/ros2_ws/src/imu_velocity) | `imu_velocity_node`가 IMU 가속도를 적분하고 GPS 이동거리로 보정한 속력을 `/<name>/speed_mps`와 `/<name>/speed_kph`에 발행합니다. |
| [`path_saver`](GAZEBO_SIM/ros2_ws/src/path_saver) | `path_saver_node`가 `/robot_<N>/utm_pose`를 구독해 `x,y,z`를 CSV로 기록합니다. 해당 토픽을 발행하는 노드가 필요합니다. |

[Unitree Go1 소스](GAZEBO_SIM/ros2_ws/src/unitree_ros2_sim-main)에는 `go1_description`, `go1_gazebo`, `go1_navigation`, `ros2_unitree_legged_controller`, `ros2_unitree_legged_msgs`, `unitree_guide2`가 들어 있습니다. 모델, Gazebo 월드, 관절 제어기와 Nav2 연동은 이 패키지들이 담당합니다.

### 순찰 데이터 흐름

```mermaid
flowchart LR
    SIM["Gazebo · GPS / IMU"] --> STATUS["상태 관리 · UTM / 진행 방향"]
    USER["ROS 2 이동 서비스"] --> STATUS
    STATUS -->|"현재 위치와 계획 요청"| PLAN["A* 경로 계획"]
    MAP["global_map.json"] --> PLAN
    PLAN -->|"전체 경로 / 접근 경로"| FOLLOW["Pure Pursuit 경로 추종"]
    STATUS -->|"위치 / 진행 방향 / 모드"| FOLLOW
    STATUS -->|"수동 모드"| TELEOP["수동 제어"]
    KEY["키보드"] --> TELEOP
    FOLLOW -->|"cmd_vel"| SIM
    TELEOP -->|"cmd_vel"| SIM
```

## 빌드와 실행

예시 환경은 **Ubuntu 22.04 x86_64, ROS 2 Humble, Gazebo Classic 11**입니다. 아래 명령은 Bash 기준이며, 이 브랜치에서는 소스와 설정을 대조해 작성했습니다. ROS 2 빌드와 Gazebo 주행 검증은 Linux 환경에서 별도로 필요합니다. [ROS 2 Humble 설치 문서](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst) · [Gazebo Classic ROS 2 연동 문서](https://get.gazebosim.org/tutorials?cat=connect_ros&tut=ros2_installing)

### TurtleBot3 순찰

**1. 의존성을 설치하고 순찰 패키지를 빌드합니다.** 저장소 루트에서 시작합니다. `rosdep`을 처음 쓰는 환경에서는 `sudo rosdep init`을 한 번 실행합니다. 빌드 대상을 지정하면 CHAMP와 SLAM 등 별도 실험의 의존성을 함께 설치할 필요가 없습니다. [colcon 패키지 검색 옵션](https://colcon.readthedocs.io/en/released/reference/discovery-arguments.html)

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install build-essential python3-colcon-common-extensions python3-rosdep \
  ros-humble-gazebo-ros-pkgs ros-humble-robot-state-publisher ros-humble-tf2-eigen \
  libgeographic-dev libpcl-dev python3-networkx python3-numpy python3-matplotlib
rosdep update

cd GAZEBO_SIM/ssafy_ws
packages=(
  src/robot_custom_interfaces
  src/robot_status_publisher
  src/robot_planning_pkg
  src/robot_control_pkg
  src/robot_vision_pkg
  src/robot_ai_pkg
  src/gps_hz_pkg
  src/total_launch_pkg
  src/turtlebot3_description
  src/turtlebot3_simulations/turtlebot3_gazebo
  src/velodyne_simulator/velodyne_description
  src/velodyne_simulator/velodyne_gazebo_plugins
)

# PCL은 위에서 설치한 libpcl-dev로 충족합니다.
rosdep install --from-paths "${packages[@]}" --ignore-src --rosdistro humble --skip-keys PCL -y
colcon build --symlink-install --paths "${packages[@]}" --cmake-args -DCMAKE_CXX_STANDARD=17
```

**2. 터미널마다 ROS 환경을 불러옵니다.** 다음 명령은 새 터미널을 저장소 루트에서 열었을 때 기준입니다. 플래너가 현재 디렉터리 기준으로 지도를 읽으므로 통합 런치도 `ssafy_ws`에서 실행합니다.

```bash
cd GAZEBO_SIM/ssafy_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=30
```

**3. 터미널 A에서 Gazebo를 시작합니다.** 단일 로봇용 `patrol_test.launch.py`는 `ssafy` 모델과 경로 표시를 불러옵니다.

```bash
export TURTLEBOT3_MODEL=burger
export GAZEBO_MODEL_PATH="$(ros2 pkg prefix --share turtlebot3_gazebo)/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export GAZEBO_RESOURCE_PATH="$PWD${GAZEBO_RESOURCE_PATH:+:$GAZEBO_RESOURCE_PATH}"
ros2 launch turtlebot3_gazebo patrol_test.launch.py
```

다른 월드에도 같은 모델 경로 설정을 사용합니다. 월드를 바꿀 때는 GPS 원점과 장애물 배치가 경로 그래프에 맞는지 확인하세요.

| 런치 | 월드 구성과 확인 사항 |
| --- | --- |
| `ssafy_office.launch.py` | `c101.world`의 `ssafy`와 `samsung`. 일부 칸막이와 문 메시의 모델 경로를 확인해야 합니다. |
| `tb3_imu_lidar_gps_burger.launch.py` | `ssafy`, `samsung`, `charging`을 참조하는 월드. `charging_model`은 저장소에 없습니다. |
| `eight_robots.launch.py` | `ssafy_8_robots.world`에 로봇 8대가 정의돼 있습니다. 이 월드도 외부 `charging_model`이 필요합니다. |

**4. 터미널 B에서 `ssafy` 제어 스택을 시작합니다.** 오피스 월드에서 `samsung`도 제어하려면 터미널을 하나 더 열고 두 번째 명령을 실행합니다. `robot_name`은 센서와 구동 토픽의 접두어이며 `robot_number`는 상태, 경로, 서비스 및 TCP 포트를 결정합니다.

```bash
# 터미널 B
ros2 launch total_launch_pkg ssafy_robot_launch.py robot_name:=ssafy robot_number:=1

# 오피스 월드에서 두 번째 로봇을 추가할 때
ros2 launch total_launch_pkg ssafy_robot_launch.py robot_name:=samsung robot_number:=2
```

**5. 터미널 C에서 센서와 제어 연결을 확인합니다.**

```bash
ros2 topic echo /ssafy/gps --once
ros2 topic echo /ssafy/imu --once
ros2 topic echo /robot_1/utm_pose --once
ros2 topic echo /robot_1/status --once
ros2 service list -t | grep /robot_1/
ros2 topic info /ssafy/cmd_vel --verbose
```

UTM 위치가 들어오면 아래 경로 예시를 하나씩 실행할 수 있습니다. 수동 조작은 먼저 `manual` 서비스를 호출한 뒤 키보드 노드를 켭니다. 방향키는 전후진과 회전, `I/O/K/L`은 대각선 조작, 스페이스는 제동입니다.

```bash
ros2 service call /robot_1/manual robot_custom_interfaces/srv/Manual '{}'
ros2 run robot_control_pkg key_publisher --ros-args -p robot_name:=ssafy -p robot_number:=1
```

3D LiDAR 감지 노드는 `/ssafy/velodyne_points`가 들어오는 것을 확인한 뒤 별도 터미널에서 실행할 수 있습니다.

```bash
ros2 run robot_vision_pkg velodyne_detection --ros-args -p robot_name:=ssafy -p robot_number:=1
```

### `ros2_ws` 유틸리티와 Go1

유틸리티만 볼 때는 새 터미널을 저장소 루트에서 열고, 다음 네 패키지를 빌드합니다.

```bash
source /opt/ros/humble/setup.bash
cd GAZEBO_SIM/ros2_ws
rosdep install --from-paths src/keyboard_input src/middle_teleop src/imu_velocity src/path_saver \
  --ignore-src --rosdistro humble -y
colcon build --symlink-install --paths src/keyboard_input src/middle_teleop src/imu_velocity src/path_saver \
  --cmake-args -DCMAKE_CXX_STANDARD=17
source install/setup.bash
ros2 pkg executables keyboard_input
```

키보드와 중계 노드를 함께 시험하려면 같은 `robot_name`을 사용하고 각 노드를 별도 터미널에서 실행합니다. 동일 로봇의 `cmd_vel`에 발행하는 다른 제어기는 종료한 뒤 실행하세요.

```bash
ros2 run middle_teleop middle_teleop_node --ros-args -p robot_name:=ssafy
ros2 run keyboard_input key_publisher --ros-args -p robot_name:=ssafy
```

센서나 주행 모델을 연결하지 않아도 세 번째 터미널의 `ros2 topic echo /ssafy/cmd_vel`로 입력 변환을 확인할 수 있습니다. 경로 기록은 `ros2 run path_saver path_saver_node --ros-args -p robot_number:=1`로 실행합니다. `/home/ubuntu/csv_files` 쓰기 권한이 필요하며, `/robot_1/utm_pose`를 발행하는 스택과 같은 `ROS_DOMAIN_ID`를 사용합니다.

Go1을 띄우려면 LCM과 `ros2_control`, Gazebo 플러그인 등 Go1 패키지의 의존성을 설치하고 해당 패키지까지 빌드합니다. 시뮬레이터의 진입점은 `ros2 launch go1_gazebo spawn_go1.launch.py`이며, 이후 컨트롤러가 준비되면 별도 터미널에서 `ros2 run unitree_guide2 junior_ctrl`을 실행합니다. Go1의 주행 모드는 `/cmd_vel`을 구독하므로 앞의 키보드 중계기를 연결하려면 `-r /ssafy/cmd_vel:=/cmd_vel`을 추가합니다. Nav2는 설정의 절대 경로를 해결한 뒤 별도로 확인할 대상입니다. [Go1 패키지의 설치 및 실행 안내](GAZEBO_SIM/ros2_ws/src/unitree_ros2_sim-main/README.md)

## ROS 인터페이스

| 이름 | 메시지와 용도 |
| --- | --- |
| `/<name>/gps`, `/<name>/imu` | `NavSatFix`와 `Imu` 센서 입력 |
| `/<name>/velodyne_points` | 선택 실행하는 LiDAR 감지 노드의 `PointCloud2` 입력 |
| `/robot_<N>/utm_pose`, `/robot_<N>/heading` | `PoseStamped`의 UTM 위치와 `Float32`의 진행 방향 |
| `/robot_<N>/status` | `Status`의 모드와 로봇 정보 |
| `/robot_<N>/global_path`, `/robot_<N>/approach_path` | `nav_msgs/Path`의 이동·순찰 경로와 선택적으로 발행되는 접근 경로 |
| `/robot_<N>/key_input` | `ssafy_ws` 수동 제어용 `String` 명령 |
| `/<name>/cmd_vel` | 주행 제어기가 보내는 `Twist` 속도 명령 |
| `/robot_<N>/down_utm`, `/robot_<N>/down_status` | 외부 표시 등에 쓰는 1 Hz 위치·상태 |
| `/robot_<N>/ai_info` | TCP 연동 노드가 전달하는 `String` 메시지 |

| 서비스 접미어 | 타입 | 동작 |
| --- | --- | --- |
| `homing` | `Homing` | 지도에 지정된 복귀 지점까지 경로를 요청합니다. |
| `navigate` | `Navigate` | UTM 목표 좌표 하나로 이동합니다. |
| `patrol` | `Patrol` | UTM 경유점 배열을 순찰 경로로 변환합니다. |
| `waiting` | `Waiting` | 비상 정지 또는 일시 정지 상태에서 대기 모드로 전환합니다. |
| `manual` | `Manual` | 수동 모드로 전환합니다. |
| `stop`, `temp_stop`, `resume` | `Estop` | 비상 정지, 일시 정지, 재개를 요청합니다. |

서비스 경로는 `/robot_<N>/<접미어>`입니다. `homing`, `navigate`, `patrol`, `manual`은 `waiting` 상태에서 요청합니다. 진행 중인 작업을 끝내고 다른 명령을 시험하려면 `temp_stop` 후 `waiting`을 호출합니다. 좌표 예시는 `global_map.json`과 같은 UTM 좌표계를 사용합니다. `theta`는 인터페이스에 포함되며 현재 플래너는 `x`와 `y`로 경로를 계산합니다.

```bash
# 아래 각 이동 명령은 waiting 상태에서 개별 실행
ros2 service call /robot_1/homing robot_custom_interfaces/srv/Homing '{}'
ros2 service call /robot_1/navigate robot_custom_interfaces/srv/Navigate \
  '{goal: {x: 304401.28, y: 3892837.51, theta: 0.0}}'
ros2 service call /robot_1/patrol robot_custom_interfaces/srv/Patrol \
  '{goals: [{x: 304401.28, y: 3892837.51, theta: 0.0}, {x: 304417.69, y: 3892838.63, theta: 0.0}]}'

ros2 service call /robot_1/temp_stop robot_custom_interfaces/srv/Estop '{}'
ros2 service call /robot_1/resume robot_custom_interfaces/srv/Estop '{}'
ros2 service call /robot_1/stop robot_custom_interfaces/srv/Estop '{}'
ros2 service call /robot_1/waiting robot_custom_interfaces/srv/Waiting '{}'
```

## 현재 문제와 개선 우선순위

| 우선순위 | 소스에서 확인한 현재 동작과 영향 | 후속 작업 |
| --- | --- | --- |
| 높음 | 플래너가 `map/global_map.json`을 실행 디렉터리에서 읽습니다. 다른 위치에서 런치하면 지도 로드에 실패하고 `*_plan` 서비스가 준비되지 않습니다. [플래너 소스](GAZEBO_SIM/ssafy_ws/src/robot_planning_pkg/robot_planning_pkg/global_path_planner.py) | 지도를 패키지와 함께 설치하고, 런치 인자에서 지도와 복귀 좌표를 지정할 수 있도록 변경합니다. |
| 높음 | 상태 노드는 계획 요청 전에 모드를 전환하고 `success`를 설정합니다. 플래너를 기다리는 콜백에는 총 대기 제한이 없고, 실패 처리도 로그에 의존합니다. 서비스의 성공 응답만으로 실제 경로가 생성됐는지 판단하기 어렵습니다. [상태 노드 소스](GAZEBO_SIM/ssafy_ws/src/robot_status_publisher/src/one_robot_status_pub.cpp) | 계획 요청에 제한 시간을 두고, 경로 생성에 성공한 뒤 모드를 전환합니다. 실패한 경우 대기 상태로 복귀하도록 검증합니다. |
| 높음 | 통합 런치에서 Gazebo와 `velodyne_detection`의 실행이 주석 처리돼 있습니다. 기본 순찰 런치만 실행하면 LiDAR 기반 일시 정지·재개 경로가 동작하지 않습니다. [통합 런치](GAZEBO_SIM/ssafy_ws/src/total_launch_pkg/launch/ssafy_robot_launch.py) | 시뮬레이터와 LiDAR 감지를 선택하는 런치 인자를 추가하고, 센서 수신과 정지 동작을 함께 확인합니다. |
| 높음 | 현재 오피스 월드는 패키지에 없는 칸막이·문 메시 경로를 참조하고, XML 선언 앞의 빈 줄은 엄격한 XML 파서에서 오류를 냅니다. 다중 로봇 월드 두 곳의 `charging_model`도 `main`부터 빠져 있습니다. [오피스 월드](GAZEBO_SIM/ssafy_ws/src/turtlebot3_simulations/turtlebot3_gazebo/worlds/c101.world) · [8대 월드](GAZEBO_SIM/ssafy_ws/src/turtlebot3_simulations/turtlebot3_gazebo/worlds/ssafy_8_robots.world) | 월드별 모델 URI와 외부 의존성을 정리하고, 새 환경에서 모든 모델의 로드와 충돌체를 확인합니다. |
| 높음 | `robot_status_publisher`의 CMake가 GeographicLib의 x86_64 라이브러리 절대 경로에 링크합니다. 일부 런타임 의존성은 패키지 명세에 빠져 있습니다. [CMake 설정](GAZEBO_SIM/ssafy_ws/src/robot_status_publisher/CMakeLists.txt) · [통합 런치 패키지 명세](GAZEBO_SIM/ssafy_ws/src/total_launch_pkg/package.xml) | 탐색한 라이브러리를 링크하고, 누락된 ROS/Python 의존성 및 C++17 요구를 각 패키지에 명시합니다. |
| 중간 | 순찰 그래프와 복귀 좌표가 특정 UTM 환경에 맞춰져 있습니다. 플래너에는 가장 가까운 노드까지의 거리 제한이 없어 멀리 떨어진 목표도 그래프 위 좌표로 변환됩니다. [플래너 소스](GAZEBO_SIM/ssafy_ws/src/robot_planning_pkg/robot_planning_pkg/global_path_planner.py) | 월드와 지도의 좌표계를 함께 관리하고, 그래프에서 너무 멀리 벗어난 시작점이나 목표를 거절합니다. |
| 중간 | 두 워크스페이스의 키보드 토픽이 서로 다릅니다. 속력 추정 노드는 같은 이름으로 실행되며 출력 토픽도 겹칩니다. 여러 로봇의 통합 런치를 반복 실행하면 노드 이름이 겹칠 수 있습니다. [Go1 쪽 수동 제어](GAZEBO_SIM/ros2_ws/src/middle_teleop/src/middle_teleop_node.cpp) · [TurtleBot3 쪽 수동 제어](GAZEBO_SIM/ssafy_ws/src/robot_control_pkg/src/middle_teleop_node.cpp) | 워크스페이스별 토픽 계약을 명시하고, 로봇별 노드 네임스페이스와 속도 명령의 소유권을 정리합니다. |
| 중간 | TCP 연동이 모든 네트워크 인터페이스에 바인딩하고 `recv()` 한 번의 결과를 메시지 하나로 처리합니다. 포트는 `5000 + N - 1`로 고정되며 연결 인증과 메시지 경계 처리가 없습니다. [TCP 연동 소스](GAZEBO_SIM/ssafy_ws/src/robot_ai_pkg/robot_ai_pkg/ai_process.py) | 바인딩 주소와 포트를 파라미터로 옮기고, 메시지 경계와 연결 인증을 정의합니다. |
| 중간 | `path_saver`의 출력 디렉터리와 Go1 Nav2의 동작 트리 XML 경로가 개발 당시 머신에 고정돼 있습니다. [CSV 기록 소스](GAZEBO_SIM/ros2_ws/src/path_saver/src/path_saver_node.cpp) · [Nav2 설정](GAZEBO_SIM/ros2_ws/src/unitree_ros2_sim-main/go1_sim/go1_navigation/params/nav2_params.yaml) | 저장 경로는 파라미터로 받고, 동작 트리는 패키지 설치 경로에서 찾도록 변경합니다. |
| 중간 | `Status`의 배터리, 온도, 네트워크 값은 시뮬레이션용입니다. `gps_hz_pkg`는 센서가 끊겨도 마지막 위치를 새 타임스탬프로 재발행합니다. [상태 메시지](GAZEBO_SIM/ssafy_ws/src/robot_custom_interfaces/msg/Status.msg) · [1 Hz 재발행 소스](GAZEBO_SIM/ssafy_ws/src/gps_hz_pkg/gps_hz_pkg/gps.py) | 센서 원본 시각을 유지하고, 갱신이 끊긴 데이터를 소비자가 구분할 수 있도록 표시합니다. |

## 대용량 자산

`dev` 체크아웃에서 Isaac Sim USD와 썸네일, 별도 오피스 월드·모델 사본, 대용량 GIF 및 ZIP, Blender 편집 원본과 중복 DDS를 정리했습니다. 두 워크스페이스에 있던 런치와 월드, Gazebo 실행용 모델, Go1 URDF가 참조하는 메시, 순찰 그래프는 보존했습니다.

| 기준 | 정리 전 | 정리 후 |
| --- | ---: | ---: |
| Git 추적 파일의 작업 트리 크기 합계 | 약 1,195 MiB | 약 692 MiB |
| 정리한 자산 | | 298개 · 약 503 MiB 감소 |

원본은 `main` 이력에서 확인할 수 있습니다. 예를 들어 현재 브랜치를 전환하지 않고 Isaac Sim 사본을 별도 압축 파일로 꺼낼 수 있습니다.

```bash
git archive --format=zip --output=../isaac-sim-assets.zip main GAZEBO_SIM/Isaac_sim_usd
```

위 수치는 체크아웃되는 파일의 크기입니다. 기존 커밋에 원본이 남아 있어 Git 이력까지 받는 클론에는 해당 객체도 포함됩니다.
