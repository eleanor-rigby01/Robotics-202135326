# 최종 프로젝트 | ROS 2와 ESP32 자율주행

Gazebo에서 장애물 회피, 지도 작성, 목표 주행, 실패 복구를 시연하고, 같은 자율주행 흐름을 실제 ESP32 로봇에 연결한다. 실차는 LiDAR와 좌우 바퀴 엔코더로 지도와 이동 정보를 얻는다. 지도를 저장한 뒤 RViz에서 목표를 지정하면 Nav2가 경로를 계산하고 ESP32가 모터를 구동한다.

현재 상태는 코드와 실행 설정을 준비한 단계다. 아래 절차는 수업용 Ubuntu 환경을 기준으로 작성했으며, 빌드 및 장비 실행 결과는 시연 후 기록한다.

## 설계와 구현

| 기능 | 사용한 코드와 동작 |
| --- | --- |
| Project01 장애물 회피 | `../Project01/car_move/`의 LiDAR·IMU 기반 RC카 코드와 기존 영상을 사용한다. 전방에 장애물이 가까우면 좌우 거리를 비교해 더 열린 쪽으로 회전한다. |
| 가상 로봇 자동 맵핑 | `src/3_lidar`의 `simple_yaw_oa_escape.py`가 전진·회전·후진 상태를 전환한다. 전방이 막히면 30° 회전을 시도하고, 세 번 회전한 뒤에도 막혀 있으면 1초 후진한 다음 90° 회전한다. SLAM Toolbox가 주행 중 지도를 작성한다. |
| 좁은 월드 목표 주행 | `src/9_navigation`이 가상 로봇을 띄우고, `src/10_costmap`의 Nav2 설정으로 경로를 따라간다. Global Costmap은 전체 경로를, Local Costmap은 로봇 주변의 장애물을 고려하는 데 쓴다. MPPI는 장애물 주변 비용과 경로를 따라가는 비용을 함께 평가한다. |
| Gazebo 실패 복구 | `src/11_bt`의 수정된 BT가 계획 실패 유형을 구분해 위치 재추정이나 Costmap 초기화를 시도한다. 강사 제출용 XML은 `colcon_ws/behavior_trees/nav_to.xml`이다. |
| 실차 위치 추정 | `odom_dynamic_tf.py`가 좌우 바퀴 이동 거리의 평균을 전진 거리로, 거리 차이를 바퀴 간격으로 나눈 값을 회전각으로 계산한다. `/odom`과 `odom → base_footprint` TF를 발행한다. |
| 실차 목표 주행과 복구 | Nav2가 주기적으로 경로를 다시 계산한다. 실패하면 잠시 기다렸다가 경로를 다시 찾고, 그래도 주행을 재개하지 못하면 짧은 후진을 시도한다. `rear_guard.py`가 후방 스캔을 확인해, 뒤가 막혔거나 센서 정보가 부족할 때는 후진 명령을 정지로 바꾼다. |

실차에서는 `main.cpp`의 micro-ROS 태스크가 속도 명령 수신과 센서값 발행을 처리한다. `lidar_scan.cpp`의 LiDAR 태스크는 UART 데이터를 한 바퀴 단위로 모은다. 모터 태스크는 속도 명령을 좌우 PWM 출력으로 바꾸고, 0.4초간 새 명령을 받지 못하면 정지한다. PC의 `lidar_bridge.py`가 LiDAR 거리 배열을 `/scan`으로 변환한다. SLAM Toolbox는 맵핑 중, AMCL은 저장 지도에서 주행 중에 각각 `map → odom`을 제공한다.

## 환경과 빌드

수업의 Ubuntu 환경에서 ROS 2 Jazzy, colcon, Gazebo와 ROS–Gazebo 브리지, TurtleBot3 Burger 패키지, Nav2, SLAM Toolbox, RViz2, `tf_transformations`, `teleop_twist_keyboard`를 사용한다. 실차에는 수업의 ESP-IDF 환경, ESP32 PCB, micro-ROS Agent가 필요하다.

학생 저장소를 가져온 뒤 아래 예시는 `Final_project/robot_navigation/colcon_ws`에서 실행한다. 다른 위치에 학교 작업공간이 있다면 그 `colcon_ws`에서 같은 명령을 사용한다.

```bash
cd Final_project/robot_navigation/colcon_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select \
  3_lidar 6_gazebo 8_custom_config 9_navigation 10_costmap 11_bt final_project
source install/setup.bash
```

각 새 ROS 터미널에서 ROS 2와 해당 작업공간의 `install/setup.bash`를 다시 불러온다. 시뮬레이션 터미널에는 `export TURTLEBOT3_MODEL=burger`를 적용한다.

## 시뮬레이션 시연

### Custom world 자동 맵핑

아래 세 명령을 각각 다른 터미널에서 실행하고 RViz에서 `map`을 Fixed Frame으로 설정한다. 지도 화면을 보려면 `/map` 표시를 추가한다.

```bash
ros2 launch 8_custom_config my_world_edit.launch.py
ros2 launch 8_custom_config online_async_custom.launch.py use_sim_time:=true
ros2 run 3_lidar simple_yaw_oa_escape --ros-args -p use_sim_time:=true
```

별도 터미널에서 `rviz2 --ros-args -p use_sim_time:=true`를 실행한다. 패키지의 `custom_slam.launch.py`로 한 번에 실행하려면 학교 PC에 `gnome-terminal`, `~/.rviz2/test.rviz`, launch에 지정된 작업공간 경로가 필요하다. 명령이 나오는데 가상 로봇이 정지해 있으면 `ros2 topic info /cmd_vel -v`에서 회피 노드와 Gazebo 브리지의 메시지 형식이 둘 다 `TwistStamped`인지 확인한다.

지도가 그려지는 장면을 촬영하고, 새 터미널에서 다음과 같이 저장한다.

```bash
ros2 run nav2_map_server map_saver_cli -f "$PWD/map/custom_map" \
  --ros-args -p use_sim_time:=true
```

### Narrow world 네 방 주행

자동 맵핑을 끝낸 뒤 Gazebo와 Nav2를 별도 터미널에서 실행한다.

```bash
ros2 launch 9_navigation my_nav_world.launch.py world:=narrow_world.world
ros2 launch 10_costmap nav_bringup_costmap.launch.py \
  map:="$PWD/map/narrow_map.yaml" use_sim_time:=true
```

RViz에서 가상 로봇의 실제 시작 위치와 방향에 맞춰 **2D Pose Estimate**를 설정한 뒤 **Nav2 Goal**로 각 방에 목표를 지정한다. 동서남북 도달 여부를 기록한다. 같은 시작점과 목표에서 Costmap이나 MPPI 설정을 바꿨다면 변경 전후의 좁은 문 통과 결과와 정지 여부를 기록한다.

### BT 실패 복구

Gazebo에서 `custom_world.world`를 연 뒤, 다른 터미널에서 수정 BT를 연결한 Nav2를 실행한다. 기본 실행은 `11_bt` 패키지에 설치된 XML을 읽는다.

```bash
ros2 launch 9_navigation my_nav_world.launch.py world:=custom_world.world
ros2 launch 11_bt nav_bringup_bt.launch.py \
  map:="$PWD/map/custom_world.yaml" use_sim_time:=true
```

**2D Pose Estimate**로 위치를 잘못 지정하거나 가상 로봇의 경로에 장애물을 놓아 실패를 재현한다. 목표를 지정한 다음 실제 오류, 선택된 복구 동작, 재계획 여부, 주행 재개 여부를 화면과 함께 기록한다.

## 실차 시연

### ESP32와 PC 연결

수업용 `idfsh` 환경에서 `robot_navigation/firmware/esp32` 프로젝트를 연다. `idf.py menuconfig`에서 실차 Wi-Fi와 Agent 주소·포트를 학교 장비에 맞게 설정한다. 현재 펌웨어의 ROS 도메인은 4, 수업 설정의 UDP 포트는 8888이다. 보드 포트를 확인한 뒤 빌드하고 업로드한다.

```bash
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor   # 실제 보드 포트로 변경
```

Agent용 터미널에서 수업의 Agent 환경을 불러온 다음 실행한다. 실차에 연결하는 모든 ROS 터미널에서 같은 도메인을 사용한다.

```bash
export ROS_DOMAIN_ID=4
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

처음에는 바퀴를 바닥에서 띄우고 모터 방향과 정지를 확인한다. 앞에 물체를 뒀을 때 RViz에서도 정면에 보이는지, 바퀴를 앞쪽으로 굴리면 오도메트리가 전진 방향으로 변하는지 확인한다.

### 지도 작성과 저장

`colcon_ws`에서 맵핑 모드를 실행한다. 별도 터미널에서 키보드 조종과 지도 저장을 실행한다.

```bash
ros2 launch final_project full_navigation.launch.py mode:=mapping
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=cmd_vel_checked -p speed:=0.10 -p turn:=0.50
```

```bash
mkdir -p map
ros2 run nav2_map_server map_saver_cli -f "$PWD/map/final_map"
```

### 지도에서 목표 주행

키보드 조종과 맵핑 launch를 종료한다. Agent 연결을 유지한 상태에서 저장한 지도로 주행 모드를 실행한다.

```bash
ros2 launch final_project full_navigation.launch.py \
  mode:=navigation map:="$PWD/map/final_map.yaml"
```

RViz의 **2D Pose Estimate**로 로봇의 현재 위치와 방향을 맞춘 뒤 **Nav2 Goal**로 가까운 목표를 고른다. 목표 도착과 정지를 녹화한다. RViz 설정을 저장할 때는 `colcon_ws/rviz/final_config.rviz` 경로를 사용한다.

## 제출 파일을 복제한 뒤 사용할 위치

지도 YAML과 PGM은 한 폴더에 둔다. 다음 예시는 지도와 RViz 설정을 생성한 이후 `colcon_ws` 루트에서 실행한다.

```bash
mkdir -p run_assets/map run_assets/rviz run_assets/behavior_trees
cp map/final_map.yaml map/final_map.pgm run_assets/map/
cp rviz/final_config.rviz run_assets/rviz/
cp behavior_trees/nav_to.xml run_assets/behavior_trees/
```

실차에서는 `map:="$PWD/run_assets/map/final_map.yaml"`과 `rviz_config:="$PWD/run_assets/rviz/final_config.rviz"`를 `full_navigation.launch.py`에 전달한다. 제출용 `nav_to.xml`로 Gazebo 복구를 재현할 때는 아래처럼 `11_bt` YAML의 단일 목표용 BT 경로를 복사한 파일로 바꿔 실행한다. 실차 주행은 `final_project`에 설치된 실차 복구용 `nav_recovery.xml`을 사용한다.

```bash
python3 - <<'PY'
from pathlib import Path

params = Path('src/11_bt/config/nav2_params.yaml').read_text(encoding='utf-8')
tree = Path('run_assets/behavior_trees/nav_to.xml').resolve(strict=True)
params = params.replace('<bt_directory>/nav_to.xml', str(tree), 1)
Path('run_assets/nav2_bt.yaml').write_text(params, encoding='utf-8')
PY
ros2 launch 11_bt nav_bringup_bt.launch.py map:="$PWD/map/custom_world.yaml" \
  use_sim_time:=true params_file:="$PWD/run_assets/nav2_bt.yaml"
```

## 시연 결과와 제출 자료

| 시연 | 결과와 첨부할 자료 |
| --- | --- |
| 1. Project01 실차 회피 | 기존 `../Project01/car_move/`의 시연 영상과 알고리즘 이미지 사용 |
| 2. 자동 맵핑 | FSM 이미지, `custom_map.yaml/.pgm`, 지도 생성 영상 추가 예정 |
| 3. 동서남북 네 방 | 방별 도달 여부, Local·Global Costmap 및 MPPI 변경 전후 결과, 영상 추가 예정 |
| 4. BT 복구 | `../Project02/11_bt/docs/`의 스크린샷 활용. 실제 오류·복구·재주행 결과와 영상 추가 예정 |
| 5. 실차 지도와 목표 주행 | `final_map.yaml/.pgm`, `final_config.rviz`, 목표 도착 여부와 영상 추가 예정 |

발표 PDF와 시연 영상은 각각 `docs/`와 `docs/videos/`에, 알고리즘 및 BT 이미지는 `docs/images/`에 정리한다. ESP32 펌웨어와 수업 실행 스크립트는 각각 `robot_navigation/firmware/`와 `robot_navigation/scripts/`에 둔다.
