# ROS 2와 ESP32 기반 실내 자율주행

LiDAR와 바퀴 엔코더로 주변 환경과 이동 거리를 파악하고, 직접 만든 지도에서 목표까지 주행하는 로봇을 설계했다.

<details>
<summary>공통 실행 환경 및 빌드 방법 (2~5번)</summary>

ROS 2 Jazzy, Gazebo, ros_gz, TurtleBot3 Burger, Nav2, SLAM Toolbox, RViz2, tf_transformations가 필요하다. 실차는 ESP-IDF, micro-ROS Agent와 teleop_twist_keyboard도 사용한다.



저장소 루트에서 빌드한다. 제출용 BT는 빌드 전에 패키지로 복사한다.

```bash
cd FinalProject/robot_navigation/colcon_ws
source /opt/ros/jazzy/setup.bash
cp behavior_trees/nav_to.xml src/11_bt/behaviors_tree/edit/nav_to.xml
colcon build --symlink-install --packages-select 3_lidar 6_gazebo 8_custom_config 9_navigation 10_costmap 11_bt final_project
```

새 터미널마다 같은 colcon_ws에서 아래 명령을 실행한다. 각 실험의 노드는 별도 터미널에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=burger
```

</details>

---

## 1. Project01 실차 장애물 회피

LiDAR로 측정한 전방 거리가 0.50 m 미만이면 멈추고 좌우 중 더 넓은 쪽으로 돈다. `car_move.ino`에서는 IMU의 각속도를 시간에 따라 누적해 약 90° 회전했을 때 모터를 멈춘다.

```cpp
yaw += gz * dt;
if (abs(yaw) >= 90) {
    stop();
    isTurning = false;
    scanStarted = false;
    Serial.println("Turn complete");
}
```

**시연** [장애물 회피 영상 1](docs/videos/project01_1.mp4) · [장애물 회피 영상 2](docs/videos/project01_2.mp4)

---

## 2. custom_world 자동 맵핑

`simple_yaw_oa_escape.py`는 전방 0.25 m 이내에 장애물이 있으면 전진(MOVE)에서 회전(TURN)으로 전환한다. 30°씩 세 번 돌아도 막히면 1초간 후진(BACKWARD)한 뒤 약 90° 돌아 탈출을 시도한다.

```python
if self.turn_count >= 3:
    self.state = "BACKWARD"
    self.turn_count = 0
    self.backward_start = self.get_clock().now()
else:
    self.turn_count += 1
    self.state = "TURN"
```

**결과** 탈출 알고리즘과 SLAM Toolbox로 `custom_world.world`의 자동 맵핑을 완료했다.

<details>
<summary>자동 맵핑 실행 방법</summary>

```bash
ros2 launch 8_custom_config my_world_edit.launch.py
ros2 launch 8_custom_config online_async_custom.launch.py use_sim_time:=true
ros2 run 3_lidar simple_yaw_oa_escape --ros-args -p use_sim_time:=true
```

각 명령을 별도 터미널에서 실행한다.

</details>

---

## 3. narrow_world 좁은 통로 자율주행

`narrow_world.world`의 동·서·남·북 각 방을 목표로 삼았다. `narrow_map.pgm`에서 동쪽 통로 일부의 폭은 약 0.65 m였다. 로봇 크기를 지나치게 크게 잡으면 통과 가능한 길도 막힌 것으로 판단할 수 있어 `10_costmap/config/narrow_params.yaml`을 별도로 준비했다.

- **로봇 크기** 전체 경로 계획과 근거리 충돌 판단에 같은 기준을 쓰도록 Global과 Local의 로봇 반지름을 모두 0.14 m로 설정했다.
- **벽과의 거리** Global 팽창 반경은 0.70 m로 유지해 벽에서 떨어진 경로를 유도했다. Local은 0.35 m로 설정해 좁은 통로에서 양쪽 벽의 비용이 미치는 범위를 줄였다.
- **MPPI** 장애물 비용과 경로 정렬 가중치는 유지했다. 경로를 따라 전진하는 움직임을 더 중요하게 평가하도록 PathFollowCritic 가중치를 6.0으로 설정했다.

**`narrow_params.yaml` 주요 설정** (각 항목의 상위 경로 생략)

```yaml
robot_radius: 0.14       # Global과 Local 공통 (m)
inflation_radius: 0.35   # Local 팽창 반경 (m)
PathFollowCritic:
  cost_weight: 6.0       # MPPI 경로 추종 가중치
```

**결과** 목표 지점에 도착하기 전에 로봇이 멈췄다. 설정 조정 후 동·서·남·북 각 방의 도착 여부는 검증하지 못했다.

<details>
<summary>좁은 통로 주행 실행 방법</summary>

```bash
ros2 launch 9_navigation my_nav_world.launch.py world:=narrow_world.world x_pose:=0.0 y_pose:=0.0
ros2 launch 10_costmap nav_bringup_costmap.launch.py map:="$PWD/map/narrow_map.yaml" params_file:="$PWD/src/10_costmap/config/narrow_params.yaml" use_sim_time:=true
rviz2 -d "$(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_default_view.rviz" --ros-args -p use_sim_time:=true
```

RViz에서 2D Pose Estimate로 위치를 맞춘 뒤 Nav2 Goal로 각 방의 목표를 지정한다.

</details>

---

## 4. Project02 행동 트리(BT) 복구

<a id="실행-방법"></a>

`nav_to.xml`의 RoundRobin 마지막에 위치 복구 Sequence를 추가했다. 위치 추정을 초기화한 뒤 약 180° 회전해 주변을 관측하고 2초간 기다린다. 전체와 주변 비용 지도를 순서대로 초기화한 뒤 주행을 다시 시도한다.

```xml
<Sequence>
  <ReinitializeGlobalLocalization service_name="reinitialize_global_localization"/>
  <Spin spin_dist="3.14"
        time_allowance="20.0"
        error_code_id="{spin_error_code}"/>
  <Wait wait_duration="2.0"/>
  <ClearEntireCostmap service_name="global_costmap/clear_entirely_global_costmap"/>
  <ClearEntireCostmap service_name="local_costmap/clear_entirely_local_costmap"/>
</Sequence>
```

**결과** 정상 주행과 복구 동작 실행은 확인했다. 추가 실험에서 360° 회전하고 5초간 기다려도 위치 추정이 불안정해 주행을 재개하지 못했다. 위치가 안정됐는지 확인하는 조건이 없어 재계획을 너무 일찍 시도했을 가능성이 있다.

<details>
<summary>BT 복구 실험 방법</summary>

```bash
ros2 launch 9_navigation my_nav_world.launch.py world:=custom_world.world
ros2 launch 11_bt nav_bringup_bt.launch.py map:="$PWD/map/custom_world.yaml" use_sim_time:=true
rviz2 -d "$(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_default_view.rviz" --ros-args -p use_sim_time:=true
```

RViz에서 초기 위치를 일부러 다르게 지정하고 목표를 설정해 복구 동작을 확인한다.

</details>

---

<a id="주요-설계"></a>

## 5. 실차 자율주행 준비

키보드로 조종하며 지도를 만든 뒤, RViz에서 목적지를 한 번 지정하면 로봇이 스스로 이동하고 멈추도록 설계했다. 아래는 실차 실험 전 작성한 코드의 역할이다.

| 핵심 파일 | 역할과 설계 이유 |
| --- | --- |
| `main.cpp` | ESP32에서 센서 통신과 모터 제어를 별도 FreeRTOS 작업으로 나눴다. Wi-Fi로 센서값을 보내고, 새 속도 명령이 0.4초간 없으면 모터를 멈추도록 했다. |
| `lidar_bridge.py` | PC에서 LiDAR 거리 배열을 ROS 2의 `/scan`으로 변환해 지도 작성과 장애물 감지에 쓰도록 했다. |
| `odom_dynamic_tf.py` | 좌우 바퀴 이동 거리의 평균으로 전진량을, 거리 차이를 바퀴 간격으로 나눠 회전각을 계산한다. 이 값으로 `/odom`과 로봇의 위치·방향을 나타내는 TF를 발행한다. |
| `full_navigation.launch.py` | PCB 로봇 모델과 센서 노드를 함께 실행한다. 지도 작성에는 SLAM Toolbox를, 저장된 지도에서 위치 추정과 목표 주행에는 AMCL과 Nav2를 사용한다. |
| `nav_recovery.xml`, `rear_guard.py` | 먼저 경로를 다시 찾고, 실패하면 0.15 m 후진을 시도한다. 후방 공간이 부족하거나 LiDAR 관측이 불충분하면 후진을 차단한다. |

**엔코더로 이동량 계산** (`odom_dynamic_tf.py`)

`dl`과 `dr`은 좌우 바퀴의 이동 거리이고, `self.track`은 두 바퀴 사이의 간격이다.

```python
distance = (dl + dr) / 2.0
rotation = (dr - dl) / self.track
```

**속도 명령이 끊기면 정지** (`main.cpp`)

```cpp
constexpr int64_t timeout_us = 400000;
if (esp_timer_get_time() - command.received_us >= timeout_us) command = {};
```

**진행 상황** 센서 처리와 모터 제어, 지도 작성 및 목표 주행 코드를 준비했다. 실차 실습은 진행하지 못했다.

<details>
<summary>실차 연결 및 지도 저장 절차 (실차 미검증)</summary>

`robot_navigation/firmware/esp32`에서 `idf.py menuconfig`로 Wi-Fi와 Agent IP를 설정한다. 실제 보드 포트에 맞춰 `idf.py build`와 `idf.py -p /dev/ttyUSB0 flash monitor`를 실행한다.

실차 ROS 터미널마다 `export ROS_DOMAIN_ID=4`를 적용한다. 모터의 방향과 정지를 확인한 뒤 조종한다.

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
ros2 launch final_project full_navigation.launch.py mode:=mapping
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_checked -p speed:=0.10 -p turn:=0.50
ros2 run nav2_map_server map_saver_cli -f "$PWD/map/final_map"
```

</details>

---

[발표 자료](docs/Robotics.pdf) · Project01 외 시연은 시간 부족으로 녹화하지 못했다.
