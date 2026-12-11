# 2026년 12월 5일 실습

## 이론
- ESS: Particle의 유효 샘플 수를 나타내며 Resampling의 기준으로 사용한다.
- Occupancy Grid Map: 지도를 Free, Occupied, Unknown 상태의 격자로 표현하고 관측에 따라 점유 확률을 갱신한다.
- 지도 파일: PGM은 지도 이미지, YAML은 해상도, 원점, 점유 판단 기준 등의 정보를 저장한다.
- SLAM: Odometry로 위치를 예측하고 LiDAR Scan Matching으로 보정한다.
- Factor Graph: 로봇 위치와 Landmark를 Node로, 이동 및 관측 관계를 Edge로 표현한다.
- Sensor Fusion: LiDAR, Odometry, IMU의 장단점을 보완하며 EKF를 이용해 위치를 추정한다.

## 실습

### 5_slam
Gazebo, SLAM Toolbox, RViz, 장애물 회피 노드를 하나의 Launch 파일로 실행하도록 구성하였다.

참조 경로:
- `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py`
- `/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py`

작성 파일: `5_slam/launch/my_slam_launch.py`, `5_slam/random_motion.py`

### 6_gazebo
기존 Gazebo Launch를 참고하여 `my_world.launch.py`를 작성하고 제공된 `custom_world.world`를 실행하도록 변경하였다.

참조 경로:
- `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py`
- `/opt/ros/jazzy/share/ros_gz_sim/launch/gz_sim.launch.py`
- `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py`
- `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/robot_state_publisher.launch.py`

### 7_sensor_fusion
Odometry와 IMU를 이용한 EKF 설정을 추가하였다.

| 참조 경로 | 작성/복사 파일 |
|---|---|
| `/opt/ros/jazzy/share/robot_localization/params/ekf.yaml` | `config/ekf.yaml` |

`sensor_fusion_launch.py`에 EKF 노드 설정을 추가하였다.

### 8_custom_config
시스템 파일을 직접 수정하지 않고 사용자 패키지에서 모델과 설정 파일을 관리하도록 구성하였다.

| 참조 경로 | 대상 파일 |
|---|---|
| `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py` | `launch/my_world_edit.launch.py` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py` | `launch/spawn_my_burger.launch.py` |
| `/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py` | `launch/online_async_custom.launch.py` |
| `/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml` | `config/mapper_params_online_async.yaml` |
| `/opt/ros/jazzy/share/robot_localization/params/ekf.yaml` | `config/ekf.yaml` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml` | `config/turtlebot3_burger_bridge.yaml` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf` | `models/turtlebot3_burger/model.sdf` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model-1_4.sdf` | `models/turtlebot3_burger/model-1_4.sdf` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.config` | `models/turtlebot3_burger/model.config` |

`custom_slam.launch.py`에서 사용자 Launch 및 SLAM 설정을 참조하도록 변경하였다.
