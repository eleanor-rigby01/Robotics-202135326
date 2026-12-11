# 2026년 12월 6일 실습

## 이론
- Nav2: Planner, Controller, Behavior Server, BT Navigator로 자율주행을 수행한다.
- Lifecycle Node: Unconfigured, Inactive, Active, Finalized 상태로 노드의 실행을 관리한다.
- Costmap: 장애물과 이동 공간을 비용으로 표현한다. Static, Obstacle/Voxel, Inflation Layer로 구성할 수 있다.
- Global Costmap: 전체 경로 계획에 사용한다. Local Costmap: 로봇 주변의 실시간 장애물 회피에 사용한다.
- Global Planner: Dijkstra, A* 등을 이용해 목적지까지 경로를 계산한다.
- Local Controller: Look-ahead, DWA/DWB, TEB, MPPI 등의 방식으로 경로 추종 및 속도 제어를 수행한다.
- MPPI: 여러 후보 궤적을 예측하고 Critic 비용을 반영하여 제어 명령을 계산한다.

### Behavior Tree (BT)
- FSM과 달리 트리 구조를 이용해 복잡한 행동과 예외 상황을 관리한다.
- 각 노드는 Tick 단위로 평가되며 Success, Failure, Running 상태를 반환한다.
- Action: 실제 행동 수행, Condition: 조건 확인
- Composite: 자식 노드의 실행 흐름 제어, Decorator: 자식 노드의 실행 또는 결과 제어
- Sequence: 모든 자식 노드가 성공해야 성공
- Selector(Fallback): 하나라도 성공하면 성공
- Parallel: 여러 자식 노드를 실행하고 성공·실패 조건에 따라 판단
- Reactive Sequence/Fallback: 매 Tick마다 처음부터 조건 재평가
- Pipeline Sequence: 기존 작업을 유지하면서 다음 작업 수행
- Recovery Node: 주 행동 실패 시 복구 행동 수행 후 재시도
- Round Robin: 여러 행동을 순차적으로 번갈아 수행

Nav2에서는 BT를 이용해 경로 계획, 경로 추종 및 주행 실패 시 복구 동작을 관리한다.

## 실습

### 9_navigation
기존 `6_gazebo`, `8_custom_config` 패키지를 바탕으로 Nav2 주행용 Gazebo 환경을 구성하였다.

| 참조 경로 | 대상 파일 |
|---|---|
| `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py` | `launch/my_nav_world.launch.py` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py` | `launch/spawn_my_burger_edit.launch.py` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml` | `config/turtlebot3_burger_bridge.yaml` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf` | `models/turtlebot3_burger/model.sdf` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model-1_4.sdf` | `models/turtlebot3_burger/model-1_4.sdf` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.config` | `models/turtlebot3_burger/model.config` |

추가 참조 경로:
- `/opt/ros/jazzy/share/ros_gz_sim/launch/gz_sim.launch.py`
- `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/robot_state_publisher.launch.py`

### 10_costmap
Nav2 설정을 사용자 패키지에서 수정할 수 있도록 구성하였다.

| 참조 경로 | 대상 파일 |
|---|---|
| `/opt/ros/jazzy/share/nav2_bringup/launch/bringup_launch.py` | `launch/nav_bringup_costmap.launch.py` |
| `/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml` | `config/nav2_params.yaml` |

추가 참조 경로:
- `/opt/ros/jazzy/share/nav2_bringup/launch/slam_launch.py`
- `/opt/ros/jazzy/share/nav2_bringup/launch/localization_launch.py`
- `/opt/ros/jazzy/share/nav2_bringup/launch/navigation_launch.py`

#### MPPI Critic
- CostCritic: 장애물 비용 평가
- PathAlignCritic: 경로 일치 정도 평가
- PathFollowCritic: 경로 앞쪽 목표점으로 진행하는 정도 평가
- ConstraintCritic, GoalCritic, GoalAngleCritic, PathAngleCritic, PreferForwardCritic: 주행 제약, 목표 위치·방향, 경로 방향 및 전진 선호 평가
