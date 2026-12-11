# 프로젝트 #2 — Custom Behavior Tree

## 1. 프로젝트 개요

ROS2 Jazzy의 Nav2 Behavior Tree를 수정하여 Localization 실패 또는 장애물로 인한 경로 계획 실패 시 오류 유형에 적합한 Recovery 행동을 선택하고 자율주행을 재개하도록 설계한다. 테스트 환경은 Gazebo의 `custom_world`이며, RViz2에서 위치 추정과 경로 변화를 확인한다.

## 2. 개발 환경

- ROS2 Jazzy, Nav2
- Gazebo, RViz2
- Groot2 (BehaviorTree.CPP 4.10 편집기)
- 패키지: `11_bt`

## 3. 수정한 Behavior Tree

### 전체 BT 구조

![전체 Behavior Tree](docs/bt_full.png)

*그림 1. 전체 MainTree 구조.*

### 수정한 복구 영역 확대

![복구 진입 조건](docs/bt_error_condition.png)

*그림 2. 203;205 오류를 검사하는 복구 진입 조건.*

![203번 복구 분기](docs/bt_203.png)

*그림 3. 203번 오류 검사, 위치 재초기화, 회전 및 대기.*

![205번 복구 분기](docs/bt_205.png)

*그림 4. 205번 오류의 Costmap 초기화 및 위치 재추정 대안.*

![기존 일반 복구 영역](docs/bt_general_recovery.png)

*그림 5. 기존 RoundRobin 복구 행동.*

### 기존 구조와 변경 사항

기존의 정상 주행 영역(PipelineSequence), 경로 계획(ComputePathToPose), 경로 추종(FollowPath)은 유지하였다. 시스템 복구 진입 조건에 `AreErrorCodesPresent`를 추가하고, 복구 행동 선택 영역에 Fallback을 배치하여 203번, 205번 오류를 우선 검사하도록 구성하였다.

| 오류 | 의미 | 설계한 복구 행동 |
| --- | --- | --- |
| 203 | 시작 위치가 지도 밖에 있음 (START_OUTSIDE_MAP) | 위치 재초기화 → 180도 회전 → 2초 대기 |
| 205 | 시작 위치가 장애물 영역에 있음 (START_OCCUPIED) | Global Costmap 초기화와 위치 재추정을 복구 대안으로 구성 |
| 기타 복구 가능한 오류 | 기존 복구 조건이 허용하는 주행 실패 | 기존 Costmap 초기화, 회전, 대기, 후진 |

203번과 205번은 Localization 실패 자체를 확정하는 코드가 아니라 경로 계획 오류이므로, 위치 추정 문제의 가능성을 고려한 복구 분기로 사용하였다.

### 주요 노드 해석

- `AreErrorCodesPresent`: Blackboard의 `{compute_path_error_code}`를 검사한다. 복구 진입 조건은 `203;205`이다.
- `Fallback`: 앞 분기가 실패하면 다음 분기를 시도한다.
- `Sequence`: 자식 노드를 순서대로 실행하며 실패하면 해당 분기를 종료한다.
- `ReinitializeGlobalLocalization`: `reinitialize_global_localization` 서비스를 호출하여 AMCL 위치 재초기화를 요청한다.
- `Spin`: 3.14 rad(약 180도), 제한 시간 20초로 회전하여 주변 관측을 돕는다.
- `Wait`: 2초 동안 대기하여 위치 추정 갱신 시간을 확보한다. 위치 추정 수렴을 보장하지는 않는다.
- `ClearEntireCostmap`: Costmap의 장애물 정보를 초기화한다. 실제 장애물을 제거하는 것은 아니다.
- `RoundRobin`: 복구 행동을 순환하도록 구성한 노드이다. 205번 분기의 중첩 구조와 기존 복구 영역의 순환 상태 유지 여부는 실제 실행에서 검증해야 한다.
- `RecoveryNode`: 복구 성공 후 정상 주행 영역을 다시 시도한다. 최상위 재시도 횟수는 6회로 설정되어 있다.

## 4. 파일별 설명

| 경로 (`11_bt` 기준) | 설명 |
| --- | --- |
| `behavior_trees/original/` | 수정하지 않은 원본 XML 보관 |
| `behavior_trees/edit/nav_to.xml` | 단일 목적지 주행용 BT. 이번 프로젝트의 수정 대상 |
| `behavior_trees/edit/nav_thru.xml` | 여러 목적지 경유용 BT. 원본 코드 유지 |
| `behavior_trees/edit/nav2_tree_nodes.xml` | Groot2에서 사용하는 Nav2 노드 정의 |
| `config/nav2_params.yaml` | AMCL, BT Navigator, Planner, Controller, Costmap, Behavior Server 등의 설정 |
| `launch/nav_bringup_bt.launch.py` | Nav2 실행 및 `11_bt`의 YAML 설정 연결 |
| `README.md` | 프로젝트 설명 및 실행 방법 |

### nav2_params.yaml

`10_costmap/config/nav2_params.yaml`을 기반으로 수업 가이드 42번의 두 항목을 `bt_navigator.ros__parameters`에 추가하였다.

```yaml
    default_nav_to_pose_bt_xml: "$HOME/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml"
    default_nav_through_poses_bt_xml: "$HOME/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit/nav_thru.xml"
```

첫 번째는 단일 목적지 주행 BT, 두 번째는 여러 목적지 경유 BT의 기본 경로이다. `$HOME`은 YAML에서 자동으로 확장된다고 가정할 수 없으며, 현재 launch 코드에는 명시적인 HOME 치환이 없다. 학교에서 실제 절대 경로로 변경하거나 launch에서 치환한 후 적용 여부를 확인한다.

### nav_bringup_bt.launch.py

기존 `10_costmap`의 `nav_bringup_costmap.launch.py`를 기반으로 설정 파일을 찾는 패키지를 변경하였다.

```python
bringup_dir2 = get_package_share_directory('11_bt')
```

`params_file`의 기본값은 해당 패키지의 `config/nav2_params.yaml`이다. Nav2의 localization 및 navigation launch를 호출하고 지도 경로, 시뮬레이션 시간, 자동 시작 등의 실행 인자를 전달한다. 이 구성은 강사 README에 명시된 실행 명령을 충족하기 위해 선택한 방식이며 실제 실행은 미검증이다.

## 5. 실행 방법

학교 ROS2 환경에서 `11_bt` 패키지에 파일을 배치하고, 패키지 설정에서 `launch`와 `config`가 설치되는지 확인한다. YAML의 BT 경로와 두 XML 파일의 존재 여부도 확인한다.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/robot_navigation/colcon_ws
colcon build --symlink-install
source install/setup.bash
```

각 터미널에서 ROS2 및 워크스페이스 환경을 source한 뒤 실행한다.

**터미널 1 — Gazebo**

```bash
ros2 launch 9_navigation my_nav_world.launch.py
```

**터미널 2 — RViz2**

```bash
rviz2
```

**터미널 3 — Nav2**

```bash
ros2 launch 11_bt nav_bringup_bt.launch.py map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml use_sim_time:=true autostart:=true
```

## 6. 테스트 및 결과

| 테스트 | 방법 | 확인할 동작 | 실제 결과 |
| --- | --- | --- | --- |
| 정상 주행 | 올바른 Initial Pose와 목표 지정 | 정상 주행 | 미실시 |
| Localization 실패 | RViz2에서 Initial Pose를 의도적으로 잘못 지정 | 오류 코드, 위치 재초기화, 경로 재계획 및 주행 재개 | 미실시 |
| 장애물 발생 | Gazebo에서 주행 경로에 장애물 추가 | 복구 행동 선택, 경로 재계획 및 주행 재개 | 미실시 |

실험 중 실제 오류 코드, 복구 행동과 소요 시간, 성공 여부를 기록한다. 특히 205번 분기의 Costmap 초기화만 반복되는지와 기존 RoundRobin의 다음 행동 선택 여부를 확인한다. 잘못된 Initial Pose가 항상 203번 또는 205번을 발생시키는 것은 아니다.

## 7. 시연 영상

- Localization 실패 및 복구: 테스트 후 영상 링크 추가
- 장애물 발생 및 경로 재계획: 테스트 후 영상 링크 추가

## 8. 결론

기존 주행 구조를 유지하면서 경로 계획 오류에 따른 우선 복구 분기를 추가하였다. 실제 복구 성능 및 예외 상황 대응 능력은 Gazebo 테스트 이후 평가할 예정이다.

<!-- 제출 전: 실제 테스트 결과, 시연 영상, 수업 공통 README 필수 항목(별도 안내 확인)을 추가할 것. -->
