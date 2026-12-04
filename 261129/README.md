# 2026년 11월 29일 실습

### 실습 내용
ROS2의 TF를 이용해 좌표계 사이의 관계를 발행하고, LiDAR로 측정한 점을 차체 또는 odom 기준 좌표로 변환하였다. 변환된 점을 누적하여 RViz에서 주변 환경을 시각화하는 코드를 작성하였다.

### 관련 이론
- **TF:** 좌표계 변환 관리 시스템이다. `frame_id`는 부모 좌표계, `child_frame_id`는 자식 좌표계를 나타낸다. 부모를 기준으로 자식의 상대 위치와 방향을 표현한다.
- **Static / Dynamic TF:** Static TF는 차체와 센서처럼 변하지 않는 관계를, Dynamic TF는 odom과 차체처럼 시간에 따라 변하는 관계를 전달한다.
- **Broadcaster / Listener:** Broadcaster는 좌표계 관계를 발행하고 Listener는 이를 수신하여 Buffer에 저장한다. 저장된 관계를 이용해 점의 좌표를 다른 좌표계 기준으로 변환할 수 있다.
- **Odometry / Localization:** Odometry는 이동량을 이용한 상대적인 위치 추정이며, Localization은 지도에서 로봇의 위치와 방향을 추정하는 과정이다.
- **SLAM:** 로봇의 위치 추정과 지도 작성을 동시에 수행하는 기술이다. LiDAR, 카메라, IMU, 바퀴 엔코더 등의 정보를 활용한다. Online SLAM은 실시간으로, Offline SLAM은 저장된 데이터를 이용해 처리한다.
- **Scan Matching / ICP:** 현재와 과거의 LiDAR 측정값 또는 지도와의 관계를 비교해 위치를 추정한다. ICP는 두 점 집합의 대응점을 찾고 회전과 이동을 반복 계산하여 오차를 줄이는 방식이다.
- **위치 추정:** Kalman Filter는 예측과 측정값을 이용한 갱신으로 상태를 추정한다. Particle Filter는 여러 위치 후보를 생성하고 예측, 가중치 갱신, Resampling을 통해 위치를 추정한다. AMCL은 불확실성에 따라 Particle 수 등을 조절하는 위치 추정 방식이다.

### 실습 과정 및 결과

**1. Static TF (`tf_static.py`)**  
`hello_base_link`를 부모 좌표계로, `hello_laser`와 `hello_imu`를 자식 좌표계로 설정하였다. 차체를 기준으로 LiDAR의 위치는 (0.2, 0.3, 1.0), IMU의 위치는 (0, 0, -1.0)으로 설정하고 고정된 관계를 발행하는 구조를 학습하였다.

**2. Dynamic TF (`tf_dynamic.py`)**  
`hello_odom`을 기준으로 차체의 위치를 0.1초마다 발행하도록 구성하였다. 각도를 0.05rad씩 증가시키며 sin과 cos를 이용해 반지름 1m의 원형 경로상의 위치를 계산한다. 차체의 방향은 고정되어 있으며 실제 로봇의 이동을 측정하는 코드가 아닌 가상의 위치를 발행하는 예제이다.

**3. TF Listener (`tf_listener.py`)**  
Broadcaster가 발행한 TF를 Buffer에 저장하고 `PointStamped`와 `transform()`을 이용하여 점의 좌표를 변환하는 방법을 학습하였다. 점의 실제 위치는 변하지 않고 좌표를 표현하는 기준만 바뀐다는 점을 이해하였다.

**4. LiDAR 좌표 변환 (`tf_lidar_listener.py`)**  
기존 Listener의 Timer를 Subscriber로 변경하여 `/scan` 메시지가 수신될 때 모든 유한한 거리값을 처리하도록 작성하였다. 측정점의 각도와 좌표는 다음과 같이 계산하였다.

```python
distance = scan.ranges[i]
angle = scan.angle_min + i * scan.angle_increment
x = distance * math.cos(angle)
y = distance * math.sin(angle)
z = 0.0
```

계산한 좌표를 `PointStamped`에 저장하고 LiDAR 기준에서 차체 기준으로 변환하여 터미널에 출력하도록 구성하였다. TF 변환에 실패할 경우 예외 처리를 통해 경고를 출력하도록 하였다.

**5. LiDAR 매핑 (`lidar_mapper.py`)**  
LiDAR 측정점의 좌표계와 측정 시간을 메시지의 Header에서 가져와 `odom` 기준으로 변환하고 `self.points`에 누적 저장하였다. 최근 2000개 점의 x, y 좌표를 지름 0.05m의 붉은 구체로 표현하고, `MarkerArray`를 `/lidar_points` 토픽으로 발행하도록 작성하였다.

**6. TF Tree 확인 (`frames_2026-11-29_16.20.46.pdf`)**  
실습에서 확인한 TF Tree는 `map → odom → base_footprint → base_link → base_scan`의 관계를 포함한다. LiDAR와 odom 사이의 중간 좌표계 관계를 TF가 연결하여 좌표를 변환할 수 있다는 점을 학습하였다.

### 실행 방법 및 참고 사항
- ROS2 환경에서 `/scan`과 필요한 TF 정보를 발행하는 노드를 실행한다.
- 기본 TF 예제는 Static 및 Dynamic Broadcaster를 실행한 뒤 Listener를 실행한다.
- `tf_lidar_listener.py`의 `hello_laser`, `hello_base_link`는 실제 로봇의 좌표계 이름에 맞춰 수정해야 한다. `lidar_mapper.py`는 메시지의 실제 `frame_id`를 사용하며 `odom`과 연결되어 있어야 한다.
- RViz에서 Fixed Frame을 `odom`으로 설정하고 MarkerArray의 토픽을 `/lidar_points`로 선택한다.
- 필요한 메시지 구조와 좌표계는 `ros2 interface show sensor_msgs/msg/LaserScan`, `ros2 run tf2_tools view_frames` 등의 명령어로 확인할 수 있다.

### 실습 정리
Subscriber로 센서 데이터를 받고 TF를 이용해 좌표를 변환한 뒤 Publisher로 시각화 정보를 전달하는 과정을 학습하였다. 차체 기준 좌표와 odom 기준 좌표의 차이를 이해하고 기존 TF Listener를 응용하여 LiDAR 매핑 코드를 작성하였다. 이번 매핑은 Odometry를 이용한 측정점 누적 방식으로, 위치 오차를 보정하는 완전한 SLAM은 아니다. 최근 2000개 점만 표시하지만 리스트 자체는 계속 증가하며, 거리값은 inf와 nan만 제외하도록 구성하였다. 수정한 두 코드의 실제 ROS2 실행 결과는 별도로 검증하지 않았다.
