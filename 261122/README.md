# 2026년 11월 22일 실습

### 실습 내용
ROS2에서 노드 사이에 메시지를 전달하는 방법과 Service를 이용한 요청 및 응답 방식을 실습하였다.

### 관련 이론
- **ROS2:** 로봇의 여러 기능을 노드로 나누고, 통일된 인터페이스를 통해 데이터를 주고받을 수 있게 한다. ROS1과 달리 DDS 기반의 분산 통신을 사용한다.
- **DDS / Domain ID:** 같은 도메인에 속한 ROS2 노드는 서로 자동으로 발견할 수 있다.
- **Topic:** Publisher가 메시지를 발행하면 Subscriber가 해당 토픽의 메시지를 수신한다. 토픽과 메시지 타입을 맞춰야 한다.
- **QoS:** 노드 간 통신 규칙으로 Reliable과 Best Effort, Volatile과 Transient Local 등의 설정이 있다.
- **Colcon Workspace:** `src`, `build`, `install`, `log`로 소스 코드와 빌드 결과 등을 구분한다. Colcon으로 패키지를 빌드하며 Launch 파일로 여러 노드를 실행할 수 있다.
- **Service / Action:** Service는 요청과 응답을 사용하는 방식이며, Action은 오래 걸리는 작업의 목표, 진행 상태, 결과를 전달하는 방식이다.
- **사용자 정의 인터페이스:** `.msg`로 메시지의 구조를, `.srv`로 Service의 요청과 응답 구조를 정의한다.

### 실습 과정 및 결과

**1. 메시지 송수신 (`talker.py`, `listener.py`)**  
Talker에서 일정 시간마다 문자열 메시지를 `/demo_topic`으로 발행하고 Listener에서 이를 수신하여 출력하는 구조를 실습하였다. Publisher와 Subscriber의 역할 및 콜백 함수가 실행되는 시점을 학습하였다.

**2. 방향 입력 및 좌표 전달 (`publisher.py`, `processor.py`, `subscriber.py`)**  
Publisher에서 키보드로 w, a, s, d를 입력받아 문자열 메시지를 발행하고, Processor에서 입력 방향에 따라 x, y 좌표를 변경한 뒤 Subscriber로 전달하는 것을 목표로 하였다.

Publisher의 입력 및 발행 코드는 작성했지만, Processor에서 좌표를 계속 유지하는 방법과 콜백 함수 안에서 수신한 메시지를 처리하는 방법이 어려웠다. 문자열 메시지를 정수 배열 메시지로 바꾸고 다시 발행하는 부분도 완성하지 못했다. Subscriber 역시 좌표용 메시지 타입과 토픽으로 수정하지 못하고 기존 문자열 수신 코드가 남아 있었다. 따라서 당시에는 세 노드를 연결한 전체 동작을 확인하지 못했다.

**3. 두 정수의 합 계산 (`add_ints_server.py`, `add_ints_client.py`)**  
Client에서 두 정수를 요청하면 Server가 합을 계산하여 응답하는 Service 코드를 실습하였다. 요청값과 응답값의 구조 및 비동기 요청 결과를 받는 과정을 학습하였다.

**4. 로봇 이동 좌표 계산 (`move_robot_server.py`, `move_robot_client.py`)**  
현재 위치(x, y), 방향(theta), 이동 거리를 전달하고 sin과 cos를 이용해 이동 후 좌표를 계산하는 Service를 작성하였다. 각도를 라디안으로 변환하여 계산하였으나, 요청과 응답의 변수 접근을 혼동하여 Server의 출력 부분과 Client의 결과 출력 부분에 오류가 남았다. 당시 전체 동작 검증까지 완료하지 못했다.

### 사용자 정의 인터페이스 (.msg, .srv)
- `.msg` 파일은 노드 사이에서 주고받는 메시지의 자료형과 변수명을 정의한다. 예를 들어 `int64 my_num`은 정수 데이터를, `float64 x`, `float64 y`, `float64 theta`는 로봇의 위치와 방향을 표현할 수 있다.
- `.srv` 파일은 Service의 요청(Request)과 응답(Response)을 정의하며, `---`를 기준으로 위쪽은 요청, 아래쪽은 응답이다.
- AddTwoInts 실습에서는 두 정수를 요청하고 합을 응답받는 구조를 사용하였다. MoveRobot 실습에서는 현재 위치와 방향, 이동 거리를 요청하고 이동 후 위치를 응답받는 구조를 사용하였다.
- 사용자 정의 인터페이스는 패키지에 등록하고 빌드한 뒤 Python 코드에서 불러와 사용한다.

실습 코드에서 사용하는 요청과 응답의 변수 구조는 다음과 같다.

| Service | 요청 | 응답 |
|---|---|---|
| AddTwoInts | `a.my_num`, `b.my_num` | `sum.my_num` |
| MoveRobot | `current_pose.x`, `current_pose.y`, `current_pose.theta`, `distance` | `result_pose.x`, `result_pose.y`, `result_pose.theta` |

※ 실제 `.msg`, `.srv` 원본은 확인하지 못했으므로 자료형 예시는 설명용이며, 변수 구조는 제공된 Python 실습 코드를 기준으로 정리하였다.

### Colcon 빌드 과정
Workspace에서 Colcon을 이용해 패키지와 사용자 정의 인터페이스를 빌드하고, 빌드된 패키지를 사용할 수 있도록 환경을 설정한다. `.msg`나 `.srv` 파일을 수정한 경우에는 다시 빌드해야 변경된 내용을 사용할 수 있다.

### 실행 방법 및 참고 사항
- ROS2 환경에서 필요한 패키지와 사용자 정의 인터페이스를 준비하고 Colcon으로 빌드한 후 실행한다.
- Topic 실습은 송신 및 수신 노드를 각각 실행하며, Service 실습은 Server를 먼저 실행한 뒤 Client에서 요청한다.
- 미완성 코드에는 메시지 타입, 토픽, 콜백 및 응답 출력 부분의 수정이 필요하다.

### 실습 정리
Topic과 Service의 통신 방식 차이를 배웠다. 기본 예제의 구조는 이해했지만 여러 노드를 연결하여 데이터를 처리하는 과정에서 어려움을 겪었다. 특히 수신한 데이터를 어디에서 처리하고 어떤 메시지 타입으로 다시 전달할지 구분하는 것이 중요하다는 점을 알게 되었다.
