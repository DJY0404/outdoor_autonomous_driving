# Troubleshooting

환경: ROS 2 Lyrical, Gazebo Jetty, WSL2 Ubuntu
베이스: `navigation2_tutorials` (lyrical 브랜치) `nav2_gps_waypoint_follower_demo`, `nav2_minimal_tb3_sim`, `robot_localization`

---

> 수정한 launch·yaml 파일은 원본을 고치지 않고 `outdoor_bringup` 패키지에 복사해 관리한다.

## Issue 1. robot_localization EKF가 아무것도 발행하지 않음

### 증상
- `dual_ekf_navsat.launch.py` 실행 후 `/odometry/global`, `/odometry/local`에 메시지가 없음
- `ros2 topic echo`가 아무것도 출력하지 않고 대기만 함
- `ros2 node list`에는 `/ekf_filter_node_odom`, `/ekf_filter_node_map`이 정상적으로 보임

### 원인을 찾은 과정
1. `ros2 topic info /odometry/global` → `Publisher count: 0`, `Subscription count: 1`
   - 받는 쪽(navsat_transform)은 있는데 보내는 쪽이 없음
   - `/odometry/local`은 `Unknown topic`
   - → 노드는 살아 있는데 발행을 안 함
2. `ros2 node info /ekf_filter_node_odom`
   - `/odom`, `/imu/data` 구독이 없음
   - 대신 `change_state`, `get_state`, `transition_event`가 있음 → **라이프사이클 노드**
3. robot_localization 소스 확인: `RosFilter`가 `rclcpp_lifecycle::LifecycleNode`를 상속
   (EKF/UKF 라이프사이클 지원 추가: cra-ros-pkg/robot_localization#959)

### 원인
Lyrical의 robot_localization은 EKF가 라이프사이클 노드로 바뀜.
튜토리얼 launch 파일은 일반 `Node`로 실행해서 `unconfigured` 상태에 머묾 → 구독·발행을 시작하지 않음.

### 해결
- 임시: 수동으로 상태 전이
  ```bash
  ros2 lifecycle set /ekf_filter_node_odom configure
  ros2 lifecycle set /ekf_filter_node_odom activate
  # ekf_filter_node_map도 동일
  ```
- 영구: `dual_ekf_navsat.launch.py`에서 EKF 2개를 수정
  ```python
  launch_ros.actions.LifecycleNode(     # Node → LifecycleNode
      package="robot_localization",
      executable="ekf_node",
      name="ekf_filter_node_odom",
      namespace="",                     # LifecycleNode는 필수
      autostart=True,                   # 자동 configure + activate
      output="screen",
      parameters=[rl_params_file, {"use_sim_time": True}],
      remappings=[("odometry/filtered", "odometry/local")],
  ),
  ```
- `navsat_transform_node`는 아직 일반 `rclcpp::Node`라서 그대로 둠
  (참고: navsat_transform도 라이프사이클로 바꾸자는 제안 cra-ros-pkg/robot_localization#962. 반영되면 같은 수정 필요)

### 배운 점
- 노드가 `node list`에 떠 있어도 "동작 중"이라는 보장은 없음 → `node info`로 구독/발행 목록까지 확인
- 라이프사이클 상태 전이: unconfigured → (configure) → inactive → (activate) → active

---

## Issue 2. TF 트리가 깨짐 (base_link 부모가 두 개)

### 증상
EKF 활성화 후 `view_frames` 결과:
```
map → odom → base_link (30Hz) → 바퀴, 센서...
       odom → base_footprint (28Hz)   ← 따로 떨어져 있음
```
기대한 모양: `map → odom → base_footprint → base_link → ...`

### 원인을 찾은 과정
1. `odom → base_footprint` 28Hz: EKF가 꺼져 있을 때 뽑은 TF 트리에도 같은 주기(27.979Hz)로 있었음 → Gazebo DiffDrive 플러그인
2. `odom → base_link` 30Hz: EKF 설정 `frequency: 30.0`과 일치 → 로컬 EKF
3. 그런데 yaml에는 `base_link_frame: base_footprint`로 되어 있음 → 왜 `base_link`로 보내는지 소스 확인
4. robot_localization `ros_filter.cpp` (lyrical-devel):
   ```cpp
   // line 140
   this->declare_parameter("base_link_frame_output", std::string("base_link"));
   // line 1129-1130
   // Handle base_link_frame_output with fallback to base_link_frame
   this->get_parameter_or("base_link_frame_output", base_link_output_frame_id_, base_link_frame_id_);
   ```
   - 주석 의도: output을 안 쓰면 `base_link_frame` 값을 사용
   - 실제: 이미 기본값 `"base_link"`로 선언돼 있어서 fallback이 동작하지 않음

### 원인
새 파라미터 `base_link_frame_output`의 기본값이 `"base_link"`라서, `base_link_frame`만 설정한 기존 설정은 TF를 `odom → base_link`로 발행함.
`robot_state_publisher`의 `base_footprint → base_link`와 충돌해 `base_link`의 부모가 두 개가 됨.

### 해결
`dual_ekf_navsat_params.yaml`의 EKF 두 섹션에 추가:
```yaml
base_link_frame: base_footprint
base_link_frame_output: base_footprint
```

### 배운 점
- `base_link_frame`: EKF 내부 계산 기준 몸체 프레임
- `base_link_frame_output`: 발행하는 odometry의 child_frame_id / TF 자식 프레임 이름
- ROS 파라미터는 이름에 오타가 있어도 에러 없이 무시됨 → 이름을 정확히 쓸 것
- `view_frames`의 Broadcaster 칸은 최신 ROS에서 `default_authority`로만 나와서 발행자 식별에 못 씀 → 주기(Hz)나 `ros2 topic info /tf -v`로 판단

---

## Issue 3. odom TF 발행자 중복

### 증상
`ros2 topic info /tf -v`의 Publisher 목록에 `ros_gz_bridge`와 `ekf_filter_node_odom`이 둘 다 있음
→ 같은 변환 `odom → base_footprint`를 두 곳에서 발행

### 원인
- `nav2_minimal_tb3_sim`의 `gz_waffle_gps.sdf.xacro` DiffDrive 플러그인이 `<tf_topic>`으로 odom TF를 발행
- `turtlebot3_waffle_gps_bridge.yaml`의 `tf` 항목이 이를 ROS `/tf`로 넘김
- 로컬 EKF도 `publish_tf: true`로 같은 TF를 발행

### 왜 문제인가
TF를 받는 쪽은 두 값을 번갈아 받아 로봇 위치가 떨림. 지금은 GPS 노이즈 0이라 티가 안 나지만 노이즈를 넣으면 드러남.

### 해결 (완료, 2026-12-22 확인)
- EKF 쪽을 남김: EKF의 목적이 센서 융합이고, Gazebo 오도메트리는 `/odom` 토픽으로 EKF 입력에 이미 쓰임
- `/opt/ros`의 설치 파일은 직접 고치지 않고 내 패키지 `outdoor_bringup`으로 복사해서 수정
  - `spawn_tb3_gps.launch.py`: bridge yaml 경로만 내 패키지로 변경 (bridge 경로가 launch 인자가 아니라 코드에 고정돼 있어서 launch 파일도 복사 필요)
  - `gazebo_gps_world.launch.py`: spawn launch include 경로만 내 패키지로 변경
  - `turtlebot3_waffle_gps_bridge.yaml`: `tf` 항목 주석 처리 (`odom` 토픽 항목은 유지)
- 결과:
  - `ros2 topic info /tf -v` 발행자: `ekf_filter_node_odom`, `ekf_filter_node_map`, `robot_state_publisher` (ros_gz_bridge 빠짐)
  - `view_frames`: `map → odom → base_footprint → base_link` 한 줄로 연결
  - 바퀴 TF(약 14Hz) 유지: robot_state_publisher가 bridge된 `/joint_states`로 만들기 때문에 Gazebo `tf`를 빼도 영향 없음

### 배운 점
- REP-105: odom TF 발행자는 하나여야 함
- "재료(`/odom` 토픽)는 받고, 완성품(TF)은 EKF만 낸다"

---

## Issue 4. teleop을 켜도 로봇이 움직이지 않음

### 증상
`teleop_twist_keyboard`로 키를 눌러도 Gazebo의 로봇이 움직이지 않음

### 원인을 찾은 과정
`ros2 topic info /cmd_vel -v`로 발행자와 구독자의 타입 비교
- 발행자 `teleop_twist_keyboard`: `geometry_msgs/msg/Twist`
- 구독자 `ros_gz_bridge`: `geometry_msgs/msg/TwistStamped`

### 원인
토픽 이름은 같지만 메시지 타입이 달라서 연결되지 않음

### 해결
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

### 배운 점
- 발행자 1, 구독자 1로 보여도 타입이 다르면 메시지가 전달되지 않음 → `-v`로 타입까지 확인
- `TwistStamped` = `Twist` + header(시각, 프레임)
- 나중에 경로 추종 노드에서 `/cmd_vel`을 발행할 때도 `TwistStamped`를 써야 함

---

## Issue 5. sensor_monitor의 위도가 0.33으로 출력됨

### 증상
`lat: 0.331728 lon: -122.454607` (월드 설정 위도는 38.16 근처)

### 원인
`latitude`(위도) 자리에 `altitude`(고도)를 넣음. 둘 다 `double`이라 컴파일 에러가 나지 않음

### 해결
`latitude`로 수정 → `lat: 38.161456 lon: -122.454607 status: 0`

### 배운 점
- 출력이 나온다고 맞는 값은 아님 → 월드 설정값이나 `ros2 topic echo`와 비교해서 확인

---

## Issue 6. 센서가 끊겨도 마지막 값이 정상처럼 출력됨

### 증상
값이 나오는 도중 Gazebo를 끄면 `sensor_monitor`가 마지막 좌표를 계속 출력함

### 원인
수신 여부를 `bool`로만 확인함. 한 번 `true`가 되면 돌아오지 않아 "받은 적이 있는지"만 알고 "최근에 받았는지"는 모름

### 해결
- 각 센서 콜백에서 받은 시각을 `rclcpp::Time`으로 저장
- 1초 타이머에서 세 경우로 구분: 받은 적 없음 → 끊김 → 정상
- 끊김 기준은 센서 주기에 맞춤: GPS(1Hz) 3.0초, IMU(200Hz) 0.5초, Odom(약 28Hz) 0.5초

### 확인 결과 (2026-12-22)
Gazebo 종료 후 IMU·Odom은 마지막 수신 1.4초, GPS는 3.0초 시점에 끊김으로 표시되고, 경과 시간이 1초씩 증가함

### 배운 점
- 받은 적이 있는지를 먼저 검사해야 함. 초기화되지 않은 `rclcpp::Time`은 `now()`와 시계 종류가 달라 뺄 때 예외가 날 수 있음
- 이 노드를 `use_sim_time`으로 실행하면 Gazebo 종료 시 시계도 멈춰 끊김을 감지할 수 없음

---

## 이슈 제보 계획
- robot_localization: `base_link_frame_output` 기본값이 fallback을 막는 문제
- navigation2_tutorials: GPS 데모가 Lyrical에서 동작하지 않음 (Issue 1, 2, 3)
- 올리기 전: 설치 버전 확인, 기존 이슈·PR 검색, 수정 전후 `view_frames` 캡처 첨부
