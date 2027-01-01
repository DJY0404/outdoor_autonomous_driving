# 실외 자율주행 시뮬레이션

ROS 2 Lyrical과 Gazebo Jetty에서 측위·경로계획·인지를 C++로 구현하는 프로젝트입니다.
기존 패키지로 기준 결과를 만든 뒤, 직접 구현한 노드로 교체하며 비교합니다.

## 진행 상황
- [x] 1단계: GPS 시뮬레이션과 듀얼 EKF 실행 환경 구성, TF 트리 수정
- [x] 2단계: 센서 모니터링 C++ 노드 (`sensor_monitor`)
- [ ] 3단계: EKF 직접 구현, robot_localization과 비교
- [ ] 4단계: A* 전역 경로, Pure Pursuit 경로 추종
- [ ] 5단계: 3D LiDAR 장애물 검출
- [ ] 6단계: 통합

## 패키지
| 패키지 | 내용 |
|---|---|
| `outdoor_bringup` | 시뮬레이션·EKF 실행 파일과 설정 |
| `outdoor_localization` | 측위 관련 C++ 노드 |

### sensor_monitor
`/gps/fix`, `/imu/data`, `/odom`을 구독해 1초마다 상태를 출력합니다.
센서별로 미수신, 끊김, 정상을 구분합니다.

## 설치
```bash
git clone https://github.com/DJY0404/outdoor_autonomous_driving.git ~/outdoor_ws
cd ~/outdoor_ws/src
git clone -b lyrical https://github.com/ros-navigation/navigation2_tutorials.git
cd ~/outdoor_ws
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src/outdoor_bringup src/outdoor_localization \
  src/navigation2_tutorials/nav2_gps_waypoint_follower_demo \
  --ignore-src -r -y --skip-keys "mapviz mapviz_plugins tile_map"
colcon build --packages-up-to outdoor_bringup outdoor_localization --symlink-install
source install/setup.bash
```

## 실행
터미널마다 `source ~/outdoor_ws/install/setup.bash`를 먼저 실행합니다.
```bash
ros2 launch outdoor_bringup gazebo_gps_world.launch.py
ros2 launch outdoor_bringup dual_ekf_navsat.launch.py
ros2 run outdoor_localization sensor_monitor
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

## 실험 기록
| 날짜 | 실험 | 핵심 결과 |
|---|---|---|
| 2026-12-24 | [휠 오도메트리와 IMU의 yaw 차이](docs/yaw_drift.md) | 회전량에 비례해 한 바퀴에 약 1.25도씩 벌어짐 |
| 2026-12-29 | [직접 짠 예측 노드 검증](docs/ekf_prediction.md) | 직진 2.3m에서 차이 0.1mm 미만, 회전 시 한 바퀴에 약 1.25도 차이 재확인 |
| 2027-01-01 | [yaw 예측과 적분 방법 개선](docs/yaw_prediction.md) | `/odom`과의 위치 차이를 최대 1.5cm에서 0.1cm로 줄임 |

## 문제 해결 기록
[docs/troubleshooting.md](docs/troubleshooting.md)

## 출처
`outdoor_bringup`의 launch·설정 파일은 아래 저장소의 파일을 수정한 것입니다.
- [navigation2_tutorials](https://github.com/ros-navigation/navigation2_tutorials)
- [nav2_minimal_turtlebot_simulation](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation)
