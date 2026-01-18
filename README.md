# Pure Pursuit Controller

ROS2 Jazzy용 Pure Pursuit path following 알고리즘 패키지입니다.

## 📦 패키지 정보

- **패키지명**: pure_pursuit_controller
- **버전**: 1.0.0
- **라이센스**: Apache-2.0
- **ROS 버전**: ROS2 Jazzy

## 🎯 Pure Pursuit 알고리즘

Pure Pursuit은 lookahead point를 추적하여 경로를 따라가는 기하학적 경로 추종 알고리즘입니다.

### 핵심 공식

```
δ = atan(2 * L * sin(α) / l_d)
```

**변수:**
- δ: 조향 각도
- L: 축간 거리 (wheelbase)
- α: 차량에서 lookahead point까지의 각도
- l_d: lookahead distance

### Adaptive Lookahead

```
l_d = k_dd * v + l_d_min
```

속도에 따라 lookahead distance가 자동으로 조정됩니다.

## 📋 의존성

- rclcpp
- turtlesim
- nav_msgs
- geometry_msgs
- tf2
- tf2_geometry_msgs

## 🔧 빌드 방법

```bash
cd ~/turtle_tracker_ws
colcon build --packages-select pure_pursuit_controller
source install/setup.bash
```

## 🚀 실행 방법

### 방법 1: 전체 시스템 실행 (권장)

```bash
ros2 launch pure_pursuit_controller full_system.launch.py
```

이 명령어는 다음을 모두 실행합니다:
- turtlesim_node
- circular_path_publisher_node
- pure_pursuit_controller_node
- turtle_tracker_node

### 방법 2: 개별 실행

```bash
# 터미널 1: turtlesim
ros2 run turtlesim turtlesim_node

# 터미널 2: path publisher
ros2 run path_publisher circular_path_publisher_node

# 터미널 3: pure pursuit controller
ros2 run pure_pursuit_controller pure_pursuit_controller_node

# 터미널 4: tracker (시각화)
ros2 run turtle_tracker turtle_tracker_node
```

### 방법 3: 커스텀 파라미터로 실행

```bash
ros2 launch pure_pursuit_controller pure_pursuit_controller.launch.py \
    lookahead_distance:=1.5 \
    max_linear_vel:=2.5 \
    use_adaptive_lookahead:=true
```

## ⚙️ 파라미터

| 파라미터 | 타입 | 기본값 | 설명 |
|---------|------|--------|------|
| lookahead_distance | double | 1.0 | Lookahead 거리 (m) |
| min_lookahead_distance | double | 0.5 | 최소 lookahead 거리 (m) |
| max_lookahead_distance | double | 2.0 | 최대 lookahead 거리 (m) |
| lookahead_gain | double | 0.5 | Lookahead gain (속도 의존성) |
| max_linear_vel | double | 2.0 | 최대 선속도 (m/s) |
| min_linear_vel | double | 0.5 | 최소 선속도 (m/s) |
| max_angular_vel | double | 2.0 | 최대 각속도 (rad/s) |
| goal_tolerance | double | 0.1 | 목표 도달 허용 오차 (m) |
| wheelbase | double | 0.1 | 차량 축간 거리 (m) |
| use_adaptive_lookahead | bool | true | Adaptive lookahead 사용 여부 |

## 📊 토픽

### 구독 (Subscribed Topics)

| 토픽 | 타입 | 설명 |
|------|------|------|
| `/turtle1/pose` | turtlesim/msg/Pose | 거북이의 현재 위치와 방향 |
| `/desired_path` | nav_msgs/msg/Path | 추종할 목표 경로 |

### 발행 (Published Topics)

| 토픽 | 타입 | 설명 |
|------|------|------|
| `/turtle1/cmd_vel` | geometry_msgs/msg/Twist | 속도 명령 |

## 🎮 파라미터 튜닝 가이드

### lookahead_distance

**영향:**
- 작을수록 → 정확한 경로 추종, 급격한 조향
- 클수록 → 부드러운 주행, shortcutting 가능

**추천값:**
```bash
# 작은 반지름 경로
ros2 param set /pure_pursuit_controller lookahead_distance 0.7

# 큰 반지름 경로
ros2 param set /pure_pursuit_controller lookahead_distance 1.5

# 고속 주행
ros2 param set /pure_pursuit_controller lookahead_distance 2.0
```

### lookahead_gain (Adaptive Lookahead)

**공식:** `l_d = lookahead_gain × velocity + min_lookahead_distance`

**추천값:** 0.3 ~ 0.7

```bash
# 속도 의존성 증가
ros2 param set /pure_pursuit_controller lookahead_gain 0.7

# 속도 의존성 감소
ros2 param set /pure_pursuit_controller lookahead_gain 0.3
```

### max_linear_vel

```bash
# 고속 주행
ros2 param set /pure_pursuit_controller max_linear_vel 3.0

# 정밀 제어
ros2 param set /pure_pursuit_controller max_linear_vel 1.5
```

## 📈 성능 모니터링

### 로그 출력

5초마다 다음 정보를 출력합니다:

```
[INFO] Lookahead: 1.20m, Alpha: 12.5°, Vel: 2.0, Ang_vel: 0.35
```

**지표:**
- **Lookahead**: 현재 사용 중인 lookahead distance
- **Alpha**: 차량에서 lookahead point까지의 각도
- **Vel**: 현재 선속도
- **Ang_vel**: 현재 각속도

### 좋은 성능 지표

| 지표 | 목표값 | 설명 |
|------|--------|------|
| Alpha | -30° ~ +30° | 부드러운 조향 |
| Lookahead | 0.5 ~ 2.0 m | 적절한 예측 거리 |

## 🔍 알고리즘 특징

### 장점
- ✅ 구현이 간단하고 직관적
- ✅ 부드러운 경로 추종
- ✅ 고속 주행에 적합
- ✅ 계산 효율적

### 단점
- ⚠️ 저속에서 불안정할 수 있음
- ⚠️ Shortcutting 현상 발생 가능
- ⚠️ Lookahead 튜닝 필요

## 🐛 문제 해결

### 거북이가 경로를 shortcut함

**원인:** Lookahead distance가 너무 큼

**해결:**
```bash
ros2 param set /pure_pursuit_controller lookahead_distance 0.7
ros2 param set /pure_pursuit_controller max_lookahead_distance 1.5
```

### 거북이가 떨림

**원인:** Lookahead distance가 너무 작음

**해결:**
```bash
ros2 param set /pure_pursuit_controller lookahead_distance 1.2
ros2 param set /pure_pursuit_controller min_lookahead_distance 0.8
```

### 저속에서 불안정

**원인:** Adaptive lookahead로 lookahead가 너무 작아짐

**해결:**
```bash
ros2 param set /pure_pursuit_controller min_lookahead_distance 0.8
ros2 param set /pure_pursuit_controller use_adaptive_lookahead false
```

## 📚 Pure Pursuit vs Stanley

| 특성 | Pure Pursuit | Stanley |
|------|--------------|---------|
| **핵심** | Lookahead point 추적 | Cross-track error 보정 |
| **장점** | 부드러운 주행 | 정확한 추종 |
| **최적 사용** | 고속, 부드러운 커브 | 정밀 제어, 저속 |

## 🎓 사용 팁

### 원형 경로 최적 설정

```yaml
lookahead_distance: 1.0
max_linear_vel: 2.0
use_adaptive_lookahead: true
lookahead_gain: 0.5
```

### 고속 주행

```yaml
lookahead_distance: 1.5
max_linear_vel: 3.0
lookahead_gain: 0.7
max_lookahead_distance: 2.5
```

### 정밀 제어

```yaml
lookahead_distance: 0.7
max_linear_vel: 1.5
use_adaptive_lookahead: false
```

## 📁 패키지 구조

```
pure_pursuit_controller/
├── CMakeLists.txt
├── package.xml
├── README.md
├── src/
│   └── pure_pursuit_controller_node.cpp
├── include/
│   └── pure_pursuit_controller/
└── launch/
    ├── pure_pursuit_controller.launch.py
    └── full_system.launch.py
```

## 🔗 관련 패키지

- **path_publisher**: 원형 경로 생성
- **turtle_tracker**: OpenCV 기반 시각화
- **stanley_controller**: Stanley 알고리즘 (비교용)

## 📖 참고 자료

- Pure Pursuit 논문: "Implementation of the Pure Pursuit Path Tracking Algorithm" (1992)
- ROS Navigation: Nav2 Regulated Pure Pursuit Controller

## 🎉 결론

Pure Pursuit은 간단하면서도 효과적인 경로 추종 알고리즘입니다. 
특히 부드러운 주행이 필요한 고속 환경에서 탁월한 성능을 발휘합니다!

Happy Path Following! 🚗✨
