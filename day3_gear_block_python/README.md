# Day 3 — ROS 2 Python

이 폴더 자체가 `rokey`라는 이름의 ament_python 패키지입니다. 같은 워크스페이스에 기존 `rokey` 패키지가 있다면 중복 배치하지 않습니다.
두산 드라이버(`dsr_common2`, `dsr_msgs2`)와 그리퍼 bringup은 기존 실습 환경을 사용하며 이 저장소에는 포함하지 않습니다.

## 빌드

두산 드라이버가 설치된 ROS 2 Jazzy 워크스페이스의 `src`에 이 폴더를 `rokey` 패키지로 배치한 뒤 실행합니다.

```bash
cd ~/ws_cobot_pjt/ws_dsr
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rokey --symlink-install
source install/setup.bash
```

## 실제 로봇 연결과 실행

아래 환경 설정은 **두 터미널 모두**에 적용합니다. 같은 PC에서 드라이버와 작업 노드를 실행하는 로컬 탐색 설정이며, 강의실 Discovery Server를 사용할 때는 두 터미널 모두 동일한 서버 설정을 사용해야 합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=70
```

터미널 1에서 실제 로봇 드라이버를 한 번만 실행합니다.

```bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345
```

`Configured and activated dsr_controller2` 확인 후 터미널 2에서 필요한 작업 하나를 선택합니다.

```bash
# 그리퍼 테스트: 홈 이동 후 3회 열기·닫기
ros2 run rokey grip_test

# 블록 측정·정렬·운반
ros2 run rokey D_3_drl_block_pick_n_place

# 기어 G1~G3 배치 + G4 선기어 삽입
ros2 run rokey D_3_drl_sun_gear
```

선택 실행:

```bash
# 측정만 수행하며 블록을 옮기지 않음. 팔 이동과 접촉 측정은 실행됨.
BLOCK_MEASURE_ONLY=1 ros2 run rokey D_3_drl_block_pick_n_place

# G4 선기어만 집어서 삽입
GEAR_ONLY_SUN=1 ros2 run rokey D_3_drl_sun_gear
```

동작을 중단하려면 작업 터미널에서 Ctrl+C를 누르고, 연결까지 종료하려면 bringup 터미널에서도 Ctrl+C를 누릅니다. RViz 창만 닫아도 드라이버는 남을 수 있습니다.

## 최신 파라미터

- 공통 로봇 ID/모델: `dsr01` / `m0609`
- TCP/툴: `DoutC_GripperDA_v2` / `Tool Weight`
- 블록 측정: 베이스 -Z 목표 힘 8N, 접촉 힘 변화 2.5N, 힘 중단 판정 15N
- 블록 일반 이동: 150mm/s, 집기·상승 30mm/s, 내려놓기 10mm/s
- 선기어: 베이스 -Z 최대 1.5mm 단계 이동, 상대 +15°/-15° 회전, 하강 보류 힘 변화 10N, 힘 한계 30N
- 선기어 최대 삽입 깊이: 접근점에서 20mm, 시간 제한 30초

힘·깊이 제한은 ROS 서비스 조회를 통한 소프트웨어 판정입니다. 실제 장비의 정지 거리나 실시간 안전 제한을 보장하지 않습니다. 티칭 위치와 작업물 배치를 확인한 상태에서 사용합니다.
