# 새 호출벨 등록 방법

새 호출벨을 구매했을 때 벨의 고유 ID를 확인하고, 원하는 스테이션 이름을 지정하는 절차입니다.

## 1. 준비

호출벨 시험 중 로봇이 움직이지 않도록 전체 AMR 실행을 종료합니다. 호출벨 USB 수신기는 연결해 둡니다.

```bash
cd ~/amr_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
printf 'bells: {}\n' > /tmp/bell_map_test.yaml
```

## 2. 호출벨 ID 확인

실제 운행에 사용하는 호출 관리자는 실행하지 않고, 벨 드라이버만 빈 매핑으로 실행합니다.

```bash
ros2 run bell_call bell_driver --ros-args \
  -p bell_map_file:=/tmp/bell_map_test.yaml
```

새 벨을 하나씩 원하는 번호 순서대로 누릅니다. 다음과 같은 로그에서 ID를 기록합니다.

```text
매핑 안 된 벨 ID: 2510E706 (bell_map.yaml 에 추가 필요)
```

벨을 누른 직후 해당 벨에 `1번`, `2번`처럼 물리적인 라벨을 붙이면 ID가 뒤바뀌는 것을 방지할 수 있습니다.

## 3. 이름 지정

`src/bell_call/config/bell_map.yaml`의 `bells` 항목에 `고유 ID: 목적지 이름` 형식으로 등록합니다.

```yaml
bells:
  "2510E706": "1"   # 1번 벨
  "25103447": "2"   # 2번 벨
  "2509818E": "3"   # 3번 벨
```

오른쪽 값은 단순한 벨 번호가 아니라 목적지 노드의 **이름**입니다. 예를 들어 `"1"`로 지정했다면 `local_graph.json`에 `name`이 정확히 `"1"`인 노드가 있어야 합니다. 노드의 숫자 `id`와는 관계가 없습니다.

기존 벨을 교체하는 경우 이전 ID를 새 ID로 변경합니다. 기존 벨과 새 벨을 모두 사용하려면 서로 다른 ID에 같은 목적지 이름을 지정할 수도 있습니다.

## 4. 빌드 및 반영

ID 확인용 드라이버를 `Ctrl+C`로 종료한 뒤 빌드합니다.

```bash
cd ~/amr_ws
colcon build --packages-select bell_call --symlink-install
source install/setup.bash
```

## 5. 매핑 시험

먼저 벨 드라이버만 실행하여 매핑을 확인합니다.

```bash
ros2 run bell_call bell_driver
```

등록한 벨을 누르면 다음처럼 지정한 목적지가 출력되어야 합니다.

```text
벨 CALL -> 스테이션 '1' (ID 2510E706)
```

반복 시험할 때는 기본 중복 방지 시간이 5초이므로 같은 벨은 5초 이상의 간격을 두고 누릅니다.

## 6. 실제 주행 시험

1. 목적지 이름이 지도에 존재하는지 확인합니다.
2. 로봇 주변에 사람과 장애물이 없는지 확인합니다.
3. 비상정지 버튼을 바로 누를 수 있는 상태에서 AMR 전체 시스템을 실행합니다.
4. 벨을 하나씩 눌러 올바른 목적지로 이동하는지 확인합니다.

호출벨 매핑은 다음 흐름으로 동작합니다.

```text
호출벨 ID → bell_map.yaml의 목적지 이름 → /bell_event → 호출 대기열 → 해당 이름의 지도 노드
```
