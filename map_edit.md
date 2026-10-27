# 맵 수정 명령

로봇이 위치를 찾을 때 읽는 파일은 `src/hero/maps/map/scans.pcd` 하나다.
설치 경로는 이 파일의 링크라서, 덮어쓴 뒤 `./run_amr.sh` 를 다시 켜면 적용된다. 빌드는 필요 없다.

CloudCompare(apt)는 PCD를 열지 못한다. 편집은 PLY로 하고, 반영 전에 PCD로 되돌린다.
스크립트는 `src/hero/scripts/` 에 있다.

```bash
cd ~/amr_ws/src/hero/scripts
```

## 지금 적용된 맵

직접 자른 `~/Documents/map180_body_edited.ply` + 천장. 점 1,835,847개.
로그에 `Raw map points: 1835847` 이 나오면 이 맵이다.

위치 매칭 설정(`hrs_robot.launch.py`)도 이미 반영돼 있다. `ndt_epsilon` 0.0001, 맵 반경 12 m, 스캔 1~12 m, 천장 포함, 매칭 2 Hz.

`~/scans_v2_clean.pcd` 는 시작/끝 어긋남을 다시 맞춘 맵이다. 노드 좌표가 같이 움직여서 아직 로봇에는 넣지 않았다.

## 보기

```bash
python3 pcd_ply_convert.py ../maps/map/scans.pcd ~/map_now.ply
CloudCompare ~/map_now.ply
```

열 때 PLY 방식은 Apply, Global shift는 No. 색이 흰색이면 점군 선택 후 Colors를 RGB로 둔다.

## 점 지우기

벽만 가볍게 뺀다. 바닥(-0.2 m 아래)과 천장(2 m 위)은 빠진다.

```bash
python3 pcd_ply_convert.py ../maps/map/scans.pcd ~/map_body.ply --zmin -0.2 --zmax 2.0 --voxel 0.1
python3 pcd_ply_convert.py ../maps/map/scans.pcd ~/map_ceiling.ply --zmin 2.0 --zmax 3.5 --voxel 0.1
CloudCompare ~/map_body.ply
```

CloudCompare: 점군 선택 → 가위(Edit → Segment) → 지울 곳을 왼쪽 클릭으로 둘러싸고 오른쪽 클릭으로 닫기 → Segment Out → 체크(✓) → 쓰레기 점군 Delete → 남은 점군만 File → Save.

저장은 PLY, Binary, 예: `~/Documents/map_body_edited.ply`.

천장과 합쳐서 로봇 맵에 넣기:

```bash
python3 pcd_ply_convert.py ~/Documents/map_body_edited.ply ~/map_ceiling.ply ~/scans_edited.pcd
cp ../maps/map/scans.pcd ../maps/map/scans_before_edit.pcd
cp ~/scans_edited.pcd ../maps/map/scans.pcd
```

합칠 때 나오는 x, y 범위가 원본과 비슷해야 한다. 원본은 대략 x -19~62, y -74~38. 범위가 크게 다르면 Global shift가 들어간 것이니 덮어쓰지 않는다.

되돌리기:

```bash
cp ../maps/map/scans_before_edit.pcd ../maps/map/scans.pcd
```

## 경로 위 점 한 번에 지우기

맵을 만들 때 로봇이 지나간 자리(가로 0.4 m, 라이다 기준 높이 -0.6~1.3 m)를 지운다. 궤적은 그 맵을 만든 GLIM 덤프여야 한다.

```bash
python3 map_clear_path.py ~/map_body.ply ~/map_body_clean.ply \
  --traj ~/glim_dumps/site_20261022/traj_lidar.txt --radius 0.4
CloudCompare ~/map_body_clean.ply ~/map_body_clean_removed.ply
```

`_removed.ply` 가 지운 점이다. 확인 후 위 "합쳐서 넣기"에서 body 파일만 `map_body_clean.ply` 로 바꿔 실행한다.

## 정면 180°만 다시 쌓기

새 녹화가 필요 없다. 기존 bag과 GLIM 경로로, 라이다 정면 180°만 쌓는다. 10분 넘게 걸린다.

```bash
source /opt/ros/humble/setup.bash
python3 glim_traj_densify.py \
  ~/map_bags/map_20261021_140731 \
  ~/glim_dumps/site_20261022 \
  ~/scans_front180.pcd \
  --voxel 0.05 --fov-deg 180
```

만든 PCD를 다시 body/ceiling PLY로 나눈 뒤, 점 지우기나 경로 삭제를 하고 `scans.pcd` 에 넣는다.
`--fov-deg` 기본값은 360이라 `./map.sh build` 동작은 바뀌지 않는다. `./map.sh build` 를 다시 하면 손으로 지운 내용이 덮인다.
