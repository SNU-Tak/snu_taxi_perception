# snu_taxi_perception

SNU taxi 스택의 perception. **CARLA ground truth만 내보낸다** — 학습 검출기와 tracker는 없다.
물체를 어느 범위까지 볼지는 각 planner가 정한다.

```text
/carla/<ego>/odometry  ──localization_node──▶  /localization/<ego>/odometry
/carla/<ego>/objects   ─┐
/carla/actor_list      ─┼─object_detection_node──▶  /perception/objects  (ObjectStateArray)
/carla/<ego>/vehicle_info┘
```

## 노드

| 노드 | 입력 | 출력 | 하는 일 |
|---|---|---|---|
| `localization_node` | `/carla/<ego>/odometry` | `/localization/<ego>/odometry` | GT ego pose를 그대로 넘긴다 |
| `object_detection_node` | `/carla/<ego>/objects` (없으면 `/carla/objects`), `/carla/actor_list`, `/carla/<ego>/vehicle_info` | `/perception/objects` | GT 물체를 map frame `ObjectStateArray`로 바꾼다 |

`/perception/objects` 계약:
- frame `map`, stamp = bridge의 objects stamp.
- `object_id` = CARLA actor id. ego는 빠진다.
- 속도 `vx, vy`·`yaw_rate`는 시뮬레이터 twist(map 축, 절대 속도). `vz = 0`.
- `dx, dy, dz`는 박스 전체 크기. `confidence = 1`, `predicted_only = false`, `is_landmark = false`.
- **거리 제한 없음** — 월드의 모든 물체가 나간다. 입력 영역은 planner 몫이다
  (sampling: `object_range` 중심 거리 원, rl: PlanT 타원 앞 100 m / 옆·뒤 50 m).
- 클래스: 보행자·자전거·승용·트럭·이륜·기타 차량만 남긴다. `class_id`는 nuScenes 검출 클래스 순서
  (0 car, 1 truck, 3 bus, 8 pedestrian; SNU 버스·셔틀은 bus). CARLA type_id로 정하고,
  actor list가 아직 없으면 bridge 분류로 정한다. 이륜차는 `object_classified = false`.

파라미터(`object_detection_node`): `ego_role_name`, `objects_topic`(기본 `/perception/objects`),
`carla_to_map_x/y/yaw`(CARLA → map 변환, bringup이 controller와 같은 값을 준다).

## 빌드·테스트

```bash
cd <workspace>
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install --packages-select snu_taxi_perception
colcon test --packages-select snu_taxi_perception && colcon test-result --verbose
```

테스트는 `test_carla_object_detector`(type_id → class id 매핑) 하나다.
