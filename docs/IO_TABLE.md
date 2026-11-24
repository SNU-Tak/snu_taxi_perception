# perception I/O

| 노드 | 방향 | 토픽 | 타입 | 비고 |
|---|---|---|---|---|
| `localization_node` | sub | `/carla/<ego>/odometry` | `nav_msgs/Odometry` | CARLA GT |
| | pub | `/localization/<ego>/odometry` | `nav_msgs/Odometry` | planner·route_planner가 읽는 ego pose |
| `object_detection_node` | sub | `/carla/<ego>/objects` | `derived_object_msgs/ObjectArray` | ego 제외 GT. 이 토픽이 오면 아래 global 토픽은 무시 |
| | sub | `/carla/objects` | `derived_object_msgs/ObjectArray` | ego 토픽이 오기 전 대체 입력 |
| | sub | `/carla/actor_list` | `carla_msgs/CarlaActorList` | type_id → class id |
| | sub | `/carla/<ego>/vehicle_info` | `carla_msgs/CarlaEgoVehicleInfo` | ego actor id (latched) |
| | pub | `/perception/objects` | `snu_taxi_interfaces/ObjectStateArray` | map frame, id = actor id, GT 속도, 거리 제한 없음 |

계약 세부는 `README.md`.
