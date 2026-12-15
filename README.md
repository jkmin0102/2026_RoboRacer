# RoboRacer 2026 | 자율주행 레이싱 제어

**인천대학교 · ROS 2 Jazzy · F1TENTH Gym**

우리 팀은 차량 위치 추정, 레이싱 라인 생성, 조향·속도 제어와 장애물 회피를 ROS 2로 통합했습니다. 직선에서는 먼 지점, 코너에서는 가까운 지점을 목표로 삼습니다. 전방에 장애물이 나타나면 먼저 간격을 조절하고 **통과할 경로가 확보되면 회피를 시작합니다.**

<p align="center">
  <img src="docs/media/start-line.webp" width="53%" alt="코스 출발선에서 대기 중인 하늘색 표식의 차량">
  <img src="docs/media/race-car.webp" width="42%" alt="전방 LiDAR와 연산 보드를 탑재한 RoboRacer 참가 차량">
  <br>
  <em>출발선에 선 참가 차량과 전방 LiDAR·연산 보드의 배치</em>
</p>

[실차 주행](#demo) · [레이싱 라인](#path) · [경로 추종 제어기](#control) · [장애물 회피 로그](#log) · [시뮬레이션 실행](#sim) · [개발 이력](#history)

<a id="demo"></a>

## 실차 장애물 회피

<p align="center">
  <img src="docs/media/obstacle-pass.gif" width="640" alt="하늘색 표식의 차량이 회색 장애물 오른쪽을 지나 왼쪽으로 선회하는 장면">
  <br>
  <em>장애물 통과와 코너 진입 · 1배속<br>하늘색 표식의 차량이 회색 장애물 오른쪽을 통과한 뒤 왼쪽으로 선회해 다음 코너로 진입합니다.</em>
</p>

차량은 LiDAR로 검출한 물체의 위치를 트랙 기준 좌표로 변환합니다. [주행 판단 모듈](#log)이 추종 또는 회피를 선택하면 [제어기](#control)가 선택한 경로를 따라갈 조향각과 속도를 계산합니다.

<a id="path"></a>

## 지도에서 레이싱 라인까지

![retest1 점유 지도 위의 레이싱 라인과 기준 속도 분포](docs/figures/raceline.png)

[`retest1` 지도](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/maps/retest1/retest1.png)에서 [IQP 경로 데이터](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/maps/retest1/global_waypoints.json)의 `x_m`, `y_m`은 차량이 따라갈 위치를, `vx_mps`는 각 지점에서의 **계획 속도**를 나타냅니다. 시작점과 종점이 일치하는 경로점 432개가 저장돼 있고, 마지막 누적 거리 `s_m`은 43.1 m입니다. 계획 속도 범위는 **2.32–8.11 m/s**입니다. 구간별 배율과 제어기 보정이 적용되기 전의 값입니다.

[전역 경로 생성](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/launch/raceline_generator.launch.xml) → [경로 발행](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/planner/gb_optimizer/gb_optimizer/global_trajectory_publisher.py) → [구간별 속도 설정](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/maps/retest1/speed_scaling.yaml) → [랩 수에 따른 설정 전환](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/scripts/race_phase_speed_node.py)

[결승 실행 파일](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/launch/final.launch.xml)의 기본 설정은 완주한 랩이 3회에 도달하면 전체 구간에 동일하게 적용하던 속도 배율을 지도별 배율로 바꿉니다. `retest1`은 트랙을 5개 구간으로 나눠 속도를 설정합니다.

<a id="control"></a>

## 조향과 속도를 함께 결정하는 제어기

[제어 노드](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/controller/controller/controller_manager.py#L124-L168)는 `/behavior_strategy`에서 지역 경로와 추종 대상을 받고, 차량 위치·속도와 함께 [제어 함수](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/controller/controller/combined/src/Controller.py#L150-L252)에 전달합니다. 50 Hz로 설정한 제어 루프에서 속도와 조향각을 계산해 `/vesc/high_level/ackermann_cmd`로 보냅니다.

### 코너에서 목표점을 가까이 잡는 방법

1. **위치 예측** — 현재 속도와 직전 조향 명령으로 [0.05초 뒤의 차량 위치](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/controller/controller/combined/src/Controller.py#L669-L737)를 계산합니다.
2. **목표점 선택** — 속도와 전방 경로의 평균 절대 곡률로 [전방 주시 거리 L1](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/controller/controller/combined/src/Controller.py#L369-L396)을 정합니다. 예측 위치에서 가까운 경로점을 찾고 그 앞의 목표점을 선택합니다.
3. **조향 보정** — [Pure Pursuit 조향각](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/controller/controller/combined/src/Controller.py#L310-L359)에 [방향 오차 보정](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/controller/controller/combined/src/Controller.py#L631-L667)을 더합니다. PID 구조에서 기본 적분 이득은 0이며, 최종 조향각은 ±0.53 rad로 제한합니다.
4. **속도 보정** — [횡오차와 곡률, 방향 오차](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/controller/controller/combined/src/Controller.py#L588-L629)를 반영해 경로상의 목표 속도를 조정합니다.

[기본 제어 설정](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/config/controller.yaml)에서 일반 경로 추종 상태(`GB_TRACK`), 속도 4 m/s, 예측 횡오차 0 m로 고정하고 곡률만 바꿔 계산한 예입니다.

| 전방 평균 절대 곡률 | 제한 전 L1 | 적용 L1 | 해석 |
|---:|---:|---:|---|
| 0.00 m⁻¹ | 2.68 m | **2.68 m** | 직선에서 먼 지점을 선택 |
| 0.25 m⁻¹ | 1.80 m | **1.80 m** | 곡률이 커지면서 가까운 지점을 선택 |
| 0.50 m⁻¹ | 0.92 m | **1.20 m** | 최소 주시 거리 적용 |

이 조건에서 제한 전 주시 거리는 `0.67 × 4 − 0.22 × 평균 절대 곡률 × 4²`입니다. 출발 상태와 저속 구간에는 별도의 계산 규칙을 적용합니다.

### 선행차를 따라갈 때

차량과 선행차의 위치를 트랙 진행 거리 `s`와 횡방향 위치 `d`로 나타냅니다. [추종 제어기](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/controller/controller/combined/src/Controller.py#L454-L516)는 결승선을 사이에 둔 경우에도 트랙 길이를 반영해 앞차와의 간격을 구합니다. 목표 간격과 실제 간격의 차이, 두 차량의 상대속도를 이용해 속도 명령을 조절합니다.

[상대 차량 추종 설정](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/config/dynamic_controller.yaml)에서 목표 간격은 `1.5 + 0.10 × 자차 속도`입니다. 자차 4 m/s, 선행차 3 m/s이면 목표는 **1.90 m**입니다. 선행차가 보이고 기준 속도 상한이 6 m/s일 때 실제 간격이 1.0 m이면 추종 함수가 2.30 m/s, 3.0 m이면 3.30 m/s를 반환합니다. 이후 경로 오차에 따라 속도가 다시 보정됩니다.

<a id="log"></a>

## 로그로 살펴본 장애물 회피와 경로 복귀

[8월 22일 `0820test1` 주행 로그](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/logfile/state_machine_20260822_082405.log#L643-L686)에서 장애물 앞에서 감속한 뒤 회피 경로를 거쳐 기준 경로로 복귀하는 구간을 골랐습니다. 아래 표와 그래프는 앞의 실차 영상 및 `retest1` 경로와 별개로 이 로그에 기록된 값만 사용했습니다.

![추종 진입 후 약 7초간의 속도와 횡방향 위치 변화](docs/figures/avoidance-log.png)

*점은 상태 전환과 장애물 관측 시점에 기록된 값입니다. 배경색은 해당 시점의 주행 상태를 나타냅니다.*

| 추종 진입 후 | 상태 | 종방향 속도 | 횡방향 위치 d | 기록에서 확인한 동작 |
|---:|---|---:|---:|---|
| 0.000초 | `TRAILING` | 2.19 m/s | +0.06 m | [기준 경로 추종에서 간격 유지로 전환](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/logfile/state_machine_20260822_082405.log#L643-L647) |
| 2.420초 | `OVERTAKE` | 0.51 m/s | −0.01 m | [정적 장애물로 분류하고 회피 경로의 유효 시간과 안전 조건을 확인](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/logfile/state_machine_20260822_082405.log#L670-L672) |
| 3.909초 | `OVERTAKE` | 1.85 m/s | +0.62 m | [기준 경로 옆으로 이동](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/logfile/state_machine_20260822_082405.log#L673-L676) |
| 5.179초 | `GB_TRACK` | 2.59 m/s | +0.03 m | [기준 경로 추종으로 복귀](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/logfile/state_machine_20260822_082405.log#L678-L681) |

여기서 `OVERTAKE`는 정적 장애물 회피에도 쓰이는 상태입니다. 이 구간은 **회피 경로 채택과 복귀 시점**을 보여줍니다. 주행 로그에는 실차·시뮬레이션 여부가 명시돼 있지 않습니다.

이동하는 상대 차량은 [별도의 진입 조건](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/state_machine/state_machine/state_machine_node.py#L1371-L1401)으로 판단합니다. 추월 허용 구간인지, 상대 차량과 가까워지는지, 회피 경로가 최신이며 비어 있는지 확인합니다. 추종을 유지하라는 지시가 있으면 새 추월에 진입하지 않습니다.

<a id="sim"></a>

## 시뮬레이션으로 인식과 판단을 나눠 확인하기

[F1TENTH Gym 기반 시뮬레이터](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/race_utils/unicorn_gym/README.md)와 [RViz Pitwall 패널](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/race_utils/pitwall/src/pitwall_panel.cpp)을 연결합니다. 동일한 가상 장애물을 서로 다른 단계에 넣어 인식 과정과 주행 판단을 구분해 점검할 수 있습니다.

| 시험 방식 | 가상 장애물을 넣는 위치 | 확인할 내용 |
|---|---|---|
| [LiDAR Overlay](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/race_utils/unicorn_gym/virtual_perception/virtual_perception/scan_overlay.py) | LiDAR 스캔에 가상 물체의 윤곽을 반영 | 물체를 검출하고 추적한 뒤 회피 경로를 생성하는지 |
| [Tracking Merge](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/race_utils/unicorn_gym/virtual_perception/virtual_perception/tracking_merger.py) | 추적 결과에 가상 물체의 위치와 속도를 추가 | 물체 정보가 주어졌을 때 추종·회피 판단이 적절한지 |

### 시뮬레이션 실행

[개발 환경](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/environment.yml)과 [시뮬레이터 의존성](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/race_utils/unicorn_gym/README.md)을 갖추고 ROS 2 Jazzy 워크스페이스를 빌드한 뒤, `install` 폴더가 있는 워크스페이스 최상위에서 실행합니다. 아래는 [예선](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/launch/quali.launch.xml)과 [결승](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/launch/final.launch.xml)의 실행 예입니다. 한 번에 하나만 실행하고 시뮬레이션에서는 `sim:=true`를 명시합니다.

```bash
source install/setup.bash
# 정적 장애물 시나리오
ros2 launch stack_master quali.launch.xml map:=retest1 sim:=true virtual:=true
```

```bash
source install/setup.bash
# 가상 상대 차량과 함께 주행하는 시나리오
ros2 launch stack_master final.launch.xml map:=retest1 sim:=true virtual:=true
```

1. RViz의 Pitwall에서 **Keyboard**를 선택하고 `A`로 자율주행 모드에 진입합니다. `H`는 수동 모드입니다.
2. 정적 장애물은 **Publish Point**로 배치합니다. 상대 차량은 **2D Goal Pose**로 배치한 뒤 **Path** 또는 **FTG**를 선택합니다.
3. `/tracking/obstacles`, `/state_machine`, `/behavior_strategy`, `/vesc/high_level/ackermann_cmd`를 순서대로 확인해 관측 결과와 주행 명령을 비교합니다.

[시뮬레이션과 실차 입력 선택](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/launch/low_level.launch.xml) · [가상 장애물 배치](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/race_utils/unicorn_gym/virtual_perception/virtual_perception/static_obstacle_manager.py) · [키보드 입력](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/scripts/keyboard_joy_node.py) · [제어기 입력 구성](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/controller/controller/controller_manager.py#L321-L373)

<details>
<summary>실차 위치 추정과 회피 경로 계획 코드</summary>

| 기능 | 구현 |
|---|---|
| 위치 추정 | [실차 위치 추정 실행 구성](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/launch/localization.launch.xml)에서 Particle Filter, Cartographer, KISS-ICP를 선택할 수 있습니다. |
| 장애물 인식 | [LiDAR 검출](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/perception/src/detect.cpp)과 [다중 물체 추적](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/perception/scripts/multi_tracking.py) 결과를 주행 판단에 전달합니다. |
| 정적 장애물 | [스플라인 회피 경로](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/planner/spliner/spliner/static_avoidance_node.py)와 [정적 경로의 가용성 검사](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/state_machine/state_machine/state_machine_node.py#L1402-L1450)를 사용합니다. |
| 동적 장애물 | [결승 실행 설정](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/stack_master/launch/final.launch.xml#L211-L221)에서 [차선 변경 방식](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/planner/lane_change_planner/lane_change_planner/change_avoidance_node.py)과 [SQP 방식](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/planner/sqp_planner/sqp_planner/sqp_avoidance_node.py)을 선택할 수 있습니다. 기본값은 `lane_change`입니다. |
| 상태 전환 시험 | [추월 진입 조건](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/state_machine/test/test_overtake_gate.py)과 [예측 경로 검사](https://github.com/jkmin0102/2026_RoboRacer/blob/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3/state_machine/test/test_prediction_corridor.py)의 테스트 사례를 확인할 수 있습니다. |

</details>

<a id="history"></a>

## 코드로 확인하는 개발 이력

[실차 조향 서보 오프셋 조정](https://github.com/jkmin0102/2026_RoboRacer/commit/247b4ed13b158eae1ce0021e01ad287bb7a3e26a) · [전방 주시 거리 조정](https://github.com/jkmin0102/2026_RoboRacer/commit/6d86973555ff1db3b22f108963fa14ee70a22f40) · [정적 장애물 회피 경로 유지](https://github.com/jkmin0102/2026_RoboRacer/commit/0e8b995f8d945de19dd9cb94ec3749af3dcda337) · [추종 중 속도 제한](https://github.com/jkmin0102/2026_RoboRacer/commit/2689647f5839dce2c0afad19f1a7c4d24d9eeb06) · [결승 실행 구성](https://github.com/jkmin0102/2026_RoboRacer/commit/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3)
