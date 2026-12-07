# 창고 주행 시스템 · 센서에서 최종 명령과 판정까지

`opticore-amr`가 제공하는 60 × 40m 창고, 차체, 위치추정, A*와 DWA 위에 이 저장소의 지역 주행 제어와 계측을 얹었다. 아래는 `amr1` 한 대에서 시험한 M6 후보의 명령 경로다. 2–7차는 같은 seed 7 번들을 유지하고 통행 제어 코드를 다르게 고정했다. 독립 시험까지 마친 마지막 제어기는 5차 `689d234`, 자격 검증에서 종료된 마지막 제어기는 7차 `480799e`다. 그림의 토픽 이름은 로봇 네임스페이스를 생략했다.

```mermaid
flowchart LR
    goal["goal_pose"] --> astar["A*"]
    astar -->|global_path| policy["m3_policy: 관측 → 모델 → 통행 제어 → 안전 필터"]
    goal --> policy
    sensors["LiDAR · 필터 오도메트리 · TF"] --> policy
    astar -->|global_path| dwa["기존 DWA"]
    dwa -->|동적 장애물 레이어| astar
    policy -->|목표별 명령·상태 보고| arb["operational_arbiter"]
    dwa -->|대체 명령| arb
    arb -->|dwa/status| astar
    arb -->|cmd_vel| robot["Gazebo 로봇"]
    robot -->|ground_truth · 물리 접촉| score["기록기 · 독립 평가기"]
    arb -->|적용 명령·출처| score
```

## 비교 구성에서 누가 운전했나

| 구성 | 단일 로봇 launch 인자 | 최종 속도의 출처 |
|---|---|---|
| B0 · 참조 | `planner:=b0 command:=pass` | 원본 DWA가 `cmd_vel`을 직접 발행 |
| B1 · 유지하기로 한 기준선 | `planner:=b1 command:=pass` | DWA 후보를 `cmd_arbiter`가 중계 |
| 첫 독립 시험 후보 | `planner:=b1 command:=operational` | seed 7 모델과 안전 필터의 출력을 운용 중재기가 선택. 정책 고장 시 조건부 DWA 복귀 |
| 2차 이후 후보 | 위 운용 구성에 `followup_navigation:=true` 추가 | 같은 가중치를 사용하되 LiDAR와 A*를 이용한 통행 제어가 지역 경로와 목표 속도에 개입 |

독립 비교에서는 B0·B1·후보 모두 `survey_registration:=true tuning:=resolved`로 위치추정과 튜닝을 맞춘다. DWA를 계속 띄우는 데에는 또 다른 이유가 있다. 이 노드가 내는 동적 장애물 레이어를 A*가 재계획에 사용한다. B1 기반에서는 원래 DWA의 명령·상태를 `dwa_fallback/*`로 옮겨 최종 `cmd_vel`과 유효 `dwa/status`의 발행자가 로봇당 한 개가 되도록 한다. [launch 인자](../../integrations/ros2/amr_learned_planner/launch/m2_baseline.launch.py) · [상류 노드 연결](../../integrations/ros2/amr_learned_planner/amr_learned_planner/m2_bringup.py)

## 한 제어 주기에서 일어나는 일

1. **시각을 맞춘다.** 원본 LiDAR는 10Hz, 360° 720개 빔이고 로봇 중심보다 0.25m 앞에 있다. 원시 스캔을 로봇 기준 전방 270°, 8m, 72개 거리로 바꾼다. 제어는 20Hz지만 최근 **서로 다른 획득 시각 네 개**만 오래된 순서대로 쌓는다. 중간 제어 틱은 같은 이력을 재사용한다. 필터 오도메트리 시각의 TF로 현재 목표와 A* 경로를 같은 좌표계로 옮긴다. [공통 관측 구현](../../packages/amr_lite/amr_lite/learning/stamped_io.py) · [Lite·ROS 입력 계약](../m3/policy-io.md)
2. **모델이 속도를 제안한다.** 스캔 288개 값에 경로상 0.65m 앞 목표의 거리·방위, 측정 속도, 횡방향·방향 오차 8개 값을 더해 `float32[296]`을 만든다. NumPy 추론기가 정규화한 전진·회전 행동 두 개를 낸다. 번들 행동 계약의 상한은 1.5m/s·1.5rad/s이고, 창고 **운용** 중에는 0.45m/s·0.60rad/s로 제한한다. SB3의 PPO 클래스는 최종 모델의 저장 형식에 사용됐다. 실제 v2 가중치의 학습 방법은 `behavior_cloning_dagger`다. [선정 번들 계약](../../experiments/m6/models/return-bc-passing-v2/7/bundle/bundle.json) · [학습 기록](../../experiments/m6/models/return-bc-passing-v2/7/training.json) · [추론기](../../packages/amr_lite/amr_lite/deploy/runtime.py)
3. **통로와 명령을 확인한다.** 후속 후보는 최신 스캔에서 우회 통로와 하류 A* 경로가 이어지는지 확인해 추종할 경로를 고르고, 모델의 제안에 측방 회피·차단 대기·도크 접근을 반영한다. 그 뒤 scan shield가 장애물 점·이동 추적으로 명령을 검사한다. 보호 개입이 우선하며, 정상 통과 때는 직전에 적용된 명령을 바탕으로 가감속을 제한한다. [통행 제어](../../integrations/ros2/amr_learned_planner/amr_learned_planner/core/route_guidance.py) · [지게차 우회](../../integrations/ros2/amr_learned_planner/amr_learned_planner/core/scan_detour.py) · [안전 필터](../../packages/amr_lite/amr_lite/planning/scan_shield.py) · [정책 노드의 적용 순서](../../integrations/ros2/amr_learned_planner/amr_learned_planner/m3_policy_node.py)
4. **중재기가 발행 권한을 결정한다.** 새 목표나 취소를 받으면 이전 명령을 버린다. 센서나 경로가 유효하지 않으면 두 주행기의 명령을 모두 차단하고 속도 0을 발행한다. 입력은 정상인데 행동이 비정상이거나 계산 기한(25ms)을 넘으면 0.30초간 정지한 뒤 새 DWA 명령으로 전환할 수 있다. 정상 정책 보고가 1초간 이어져야 복귀한다. 이 기한은 센서 수신부터 바퀴 반응까지의 총 지연이 아니다. [운용 중재기](../../integrations/ros2/amr_learned_planner/amr_learned_planner/operational_arbiter_node.py) · [정지·재계획·복구 조건](../m5/operations.md)

따라서 모델 행동과 바퀴에 보낸 명령은 따로 추적해야 한다. 예를 들어 이전 후속 후보 `93d2ef0`의 개발 주행에서는 같은 관측으로 모델 출력 15,095개를 재현했다. 그중 2,556회는 통행 제어 적용 후 목표가 상한을 적용한 모델 제안과 0.01m/s 또는 0.01rad/s 넘게 달랐다. 이 기록은 어떤 명령이 바뀌었는지를 보여 준다. 각 구성요소 덕분에 몇 회 더 도착했는지를 분리하려면 별도의 폐루프 비교가 필요하다. [명령 검산 기록](../../experiments/m6/hybrid-qualified-development-command-audit.json)

5차의 제어기는 이동체와 벽 사이의 측방 공간에서 제동할 수 있는지, 교행 뒤에 다시 전진할 공간이 보이는지도 검사한다. 횡단 시 비워진 쪽을 추종하는 코드와 정면 접근 시 옆 통로를 유지하는 코드는 역할이 다르다. 마지막 동향 피격에서는 굽은 A* 구간에서 추정한 횡속도가 측면 선택을 뒤집었다. [횡단 뒤 경로 연결](../../integrations/ros2/amr_learned_planner/amr_learned_planner/core/crossing_pass.py) · [측면 제동](../../integrations/ros2/amr_learned_planner/amr_learned_planner/core/oncoming_band.py) · [7차 기록 재생](../../experiments/m6/seventh-passage-east-diagnosis.json)

## 위치추정과 채점은 왜 분리했나

개발 중 한 번은 제어기가 목표까지 0.078m 남았다고 추정했는데 Gazebo 위치로 잰 거리는 0.647m였다. 위치추정기는 AMCL·오도메트리와 창고의 알려진 고정 벽면에 대한 LiDAR 정합을 사용한다. 후속 후보는 첫 정합이 실패하면 최근 정합과 이동거리를 확인해 **새 스캔으로** 재시도한다. 이러한 보정은 B1과 B0에도 공통 적용한다. Gazebo 기준 위치(`ground_truth`)나 접촉 토픽은 운전 입력에 넣지 않는다. [위치추정 노드](../../integrations/ros2/amr_learned_planner/amr_learned_planner/survey_localization_node.py) · [오차를 재현한 기록](../../experiments/m6/survey-reacquisition-development.json)

평가기는 목표 ID와 시각을 기준으로 경로·도착 신호, 좌표 변환, 정지를 대조한다. `map`의 목표와 Gazebo `world` 위치를 같은 좌표계에 놓고 종점 오차를 구한다. 접촉은 LiDAR 근접 경보 대신 Fortress 물리 플러그인으로 관찰한다. 바퀴와 바닥의 정상 접촉은 제외하고, 시작·종료를 덮는 접촉 표본이 없으면 ‘무접촉’으로 채점하지 않는다. [창고 좌표계](../m2/warehouse.md) · [물리 접촉 플러그인](../../integrations/ros2/amr_m2_contact_monitor/) · [기록 스키마](../m2/episode-schema.md) · [독립 시험 실행·판정 코드](../../experiments/m6/run_comparison.py)

5차 정면 **측면 통과**는 로봇과 이동체의 시간별 위치로 별도 판정한다. 접근 중 로봇이 옆으로 0.45m 이상 움직이고, 나란해진 순간 중심 간 횡거리가 두 외접반경의 합을 0.05m 이상 넘고, 그 후 목표 방향으로 1m 이상 진행하며 전 구간에 접촉이 없어야 한다. 단순히 정지한 로봇 옆을 물체가 지나간 경우와 구별하기 위해서다. [교행 측정 조건](../m6/headon-passage.md) · [시행 행과 교행 궤적의 대응 검사](../../scripts/m6/audit_multiroute.py)

## 두 로봇과 B1 복귀

`amr1`과 `amr2`는 한 시계를 공유하지만 목표·센서 이력·최종 명령 권한은 각각 갖는다. `pair` 시험은 한 대를 세워도 다른 대가 움직이는지 본다. `fleet` 시험은 상류 교착 관리자가 실제로 뒤차에 대기 목표를 발행하고 원래 목적지를 다시 보냈는지, 그 뒤 로봇이 움직였는지까지 확인한다. [두 로봇 시험의 구분과 판정](../m5/pair.md)

개발 세션을 끝낼 때는 현재 목표 ID로 `cancel_goal`을 보낸다. `cmd_arbiter/state` 보고의 `state`가 `CANCELLED`인지, 최종 명령이 0이고 오도메트리에서도 정지했는지 확인한다. 기존 launch를 종료한 뒤 같은 위치추정 설정에서 `planner:=b1 command:=pass`로 새 세션을 시작한다. [B1 복귀 명령](../m6/decision.md) · [실행 환경과 증거 파일](reproduction.md)
