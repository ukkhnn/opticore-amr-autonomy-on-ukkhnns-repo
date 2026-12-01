# M6 진입과 창고 배포 판단

## 후속 독립 시험에 투입한 구성

**후보 `126ac73`으로 결정했다.** 같은 seed 7 가중치와 운용 코드가 창고 개발 임무 8개와 M5 운용 검증 7개를 모두 통과했다. 같은 후보는 개발 배치에서 주차된 지게차의 북쪽과 남쪽을 각각 지나 도크에 도착했다. [개발 주행](confirmation-development.md) · [M5 운용 검산](../../experiments/m6/confirmation-operations.json)

주 비교와 B0 참조에 사용하는 체크아웃은 `9ac8e44c6858ea67bd1c5b8262394e7beb3247e4`이다. 재현하려면 저장소 루트에서 `git switch --detach 9ac8e44c6858ea67bd1c5b8262394e7beb3247e4`로 이동한 뒤 두 단계를 실행한다. 미사용 경로 네 개에서 기존 B1과 후보를 192쌍 비교하고 같은 경로의 B0 참조 80회를 따로 측정한다. [고정된 시험 규약과 실행 명령](confirmation-protocol.md)

## 후속 후보와 검증 범위

후속 독립 시험에는 후보 하나를 고정한다. `126ac73`은 새 A* 경로로의 지게차 우회 인계와 정면 장애물의 통과 방향 유지를 합친 후보다. 원래 개발 8개와 M5 운용 7개를 통과하면 이 커밋을 사용한다. 미달하면 두 검증이 이미 끝난 `93d2ef0`을 실행한다. 후자의 실행 코드와 커밋된 개발 게이트가 함께 있는 체크아웃은 `8fad248`이다. 지게차 추가 주행은 반복성 진단으로 전부 기록한다. 네 미사용 경로의 결과를 열기 전에 이 순서를 정했다. [개발 기록](confirmation-development.md) · [독립 시험 규약](confirmation-protocol.md)

**후속 후보 `93d2ef0`은 Gazebo 개발 임무 8/8개를 통과했고, 별도로 반복한 지게차 경로에서는 목표 4.81m 앞에서 멈췄다.** 최초 여덟 주행의 실제 도착 오차는 7.29~8.06cm였고 접촉, DWA 전환, 추론 기한 초과는 각각 0회였다. 추가 역방향 차단 임무는 두 개 모두 도착했다. [임무별 기록과 지게차 우회 경로](confirmation-development.md)

첫 독립 평가에서 정면 접근과 일시 차단은 각각 0/20회 완료했다. 후속 후보는 선정된 seed 7의 속도 제안에 LiDAR와 A* 경로를 함께 사용한다. 맞은편 물체로 접근하는 동안 측면 공간을 확인해 비켜 가고, 통로 전체가 막히면 멈췄다가 새 스캔에서 여유 공간이 생겼을 때 출발한다. 경로와 스캔을 해석하는 제어 로직도 달라졌으므로 후속 비교의 대상은 **모델과 주행 제어기를 합친 구성**이다. [경로·센서 제어 코드](../../integrations/ros2/amr_learned_planner/amr_learned_planner/core/route_guidance.py)

Gazebo 비교는 세 구성 모두 `survey_registration:=true tuning:=resolved`를 사용한다. 빌드한 Humble·Fortress 환경에서 저장소 루트로 이동해 아래 명령으로 후보의 단일 로봇 개발 세션을 시작한다. `mktemp`로 만든 디렉터리에 새 제어 기록이 남는다. [단일 로봇 운용·복귀 절차](../m5/operations.md)

```sh
trace_dir=$(mktemp -d)
ros2 launch amr_learned_planner m2_baseline.launch.py \
  robot:=amr1 planner:=b1 command:=operational followup_navigation:=true \
  survey_registration:=true tuning:=resolved \
  m3_bundle:="$PWD/experiments/m6/models/return-bc-passing-v2/7/bundle" \
  m3_trace:="$trace_dir/replay.jsonl"
```

같은 위치추정과 튜닝으로 B1으로 돌아갈 때는 활성 목표를 취소하고 명령·오도메트리에서 정지를 확인한다. 세션을 종료한 뒤 `ros2 launch amr_learned_planner m2_baseline.launch.py robot:=amr1 planner:=b1 command:=pass survey_registration:=true tuning:=resolved`로 다시 시작한다. 시험 경로·출발점·장애물과 계측은 [사전 등록 실행기](confirmation-protocol.md)로 재현한다.

개발용 물리 시험은 원래 train·selection의 여덟 임무에서 각각 제한시간 120초 이내, 접촉 0회, 실제 목표 오차 0.25m 이내를 요구한다. 이를 통과한 후보를 동결해 같은 창고의 새 경로 네 개에서 192쌍, B0 참조 80회를 측정한다. 첫 80쌍은 별도 결과로 보존한다. [새 임무·표본 수와 채택 기준](confirmation-protocol.md)

개발용 정적 주행 한 건에서 추정 목표 오차는 0.078m였지만 Gazebo 실제 오차는 0.647m여서 실패했다. `93d2ef0`의 공통 위치추정기는 AMCL의 초기값으로 벽면 정합이 실패했을 때, 최근에 실측한 정합값과 현재 오도메트리로 새 LiDAR 스캔의 정합을 한 번 더 시도한다. 시간·주행거리·좌표 연속성과 기존 벽면 잔차를 모두 검사한다. 당시에는 AMCL 원본 변환을 저장하지 않아 공개된 변환을 초기값으로 재생했다. 마지막 스캔 150개가 모두 정합했고 마지막 스캔의 위치 오차는 0.003m였다. 원래 시행의 판정은 도착 반경 밖으로 남겼다. 새 평가에서는 후보·B1·B0 모두 같은 보정을 사용하고 원래 AMCL 변환과 보정 후 변환을 함께 기록한다. [위치추정 재생과 자료별 한계](../../experiments/m6/survey-reacquisition-development.json) · [개발 시행과 원본 해시](../../experiments/m6/confirmation-pilots.json)

## 2026-12-01 독립 평가 결과

**사전 기준에 따라 채택을 보류하고 기존 B1을 유지한다.** 선정 모델 seed 7과 B1을 같은 임무 80쌍에서 실행했다. 79쌍에서 양쪽 결과가 유효했고, 별도 B0 참조는 80/80회 유효했다. 동적 완료율 차이는 +33.3%p였지만 개선은 횡단 임무에 집중됐다. 전체 접촉률 차이의 95% 구간 상한은 +20.6%p로, 접촉률이 높아질 가능성을 배제하지 못했다. 정적 임무에서도 완료율과 시간 초과율 기준을 입증하지 못했다. 실물 창고 배포는 보류한다. [임무별 결과와 신뢰구간](independent-results.md) · [동결한 평가 규약](gazebo-comparison.md)

## 2026-11-30 모델 선정 당시 기록

**11월 30일 M5 통과 후 M6 모델 선정을 완료했다.** 독립 비교 대상은 `return-bc-passing-v2`의 seed 7 최종 체크포인트다. 같은 창고의 최신 Gazebo 개발 시험에서 후보 세 개가 17/17 조건을 통과했고, 단일 로봇의 도착 39회에서 실제 오차는 모두 0.056m 미만이었다. [M5 운용 결과](../m5/README.md) · [선정 체크포인트와 실제 가중치](../../experiments/m6/models/return-bc-passing-v2/7/bundle/bundle.json)

| 항목 | 최신 판단 근거 |
|---|---|
| 모델 선택 | 로컬 CPU에서 같은 두 단계 학습으로 다섯 모델을 확보했다. 사전에 정한 80회 Lite 선정 평가에서 seed 7의 무접촉 완료는 12/16회였다. 정적·횡단·일시 차단은 각각 4/4회 완료했다. [학습 및 모델 검산](return-training.md) · [전체 순위](selection.md) |
| 선정 모델 운용 재검증 | seed 7의 가중치를 고정해 새 Gazebo 창고에서 기준·차단·근거리 반복·고장 복구·50m 두 번 왕복·두 로봇 개별 제어·fleet 재개를 7/7 통과했다. 장거리 네 구간의 실제 도착 오차는 3.2–4.6cm였고 모든 접촉 계측에서 접촉은 0회였다. [선정 후 7개 시행의 원본 해시와 판정](../../experiments/m6/return-selected-warehouse.json) |
| 독립 평가 진입 점검 | 실제 Humble/Fortress 컨테이너가 접촉 보정 2개, 선정 순위·가중치·운용 보고서의 해시를 확인하고 정상 종료했다. 점검 중 발행한 독립 임무는 0개다. [컨테이너 점검 결과](../../experiments/m6/return-readiness.json) |
| 접촉·운용 한계 | 선정용 정면 접근에서는 seed 7을 포함해 다섯 모델 모두 4회씩 접촉했다. 20회 중 19회는 멈춘 로봇이 접근하는 장애물의 경로에 남아 발생했다. [접촉 재생 근거](../../experiments/m6/selection-headon-replay.json) |
| 독립 시험과 실배포 | 독립 분할에서 수행한 시행은 0회다. 현재 실배포는 보류한다. 독립 Gazebo 비교의 주 평가 대상은 같은 창고의 B1과 선정된 운용 시스템이다. 동일 임무 80쌍·160회를 계획했고 B0 참조 80회는 별도로 보고한다. [조건·예산·판정 규약](gazebo-comparison.md) |
| 주행 구성 | 기존 운영 구성과 복귀 절차를 유지한다. 개발 환경에서 학습 세션을 끝낼 때 현재 목표를 취소하고 정지를 확인한 뒤 `planner:=b1 command:=pass`로 새 세션을 시작한다. [운용 절차](../m5/operations.md) |

원 일정의 M5 목표일은 11월 27일, M6 독립 평가·채택 판단 목표일은 11월 29일이었다. 실제로 11월 30일에 선정 모델의 운용 재검증과 독립 평가 실행 준비까지 마쳤다. 후속 학습과 Gazebo 검증에는 로컬 CPU를 사용했다.

재현 시 학습 환경(Python 3.12)과 Humble(Python 3.10)의 부동소수점 합산 순서 차이를 처리한다. 최초 선정 모델 재검증에서 공통 성공 구간 합계가 약 2.3×10⁻¹³초 달라 모델 확인 단계에서 종료됐다. 임무 발행은 0회였다. 같은 여덟 구간으로 두 런타임의 합을 검산하도록 고친 뒤, 순위·지표·모델을 유지한 상태로 7개 조건을 다시 실행했다. 첫 시도는 로컬 `.cowork/m5/live-bPjUNxz7/output`에 보존했다.

## 11월 30일 새벽의 기존 PPO 판단


**창고 반복 운송에 학습 주행기 채택을 보류한다.** 세 개발 후보가 모두 M5의 일시 차단 및 왕복 운송 기준에 미달했다. 단일 로봇 기준 주행과 고장 복구에서 확인한 seed 31의 성능, seed 7의 두 로봇 대기·재개 결과는 해당 개발 조건에 한정한다. 독립 시험에서 기존 주행기와 비교할 근거는 아직 없다. [M5 재검증 결과](../m5/README.md)

| 항목 | 11월 30일 인계 상태 |
|---|---|
| 학습 | M4 혼합 설정으로 5개 seed, 총 983,040전이를 검증했다. 기존 7·19·31을 재사용했고 추가 43·55는 로컬 CPU에서 학습했다. [학습 결과·체크포인트 해시](../../experiments/m6/training.json) |
| 모델 선정과 독립 시험 | 배포 체크포인트 선정은 보류했다. Post-M1 미사용 시험 분할 실행은 0회다. |
| 운용 | 팀의 기존 창고 주행 구성을 유지한다. M5 개발 세션에서 기본 B1 주행으로 돌아갈 때는 현재 목표를 취소하고 정지를 확인한 뒤 `planner:=b1 command:=pass`로 새 세션을 시작한다. [운용·복귀 절차](../m5/operations.md) |
| 실패 재현 | M5의 `blockage`는 장애물 제거 전 정지와 제거 후 도착을, `sequence`와 `transport`는 연속 목표와 복귀를 검증한다. 11월 30일 시험 소스는 `8716ec1`이다. [주행 기록과 원본 경로](../../experiments/m5/route-followup.json) |

모델과 원시 자료는 검증에 사용한 작업본에 보관했다. 원래 세 seed는 `.cowork/m4-mixed/runs`, 추가 두 seed는 `.cowork/m6/training`에 있다. 후속 개발에서 설정을 바꾸면 어느 학습 설정과 운용 코드로 M5를 통과했는지 먼저 기록한다. 독립 평가 전에는 selection 결과로 배포 체크포인트와 비교 조건을 동결한다. [학습 재현 명령](training.md) · [비교 지표와 측정 예산](../m2/evaluation.md)
