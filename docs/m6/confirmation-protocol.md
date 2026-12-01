# M6 후속 독립 확인 시험 사전 등록

첫 시험의 채택 판단은 근거 부족이었다. 후속 시험은 seed 7의 가중치를 고정한 상태에서 수정한 운용 구성이 같은 창고의 새로운 네 임무에서 B1보다 동적 임무를 더 자주 완료하고, 접촉과 정적 성능 조건을 충족하는지 묻는다. 첫 시험은 과거 결과로 보존한다. 후속 판정에는 이번 임무에서 얻은 짝만 사용한다. [첫 시험 보고서](independent-results.md) · [사전 설정](../../experiments/m6/confirmation/protocol.json)

## 임무와 표본 수

임무 생성기는 첫 시험을 마친 커밋의 전체 해시를 고정 시드로 쓴다. 입력은 기존 임무 명세와 창고 지도다. 로봇과 장애물이 지나는 직사각형을 지도에서 검사하고 미탐색 셀도 제외한다. 같은 직사각형과 Gazebo 원본 월드에서 높이 1.5m 이하에 닿는 고정 충돌 물체 52개의 경계 상자 사이에 겹침이 없음을 확인했다. 생성기의 `--world`에 고정한 `warehouse.world`를 전달해 재현한다. 이전 train·selection·test의 어느 출발점이나 도착점에서도 최소 1m 떨어진 새 지점을 쓴다. 정적·횡단·정면 접근은 서로 다른 통로의 약 47–49m 직선 노선이고, 일시 차단은 기존 벽 통로와 다른 선반 사이의 약 16m 노선이다. 횡단 장애물이 기준 0.45m/s로 이동하는 로봇의 예상 통과 시간에 길을 가로지르도록 했다. 정면 장애물은 로봇 쪽으로 이동하고, 차단 장애물은 고정된 시각에 제거된다. 임무당 경로·시각은 모든 구성과 모든 반복에서 동일하다. 실행 결과로 임무를 추출하거나 교체하지 않는다. [생성기](../../experiments/m6/confirmation/generate_missions.py) · [고정 임무](../../experiments/m6/confirmation/missions.json)

주 비교는 **임무별 48쌍, 192쌍·384회**다. B0는 임무별 20회씩 총 80회를 별도로 실행한다. 표본 수는 원래의 다중비교 보정 구간으로, 접촉이 정면 접근에서만 발생하는 설계 상황을 계산해 정했다. 후보에서 접촉이 없고 B1에서만 정면 접촉이 매번 발생해도 반복 20회에서는 전체 접촉률 차이의 95% 상한이 +6.32%p여서 0%p 기준을 입증할 수 없다. 48회에서는 같은 이상적 상황의 상한이 −10.85%p이며, B1만 접촉한 정면 시행이 41/48회이면 상한은 −5.38%p다. 이는 사전 표본 수 검토를 위한 가정이다. 실제 효과나 통과 확률의 추정은 아니다. [고정 구간 계산](../../experiments/m6/comparison_scores.py)

## 개봉 조건과 판정

- 개발에는 기존 train과 selection을 사용한다. opt-in을 적용한 seed 7이 이 8개 임무 모두 Gazebo 물리 반경 0.25m에서 무접촉 완료해야 한다. 도커 이미지·업스트림·가중치·커밋·실측 파라미터와 로그 해시를 기록한다. 저장소에 커밋한 개발 실행의 소스를 기준으로 운용 코드·배포 모델·실험 실행기가 동일한지 점검한 후 확인 시험을 연다.
- 후보는 `command:=operational followup_navigation:=true`이며 B1과 B0은 각각 기존 `command:=pass`를 사용한다. 세 구성 모두 같은 위치추정, 지도, 물리 계측 및 지속 연결된 Gazebo 장애물 위치 갱신 방식을 사용한다. 시뮬레이션 제한시간 120초, 도착 반경 0.25m와 보조 0.40m, 계측 유효성, 난수·짝 순서·복원 추출 방법은 첫 시험 규약을 따른다.
- 단일 워커에서 주 비교 14.4시간, B0 참조 3시간의 벽시계 예산을 각 최초 빌드부터 적용한다. 한 번 발행한 목표의 결과가 불명이면 해당 자리에 그대로 기록한다. 발행 전 실패만 같은 슬롯에서 최대 한 번 재시도한다. 양쪽 코드·계측·임무·모델의 해시가 동일한 중단 세션만 원래 예산 안에서 재개한다.
- 384회 전부 유효하고 동적 완료율 차이 추정 ≥ +5%p, 95% 하한 > 0, 전체 접촉률 차이 95% 상한 ≤ 0, 정적 완료율 차이 하한 ≥ 0, 정적 시간 초과율 차이 상한 ≤ 0일 때 이 창고의 네 경로에서만 채택할 수 있다. 동적 세 임무에 각 1/3 가중치를 주고, 나머지 통계 판정과 세 가지 결과 분류는 원래 분석 함수를 그대로 쓴다. 시행을 모두 끝내거나 정해진 예산이 소진됐을 때 평가를 닫는다. 중간 결과에 따른 조기 종료, 연장, 임무 교체, 재학습 또는 반복 추가는 하지 않는다. 불명·누락·상충하는 결과와 실패한 개발 시도도 보존한다. [원래 측정·판정 규약](gazebo-comparison.md)

같은 창고를 반복 사용하므로 이 확인 시험은 새 건물이나 실물 로봇 배포에 대한 근거를 제공하지 않는다. 이전 독립 시험의 결론을 교체하거나 주 평가의 시행을 합산하지 않는다.

## 실행

개발 보고서와 운용 소스를 커밋한 후 저장소 루트에서 실행한다. 두 단계 모두 동일한 소스 커밋을 사용한다. 원본 실행 디렉터리는 `.cowork/m6/confirmation/{primary,reference}`다. 각 단계의 `plan.json`은 사전 등록·모델·개발 게이트·환경의 식별값과 실제 순서를, `results.json`은 슬롯별 원본 해시와 결과를, `assessment.json`은 종합 판정을 담는다.

```sh
export M6_DEVELOPMENT_GATE=experiments/m6/confirmation-development.json
bash scripts/m5/run_local.sh m6-confirm-primary
bash scripts/m5/run_local.sh m6-confirm-reference
```

두 단계의 `assessment.json` 생성 후 두 세션의 `output/trials` 디렉터리를 지정해 최종 자료를 만든다. 검증기는 획득 시 사용한 Humble/Fortress 이미지에서 ROS 환경을 로드한 뒤 실행한다. `--out`에 새 디렉터리를 지정한다.

```sh
source /opt/ros/humble/setup.bash
python3 scripts/m6/publish_confirmation.py \
  --study .cowork/m6/confirmation \
  --primary-environment "$PRIMARY_SESSION/output/trials" \
  --reference-environment "$REFERENCE_SESSION/output/trials" \
  --out experiments/m6/confirmation-results
```

검증기는 실제 ROS 목표 메시지와 기록기 이벤트를 대조하고, 원본 bag에서 물리 오차와 센서 범위를 다시 측정한다. 슬롯별 원시 해시 및 재채점 값을 확인해 두 단계의 최종 판정을 재계산한다. 불명 시행과 발행 전 재시도에는 사용 가능한 원본 파일 해시와 오류를 첨부한다. 출력에는 원래 `plan.json`, `results.json`, `assessment.json`과 별도 검산 보고서가 들어간다. [검증·발행 코드](../../scripts/m6/publish_confirmation.py)

### 같은 후보의 M5 운용 회귀

8개 개발 임무를 통과한 후보의 동일한 가중치와 운용 코드에서 단일 로봇 5개 조건, 두 로봇 독립 운용, fleet 대기·재개를 별도로 확인한다. M5 후보 풀의 seed 7을 지정해 한 세션에서 실행한다.

```sh
export M5_FOLLOWUP_NAVIGATION=true M5_SEED=7
export M5_CANDIDATE_SET=experiments/m5/candidates/return-bc-passing-v2.json
export M5_RUNS="$PWD/experiments/m6/models/return-bc-passing-v2"
bash scripts/m5/run_local.sh all
python3 scripts/m6/summarize_confirmation_operations.py "$M5_SESSION/output" \
  --gate experiments/m6/confirmation-development.json \
  --out experiments/m6/confirmation-operations.json
```

발행기는 보정과 입력 번들, 기존 개발 명세의 도착·고장·차단 판정, 주행 중 각 로봇의 제어 모드를 원본 로그로 대조한다. 단일 로봇에서는 정책과 중재기의 실측 설정을 확인한다. 두 로봇에서는 각 네임스페이스의 정책 상태와 실제 명령 발행자, 접촉 기록, 운용 단계 기록을 확인한다. [M5 회귀 결과 검증 코드](../../scripts/m6/summarize_confirmation_operations.py)
