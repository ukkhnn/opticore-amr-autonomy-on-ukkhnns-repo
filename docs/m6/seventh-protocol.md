# M6 일곱 번째 독립 창고 평가 사전등록

평가 대상은 코드 `480799ef932e337cfea3cf9a0ac4a4a2e44dd3c2`와 기존 seed 7 가중치를 사용하는 후보 한 개다. 공통 창고에서 기존 B1과 짝지어 비교한다. [규약](../../experiments/m6/seventh/protocol.json)

## 이전 표본과 독립성

여섯 번째 후보 `ee91d19`는 공개 개발 9회 중 한 번 정지 상태에서 피격되어 자격 심사에서 종료됐다. 마감 기록에는 독립 출발 관측 0, 목표 발행 0, 주 비교 0쌍과 B0 0회가 남아 있다. 이 연구는 당시에 등록된 8개 경로와 주 비교·참조 일정의 원본 해시를 그대로 인용한다. 두 연구에서 독립 자료를 얻는 것은 이번이 처음이다. 이전 관측을 분석 분모에 포함하지 않는다. [여섯 번째 종료 기록](../../experiments/m6/sixth/qualification-closure.json) · [여섯 번째 규약](../../experiments/m6/sixth/protocol.json)

개발팀은 후보 변경에 종료된 다섯 번째 연구의 공개 결과와 개발 전용 주행만 사용했으며, 여섯 번째에 등록된 경로 좌표·순서·독립 관측을 열람하여 제어를 설계하거나 후보를 고르지 않았다고 확인했다. 파일은 저장소 이력에 있어서 기술적 접근 차단으로 증명할 수 있는 내용은 아니다. 이번 등록은 고정 경로 혼합에서 이 후보의 성능을 검정한다. 여러 연구를 합한 오류율 또는 다른 창고에 대한 효과를 추정하지 않는다.

## 자격, 수집과 판정

1. 동일 후보가 종료된 정면 2·동향 개발 경로 각 3회에서 전수 계측, 접촉 0 및 경로별 무접촉 측면 통과와 정시 도착을 같은 시행에서 1회 이상 달성해야 한다. 별도 기존 개발 9회에서는 정지피격·미계측 0과 기존 동·서 경로별 동일 시행 측면 통과·도착 1회 이상을 요구한다.
2. 같은 후보로 기존 8개 개발 임무를 모두 성공하고 M5 7조건을 모두 통과해야 한다. 네 새 자격 보고서와 후보·모델·측정 환경을 결합하여 검증한다. 하나라도 미달이면 독립 시작 관측 또는 목표 발행 전에 이 후보의 평가를 종료한다.
3. 한 물리 워커에서 새 연구 원자료로 8개 시작점의 무목표 물리 검사를 실시한다. 모두 통과한 동일 시작 검사에 연결하여 B1과 후보의 520쌍(정적 232, 횡단·정면·일시 차단 각 96)을 측정한 뒤 B0 80회를 별도 참조로 측정한다. 목적지 판정 반경 0.25m, 제한 120초, 민감도 반경 0.40m, 주 비교 예산 40시간, 참조 3.5시간이다. 목표 전 실패만 한 번 재시도한다. 측정 실패·미실행을 포함해 모든 슬롯을 남긴다. 결과에 따른 추가 표본·일정 변경·후보 교체는 허용하지 않는다.
4. 520쌍 모두 유효하고 후보의 동적 완료율 차이가 +5%p 이상이며 95% 하한이 0보다 커야 한다. 전체 접촉률 차이 상한 ≤0, 정적 완료율 차이 하한 ≥0, 정적 시간초과율 차이 상한 ≤0도 함께 요구한다. 정면 각 경로에서 움직이는 물체를 측면 통과하고 같은 시행에서 정시 무접촉 도착한 경우가 한 번 이상이며, 모든 후보 정면 시행의 정지피격·기하 계측 불명이 0이어야 기본 운용으로 승격한다. 이 조건을 모두 충족하지 않으면 B1을 유지한다. [판정 및 검정력 근거](sixth-protocol.md)

새 자격 보고서의 파일명은 `seventh-stationary-contact.json`, `seventh-passage.json`, `seventh-development.json`, `seventh-operations.json`이다. 모두 `experiments/m6` 아래에 위치한다. 등록된 6차 무손실 코덱과 같은 표현을 쓰되 7차 전용 경로에 기록하고 원본·복원 데이터의 바이트 수와 SHA-256 및 보관물 SHA-256을 검증한다. 독립 원자료, 무목표 시작 관측, 결과 및 출판 디렉터리를 분리한다. [7차 보관 경로와 코덱 해시](../../experiments/m6/seventh/storage.json)

## 로컬 실행 및 원자료 검산

자격을 충족한 획득 커밋에서 같은 로컬 워커로 아래 세 단계를 순서대로 시작한다. 첫 실행에는 새 원자료 디렉터리를 사용한다. 원래 이름을 유지한 경로 ID와 두 일정은 6차의 미사용 manifest에서 직접 읽는다.

```sh
export M6_DEVELOPMENT_GATE=experiments/m6/seventh-development.json
export M6_OPERATIONS_REPORT=experiments/m6/seventh-operations.json
export M6_SEVENTH_DIR="$PWD/.cowork/m6/seventh"
bash scripts/m5/run_local.sh m6-seventh-preflight
bash scripts/m5/run_local.sh m6-seventh-primary
bash scripts/m5/run_local.sh m6-seventh-reference
```

두 원자료 단계가 모두 종료된 후 원래 manifest로 각 단계의 정면 교행을 측정하고 고정 ROS 환경에서 전체 슬롯을 다시 채점한다. `PASSAGE_DIR`은 별도의 결과 디렉터리다.

```sh
for phase in primary reference; do
  python3 scripts/m6/verify_headon_passage.py --index "$M6_SEVENTH_DIR/$phase/results.json" \
    --manifest experiments/m6/sixth/missions.json --out "$PASSAGE_DIR/$phase.json"
done
python3 scripts/m6/publish_confirmation.py --seventh --study "$M6_SEVENTH_DIR" \
  --primary-environment "$PRIMARY_SESSION/output/trials" --reference-environment "$REFERENCE_SESSION/output/trials" \
  --primary-passage "$PASSAGE_DIR/primary.json" --reference-passage "$PASSAGE_DIR/reference.json" \
  --out experiments/m6/seventh-results
```

이미 채점되어 원본 SHA와 크기가 등록된 7차 후보 기록만 다음 명령으로 보관할 수 있다. ROS bag과 판정 입력은 원래 바이트로 복원해 검산한다.

```sh
python3 experiments/m6/seventh/replay_storage.py pack "$M6_SEVENTH_DIR/primary/results.json" --watch
python3 experiments/m6/seventh/replay_storage.py restore "$TRIAL" "$OUTPUT"
```
