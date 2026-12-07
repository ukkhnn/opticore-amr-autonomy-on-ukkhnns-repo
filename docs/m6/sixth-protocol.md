# M6 여섯 번째 독립 Gazebo 평가 사전등록

다섯 번째 평가는 520쌍 모두 유효했고, 전체 접촉률 차이의 판정용 95% 상한이 +1.08%p여서 B1을 유지했다. 여섯 번째는 종료된 정면 경로를 개발에 재사용한 뒤, 같은 창고의 새 8경로에서 후보를 독립 비교한다. 이전 결과를 새 분모에 더하지 않는다. [이전 판정](../../experiments/m6/worldchecked-results/README.md) · [여섯 번째 규약](../../experiments/m6/sixth/protocol.json)

## 후보와 개봉 조건

후보는 `ee91d19a8eaf4a87e26ae4fba95b3e3bf0279dfb`의 제어 코드와 기존 seed 7 가중치다. 동결된 후보로 다음 네 개의 실제 개발 보고서를 확보하고 동일 소스·가중치 및 물리 환경을 확인한 뒤에만 독립 시작 위치를 관측한다. 새 경로·시작 관측·일정·결과를 후보 조정에 사용하지 않는다.

- 기존 개발 8개 모두 성공, M5 운용 7개 조건 모두 통과.
- 종료된 5차 정면 2와 기존 동향 개발 경로 각 3회에서 전체 계측, 접촉 0회, 경로별 움직이는 대상 측면 통과와 정시 무접촉 도착을 같은 시행에서 한 번 이상 달성.
- 이전 공개 정면 경로와 동향·서향 개발 경로의 기존 9회에서 정지 중 접촉과 기하 계측 불명 0회. 동향·서향 경로 각각에 동일 시행의 움직이는 대상 측면 통과 및 정시 무접촉 도착이 한 번 이상 필요하다.

새 후보의 네 보고서를 별도로 유지한다. 게이트 미달이면 이 등록의 독립 목표를 발행하지 않는다. 후보를 바꾸거나 경로를 재추첨하지 않는다.

## 경로와 표본

공개된 5차 판정 커밋 `98b85a6cfbdc132067aff6a6f72bf26fa129cf0f` 및 고정 도메인 `m6-independent-sixth-v1`에서 경로와 순서를 결정했다. 기존 세계 검증기를 사용하며 새 도메인과 공개 시드를 경로 추출에 넣는다. 별도 SHA-256 도메인으로 정한 일정 시드에 종전 균형 배정기를 적용한다. 고정된 후보 생성 순서에서 최초 물리 적격 경로를 보존한다. 지도·로봇·물체·실제 SDF 전체 월드, 52개 직접 저고도 충돌체와 외부 모델의 13개, 별도 지면 평면을 확인한다. 로봇의 시작부터 목표까지 0.45m 외피 및 1.5m 높이, actor 매듭 사이의 실제 상자와 시작 시 차체 간섭을 검사한다. 종료된 1~5차, 학습·선정·개발 및 M5 단일·pair·fleet의 경로와 양방향 중복 또는 기존 끝점 근접을 제외한다. 이전처럼 각 끝점에서 1m 이상, 길이의 65% 이상 겹치는 선분에 횡거리 0.95m 제한을 적용한다. 현재 후보용 6회·9회 공개 회귀의 지오메트리도 제외 목록에 있다. [생성기](../../experiments/m6/sixth/geometry.py)

정적 232쌍, 횡단·정면·일시 차단 각 96쌍으로 총 520쌍, 1,040회다. B0 참조는 가족별 20회로 총 80회다. 가족별 독립 경로 두 개에서 쌍마다 경로를 추출하고 쌍 내부에 B1과 후보를 배정한다. 표본 및 네 기준용 신뢰구간, 임무군 균등가중, 보조 도착 반경 0.40m와 판정용 0.25m, 물리 시간 제한 120초를 유지한다. 정적 양측 시간초과가 모두 0이면 232쌍에서도 상한이 +1.87%p여서 근거 부족일 수 있다. 통계적 적용 범위는 이 창고의 고정 경로 혼합이다. [검정력 계산](../../experiments/m6/multiroute/power.py)

## 수집과 판정

새 원본 디렉터리에 한 로컬 물리 워커만 둔다. 사전등록과 개발 게이트 이후 독립 8개 시작점에서 목표 발행 0건, 실제 위치·맵 변환·라이다·접촉 센서·교정 원본을 1회씩 측정한다. 모두 통과한 동일 원본의 해시가 주 비교와 B0에 연결되어야 한다. 실패하면 기술 중단 기록을 보존한다. 최초 빌드로부터 주 비교 40시간, 이후 참조 3.5시간이다. 일정을 고정하고 같은 소스·슬롯·기한으로 재개한다. 목표 전 실패만 동일 슬롯에서 한 번 재시도한다. 목표 발행 후 미측정·미실행을 포함한 모든 슬롯을 남긴다. 성과에 따라 일찍 중단하거나 표본을 늘리지 않는다.

520쌍 전수 유효, 동적 완료율 후보−B1 ≥+5%p 및 95% 하한 >0, 전체 접촉률 차이 상한 ≤0, 정적 완료율 차이 하한 ≥0, 정적 시간초과율 차이 상한 ≤0을 동시에 요구한다. 정면 각 경로에서 후보의 물리 측면 통과와 120초 내 무접촉 도착을 함께 한 시행이 하나 이상이고, 두 경로 후보 전체에서 정지피격과 계측 불명이 0회여야 기본 운용 승격을 허용한다. 일관된 증거를 확보하지 못한 경우 B1을 유지한다. 통계 판정과 실제 통과·정시 도착을 별도로 발표한다. 여러 연구 전체의 오류율을 단일 연구의 95% 신뢰수준으로 해석하지 않는다.

원본 ROS bag의 바이트, 이름, 실제 목표·시각·센서·actor 증거, 판정 알고리즘을 보존한다. 새 연구에서 이미 채점되어 닫힌 후보 재생 기록만 정확한 원본 크기, SHA-256 및 보관물 SHA-256을 확인하는 무손실 zstd로 저장할 수 있다. 재개·발행 시 본래 바이트와 길이를 다시 검증한다. 부분 보관물이나 실패한 검증으로 원본을 대체하지 않는다. 5차 자료는 계속 기존 저장 형식을 사용한다.

저장 형식 `amr-sixth-replay-v1`의 코덱 소스와 SHA-256을 독립 개봉 전에 고정했다. 기존과 똑같은 JSON 바이트를 복원할 수 있는 경로 좌표 행에만 축별 이진 차분을 적용하며, 그 밖의 바이트는 원문으로 압축한다. 원본과 복원본의 전체 바이트 수·SHA-256, 보관물 전체 바이트 수·SHA-256을 별도로 확인한다. ROS bag은 기존 형식으로 유지한다. [저장 규약](../../experiments/m6/sixth/storage.json) · [저장 및 복원 명령](sixth-replay-storage.md)

## 실행과 재검산

등록 후보의 8회·7조건·6회·9회 보고서를 각각 `experiments/m6/sixth-development.json`, `sixth-operations.json`, `sixth-stationary-contact.json`, `sixth-passage.json`으로 같은 디렉터리에 커밋한다. 네 보고서와 두 단계 검증 코드가 포함된 동일 획득 버전을 고정한다. 아래 명령은 같은 로컬 워커에서 순차 실행한다. 독립 목표 발행 전에 별도 자격을 다시 검증한다.

```sh
export M6_DEVELOPMENT_GATE=experiments/m6/sixth-development.json
export M6_OPERATIONS_REPORT=experiments/m6/sixth-operations.json
export M6_SIXTH_DIR="$PWD/.cowork/m6/sixth"
bash scripts/m5/run_local.sh m6-sixth-preflight
bash scripts/m5/run_local.sh m6-sixth-primary
bash scripts/m5/run_local.sh m6-sixth-reference
```

두 단계 마감 후 정면 실측과 네이티브 원본 재채점을 수행한다. `PASSAGE_DIR`은 검산 결과 두 파일을 쓸 별도 경로다. `PRIMARY_SESSION`과 `REFERENCE_SESSION`은 각 획득 세션의 경로다. 최종 출판은 원본을 읽기 전용으로 마운트한 고정 ROS 이미지에서 수행한다.

```sh
for phase in primary reference; do
  python3 scripts/m6/verify_headon_passage.py --index "$M6_SIXTH_DIR/$phase/results.json" \
    --manifest experiments/m6/sixth/missions.json --out "$PASSAGE_DIR/$phase.json"
done
python3 scripts/m6/publish_confirmation.py --sixth --study "$M6_SIXTH_DIR" \
  --primary-environment "$PRIMARY_SESSION/output/trials" --reference-environment "$REFERENCE_SESSION/output/trials" \
  --primary-passage "$PASSAGE_DIR/primary.json" --reference-passage "$PASSAGE_DIR/reference.json" \
  --out experiments/m6/sixth-results
```
