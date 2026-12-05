# M6 다섯 번째 독립 Gazebo 시험 사전등록

네 번째 연구에서 목표 발행 전에 같은 슬롯의 두 시작 시도 모두 지게차와 차체 접촉을 기록했다. 두 bag에서 실제 시뮬레이터가 접촉으로 판독한 표본은 각각 3,183/3,183개와 3,181/3,181개다. 네 번째 경로 8개 중 1개에서 실제 차체가 정적 지게차와 겹친다. 기존 생성기가 월드의 직접 선언된 저고도 충돌체 52개만 검사하고 외부 모델의 13개를 빠뜨린 것이 원인이다. 네 번째 연구는 기술 중단으로 따로 기록한다. 다섯 번째 경로 선정·검정에 네 번째 비교 점수나 부분 주행 자료를 사용하지 않는다.

## 표본과 물리 적격성

동일 창고에서 새 8경로를 뽑는다. 모델은 seed 7, 운용 코드는 `689d234`이며 동일 소스의 공개 개발 8/8, M5 운용 7/7 및 별도 정면 개발 검증을 고정한다. 이번에는 가중치, 정책·맵·속도, 제어/위치추정 설정과 120초·0.25m 주 판정을 그대로 사용한다. 등록일 현재 커밋 `fe48bc5a65b120fa944584966024ec73813ca70f`와 새 도메인 문자열에서 추출 시드와 일정 시드를 정했다. 기존 학습·선정·개발 및 이전 네 시험의 모든 경로를 제외한다. 양 끝점 간 거리 1m, 정·역방향 투영 거리 0.95m 및 짧은 선분의 65% 중복 제한, 4개 임무 종류·길이·actor 궤적 생성 규칙을 계승한다. 신규 경로끼리도 같은 조건을 적용한다. 최초 적격 경로만 순서대로 보존한다.

고정 원본 키트의 월드, 포함 모델 설정과 SDF, 로봇 URDF의 SHA256을 확인한다. 지면은 실제 수직 지지 평면 1개다. 저고도 고정 충돌체 65개에는 사람 6명의 충돌체 12개와 지게차 1개가 포함된다. 회전·상위 위치를 누적해 물체의 외접 상자를 계산한다. 시작·목표를 포함한 로봇 전체 선분에 각 축 반경 0.45m·높이 1.5m의 보수적 외피, actor의 모든 매듭 사이에는 실물 상자 반폭과 높이를 적용한다. 래스터 경계, 자유공간, 로봇 시작과 actor 초기 배치도 검사한다. 지면과의 정상 바퀴 지지를 관측하고 실제 초기 접촉은 native 사전검사에서 재확인한다. [생성기](../../experiments/m6/worldchecked/geometry.py) · [물리 월드 해석기](../../experiments/m6/worldchecked/world.py)

새 8개 경로의 원본과 일정을 먼저 고정한다. 그 뒤 같은 소스·이미지·월드로 경로별 시작 위치를 1회만 물리 검증한다. 모든 관측에서 실제 시작 위치, 신선한 무접촉, 라이다·TF·목표 발행 0건 및 교정 기록을 원자료로 검산한다. 목표·actor 제어·도착·비교 점수는 이 사전검사에서 생성하지 않는다. 8개 모두 통과한 원본 해시를 주 비교와 참조에 연결한다. 사전검사 미달 시 해당 설계를 기술 중단하고 원본을 보존한다. 실패 경로를 고르거나 같은 등록에서 재추첨하지 않는다.

정적 232쌍·횡단 96쌍·정면 96쌍·일시 차단 96쌍, 총 520쌍(주행 1,040회)이다. 각 쌍은 가족 내 두 경로 중 하나를 독립 추출하고 같은 경로에서 B1/후보 순서를 균형 배정한다. B0는 가족별 20회, 총 80회 별도 참조다. 추정치는 고정된 이 창고의 여덟 경로 혼합에 한정한다. 원래 네 지표·신뢰구간·통계/운용 승격 규칙·0.40m 보조 반경을 계승한다. 정적 시간초과가 양쪽 모두 0일 때 상한이 +1.87%p여서 근거 부족일 수 있다. 이전에 등록된 예시 분포에서 동적 완료·접촉·정적 시간 초과 검정력은 각 지표별 값이며, 전체 채택 확률과 다르다. 개발에 쓰거나 여러 연구의 자료를 합산하지 않는다. [이전 규약 및 검정력](multiroute-protocol.md) · [새 규약](../../experiments/m6/worldchecked/protocol.json)

기본 운용 승격은 전체 1,040개 주 비교가 유효하고 동적 완료율 차이 ≥+5%p 및 95% 하한 >0, 전체 접촉률 차이 상한 ≤0, 정적 완료율 차이 하한 ≥0, 정적 시간초과율 차이 상한 ≤0을 모두 충족해야 한다. 원자료 무결성에 더하여 후보는 두 정면 경로 각각에서 이동 중 장애물 측면 통과와 120초 내 무접촉 도착을 같은 시행에서 한 번 이상 달성해야 한다. 두 경로의 후보 전체에서 정지피격 0회, 기하 계측 불명 0회여야 한다. 경로별 실제 목표 오차와 측면 통과 및 도착을 구분하고, 원래 통계 판정과 실제 승격 판단을 모두 발행한다.

## 실행과 종료

예상 원자료 약 27GiB에 빌드·검산 여유를 더한다. 한 번에 한 로컬 물리 워커로 사전검사, 주 비교(최초 빌드부터 40시간 이내), 별도 참조(3.5시간 이내)를 순서대로 수행한다. 모델과 규약을 동결한 같은 획득 SHA에서 최초 일정·원본·기한을 유지해 재개한다. 주 비교 및 참조에서는 목표 전 실패만 같은 슬롯에서 한 번 재시도한다. 모든 시도, 미실행, 불명과 양쪽 분모를 보존한다. 결과에 따른 조기 종료, 추가 표본, 유리한 경로로의 대체를 허용하지 않는다. 안전·공간·물리 적격성 등 실행 불능으로 중단하면 이유, 시도·잔여 수, 등록과의 차이를 기록하고 승격을 보류한다.

```sh
python3 experiments/m6/worldchecked/geometry.py --kit .cowork/m5/input/kit.tgz
export M6_DEVELOPMENT_GATE=experiments/m6/multiroute-development.json
export M6_OPERATIONS_REPORT=experiments/m6/multiroute-operations.json
export M6_WORLDCHECKED_DIR="$PWD/.cowork/m6/worldchecked"
bash scripts/m5/run_local.sh m6-worldchecked-preflight
bash scripts/m5/run_local.sh m6-worldchecked-primary
bash scripts/m5/run_local.sh m6-worldchecked-reference
```

두 비교 단계가 마감된 뒤 아래 절차로 정면 궤적을 원자료에서 계산하고, 고정된 획득 환경의 ROS 네이티브 판독기로 전수 교차검산한다.

```sh
for phase in primary reference; do
  python3 scripts/m6/verify_headon_passage.py --index "$M6_WORLDCHECKED_DIR/$phase/results.json" \
    --manifest experiments/m6/worldchecked/missions.json --out "$PASSAGE_DIR/$phase.json"
done
python3 scripts/m6/publish_confirmation.py --worldchecked --study "$M6_WORLDCHECKED_DIR" \
  --primary-environment "$PRIMARY_SESSION/output/trials" --reference-environment "$REFERENCE_SESSION/output/trials" \
  --primary-passage "$PASSAGE_DIR/primary.json" --reference-passage "$PASSAGE_DIR/reference.json" \
  --out experiments/m6/worldchecked-results
```
