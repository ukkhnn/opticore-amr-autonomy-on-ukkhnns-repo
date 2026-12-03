# M6 세 번째 독립 Gazebo 시험 사전등록

닫힌 연구 `b4a6d2430ebbe14b265df659b1be138494385c59`에서 가중치를 선정한 seed 7의 운용 구성을 같은 창고의 새 네 경로에서 평가한다. 첫 80쌍과 후속 192쌍의 판정은 각각 근거 부족이었다. 이번 연구는 독립적으로 판정한다. 개발자는 이전 연구의 목적지와 측정값을 개발에 사용할 수 있다. 새 네 경로와 목표 좌표는 개발·모델 선정·튜닝에 사용하지 않는다. 공개 사전등록 파일로 시험을 재현할 수 있으므로 개발자와 시험 운영자가 결과 개봉 전까지 이 구분을 지킨다. 일반화 범위는 같은 지도, 이 네 고정 경로와 장애물 시간표다. [192쌍 종료 보고서](../../experiments/m6/confirmation-results/README.md)

## 경로와 시행 순서

이전 연구 종료 커밋의 전체 해시로 좌표와 장애물 시각을 추출한다. 생성기는 성능 결과를 입력받지 않는다. 정적·횡단·정면은 길이 46–49m인 수평 선분, 일시 차단은 선반 사이의 약 14–17m 수직 선분이다. 0.25m 격자에서 시작·도착과 통로를 뽑고, 로봇 반폭 0.45m와 장애물 이동 사각형이 지도상 확인된 자유 공간인지 확인한다. 기존 train·selection·test·확인 시험의 수평·수직 중심선에서 같은 방향으로 1.25m 이상 떨어진 선분으로 한정한다. 두 기존 명세의 모든 목적지·출발점, M3/M5의 단거리 목적지, 이미 채택한 새 경로의 양 끝에서 각각 1m 이상 떨어져야 한다. 이 규칙은 방향을 바꾼 중복도 제외한다. 횡단 시각은 기준 0.45m/s의 예상 교차 시점, 정면 접근 속도와 차단 해제 시각은 이전과 같은 명목 난이도로 정했다. 각 가족에서 처음 적격한 한 경로를 선택하고, 고정 Gazebo 월드의 충돌 물체 52개에 로봇·장애물의 이동 사각형이 닿지 않음을 별도 검증했다. [생성기](../../experiments/m6/replication/generate_missions.py) · [고정 명세](../../experiments/m6/replication/missions.json)

주 비교는 정적 **112쌍**, 횡단·정면·차단 각 **48쌍**, 총 **256쌍·512회**다. 같은 반복 번호의 B1과 후보가 연속해서 주행하고, 임무마다 정확히 절반의 짝에서 각 구성이 먼저 주행한다. 전체 짝의 순서와 짝 내 선후를 고정 시드와 목적별 SHA-256으로 미리 순열화했다. B0는 별도 단계에서 네 임무 각 20회, 총 80회의 고정 순열로 주행한다. 두 순서의 SHA-256을 규약에 수록했다. [순서 생성](../../experiments/m6/replication/schedule.py) · [규약](../../experiments/m6/replication/protocol.json)

## 표본 수와 예산

이전 정적 시간 초과는 후보 0/48, B1 7/48이었다. 원래 신뢰구간은 차이가 유리해도 95% 상한이 +3.45%p여서 0%p 기준을 입증하지 못했다. 설계 계산은 후보만 시간 초과할 확률 0, B1만 시간 초과할 확률 7/48, 모든 짝이 유효하며 반복 간 독립이라는 가정을 사용했다. 정적 112쌍에서는 B1만 시간 초과한 짝이 최소 10개여야 판정 상한이 0%p 이하다. 48쌍에서 이 단일 기준의 통과 확률은 15.29%, 96쌍에서는 90.85%, 104쌍에서는 94.91%, 112쌍에서는 97.29%다. 8쌍 단위에서 95%를 처음 넘는 크기를 채택했다. 새로운 정적 경로에서의 시간 초과 빈도와 전체 채택 확률은 미지수다. 예컨대 두 구성의 실제 시간 초과율이 모두 0에 가깝다면 차이에 대한 이 기준을 입증하기 어렵다. [표본 수 근거 계산](../../experiments/m6/replication/power.py)

이전 실행은 한 워커로 주 비교 약 11.7시간, B0 약 2.4시간이 걸렸다. 추가 정적 128회를 포함한 예상 소요 시간은 15.5시간과 2.4시간, 원자료는 합계 약 29GiB다. 워커 1개, 최초 빌드부터 주 비교 20시간, B0 3.5시간으로 고정한다. 모든 시행의 원자료를 보존할 공간으로 35GiB를 계획한다. 중간 성적에 따른 연장·조기종료·경로 교체·반복 추가는 허용하지 않는다. 같은 스케줄·환경·커밋에서 중단 후 같은 예산 안에 재개할 수 있다. 목표가 발행되기 전 실패에만 동일 슬롯 1회 재시도를 허용한다. 발행 뒤의 불명 결과와 미실행 슬롯은 그대로 집계한다.

## 자격과 판정

후보는 고정 seed 7 가중치와 `command:=operational followup_navigation:=true`를 사용한다. 모델·실행 코드·이미지·업스트림이 일치하는 커밋의 8개 학습·선정 물리 임무와 따로 기록한 M5 운용 7조건 통과를 확인한 후 개봉한다. B1·B0와 후보는 동일 위치추정·지도·물리 센서·종료 뒤 위치 표본 보존 방식을 쓴다. 종료 시각은 원래 기록기의 종료 시각이다. 120초 내 무접촉 도착 및 Gazebo 실제 위치 오차 0.25m를 성공으로 센다. 0.40m는 보조 분석이다. 정적은 112쌍 전체, 동적은 각 임무의 48쌍 전체를 쓰고, 동적 완료율은 세 임무를 각각 1/3로, 전체 접촉은 네 임무를 각각 1/4로 집계한다. 짝별 부트스트랩과 다중 비교를 보정한 유한 표본 이항 구간의 외피를 원래 95% 구간으로 쓴다. [원래 짝 통계](../../experiments/m6/comparison_scores.py) · [불균등 표본 집계](../../experiments/m6/replication/scores.py)

512개 결과 모두 유효하며, 동적 완료율 차이 ≥+5%p와 95% 하한 >0, 전체 접촉률 차이의 상한 ≤0, 정적 완료율 차이의 하한 ≥0, 정적 시간 초과율 차이의 상한 ≤0을 모두 만족해야 채택한다. 명백한 미달과 근거 부족의 구분도 기존 판정식을 따른다. B0는 별도 기술 통계다. 두 단계 종료 후 목표 수신과 사건 로그, 원본 bag, 소스·로그 해시 및 종료 판정을 검산하고 세 가지 결론 중 하나를 발행한다. 여러 연구에서 성공할 때까지 시험을 거듭하면 그 전체 과정의 오류율은 각 연구의 명목 95% 구간으로 통제되지 않는다. 이전 두 번의 판정과 이번 결론을 나란히 보존한다.

## 로컬 실행과 결과 검산

동일 후보의 8개 개발 임무를 통과하면 그 원본을 `experiments/m6/replication-development.json`에 커밋한다. 같은 운용 코드·가중치에서 M5의 seed 7 `all` 세션이 끝난 뒤 아래처럼 결과를 검산하고 `experiments/m6/replication-operations.json`을 커밋한다. 새 실행기는 닫힌 연구의 공개 증거와 소스 해시를 현재 이력의 `b4a6d24`에서 검증한다. 보존된 이전 Git 태그를 컨테이너에 가져올 필요가 없다.

```sh
python3 scripts/m6/summarize_confirmation_operations.py --replication "$M5_SESSION/output" \
  --gate experiments/m6/replication-development.json --out experiments/m6/replication-operations.json
export M6_DEVELOPMENT_GATE=experiments/m6/replication-development.json
export M6_OPERATIONS_REPORT=experiments/m6/replication-operations.json
bash scripts/m5/run_local.sh m6-replication-primary
bash scripts/m5/run_local.sh m6-replication-reference
```

기본 원본 경로는 `.cowork/m6/replication`이다. `M6_REPLICATION_DIR`로 지정한 다른 로컬 경로를 쓰는 경우 두 단계에서 같은 값을 사용한다. 두 단계는 같은 고정 Git 체크아웃과 고정 Humble/Fortress 이미지로 실행한다. 원래 시간 예산은 중단 후에도 경과한다. 도착 성적에 관계없이 각 단계의 `assessment.json`이 생성되면, 획득에 쓴 Git 체크아웃에서 ROS 환경을 로드하고 원본 전체를 검산한다.

```sh
source /opt/ros/humble/setup.bash
python3 scripts/m6/publish_confirmation.py --replication \
  --study "${M6_REPLICATION_DIR:-.cowork/m6/replication}" \
  --primary-environment "$PRIMARY_SESSION/output/trials" \
  --reference-environment "$REFERENCE_SESSION/output/trials" \
  --out experiments/m6/replication-results
```
