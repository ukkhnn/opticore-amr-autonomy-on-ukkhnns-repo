# M6 모델 선정 규약

M5 개발 주행을 통과한 학습 설정에서 배포 후보 한 개를 고른다. 이 규약은 선정 결과를 열기 전에 정했다. 같은 설정과 예산으로 학습한 seed 7·19·31·43·55의 최종 모델 다섯 개를 비교한다. 2단계 학습의 첫 체크포인트는 이동 장애물 시연을 추가하기 전의 부모 모델이므로 학습 계보에 보존한다. 단계별 학습 목적이 달라 마지막 단계가 끝난 모델만 순위에 넣는다. 마지막 단계 내의 중간 체크포인트가 없으므로 학습 시점별 best와 final의 차이는 추정할 수 없다. [선정 설정](../../experiments/m6/selection-protocol.json)

## 평가 조건

- M2에서 지정한 selection 창고 임무 네 종을 사용한다. 각 모델에 같은 센서 seed 두 개와 명목·실측 민감도 프로파일 두 개를 적용한다. 모델당 16회, 전체 80회이며 서로 다른 창고 임무는 4종이다. 임무 시간은 120초, 제어 주기는 0.05초다. 보호 기능, 선속도 0.45m/s·각속도 0.60rad/s 제한, 도착 반경 0.10m를 쓴다. 경량 환경의 충돌·도착은 시뮬레이터 기하와 실제 위치로 측정한다. [M2 임무 규약](../m2/missions.md)
- 동적 세 임무를 동등하게 취급해 무충돌 완료가 많은 모델을 우선한다. 동률이면 전체 접촉이 적은 모델, 정적 무충돌 완료가 많은 모델, 정적 시간 초과가 적은 모델 순으로 비교한다. 그래도 같으면 다섯 모델이 모두 성공한 동일 조건에서 총 소요시간이 짧은 모델을 고른다. 공통 성공 조건이 없거나 시간도 같으면 작은 학습 seed를 쓴다. 어느 시행이든 계측이 무효이면 순위를 확정하지 않는다.
- 다섯 모델 모두의 원자료와 순위를 보존한다. 선정 환경은 하나의 지도와 단일 목표 임무를 사용하며 ROS의 재계획·위치 추정·fleet 동작은 측정하지 않는다. 우선순위가 높은 모델에도 해당 가중치로 수행한 M5 운용 증거가 필요하다. 두 추가 seed 또는 새 체크포인트를 선정하면 독립 시험 전에 같은 M5 운용 조건을 확인한다.

## 실행

먼저 M5 재검증 보고서에서 17개 조건이 모두 유효하고 통과한 소스 커밋을 확인한다. 각 단계의 `{7,19,31,43,55}` 디렉터리에 `bundle/`, `final.zip`, `training.json`이 있어야 한다. 아래 첫 명령은 M5 보고서와 원본 후보 세 개를 대조하고, 다섯 seed 각각에서 부모와 자식의 실행 파일·번들·학습 기록 및 소스 해시를 검증한다. 학습 환경과 동일한 Python을 활성화하고 저장소 루트에서 실행한다.

```sh
export PYTHONPATH=packages/amr_lite
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
RUNS=experiments/m6/models/return-bc-passing-v2
PARENT_RUNS=experiments/m6/models/return-bc-v1
PARENT_SET=experiments/m5/candidates/return-bc-v1.json
python scripts/m6/select_candidate.py --runs "$RUNS" --m5-report "$M5_REPORT" \
  --m5-revision "$M5_REVISION" --parent-stage "$PARENT_SET" "$PARENT_RUNS" --freeze "$POOL"
python scripts/m6/select_candidate.py --runs "$RUNS" --m5-report "$M5_REPORT" \
  --m5-revision "$M5_REVISION" --parent-stage "$PARENT_SET" "$PARENT_RUNS" \
  --pool "$POOL" --out "$SELECTION_REPORT"
```

첫 명령으로 만든 풀을 보존한 뒤 두 번째 명령을 실행한다. 풀과 선정 보고서를 같은 디렉터리에 커밋한다. 이어서 `SELECTION_REPORT`에 저장소 기준 상대 경로를 지정하고, 선정된 단일 모델로 M5 일곱 조건(기본·장애물·연속 목적지·장애 주입·운송·로봇 두 대·fleet)을 새 Gazebo 세션에서 확인한다. 실행 경로의 `output`을 `SESSION_OUTPUT`으로 사용한다.

```sh
M6_SELECTION_REPORT="$SELECTION_REPORT" M5_RUNS="$PWD/$RUNS" bash scripts/m5/run_local.sh selected
python scripts/m6/summarize_selected.py "$SESSION_OUTPUT" --out "$OPERATIONS_REPORT"
```

이 실행은 고정된 M5 개발 17조건과 독립적으로 기록한다. B1 대비 동적 완료율 +5%p, 접촉과 정적 회귀 허용폭 0%p에 대한 채택 판단은 모델과 지원 계층을 동결한 뒤 별도 Gazebo 비교·독립 시험 결과로 내린다. [채택 지표와 Gazebo 예산](../m2/evaluation.md)

## 11월 30일 선정 결과

M5의 17개 통과 시행과 모델 10개(시드별 부모·최종)를 검산해 최종 체크포인트 5개를 동결했다. 10:57:22–10:58:26 KST에 정적·횡단·정면 접근·일시 차단의 4개 선정 임무에서 각 후보를 16회씩 비교했다. [동결한 모델·학습 계보·규약](../../experiments/m6/return-selection-pool.json) · [80회 시행과 순위](../../experiments/m6/return-selection.json)

| 순위 | 학습 seed | 정적 완료 / 4 | 동적 완료 / 12 | 접촉 / 16 | 시간 초과 / 16 |
|---:|---:|---:|---:|---:|---:|
| 1 | 7 | 4 | 8 | 4 | 0 |
| 2 | 43 | 4 | 6 | 4 | 2 |
| 3 | 31 | 4 | 4 | 4 | 4 |
| 4 | 55 | 4 | 4 | 4 | 4 |
| 5 | 19 | 4 | 4 | 4 | 4 |

seed 7의 최종 체크포인트를 M6 독립 비교 대상으로 선정했다. 이 모델은 정적·횡단·일시 차단을 각 4/4 완료했다. 다섯 모델 모두 선정용 정면 접근에서 센서 난수·동역학 조합 4개 전부 접촉했다. 개발용 정면 접근의 12/12 무접촉 완료가 새로운 경로로 일반화되지 않았다. 선정 결과만으로 실배포를 승인할 근거는 부족하다. [선정 번들](../../experiments/m6/models/return-bc-passing-v2/7/bundle/bundle.json)

정면 접근의 기록 20개를 그대로 재생해 접촉 시점과 대상을 확인했다. 20회 모두 이동 장애물과 접촉했고 그중 19회는 이미 완전히 정지한 로봇에 장애물이 접근했다. 접촉 시 로봇과 장애물 중심의 횡방향 거리는 최대 8.0cm였다. 개발용 정면 접근을 통과했던 seed 7의 대응 주행에서는 가장 가까운 시점에도 장애물과 0.51m의 실제 여유가 있었다. 두 임무는 진행 방향과 주변 형상, 속도 조건이 함께 달라 어느 차이가 회피 부족을 일으켰는지는 분리되지 않았다. [접촉 시점 재생과 계측](../../experiments/m6/selection-headon-replay.json)
