# 횡단·정면 교행 개선의 개발 검증

지난 192쌍 평가에서 후보의 횡단 도착은 3/48회, 정면 교행 도착은 8/48회였다. 해당 두 경로는 이미 결과가 공개됐으므로 이번 작업에서는 실패 재현과 동작 개선에 쓴다. 원래의 목표와 장애물 시각, 초기 방향, 120초 기한, 실제 목표 반경 0.25m를 유지한다. [지난 시험의 궤적·접촉 분석](../../experiments/m6/confirmation-motion-diagnosis.json)

새 독립 시험을 열기 전에 이전 코드와 수정 후보를 같은 두 경로에서 네 번씩 실행한다. 현재 seed 7과 동일한 로컬 Gazebo 이미지로 각 후보의 도착·접촉·시간 초과·불명 및 실제 목표 오차를 보존한다. 수정 후보의 동작 확인 목표는 각 경로에서 4회 중 3회 이상 실제 도착하고 두 경로의 8회 모두 무접촉인 것이다. 기존 학습·선정 임무 8개와 창고 운용 7조건도 같은 후보에서 다시 확인한다. 개발 시도와 독립 시험은 별도 세션과 보고서에 기록한다.

저장소 루트에서 다음 명령을 실행한다. `motion-pilot`은 경로별 1회, `motion-review`는 경로별 4회를 실행한다. 각 세션의 `output/study/development/report.json`에 판정과 원본 해시가 남는다.

```sh
export M5_IMAGE=sha256:80c1de731d0aa032aec28e2ab6d49a819326ae1a5aec6557f250c356f67f388b
M6_DEV_MODE=motion-review bash scripts/m5/run_local.sh m6-development
```

`M6_DEV_MODE=motion-variants`는 같은 두 공개 통로에서 개발용 변형 세 개를 실행한다. 지게차 통로에서는 출발 위치와 횡단물체 시각을 바꾼다. 정면 통로에서는 좌우 1.50m에서 약 9°로 중심선에 접근하는 물체를 각각 만나게 한다. 목표를 36~37m 거리로 두어, 제한시간 안에 초기 회피와 경로 복귀를 분리해 확인한다. [고정 개발 변형](../../experiments/m6/motion-development-missions.json)
