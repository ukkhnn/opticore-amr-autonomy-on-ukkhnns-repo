# OptiCore AMR Autonomy

창고 자율이동로봇(AMR)의 기존 주행기를 학습형 제어기로 교체할 수 있는지 검증한 저장소다. `opticore-amr`의 지도·위치추정·A* 전역 계획기를 유지하고, 경량 2D 환경(AMR-Lite)에서 학습한 정책을 ROS 2 Humble·Gazebo Fortress의 로봇에 연결했다. 초기에는 PPO를 실험했고, 창고 독립 평가에는 왕복 운송과 이동 장애물 회피를 교사 시연으로 학습한 모델을 사용했다.

**종료 판단(2026-12-07): 기본 운용은 기존 B1을 유지한다.** B1은 기존 규칙 기반 주행기(DWA)의 명령을 중재기가 로봇에 전달하는 구성이다. 마지막으로 완료된 **5차 독립 시험**에서 후보는 520회 중 412회 무접촉 도착했고 동적 완료율이 B1보다 64.58%p 높았다. 그러나 전체 접촉률이 늘지 않는다는 기준은 입증하지 못했고, 정면 접근 중 정지한 로봇에 이동 장애물이 16회 부딪혔다. **6·7차 후보도 개발 검증에서 정지 피격이 재현돼 독립 시험에 진입하지 못했다.**

## 종료 문서

| 알고 싶은 것 | 읽을 문서 |
|---|---|
| 도착률이 개선됐는데 왜 B1을 유지했나? 1–7차 중 어느 시험이 실제 판정에 쓰였나? | [프로젝트 종료 보고서](docs/closeout/README.md) |
| 작은 Lite 실험이 어떻게 창고 왕복·회피 시험으로 이어졌나? | [Phase 0–M6 개발 경과와 설계 결정](docs/closeout/milestones.md) |
| 센서 관측이 어떤 코드를 거쳐 로봇의 최종 속도가 되나? | [창고 주행 시스템과 계측](docs/closeout/system.md) |
| 모델과 520쌍의 판정을 어떻게 검산하고, 어디부터 원본 bag이 필요한가? | [산출물 검산과 실험 재현](docs/closeout/reproduction.md) |

## 저장소 구조

| 경로 | 내용 |
|---|---|
| [`packages/amr_lite/`](packages/amr_lite/) | Lite 환경·센서·학습, ROS와 공유하는 관측·안전 필터와 NumPy 추론기 |
| [`integrations/ros2/`](integrations/ros2/) | 창고 launch, 로봇별 명령 중재·위치 보정·기록 노드, Fortress 접촉 계측 플러그인 |
| [`experiments/`](experiments/) | 단계별 임무·실행기·결과. [실제 모델 파일](experiments/m6/models/), [5차 독립 시험](experiments/m6/worldchecked-results/README.md), [7차 종료 기록](experiments/m6/seventh/qualification-closure.json) |
| [`scripts/`](scripts/) | M2–M6 학습 배치, Gazebo 기동, 재생·채점·검산 도구 |
| [`docs/`](docs/) | 종료 보고서, 단계별 규약·결과, 초기 설계 기록. [상세 디렉터리 지도](docs/REPOSITORY_STRUCTURE.md) |

## 빠른 시작

모델은 저장소에 포함돼 있다. 루트에서 아래 명령을 실행하면 학습 환경이나 ROS 없이 두 학습 단계 × 다섯 seed의 파일 50개를 확인할 수 있다.

```sh
(cd experiments/m6/models && shasum -a 256 -c SHA256SUMS)
```

다음으로 [선정 모델의 기준 행동과 독립 시험 통계 재현](docs/closeout/reproduction.md)을 실행할 수 있다. Lite를 직접 주행시키려면 [AMR-Lite 설치·smoke](packages/amr_lite/README.md), 창고 시뮬레이터를 빌드하려면 [Humble·Fortress 설치·접촉 보정](docs/m2/baseline-launch.md)을 따른다.

## 실험 기록과 초기 문서

- **Lite 기준선:** [Phase 0 결과](experiments/phase0_amr_lite/RESULTS.md) · [M1 재현성 평가](experiments/m1_reproducibility/RESULTS.md)
- **창고 개발:** [M2 기준선과 계측](docs/m2/README.md) · [M3 단일 로봇 폐루프](docs/m3/README.md) · [M4 혼합 학습](docs/m4/followup.md) · [M5 반복 운송과 고장 복구](docs/m5/README.md)
- **M6 채택 판단:** [모델 선정](docs/m6/selection.md) · [1차](docs/m6/independent-results.md) · [2차](experiments/m6/confirmation-results/README.md) · [3차](experiments/m6/replication-results/README.md) · [4차 기술 중단](experiments/m6/multiroute-technical-stop/receipt.json) · [5차](experiments/m6/worldchecked-results/README.md) · [6·7차 종료 판단](docs/m6/decision.md)

10월 스파이크의 [로드맵](docs/ROADMAP.md), [아키텍처](docs/ARCHITECTURE.md), [학습 playbook](docs/EXPERIMENT_PLAYBOOK.md), [런북](docs/RUNBOOK.md), [후속 제안](docs/NEXT_STEPS.md), [코드 해설](docs/internals/README.md), [인수인계](docs/handover/README.md)는 당시의 설계와 계획을 보존한다. 이후 수행한 Post-M1 마일스톤은 위의 창고 실험 기록을 따른다.

## 개발 흐름

기본 통합 브랜치는 `dev`다. `feature/*`, `fix/*`, `docs/*`를 여기서 분기해 검증 후 병합하며, 별도 `main`은 운영하지 않는다. 새 실험은 새 결과 경로에 기록하고 기존 단계의 근거는 보존한다.
