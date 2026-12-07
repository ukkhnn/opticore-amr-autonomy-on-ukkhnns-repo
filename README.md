# OptiCore AMR Autonomy

OptiCore AMR의 경로 계획, 학습 기반 주행, 안전 제어와 향후 ROS2/Gazebo 연결을 위한 자율주행 저장소다.

목표는 `opticore-amr`의 규칙 기반 local planner(`dwa_node`)를, 경량 2D 환경에서 여러
번의 실험으로 학습한 PPO 중심 정책으로 대체하는 것이다. 학습 정책은 결정적 안전
계층 뒤에서 명령을 제안하고, ROS2에서는 기존 DWA를 fallback으로 둔 채 단계적으로
주행 권한을 넘겨받는다. 마일스톤과 gate는 [ROADMAP](docs/ROADMAP.md)를 따른다.

## 저장소 구조

```text
packages/
  amr_lite/                 Lite 환경, 학습(PPO v2·DAgger), sweep·gate, bundle export/runtime
integrations/
  ros2/amr_learned_planner/ opticore-amr용 ROS2 노드: learned planner, cmd arbiter, recorder
experiments/
  phase0_amr_lite/          Phase 0 결정·결과·한계와 선별 산출물
  m1_reproducibility/       M1 재현성 결과·manifest·요약·그래프
docs/
  ROADMAP.md                DWA → 학습형 local planner 마일스톤과 gate
  ARCHITECTURE.md           목표 스택과 관측·행동·bundle·토픽 계약
  EXPERIMENT_PLAYBOOK.md    학습 실험(E1–E6) 절차와 예산
  RUNBOOK.md                단계별 실행·검증·복구 절차
  NEXT_STEPS.md             후속 기술 항목과 팀 결정 질문
  REPOSITORY_STRUCTURE.md   디렉터리와 의존성 원칙
  internals/                서브시스템별 코드 동작 설명(환경, 센서·안전, 학습, 평가·실험, 배포·ROS2)
  handover/                 spike 회고, 검증 현황, 향후 방향과 2주 계획, 팀 온보딩
```

새 기능은 `packages/`에서 개발하고, 완료된 실험의 설정과 결과는 `experiments/<milestone>/`에 분리한다. Phase 0 기록을 새 실험 결과로 덮어쓰지 않는다.

## 빠른 시작

```bash
cd packages/amr_lite
python -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[test]'
pytest -q
```

Smoke 확인:

```bash
cd packages/amr_lite
export PYTHONPATH=. MPLCONFIGDIR=artifacts/.matplotlib
python -m amr_lite.cli.train                      # Phase 0 smoke (teacher → BC → PPO → 평가)
python -m amr_lite.cli.train_rl --smoke --output artifacts/rl/smoke          # PPO v2
python -m amr_lite.cli.sweep e3_lagrangian --smoke --output artifacts/sweeps/smoke
cd ../.. && python -m pytest -q integrations/ros2/amr_learned_planner/test  # ROS 통합 (ROS 없이)
```

세부 명령은 [AMR-Lite README](packages/amr_lite/README.md), 학습 실험은
[실험 playbook](docs/EXPERIMENT_PLAYBOOK.md), opticore-amr 연결은
[amr_learned_planner README](integrations/ros2/amr_learned_planner/README.md)를 따른다.

## 개발 흐름

- `dev`: 기본 통합 개발 브랜치
- `feature/<topic>`: 기술 영역별 기능 개발
- `fix/<topic>`: 결함 수정
- `docs/<topic>`: 문서 전용 변경

기능 브랜치는 `dev`에서 분기하고 검증 후 다시 `dev`로 병합한다. 현재는 별도의 `main` 브랜치를 운영하지 않는다.

## 문서

처음 합류했다면 [handover](docs/handover/README.md)와 [팀 온보딩](docs/handover/ONBOARDING.md)부터 읽는다 (claude 제안사항).
`(claude 제안사항)` 표시는 이번 검토에서 Claude가 제안한 판단·계획이며 팀 합의 전에는 확정이 아니다.

- [Spike 회고](docs/handover/SPIKE_REVIEW.md)
- [검증 현황과 테스트 지도](docs/handover/VERIFICATION_STATUS.md)
- [향후 방향과 2주 계획](docs/handover/DIRECTION_OPTIONS.md) (claude 제안사항)
- [코드 내부 구조](docs/internals/README.md)
- [향후 마일스톤](docs/ROADMAP.md)
- [학습형 planner 아키텍처와 계약](docs/ARCHITECTURE.md)
- [학습 실험 playbook](docs/EXPERIMENT_PLAYBOOK.md)
- [실행·검증 런북](docs/RUNBOOK.md)
- [opticore-amr 통합 패키지](integrations/ros2/amr_learned_planner/README.md)
- [다음 기술 항목](docs/NEXT_STEPS.md)
- [저장소 구조 원칙](docs/REPOSITORY_STRUCTURE.md)
- [Phase 0 결과](experiments/phase0_amr_lite/RESULTS.md)
- [Phase 0 설계 결정](experiments/phase0_amr_lite/DECISIONS.md)
- [Phase 0 알려진 한계](experiments/phase0_amr_lite/KNOWN_LIMITATIONS.md)
- [M1 재현성 결과](experiments/m1_reproducibility/RESULTS.md)

## 현재 상태

- **M6 여섯 번째 시험은 개발 자격 미달로 종료했다(2026-12-07).** 기존 정면 실패 경로는 수정 후보로 3/3회 통과해 도착했으나, 별도 동향 반복에서 정지 피격 1회가 발생했다. 독립 주행은 0회이며 기본 운용은 B1을 유지한다. [자격 판정](docs/m6/decision.md) · [원본 검산](experiments/m6/sixth-passage.json)
- **M6 다섯 번째 독립 평가 완료(2026-12-07).** 기본 운용은 B1을 유지한다. 후보 정면 96회에서 측면 통과 후 도착 77회, 정지 피격 16회, 계측 불명 0회였다. [채택 판단](docs/m6/decision.md) · [520쌍 및 B0 참조 결과](experiments/m6/worldchecked-results/README.md)
- **M6 네 번째 독립 평가 기술 중단(2026-12-05).** 시작 위치 한 곳에서 로봇과 고정 지게차가 겹쳐 목표 발행 전 무효가 발생했다. 네 번째 성능 결과는 봉인했고 기본 운용은 B1을 유지한다. 같은 후보의 다섯 번째 평가에는 완전히 새 경로 8개와 목표 발행 전 물리 검사를 등록했다. [중단 기록과 채택 판단](docs/m6/decision.md) · [새 독립 평가 규약](docs/m6/worldchecked-protocol.md)
- **M6 세 번째 독립 평가 완료(2026-12-04).** 새 창고 경로에서 후보와 B1의 256쌍과 B0 참조 80회를 모두 재채점했다. 후보는 횡단 10/48회, 정면 교행 0/48회 도착했고 정면에서 24회 접촉했다. 사전등록한 네 성능 기준 중 정적 완료율만 충족해 B1을 유지한다. [채택 판단](docs/m6/decision.md) · [경로별 결과와 원본 검산](experiments/m6/replication-results/README.md)
- **M1 완료.** 5개 학습 seed와 4,160개 test episode에서 custom Stable PPO best는
  Shield OFF 성공률 85.4%(95% CI 84.0–86.5%)로 Rule baseline 86.2%보다 우월하다는
  증거가 없었다.
- **Post-M1 계획의 M2 완료.** 로컬 Gazebo에서 개발 조건 4종을 두 번씩 비교했다. 16회 모두 유효했고 무충돌 도착은 B0 2/8, B1 1/8이었다. 정면 접근은 네 번 모두 충돌했다. [M2 판정과 원시 증거 안내](docs/m2/README.md)
- **Post-M1 계획의 M3 완료.** Lite에서 PPO 학습·재개를 검증했고, 같은 NumPy 정책으로 Gazebo 단일 로봇의 무충돌 도착과 정지·복귀를 기록했다. [M3 결과와 재현 절차](docs/m3/README.md)
- **Post-M1 M4 개발 후보 선정.** 1차 실험 이후 명목·실측 동역학을 섞어 세 seed를 다시 학습했다. Lite 기본 임무 48회 중 24회 무충돌 완료, 9회 접촉으로 M3 대비 사전 선정 기준을 통과했다. 일시 차단은 0/12, 복수 장애물은 0/12였다. 세 후보를 M5 창고 주행에서 평가했다. [M4 후속 결과](docs/m4/followup.md) · [M5 운용 코드](docs/m5/operations.md)
- **Post-M1 M5 통과 (11월 30일).** 새 왕복·회피 정책 세 개가 Gazebo의 17개 운용 조건을 모두 통과했다. 각 모델이 50m 두 번 왕복을 마쳤고, 단일 로봇의 39회 도착에서 최대 실제 오차는 5.6cm였다. 두 로봇 운용을 포함해 접촉은 0회였다. [M5 주행과 기존 실패 기록](docs/m5/README.md)
- **M6 독립 평가 (2026-12-01).** 선정 모델 seed 7과 B1로 80쌍을 모두 실행했다. 양쪽 결과가 유효한 비교는 79쌍이며, 별도 B0 참조는 80/80회 유효했다. 사전 기준에 따라 채택을 보류하고 기존 B1을 유지한다. [독립 평가 결과](docs/m6/independent-results.md) · [채택 판단](docs/m6/decision.md) · [모델 선정](docs/m6/selection.md)
- **M6 후속 독립 평가 완료(2026-12-02).** 개발 8/8개·운용 7/7개를 통과한 후보 `126ac73`을 미사용 경로 4개에서 B1과 192쌍 비교했다. 후보는 107/192회 무접촉 도착했고, 동적 완료율은 +40.38%p, 전체 접촉률은 −23.94%p였다. 양쪽 결과가 유효한 짝은 191개였고 정적 시간 초과율 차이의 95% 상한은 +3.45%p여서 채택을 보류하고 B1을 유지한다. 별도 B0 참조 80회도 원본을 재채점했다. [판정과 적용 범위](docs/m6/decision.md) · [주행별 결과와 검산](experiments/m6/confirmation-results/README.md)
- **2026-10-14 스파이크 로드맵 현황.** 당시 M2–M6 코드가 구현되어 학습·실기동을 기다리고 있었다. Gazebo 로봇과 같은 LiDAR·동역학 profile,
  센서 randomization, LiDAR 기반 Safety Shield, 절차적·창고 지도 시나리오, PPO v2와
  DAgger, sweep과 G4 gate, torch 없는 policy bundle, opticore-amr ROS2 통합 패키지가
  들어갔다. 기본 설정(Phase 0/M1)의 결과는 변경 전과 bit 단위로 같다.
- **2026-10-14 인수인계 검토.** 테스트(119 + 26)와 학습·배포 smoke가 다시 통과했다.
  G4 gate가 Shield OFF rule baseline과 비교하도록 정의돼 있어 학습 전에 배포 구성
  (Shield ON) 기준으로 고칠 것을 제안했다 (claude 제안사항). 상세는 [검증 현황](docs/handover/VERIFICATION_STATUS.md) §4.
- 당시 스파이크의 [2주 계획](docs/handover/DIRECTION_OPTIONS.md)은 결정·G3 동결, E1–E6 학습,
  M5 ROS2 실기동, M6 Gazebo paired 검증이다 (claude 제안사항).
