# Repository Structure

## 목적

실행 가능한 코드, 완료된 실험 기록, 프로젝트 문서를 분리해 Phase가 바뀌어도 과거 결과를 보존한다. 디렉터리는 담당 인원이 아니라 기술적 수명과 의존성 방향을 기준으로 나눈다.

## 현재 구조

코드·실험 기록은 `dev@cc772cd`(2026-12-07)를 기준으로 한다. 여기에 덧붙인 [종료 보고서](closeout/README.md)는 실험 결과를, [검산 안내](closeout/reproduction.md)는 Git에 포함된 증거와 별도로 필요한 자료를 설명한다.

```text
opticore-amr-autonomy/
├── packages/
│   └── amr_lite/
│       ├── amr_lite/               환경·센서·경로·학습·평가·배포·CLI
│       ├── assets/maps/            opticore-amr 창고 지도 사본
│       ├── configs/                로봇 프로파일, m2/ 관측·행동 계약, 학습 설정
│       └── tests/                  Lite 회귀 시험과 골든 관측
├── integrations/ros2/
│   ├── amr_learned_planner/        정책·위치추정·명령 중재·기록 노드와 launch
│   └── amr_m2_contact_monitor/     Fortress 물리 접촉 계측·장애물 위치 도구와 보정 시험
├── experiments/
│   ├── phase0_amr_lite/            스파이크 결과·설계 결정·대표 산출물
│   ├── m1_reproducibility/         M1 manifest·통계 CSV·그래프
│   ├── m2/                         창고 임무 명세·장면·기준선 실행기와 파일럿
│   ├── m3/                         센서·동역학 비교, 학습·재개와 4m 창고 진단
│   ├── m4/                         커리큘럼·개발 평가·혼합 학습 결과
│   ├── m5/                         단일·두 로봇·fleet 실행기, 후보 등록부와 운용 결과
│   └── m6/
│       ├── models/                 왕복·회피 모델 2단계 × 5개 seed와 체크섬
│       ├── independent/            첫 독립 시험의 계획·시행·판정·검산 결과
│       ├── confirmation-results/   2차 독립 시험(192쌍)
│       ├── replication-results/    3차 독립 시험(256쌍)
│       ├── multiroute-technical-stop/  4차 기술 중단·봉인 기록
│       ├── worldchecked-results/   5차 출발점 검증·520쌍·정면 교행 결과
│       ├── confirmation/, replication/, multiroute/, worldchecked/  2–5차 설계·규약
│       └── sixth/, seventh/        6·7차 사전등록·보관 도구·자격 미달 종료 기록
├── scripts/                        m2/–m6/ 학습·기동·재생·검산·발행 도구
├── docs/
│   ├── closeout/                   종료 보고서·개발 경과·최종 제어 구조·검산 안내
│   ├── m2/–m6/                     Post-M1 단계별 규약·측정 결과·재현 절차
│   ├── internals/                  초기 서브시스템별 코드 해설
│   └── handover/                   2026-10-14 스파이크 인수인계
├── README.md
└── LICENSE
```

## 디렉터리 원칙

### `packages/`

계속 개발하고 다른 구성요소에서 재사용할 실행 코드를 둔다.

- 패키지는 자체 설정, 테스트, 설치 정보를 가진다.
- Post-M1 Lite 창고 환경은 저장소 상대 경로의 [`m2/missions.json`](../experiments/m2/missions.json)과 [`m4/curriculum.json`](../experiments/m4/curriculum.json)을 읽는다. 해당 환경의 학습·재현에는 패키지 코드와 이 명세가 함께 필요하다.
- AMR-Lite의 새 기능과 수정은 `packages/amr_lite/`에서 진행한다.
- 향후 공통 모듈이 명확해지면 별도 패키지로 분리한다.

### `experiments/`

마일스톤별 실험 정의와 검토 가능한 근거를 둔다.

- Phase 0 결과는 `phase0_amr_lite/`에 보존한다.
- M1 재현성 결과는 `m1_reproducibility/`에 보존한다.
- 새 마일스톤은 기존 폴더를 덮어쓰지 않고 새 폴더를 만든다.
- 결과표, 사용 config, 대표 그래프와 실패 분석을 함께 남긴다.
- 최종 인계에 필요한 왕복·회피 가중치와 부모 체크포인트는 [`m6/models/`](../experiments/m6/models/)에 포함한다. 큰 중간 checkpoint, 학습 데이터 전체, 원시 ROS bag은 선별 결과와 별도로 보관한다.

### `scripts/`

마일스톤별로 실행과 검산에 사용한 도구를 둔다. 예를 들어 [M5 로컬 실행기](../scripts/m5/run_local.sh)는 고정한 소스와 이미지로 창고를 띄우고, [M6 후속 시험 발행기](../scripts/m6/publish_confirmation.py)는 완료된 시행의 원본을 읽어 공개용 결과를 만든다.

### `docs/`

프로젝트 수준의 설계·인수인계 문서와 단계별 실험 규약·결과 해설을 둔다.

- 로드맵과 의사결정 gate
- 저장소·브랜치 운영 방식
- 공통 observation/action 계약
- `m2/`–`m6/`: 창고 기준선부터 독립 평가까지 각 시점의 규약·해석·실행 절차.
- `closeout/`: 최종 판단과 그 근거를 가로질러 읽는 입구.
- `internals/`: 서브시스템별로 코드가 실제로 하는 일, 설정, 검증 범위, 알려진 한계.
  코드를 바꾸면 해당 문서도 같은 PR에서 고친다 (claude 제안사항).
- `handover/`: 특정 시점의 인수인계 기록(spike 회고, 근거 수준, 방향 제안). 기준
  commit과 날짜를 적고, 이후 상황은 새 문서나 결정 기록으로 남긴다 (claude 제안사항).

### `integrations/`

ROS2/Gazebo 연결 코드를 둔다. `ros2/amr_learned_planner`는 `opticore-amr`에 연결하는 ament_python 패키지이고, `ros2/amr_m2_contact_monitor`는 Fortress 물리 계측을 제공하는 C++ 패키지다.

- ROS2 adapter는 `packages/`의 관측·행동 계약과 shield, NumPy runtime을 import하고
  복사하지 않는다.
- ROS 독립적인 경로·장애물 처리는 `core/`에 있고, 시각·목표에 따른 운용 권한은 `operational_arbiter_node.py`가 관리한다.
- 창고 실험은 고정한 `opticore-amr` 위에 overlay를 빌드한다. [빌드·기동 방법](m2/baseline-launch.md)

## 의존성 방향

```text
experiments/의 실행기  →  packages/의 환경·정책
integrations/ros2/   →  packages/의 관측·안전 필터·NumPy 추론기
scripts/             →  마일스톤별 실행기·기록
Lite 창고 환경       →  experiments/의 고정 JSON 입력
```

이 방향을 지키면 Lite 환경과 ROS2 runtime을 독립적으로 테스트할 수 있다.

## 실험 보존 규칙

- 기존 milestone의 원자료를 새 실행으로 덮어쓰지 않는다.
- checkpoint는 best와 final을 구분한다.
- 학습 seed와 평가 seed를 모두 기록한다.
- 결과에는 사용 commit과 config를 연결한다.
- 잘못된 기록을 수정할 때는 원본 삭제 대신 수정 이유를 문서에 남긴다.

## 브랜치 원칙

- `dev`가 기본 통합 브랜치다.
- 새 작업은 `dev`에서 `feature/*`, `fix/*`, `docs/*`로 분기한다.
- 기능 브랜치에는 한 기술 목표만 담는다.
- 병합 전 관련 단위 테스트와 smoke 검증을 실행한다.
- 별도의 안정 release 흐름이 필요해지는 시점에 release branch 정책을 다시 결정한다.
