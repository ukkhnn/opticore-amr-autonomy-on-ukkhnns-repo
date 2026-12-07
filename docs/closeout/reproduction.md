# 산출물 검산과 실험 재현

저장소만 받아도 **선정 모델이 같은 입력에 같은 행동을 내는지**, **공개된 시행에서 같은 채택 판단이 나오는지** 확인할 수 있다. 센서 메시지에서 도착·접촉을 다시 판정하려면 당시 ROS bag이, 새 궤적을 측정하려면 고정한 창고 실행 환경이 필요하다. 아래 명령의 시작 위치는 저장소 루트다.

## 1. 모델 파일과 기준 행동 확인

[`experiments/m6/models/`](../../experiments/m6/models/)에는 두 학습 단계(`return-bc-v1`, `return-bc-passing-v2`) × 다섯 seed(7·19·31·43·55)가 있다. 모델마다 `final.zip`은 학습 체크포인트, `training.json`은 학습 계보·예산, `bundle/`의 JSON과 두 NPZ는 각각 추론 계약·가중치·기준 입출력이다.

```sh
(cd experiments/m6/models && shasum -a 256 -c SHA256SUMS)
```

50개 항목이 모두 `OK`여야 한다. Linux에서는 같은 디렉터리에서 `sha256sum -c SHA256SUMS`를 써도 된다. 다음은 **선정된 v2 seed 7**을 직접 불러오는 예다. Python 3.12에서 아래 세 패키지면 번들 추론과 2절의 통계 검산까지 실행할 수 있다.

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install 'numpy==1.26.4' 'PyYAML==6.0.3' 'scipy==1.13.1'
PYTHONPATH=packages/amr_lite python -m amr_lite.cli.verify_bundle \
  experiments/m6/models/return-bc-passing-v2/7/bundle --robot-profile opticore_gazebo
```

출력에서 `ok: true`, `mode: direct`, `profile: opticore_gazebo`, `golden_max_error` ≤ `1e-5`를 확인한다. 문서 작성 시 macOS arm64·Python 3.12.13에서 50개 해시가 모두 일치했다. 저장된 기준 행동과 NumPy 출력 간 최대 오차는 선정 번들에서 `7.45e-7`, 열 개 번들의 전체 800개 입력에서 `1.27e-6` 미만이었다. SB3 체크포인트까지 열어 대조하거나 v1부터 다시 학습하는 절차는 [모델 CPU 재현 문서](../m6/return-training.md)에 있다.

## 2. 마지막 독립 시험의 판정과 교행 수를 다시 계산

[`worldchecked-results/`](../../experiments/m6/worldchecked-results/)의 `primary`와 `reference`에는 각각 `plan.json`(슬롯과 순서), `results.json`(시행 행·원본 해시), `assessment.json`(통계 판정), `passages.json`(정면 교행별 물리 지표)이 있다. 1절의 가상환경에서 당시 [5차 집계 함수](../../experiments/m6/multiroute/design.py)에 계획과 결과 행을 다시 넣고, 교행 기록이 같은 시행에 속하는지 대조한다.

```sh
PYTHONPATH=experiments/m6 python - <<'PY'
import hashlib
import json
from pathlib import Path
import numpy as np
from multiroute.design import passage_gate, summarize

root = Path("experiments/m6")
protocol = json.loads((root / "worldchecked/protocol.json").read_text())
for mode in ("primary", "reference"):
    folder = root / "worldchecked-results" / mode
    plan = json.loads((folder / "plan.json").read_text())["plan"]
    index = (folder / "results.json").read_bytes()
    results = json.loads(index)
    saved = json.loads((folder / "assessment.json").read_text())
    assert results["plan"] == plan
    schedule = [tuple(slot) for slot in plan["schedule"]]
    score = summarize(results["rows"], schedule, mode, protocol)
    assert score["counts"] == saved["counts"] and score["integrity_errors"] == []
    print(mode, len(schedule), score["counts"])
    passage = json.loads((folder / "passages.json").read_text())
    counts = passage_gate(results, passage, protocol, mode, hashlib.sha256(index).hexdigest())
    if mode == "primary":
        for name, metric in score["metrics"].items():
            np.testing.assert_allclose(metric["interval_95"], saved["metrics"][name]["interval_95"],
                                       rtol=0, atol=1e-12)
        assert score["decision"] == saved["decision"]
        print("decision:", score["decision"])
        for route, arms in counts.items():
            print(route, "통과 후 도착:", arms["operational"]["pass_and_arrive"],
                  "정지 피격:", arms["operational"]["stationary_contact"])
PY
```

기대 결과는 `primary 1040`, `decision: insufficient`, `reference 80`이다. 후보 주행은 완료 412회·시간 초과 88회·접촉 16회·도착 반경 밖 4회다. `worldchecked-head_on-1`의 통과 후 도착/정지 피격은 **38/0**, `worldchecked-head_on-2`는 **39/16**이다. 두 번째 경로가 정지 피격 0회 기준을 넘었다. [검산 기록](../../experiments/m6/worldchecked-results/verification.json)의 `operational_adoption`에서 통계와 이 물리 기준을 결합한 최종 결정 `retain_b1`을 확인한다.

1·2차는 [조건별 동일 반복 수 채점기](../../experiments/m6/comparison_scores.py), 3차는 [조건별 반복 수를 지정하는 채점기](../../experiments/m6/replication/scores.py)를 쓴다. 문서 작성 시 1·2·3·5차 각각의 규약과 시행 행으로 재집계해 양쪽 유효 쌍 수, 종료 사유별 건수, 네 주 지표의 추정값·95% 구간과 통계 판정이 공개본과 일치함을 확인했다.

**마지막 후보가 왜 독립 자료를 남기지 않았는지 확인하려면:** [7차 종료 기록](../../experiments/m6/seventh/qualification-closure.json)의 `development.nine.file`을 연다. [해당 배치](../../experiments/m6/seventh-passage.json)의 `by_route.dev-passage-east.operational`에 `scheduled: 3`, `stationary_contact: 1`이 있다. [시행별 재생 기록](../../experiments/m6/seventh-passage-east-diagnosis.json)의 같은 `run_id`로 속도·방향 전환·첫 접촉 시각과 원본 해시를 추적할 수 있다. 종료 기록의 `independent.goal_dispatches`와 `primary_pairs`는 모두 0이다.

## 3. 원본이 필요한 검증

| 확인 대상 | Git에 보존한 것 | 추가로 필요한 것 |
|---|---|---|
| Phase 0·M1 | [Phase 0 선별 산출물](../../experiments/phase0_amr_lite/artifacts/), [M1 manifest·통계·그래프](../../experiments/m1_reproducibility/artifacts/) | M1의 4,160행 원자료와 학습 데이터 전체는 배포본에 없다. M2 자산 대조에서 체크포인트 12개는 일치했지만 teacher NPZ 6개는 해시가 달랐다. 같은 데이터로 재학습하려면 [manifest와 일치하는 원본](../../experiments/m2/m1-asset-audit.json)이 필요하다. |
| M6 독립 시험의 물리 결과 | [1차](../../experiments/m6/independent/verification.json) · [2차](../../experiments/m6/confirmation-results/verification.json) · [3차](../../experiments/m6/replication-results/verification.json) · [5차](../../experiments/m6/worldchecked-results/verification.json) 검산 기록. 4차는 [중단 영수증](../../experiments/m6/multiroute-technical-stop/receipt.json) | 측정 작업본의 `.cowork/m6/` 아래 차수별 원본(`gazebo`, `confirmation`, `replication`, `worldchecked`). 5차는 8개 출발점 기록과 `primary`, `reference`의 ROS bag·이벤트·장애물 궤적을 사용한다. 2절의 재집계와 원본 센서 재생은 검증 범위가 다르다. |
| 후보 개발·운용 주행 | 5차 후보의 [8개 개발 임무](../../experiments/m6/multiroute-development.json)와 [7개 운용 조건](../../experiments/m6/multiroute-operations.json), 7차의 [개발 6회](../../experiments/m6/seventh-stationary-contact.json)와 [별도 9회](../../experiments/m6/seventh-passage.json) | 각 보고서가 가리키는 측정 작업본의 `.cowork/m5/live-*/output/`. 요청·적용 명령, Gazebo 위치, 목표 발행자까지 재생할 때 사용한다. |

`.cowork/`는 Git에서 제외한다. 보고서 안의 로컬 경로는 당시 측정 장비에서 파일을 찾는 단서다. 새 체크아웃의 공개 JSON에 bag의 해시가 있다고 해서 bag 자체가 포함된 것은 아니다.

## 4. Gazebo에서 같은 구성을 다시 열 때

| 식별자 | 용도 |
|---|---|
| `cc772cd` (`dev`) | 7차 종료까지 포함한 이 문서의 기준점 |
| `e8c9197ac2801c2770c83a7ee696b2b992d473b8` | **다른 저장소** `opticore-amr`의 고정 버전. 창고 월드·차체·지도·A*·DWA를 제공 |
| `e73106fccc450f3410538e82fe9a09b5038e82bd` | 첫 독립 80쌍과 B0 참조를 측정한 autonomy 소스 |
| `126ac73` / `9ac8e44` | 2차 192쌍의 제어기 / 실행 커밋 |
| `ef60e45` / `d321e35` | 3차 256쌍의 제어기 / 실행 커밋 |
| `689d234` / `e2f8ff885f052e7e589adace5d64fa70be8c8843` | 5차 520쌍의 제어기 / 시작점 검증과 자격 증거를 갖춘 실행 커밋 |
| `ee91d19` / `480799e` | 각각 6차 / 7차 개발 자격 검증의 후보. 이 SHA의 독립 주행 실적은 없다. |

실행기는 후보의 운용 코드·가중치와 자격 보고서가 같은 구성을 가리키는지 검사한다. 1·2차의 실측 소스가 로컬 이력에 없으면 `git fetch origin tag archive/dev-before-20261201-squash`로 가져온다. 5차는 다음과 같이 원래 **실행** 커밋에서 별도 디렉터리를 열 수 있다.

```sh
git worktree add --detach ../opticore-m6-worldchecked e2f8ff885f052e7e589adace5d64fa70be8c8843
```

Gazebo 재실행에는 Ubuntu 22.04·ROS 2 Humble·Fortress, 원 측정 이미지(`opticore-m2-local:humble-fortress`)와 고정된 M2 pilot archive가 필요하다. [로컬 실행기](../../scripts/m5/run_local.sh)는 `M5_PILOT_KIT`(기본 `.cowork/m5/input/kit.tgz`)의 해시를 확인한다. 별도 작업 디렉터리에서는 보관한 키트의 절대경로를 지정한다. fleet를 포함한 운용 시험은 고정 upstream의 `amr_fleet`도 사용한다. [빌드·접촉 보정](../m2/baseline-launch.md) · [B1으로 복귀하는 절차](../m5/operations.md)

5차 실행 순서는 [고정된 규약의 실행·종료 절](../m6/worldchecked-protocol.md)을 따른다. 새 결과 디렉터리(`M6_WORLDCHECKED_DIR`)에서 8개 출발점의 무목표 물리 검사 → 주 비교(40시간 예산) → 별도 B0(3.5시간 예산) 순이다. 각 차수의 측정 결과를 덮어쓰지 않는다. [정면 궤적 측정기](../../scripts/m6/verify_headon_passage.py)와 [발행기](../../scripts/m6/publish_confirmation.py)의 `--worldchecked` 모드는 원본에서 물리 위치·접촉·교행과 두 판정을 검산한다.

6·7차 규약에 적힌 수집·[무손실 보관](../m6/sixth-replay-storage.md) 절차는 자격 통과를 전제로 한다. 두 후보 모두 그 전에 닫혔으므로 복원할 독립 bag이나 발행할 독립 판정 파일이 없다. [6차 종료](../../experiments/m6/sixth/qualification-closure.json) · [7차 종료](../../experiments/m6/seventh/qualification-closure.json)
