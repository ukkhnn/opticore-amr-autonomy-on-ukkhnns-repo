# M6 최종 설정의 5-seed 학습

이 문서는 11월 30일 새벽에 보존한 기존 M4 혼합 PPO 실험 기록이다. M5를 통과해 M6에 진입한 왕복·회피 모델은 별도 학습 설정과 다섯 seed의 실제 가중치를 사용한다. [M6 선정 모델의 학습·재현](return-training.md)

M4에서 정한 혼합 학습 설정을 그대로 사용했다. 원 계획에 따라 M5 주행 검증과 병행하는 M6-L1의 학습 작업이다. 각 에피소드에서 명목·실측 동역학을 같은 확률로 뽑고, 4프레임 관측과 보호 기능을 유지한다. seed당 CPU 스레드 1개, 환경 4개로 세 단계를 각각 65,536전이씩 학습한다. [고정한 학습 계획](../../experiments/m6/training-plan.json) · [M4 설정과 후보 선정 근거](../m4/followup.md)

seed 7·19·31은 M4 원본의 학습 소스·의존성·입력, 단계별 체크포인트·로그와 최종 actor가 공개 기록과 일치하는지 다시 검사해 재사용한다. seed 43·55는 기존 seed 수열의 간격 12를 유지해 실행 전에 지정했다. 각 seed의 단계별 체크포인트 세 개를 보존한다. 선정 단계에서 selection 분할로 best와 final을 비교하고 배포 체크포인트를 확정해야 독립 시험을 열 수 있다.

## 2026-11-30 학습 결과

로컬 CPU에서 seed 43·55를 병렬로 실행했다. 실제 학습 시간은 01:30:18~01:32:52 KST로 약 2분 34초였다. 추가 393,216전이와 M4에서 재사용한 589,824전이를 합쳐 총 983,040전이를 확인했다. 다섯 seed의 체크포인트 15개와 에피소드 로그 15개의 해시를 검증했고, 기록된 무효 에피소드는 0개였다. 각 최종 SB3 체크포인트를 다시 불러와 총 160개 골든 입력의 저장된 SB3 행동을 모두 재현했다. NumPy와 SB3의 최대 행동 오차는 2.39×10⁻⁷ 이하였다. 모델 선정과 독립 평가는 후속 작업이다. [seed별 학습 증거](../../experiments/m6/training.json)

## 로컬 재현

저장소 루트에서 고정한 소스 `f252685`의 깨끗한 체크아웃과 M4 혼합 학습 원본이 필요하다. 아래 경로는 M4 인계 파일의 로컬 배치다. `python`은 [M2 학습 설정](../../packages/amr_lite/configs/m2/ppo_start.yaml)에 지정한 SB3·Gymnasium 환경을 사용한다. 검증기는 두 추가 학습을 시작하기 전에 계획 사본·체크섬·UTC 시각을 새 출력 디렉터리에 보존한다.

```bash
set -e
repo="$PWD"
source_dir="$repo/.cowork/m4-mixed/training-source"
reused="$repo/.cowork/m4-mixed/runs"
new_runs="$repo/.cowork/m6/training-reproduction"
export PYTHONPATH="$source_dir/packages/amr_lite"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MPLBACKEND=Agg

python scripts/m6/verify_training.py --source "$source_dir" --reused "$reused" --additional "$new_runs" --prepare
cd "$source_dir"
for seed in 43 55; do
  python -m amr_lite.cli.train_m4 --variant full --seed "$seed" --stage-steps 65536 --mix-profiles --out "$new_runs/$seed"
done
cd "$repo"
python scripts/m6/verify_training.py --source "$source_dir" --reused "$reused" --additional "$new_runs" --out "$new_runs/training.json"
```

보고서에는 각 실행의 실제 UTC 시작·종료 시각, 원시 파일 해시, 학습 단계별 전이·옵티마이저 갱신 수, SB3와 NumPy 출력의 골든 입력 검증 결과가 들어간다. `stage-1.zip`, `stage-2.zip`, `final.zip` 및 에피소드 로그는 각 seed의 원본 디렉터리에 보관한다.
