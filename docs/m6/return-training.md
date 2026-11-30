# 창고 복귀·회피 모델의 CPU 재현

seed 7·19·31·43·55마다 행동 복제 모델(v1)과 같은 seed의 이동 장애물 회피 모델(v2)을 보존했다. 모델 10개와 학습 기록은 총 5,441,876바이트다. 새 체크아웃의 `experiments/m6/models/` 디렉터리를 그대로 사용하면 된다. 이 묶음의 범위는 모델 인계이며 Gazebo 주행과 ROS bag은 해당 운용 보고서에서 추적한다. [모델 파일과 SHA-256 목록](../../experiments/m6/models/SHA256SUMS) · [M6 선정 절차](selection.md)

## 학습 방법

| 단계 | 데이터와 학습 | seed당 예산 |
| --- | --- | --- |
| `return-bc-v1` | 모의 통로에서 위치를 유지하며 목적지를 왕복하고 임시 장애물 앞에서 멈추는 교사 시연을 수집했다. 관측을 변형한 샘플도 포함해 전진·좌회전·우회전 출력을 행동 복제로 학습했다. | Adam 768회 × 256개 |
| `return-bc-passing-v2` | 같은 seed의 v1을 고정했다. 개발용 이동 장애물에 대한 교사 경로, 부모 모델 경로 및 학습 중인 모델이 방문한 상태에 교사의 행동을 붙이는 DAgger 단계로 회피 보정량을 학습했다. 두 분기를 하나의 배포용 신경망에 결합했다. | Adam 1,800회 × 256개 |

시뮬레이터의 장애물 위치는 교사에서 사용하고 배포용 신경망은 센서·목표·경로 관측 296개로 행동을 계산한다. 두 단계 모두 감독 학습으로 가중치를 얻으며 SB3 PPO 정책 클래스는 체크포인트 직렬화와 직접 행동 추론에 사용한다. M6 모델 선정에서는 두 번째 단계가 완료된 다섯 모델을 비교한다. [v1 학습 코드](../../scripts/m5/train_return_actor.py) · [v2 학습 코드](../../scripts/m5/train_passing_actor.py)

각 단계와 seed의 디렉터리에는 `final.zip`(SB3 체크포인트), `training.json`(학습 소스·예산·의존성과 체크포인트 해시), `bundle/bundle.json`(추론 계약·계보), `bundle/weights.npz`(배포 가중치), `bundle/golden.npz`(관측 및 기준 행동)가 있다. v2 학습 기록에는 실제 v1 부모 번들의 해시가 있다. [v1 개발 모델 등록부](../../experiments/m5/candidates/return-bc-v1.json) · [v2 개발 모델 등록부](../../experiments/m5/candidates/return-bc-passing-v2.json)

## 새 체크아웃에서 검증

저장소 루트에서 실행한다. 파일 해시 검증은 Python 학습 환경 없이도 가능하다. Linux에서는 `sha256sum -c SHA256SUMS`도 사용할 수 있다.

```sh
(cd experiments/m6/models && shasum -a 256 -c SHA256SUMS)
```

원 실행은 macOS arm64, Python 3.12.13, CPU 단일 스레드를 사용했다. 새 환경의 설치와 실행 예시는 다음과 같다. 각 `training.json`에는 실제 학습 당시 패키지 버전이 있고, 체크포인트의 `system_info.txt`에는 플랫폼과 Python 버전이 있다.

```sh
mkdir -p .cowork
python3.12 -m venv .cowork/return-models-venv
. .cowork/return-models-venv/bin/activate
python -m pip install -e './packages/amr_lite[reference-rl,test]' \
  'numpy==1.26.4' 'PyYAML==6.0.3' 'torch==2.7.1' 'matplotlib==3.11.2' \
  'pytest==8.4.2' 'gymnasium==1.0.0' 'stable-baselines3==2.4.1' 'cloudpickle==3.1.3'
export PYTHONPATH=packages/amr_lite
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MPLBACKEND=Agg
python scripts/m6/verify_return_models.py
```

검증기는 파일 50개의 SHA-256, 고정된 학습 소스와 세 개의 원본 개발 seed, 다섯 부모와 최종 모델의 연결을 확인한다. 이어서 CPU에서 SB3 체크포인트를 다시 열어 저장된 기준 행동과 배포용 NumPy 추론 결과를 대조한다. 보존한 모델에서 관측 800개(v1 320개, v2 480개)를 검증했으며 체크포인트와 배포 번들 간 최대 행동 오차는 1.27×10⁻⁶ 미만이었다. 허용 절대 오차는 10⁻⁵다.

## 빈 출력 디렉터리에서 다시 학습

위 Python 환경을 활성화한 뒤 실행한다. 각 학습 스크립트는 새 seed 디렉터리를 만들고 체크포인트와 학습 기록을 쓴다. 시각과 실행 시간이 메타데이터에 포함되므로 원본 인계 파일의 SHA-256은 보존 파일을 확인하는 데 사용한다. 새로 학습한 모델은 각 단계의 내장 골든 검증과 저장한 기록으로 확인한다.

```sh
set -e
repro=$(mktemp -d "$PWD/.cowork/return-training-XXXXXXXX")
for seed in 7 19 31 43 55; do
  python scripts/m5/train_return_actor.py --seed "$seed" --out "$repro/return-bc-v1"
  python scripts/m5/train_passing_actor.py --seed "$seed" \
    --parent-runs "$repro/return-bc-v1" --out "$repro/return-bc-passing-v2"
done
```
