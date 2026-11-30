# M5-R1 · 단일 로봇 명령 전환과 복구

M2 창고 launch의 `planner:=b1 command:=operational` 구성이 `operational_arbiter`를 로봇별 최종 명령·상태 발행자로 사용한다. 기존 M3 번들 또는 같은 규약으로 내보낸 SB3 actor, 새 replay 파일 경로를 지정한다. 아래 명령은 Humble·Fortress, 빌드된 ROS workspace와 로컬 번들이 준비된 환경용이다.

```sh
ros2 launch amr_learned_planner m2_baseline.launch.py \
  planner:=b1 command:=operational robot:=amr1 \
  m3_bundle:="$BUNDLE_DIR" m3_trace:="$NEW_TRACE_PATH"
```

| 입력·사건 | 최종 동작과 증거 |
|---|---|
| 새 `goal_pose` | 즉시 정지하고 이전 명령을 폐기한다. 현재 목표 ID, 지도 좌표와 경로 끝점, odometry 획득 시각의 TF 및 센서 조건이 맞아야 주행한다. |
| `cancel_goal` | 로봇 namespace의 `std_msgs/String`에 활성 목표의 `map:<sec>.<9자리 nanosec>`를 담는다. 일치하면 즉시 정지하고 새 목표가 올 때까지 `CANCELLED`를 유지한다. |
| 입력 누락·지연, TF 불일치, 진단 hold | 두 주행기의 명령을 차단한다. 20 Hz로 현재 목표의 정책 보고(최대 0.20초), scan·odom(각 최대 0.50초), 유효 경로를 확인한다. |
| 정책 추론 시간 초과·비정상 행동 | 동일 입력이 정상인 경우만 0.30초간 정지 후 새로운 DWA 명령(최대 0.25초)을 받는다. 정상 정책 보고가 1초간 지속되면 learned로 복귀한다. 두 소스 모두 0.45 m/s와 0.6 rad/s의 제한을 적용한다. |
| 일시 정체 | 유효 관측으로 계속 주행을 시도하며 장애물이 움직이면 정상 주행을 재개한다. |
| 지속 정체·경로 누락 | odom 기준 0.12m 미만 이동이 3초간 지속되거나 경로가 3초간 비면 정지하고 `dwa/status=DYNAMIC_BLOCKED`를 발행한다. 기존 A*가 재계획한다. 요청 시각 이후 같은 목표에 대응하는 경로가 와야 다시 진행한다. 15초 정체는 `BLOCKED_TIMEOUT`, 15초 경로 미수신은 `PATH_TIMEOUT`으로 기록한다. |
| 결과 계측 | `cmd_arbiter/state`에 목표 ID, 시각, 상태, 명령 출처와 최종 발행 속도를 기록한다. recorder는 같은 목표의 취소·차단 종료 및 정책 이상·추론 지연을 집계한다. |

위 시간·거리 값은 개발용 기본 설정이다. 운용 모드는 추정 위치가 목표에서 0.10m 이내에 들어오면 도착을 선언한다. 창고 지도의 두 격자에 해당하며, 실제 위치 오차 0.25m 기준에 위치추정과 정지 오차의 여유를 둔다. 11월 30일 첫 재검증에서는 추정 오차 0.227m에서 도착으로 기록한 50m 편도가 실제 오차 0.256m로 미달했다. 기록기는 취소·정체·경로 시간 초과에도 종료 시각을 덮는 접촉 표본을 기다리고, 표본이 빠지면 접촉 미확정으로 남긴다. [M5 결과](README.md)

```sh
python -m pytest -q integrations/ros2/amr_learned_planner/test/test_m5_operations.py
```

## 왕복 중 속도 제어와 도크 위치 보정

같은 목표를 학습 정책이 연속 제어하고 안전 보호기가 통과를 허용하면, 직전에 중재기가 실제로 발행한 명령에서 다음 속도까지 가속·감속을 제한한다. 20Hz 기준 한 주기의 최대 각속도 변화는 0.075rad/s다. 목표가 바뀌거나 센서·추론에 이상이 생기거나, DWA 전환이나 안전 제동이 일어나면 측정 속도에서 다시 시작한다. 정책 관측에는 필터 오도메트리를 사용한다. 기존 장거리 시행에서 이 필터의 각속도는 실제보다 0.36초 늦었다. 방향을 바꾼 정책과 제한 후 회전 명령이 서로 반대였던 비율은 큰 회전 요청 중 28.8%였다. [주행별 속도 분석](../../experiments/m5/transport-twist-lag.json)

창고 운용 모드와 두 로봇 launch의 위치 추정기는 로봇별 원래 AMCL 변환, 필터 오도메트리와 원본 LiDAR를 사용한다. 등록에 필요한 두 방향의 벽면을 찾지 못하면 AMCL을 쓴다. 지도 변환의 공개 유효 시간은 관측 후 최대 0.20초이며, 센서나 AMCL에서 제공한 유효 시간을 넘지 않는다. 미리 기록한 근거리·장거리 주행에서 오도메트리 시각에 지도 변환을 요청한 13,146회 모두 응답을 얻었다. 근거리 운송 위치 오차의 95백분위는 0.020m였다. 기준 제어기와 짝 비교할 때는 `planner:=b1 command:=pass survey_registration:=true`를 사용한다. [변환 유효 시간 비교](../../experiments/m5/survey-relay-horizons.json) · [운용 노드 재생 결과](../../experiments/m5/survey-relay-public.json)

## 단일 로봇 고장 주입과 복구

운용 모드의 `m3_policy`에서만 아래 두 진단 파라미터를 쓴다. 두 파라미터 모두 기본값으로 시작하면 정상 정책 경로를 실행한다. 다른 namespace를 시험할 때는 노드와 토픽의 로봇 이름을 맞춘다.

| 주입 | 관측할 것 | 해제 |
|---|---|---|
| `ros2 param set /amr1/m3_policy diagnostic_drop_scans true` | 정책 노드가 새 스캔을 버린다. 마지막 유효 스캔 후 0.5초가 지나면 두 주행기의 명령이 차단된다. 필터링된 odometry로 실제 정지를 측정한다. | `ros2 param set /amr1/m3_policy diagnostic_drop_scans false` 후 새 스캔 이력이 차고 learned 명령이 복귀하는지 확인한다. |
| `ros2 param set /amr1/m3_policy diagnostic_inference_delay_ms 35.0` | 추론 구간에 실제 대기를 넣는다. 건강 보고의 `inference_ms`가 25ms 기한을 넘고, 같은 목표의 상태가 `FALLBACK_HOLD`를 거쳐 신선한 DWA 명령을 선택하는지 확인한다. | `ros2 param set /amr1/m3_policy diagnostic_inference_delay_ms 0.0` 후 1초 연속 정상 보고와 learned 명령 복귀를 확인한다. |

운용 모드는 A*가 연속으로 발행한 같은 좌표를 한 점으로 합친 뒤 경로 방향을 구한다. 서로 다른 점이 두 개 미만이면 유효한 경로를 기다린다. 경로가 비거나 로봇과 가장 가까운 경로 선분 사이의 거리가 1m를 넘으면 정지한다. 경로의 시작점 뒤나 끝점 너머로 진행한 거리도 이 판정에 포함된다. 이 상태가 3초 지속되면 A*에 새 경로를 요청한다. 요청 이후에 발행된 현재 목표의 경로가 도착해야 재출발할 수 있다. 이전 경로를 늦게 수신하거나 정지 중 위치 추정치가 움직여도 재계획 대기는 유지된다.

운용 검증을 중단할 때는 활성 목표 ID를 담아 `cancel_goal`을 보내고, `cmd_arbiter/state`의 `CANCELLED`, 최종 `cmd_vel`의 0, 정지한 odometry를 확인한다. 같은 launch를 종료한 뒤 새 기본 주행 세션은 `planner:=b1 command:=pass`로 시작한다. 재시작할 때는 새 기록 경로와 새 목표를 사용한다.
