# OptiCore M6 창고 주행 시연

[50초 영상 (MP4)](warehouse-demo.mp4) · [조작 가능한 3D 시연 (HTML)](warehouse-demo.html)

MP4는 1920×1080, 24 fps, 무음이며 한국어 설명이 들어 있다. HTML은 파일 하나를 WebGL 2 지원 브라우저에서 열면 오프라인으로 작동한다. 하단에서 장면을 선택하거나 시간을 이동할 수 있고, **자유 시점**에서는 드래그로 회전하고 휠로 확대할 수 있다.

| 영상 구간 | 장면 | 발표 자료 |
|---|---|---|
| 00:00–00:04 | 60 × 40 m 창고에서 세 장면의 위치 | |
| 00:04–00:18 | 서로 다른 두 Gazebo 주행이 주차 차량을 남북으로 우회해 같은 도크에 접근 | [우회 경로 SVG](forklift-detours.svg) · [정지컷 PNG](01-detours.png) |
| 00:18–00:31 | AMR-Lite에서 정면 접근하는 물체를 비켜 간 뒤 통로로 복귀 | [교행·양보 비교 SVG](lidar-and-yield.svg) · [정지컷 PNG](02-head-on.png) |
| 00:31–00:50 | 좁은 통로에서 양보하고, 차단물이 제거되자 다시 출발해 목표에 도착 | [정지컷 PNG](03-yield.png) |

두 SVG는 경로·차량·센서 반사점·그래프·글자를 벡터로 그린 16:9 도판이다. 외부 이미지나 스크립트 없이 문서와 슬라이드에 삽입할 수 있다.

## 장면의 근거

- **도크 우회 — Gazebo 기록 기반 복원.** 이 작업본에는 원본 `.bag`·`.db3`·`.mcap`이나 해당 주행의 `replay.jsonl`이 없다. [기록된 궤적 그림](../../experiments/m6/forklift-126ac73-physical-tracks.png)의 오른쪽 패널에서 후보 `126ac73`의 두 경로를 `map` 좌표로 읽었다. 범례와 목표 기호에 가리지 않는 x ≈ 10.8 → 4.15 m 구간을 표시했다. x = 7, 10 m에서 [보존된 단면 측정값](../../experiments/m6/confirmation-pilots.json)과 대조한 네 y 좌표의 차이는 모두 1 cm 이내였다. 애니메이션의 속도와 차체 방향은 경로 길이와 접선으로 재구성했다. 북측 `live-UP3DUPdB`의 **116.608초 / 7.16 cm**, 남측 `live-CmW82zz6`의 **116.372초 / 7.85 cm**는 각 **전체 주행**의 도착 시간과 오차다. [주행 판정과 원본 bag 해시](../../experiments/m6/native-passes-126ac73.json)
- **교행·양보 — AMR-Lite 재실행.** [M6 모델 seed 7](../../experiments/m6/models/return-bc-passing-v2/7/bundle)과 [기존 실행 코드](../../scripts/m6/probe_route_guidance.py)로 `train-headon`, `train-blockage`를 센서 seed `871`에서 다시 실행했다. 로봇 자세·선속도·제어 모드는 20 Hz로, LiDAR는 10 Hz 획득 시점의 자세로 기록했다. 화면에는 3.5 m 이내의 반사점 일부를 표시한다. 영상은 교행 8–34초, 차단 5.8–39.8초를 2배속으로 재생하고 마지막 도착 화면을 잠시 유지한다. 두 임무의 전체 도착 시간(115.1초, 39.8초)과 모드별 제어 주기 수는 [기존 Lite 결과](../../experiments/m6/lite-126ac73.json)와 일치했다.
- **창고와 차량.** [M2 창고 규격](../../docs/m2/warehouse.md)에 고정된 `opticore-amr`의 `warehouse.world`와 `amr_robot.urdf.xacro`를 기준으로 배치와 차체 크기를 잡았다. 경로가 보이도록 천장과 일부 전경 구조물을 생략하고 벽을 낮춰 그렸다. 주차 차량은 창고에서 `forklift_1`로 배치한 Gazebo **Pickup** 모델(Nate Koenig)이다. HTML에는 Three.js r180과 MIT 라이선스를 포함했다.
