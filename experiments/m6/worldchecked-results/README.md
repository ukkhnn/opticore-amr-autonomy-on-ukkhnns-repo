# 다섯 번째 독립 Gazebo 시험

**기본 운용에 기존 B1을 유지한다.** 평가기의 원본 판정은 `insufficient`이다.

주 비교 520/520쌍에서 양쪽 목표 수신이 확인됐다. 양쪽 결과가 모두 유효한 쌍은 520/520쌍이다. B0는 같은 여덟 경로의 별도 참조 측정이다.

| 단계 | 최초 빌드 시작 KST | 계획 시행 | 목표 수신 | 원본 재채점 시행 | 발행 전 재시도 |
| --- | --- | --- | --- | --- | --- |
| primary | 2026-12-05 23:53:29 | 1040 | 1040 | 1040 | 0 |
| reference | 2026-12-07 11:31:32 | 80 | 80 | 80 | 0 |

각 경로의 원본 시행을 종료 사유별로 집계했다. B0는 별도 참조다.

| 임무 | 구성 | 완료 | 접촉 | 시간 초과 | 도착 반경 밖 | 불명 | 발행 전 실패 | 미실행 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `worldchecked-crossing-1` | M6 후보 | 11 | 0 | 44 | 0 | 0 | 0 | 0 |
| `worldchecked-crossing-1` | B1 | 0 | 3 | 37 | 15 | 0 | 0 | 0 |
| `worldchecked-crossing-1` | B0 | 0 | 0 | 7 | 3 | 0 | 0 | 0 |
| `worldchecked-blockage-1` | M6 후보 | 45 | 0 | 0 | 0 | 0 | 0 | 0 |
| `worldchecked-blockage-1` | B1 | 0 | 0 | 32 | 13 | 0 | 0 | 0 |
| `worldchecked-blockage-1` | B0 | 0 | 0 | 6 | 1 | 0 | 0 | 0 |
| `worldchecked-static-1` | M6 후보 | 103 | 0 | 2 | 0 | 0 | 0 | 0 |
| `worldchecked-static-1` | B1 | 0 | 0 | 102 | 3 | 0 | 0 | 0 |
| `worldchecked-static-1` | B0 | 0 | 0 | 12 | 0 | 0 | 0 | 0 |
| `worldchecked-static-2` | M6 후보 | 123 | 0 | 0 | 4 | 0 | 0 | 0 |
| `worldchecked-static-2` | B1 | 0 | 0 | 49 | 78 | 0 | 0 | 0 |
| `worldchecked-static-2` | B0 | 0 | 0 | 1 | 7 | 0 | 0 | 0 |
| `worldchecked-head_on-2` | M6 후보 | 39 | 16 | 0 | 0 | 0 | 0 | 0 |
| `worldchecked-head_on-2` | B1 | 0 | 19 | 9 | 27 | 0 | 0 | 0 |
| `worldchecked-head_on-2` | B0 | 0 | 5 | 2 | 2 | 0 | 0 | 0 |
| `worldchecked-blockage-2` | M6 후보 | 51 | 0 | 0 | 0 | 0 | 0 | 0 |
| `worldchecked-blockage-2` | B1 | 0 | 0 | 37 | 14 | 0 | 0 | 0 |
| `worldchecked-blockage-2` | B0 | 0 | 0 | 8 | 5 | 0 | 0 | 0 |
| `worldchecked-head_on-1` | M6 후보 | 40 | 0 | 1 | 0 | 0 | 0 | 0 |
| `worldchecked-head_on-1` | B1 | 0 | 28 | 11 | 2 | 0 | 0 | 0 |
| `worldchecked-head_on-1` | B0 | 0 | 6 | 5 | 0 | 0 | 0 | 0 |
| `worldchecked-crossing-2` | M6 후보 | 0 | 0 | 41 | 0 | 0 | 0 | 0 |
| `worldchecked-crossing-2` | B1 | 0 | 6 | 14 | 21 | 0 | 0 | 0 |
| `worldchecked-crossing-2` | B0 | 0 | 4 | 1 | 5 | 0 | 0 | 0 |

학습 구성에서 B1을 뺀 차이를 퍼센트포인트(%p)로 표시한다. 동적 임무 세 종류를 같은 비중으로 집계했다.

| 물리 반경 | 지표 | 짝 차이 | 판정용 95% 구간 | 미측정 최악·최선 |
| --- | --- | --- | --- | --- |
| 0.25m | 동적 완료율 | +64.6 | [+50.7, +71.3] | [+64.6, +64.6] |
| 0.25m | 전체 접촉률 | -10.4 | [-20.7, +1.1] | [-10.4, -10.4] |
| 0.25m | 정적 완료율 | +97.4 | [+92.1, +99.2] | [+97.4, +97.4] |
| 0.25m | 정적 시간 초과율 | -64.2 | [-71.2, -54.9] | [-64.2, -64.2] |
| 0.40m | 동적 완료율 | +39.2 | [+18.6, +55.6] | [+39.2, +39.2] |
| 0.40m | 정적 완료율 | +72.4 | [+62.8, +79.5] | [+72.4, +72.4] |

정면 경로의 실제 측면 통과와 정지 상태 피격을 원자료에서 검산했다.

| 경로 | 구성 | 시행 | 측면 통과 | 통과 후 도착 | 접촉 | 정지피격 | 계측불명 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `worldchecked-head_on-2` | M6 후보 | 55 | 39 | 39 | 16 | 16 | 0 |
| `worldchecked-head_on-2` | B1 | 55 | 21 | 0 | 19 | 1 | 0 |
| `worldchecked-head_on-2` | B0 | 9 | 3 | 0 | 5 | 0 | 0 |
| `worldchecked-head_on-1` | M6 후보 | 41 | 39 | 38 | 0 | 0 | 0 |
| `worldchecked-head_on-1` | B1 | 41 | 3 | 0 | 28 | 1 | 0 |
| `worldchecked-head_on-1` | B0 | 11 | 1 | 0 | 6 | 0 | 0 |

[주 비교 교행별 실측](primary/passages.json) · [B0 교행별 실측](reference/passages.json)

학습 구성 520회에서 DWA 복귀 총 0회, 누적 0.00초, 최대 추론 시간 20.852ms, 기한 초과 0회였다. 양쪽 무접촉 도착을 비교할 수 있는 운송 시간은 0쌍에서 얻었다.

[주 비교 판정](primary/assessment.json) · [B0 참조 판정](reference/assessment.json) · [임무별 집계·목표 수신·불명 기록 및 원본 재검산](verification.json)

[여덟 출발점의 목표 발행 전 물리 검증](preflight/report.json)
