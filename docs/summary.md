# 1 ~ 12주차 정리 (13주차, 함태훈 · B1) — 자동 생성 `sim/w13/w13_summary_check.py`

각 줄의 핵심 숫자를 그 주 태그의 근거 파일에서 글자 그대로 찾아 확인함: **18/18 확인**. 1주차(Isaac Sim · Lab 개념 정리, `notes/01` ~ `03`)는 태그 전이라 표에서 뺌

| 주차 | 한 일 | 핵심 결과 | 근거 파일 | 태그 | 대조 |
|---|---|---|---|---|---|
| 2 | 2링크 팔 URDF · MJCF 비교 | 5 s 자유낙하 관절각 차 1e-15 rad, 최대 중력토크 5.886 N·m | `sim/scripts/run_log.txt` | `week02` | 확인 |
| 3 | 액추에이터 계단 응답 | 임계감쇠 kv 13.9 → kv 14 에서 오버슈트 0 % · 정착 0.212 s | `logs/week03.md` | `week03` | 확인 |
| 4 | STEP → 링크 분할 · 질량 · 관성 | 부품 389개, 체적 10.118 L, 왼팔 14.170 kg, 팔 4-DOF | `notes/09_our_robot_link_split_v0.md` | `week04` | 확인 |
| 5 | 공용 v1 모델 검증 ① ② ③ | 총질량 75.0965 kg(+0.004 %), 3 kg(ee) pitch 42.92 N·m | `sim/v1/results/validate_123.md` | `week05` | 확인 |
| 6 | kp · kv 튜닝 · 집기 | 계단 최악 OS 2.75 % · 정착 0.300 s | `sim/w06/results/kpkv_tune.md` | `week06` | 확인 |
| 6 | 집기 궤적 추종 | 1 kg 끝점 최대 15.4 mm, 처짐 5.5 mm | `sim/w06/results/pick_scenario.md` | `week06` | 확인 |
| 7 | 전신 직선 추종 | 최대 7.6 · RMS 4.8 mm, 베이스 0.396 m 이동 | `sim/w07/results/wb_rrc.md` | `week07` | 확인 |
| 7 | 베이스 가속 포함 토크 | 3 kg pitch 44.12 N·m | `sim/w07/results/base_torque.md` | `week07` | 확인 |
| 8 | 접촉 발산 원인 = dt | dt 0.5 ms 로 3 kg 9 → 19/20, 수집 100/100 | `sim/w08/results/contact_sweep.md` | `week08` | 확인 |
| 8 | 파지 중 토크 | 3 kg pitch 48.69 N·m (+3.78 손 검산 일치) | `sim/w08/results/grasp_torque.md` | `week08` | 확인 |
| 9 | 도메인 랜덤화 · 민감도 | 동시 성공 100 → 98 → 72/100, 테이블 +12 mm 에서 원기둥 실패(여유 11 mm) | `sim/w09/results/randomize.md` | `week09` | 확인 |
| 9 | 박종진 BC × 랜덤화 | 명령 지연 20 ms 0/25 | `sim/w09/results/bc_eval_pjj.md` | `week09` | 확인 |
| 10 | 토크 결정 자료 · params.yaml · 회귀 | RI85 3 kg pitch 여유 49.1 %, m_max 4.88 kg | `sim/w10/results/torque_decision_w10.md` | `week10` | 확인 |
| 11 | 토크 모드 | 관절 오차 0.745°(같은 게인) → q̇_des 넣으면 0.071° | `sim/w11/results/torque_mode.md` | `week11` | 확인 |
| 11 | 식별 리허설 1축 | J +0.4 % · b +1.2 % · τc −0.3 % (30 s · 2 ms · 14 bit · σ 0.5 N·m) | `sysid/results/sysid_1axis.md` | `week11` | 확인 |
| 11 | 식별 리허설 2관절 | 2단계 J_e +1.2 %, 조건수 1024 vs 5994 (30 s · 2 ms · 14 bit · σ 0.5 N·m) | `sysid/results/sysid_2joint.md` | `week11` | 확인 |
| 12 | 모델 동결 | 3 kg 필요 pitch 48.85 · roll 47.65 N·m, 여유 RI85 48.6 · TQ 143.2 %, 팔 질량 +41.7 % 까지 | `sim/w12/results/freeze_cdr.md` | `cdr-b1` | 확인 |
| 12 | ICD 최종 대조 | 35줄: 일치 20 · 불일치 7 · A팀 확인 필요 8 | `sim/w12/results/icd_check_cdr.md` | `cdr-b1` | 확인 |

## 3 kg 필요 토크(어깨 pitch)가 바뀐 과정

| 주차 | N·m | 새로 넣은 조건 |
|---|---|---|
| 5 | 42.92 | 정적 최악 자세, 짐 @ ee |
| 7 | 44.12 | 베이스 가속 1 m/s² · 1.57 rad/s² |
| 8 | 48.69 | 짐을 파지 중심으로 옮김 · 손가락 0.4 kg (무작위 표본 3,000 자세) |
| 12 | **48.85** | 최악 자세 국소 최적화 — 동결값 |

- 42.92 → 48.85 = +13.8 %. 구동기 결론(3 kg 에서 여유 20 % 이상)은 두 case 모두 그대로

## 다음 사람이 이어받을 때

1. 모델 재빌드 · 회귀: `PJJ=<박종진 저장소> python tools/rebuild_and_test.py` → 20/20 (12/26 새 clone 에서 확인, `sim/w13/results/regression_w13.md`)
2. 값을 바꿀 곳: 구동기 case · 가정값 = `config/params.yaml`, 링크 질량 · 관절 = 박종진 `b1/models/v1` inputs
3. 남은 일: ICD 확인 필요 8줄(`sim/w12/results/icd_check_cdr.md`), 실측 식별(`docs/sysid_plan.md`), 리스크 10개(`docs/cdr/b1_risk_register.md`)
