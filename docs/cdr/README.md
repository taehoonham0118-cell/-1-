# CDR B1 자료 — 함태훈 담당 (week12, 동결 태그 `cdr-b1`)

| CDR 순서 | 내용 | 파일 |
|---|---|---|
| 1 | 모델 구성 · 가정값 표(출처 · 불확실도) · 검증 5종 · 회귀 | `CDR_B1_함태훈_자료1_3_5.pptx` 2 ~ 4쪽, `config/params.yaml`, `sim/w12/results/validate5_cdr.json`, `regression_cdr.md` |
| 3 | 토크 예산과 결정(어깨 case · 짐 / 도달 제한 · 손목 · BOM 질량 여유) | 5 ~ 6쪽, `sim/w12/results/freeze_cdr.md` |
| 5 | 강건성 Top 3 · 제어 주기 · 지연 · 토크 모드 | 7 ~ 8쪽, `sim/w09/results/randomize.md`, `sim/w11/results/torque_mode.md` |
| 7 (공동) | B1 리스크 · MTR 일정 조건 | 9쪽, [`b1_risk_register.md`](b1_risk_register.md) |
| 12주차 산출물 | ICD 최종 대조표 (일치 20 · 불일치 7 · A팀 확인 필요 8) | `sim/w12/results/icd_check_cdr.md` |

- 박종진 담당: 자료 2(작업공간 · 전신 IK) · 4(시나리오 · 데이터 · BC) · 6(트윈 API · Isaac 명세) — 합칠 때 이 pptx 뒤에 붙이거나 순서대로 끼움
- 동결: `config/params.yaml` freeze 블록. 결정 미수령 → 기본값(a2_doc · 4-DOF · 3 kg · 제한 꺼짐)으로 동결. **최악 자세는 국소 최적화로 고정**(pitch 48.69 → 48.85, roll 46.71 → 47.65 N·m)
- 재현: `python tools/rebuild_and_test.py` (20/20) · `python sim/w12/w12_freeze.py` · `python sim/w12/w12_icd_check.py` · `python sim/w12/w12_validate_values.py`
