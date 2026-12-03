# ICD 최종 대조표 — 동결 모델(cdr-b1) vs A팀 입력 (week12, 함태훈) — 자동 생성 `sim/w12/w12_icd_check.py`

기준: STEP 1부(양팔 · 상판, 10월 수령) · A2 구동기 사양서(10/19 판) · 팀장 결정(10/14 · 10/16 · 11/19). **A팀 최신 도면 · BOM 은 12/3 기준 미수령** → 질량은 STEP 대비만, BOM 열은 「확인 필요」

## 요약: 일치 **20** · 불일치 **7** · A팀 확인 필요 **8** (총 35줄)

| 구분 | 항목 | 모델(동결) | 기준 | 판정 | 비고 |
|---|---|---|---|---|---|
| 이름 | 링크 이름 규칙 | 15개 | ICD 4 `{side}_{부위}_{운동}_link` | 일치 | 보조 프레임 2개(odom · cad_frame)는 링크 아님(질량 0 · 0.001 kg 더미) |
| 이름 | 관절 이름 규칙 | 11개 (팔 8 + 베이스 3) | ICD 4 `…_joint`, 베이스 planar 분해(C8) | 일치 |  |
| 질량 | left_shoulder_pitch_link | 4.396 kg | STEP 4.396 kg | 일치 | 차 0.00 % · BOM 미수령 |
| 질량 | left_shoulder_roll_link | 4.170 kg | STEP 4.170 kg | 일치 | 차 0.00 % · BOM 미수령 |
| 질량 | left_shoulder_yaw_link | 3.336 kg | STEP 3.336 kg | 일치 | 차 0.00 % · BOM 미수령 |
| 질량 | left_elbow_link | 2.268 kg | STEP 2.268 kg | 일치 | 차 0.00 % · BOM 미수령 |
| 질량 | right_shoulder_pitch_link | 4.396 kg | STEP 4.396 kg (왼팔 거울) | 일치 | 차 0.00 % · BOM 미수령 |
| 질량 | right_shoulder_roll_link | 4.170 kg | STEP 4.170 kg (왼팔 거울) | 일치 | 차 0.00 % · BOM 미수령 |
| 질량 | right_shoulder_yaw_link | 3.336 kg | STEP 3.336 kg (왼팔 거울) | 일치 | 차 0.00 % · BOM 미수령 |
| 질량 | right_elbow_link | 2.268 kg | STEP 2.268 kg (왼팔 거울) | 일치 | 차 0.00 % · BOM 미수령 |
| 질량 | torso_link | 12.063 kg | STEP RI85 고정측 4.063 kg + box 8 kg(C2 가정) | **A팀 확인 필요** | 몸통 CAD 없음 — box 가정 |
| 질량 | base_link | 30.000 kg | 하체 30 kg 가정(C1, 실측 보류) | **A팀 확인 필요** |  |
| 질량 | base_plate_link | 3.690 kg | 상판 STEP 3.69 kg | 일치 |  |
| 질량 | left_gripper_link | 0.500 kg | 그리퍼 0.5 kg box(S14, 사양 미수령) | **A팀 확인 필요** |  |
| 질량 | 총질량 | 75.097 kg | 기획서 ≤ 80 kg | 일치 | 하체 · 몸통 · 그리퍼 가정 포함 |
| 관절 원점 | left_shoulder_pitch_joint | 축 [0.0, 1.0, 0.0] · 원점 [0.0, 169.8, 1200.0] mm | RI85 제작건:1 출력 디스크 실측(STEP) | 일치 | 축 각도차 0.00° · 축선 거리 0.0 mm |
| 관절 원점 | left_shoulder_roll_joint | 축 [1.0, 0.0, 0.0] · 원점 [0.0, 277.7, 1180.0] mm | RI85 제작건:2 출력 디스크 실측(STEP) | 일치 | 축 각도차 0.01° · 축선 거리 0.1 mm |
| 관절 원점 | left_shoulder_yaw_joint | 축 [0.0, 0.0, 1.0] · 원점 [0.0, 277.7, 997.7] mm | RI85 제작건:3 출력 디스크 실측(STEP) | **불일치** | 축 각도차 1.37° · 축선 거리 2.2 mm — 공칭(직교 · 거울) 채택, A1 편차 회신 대기(S9) |
| 관절 원점 | left_elbow_joint | 축 [1.0, -0.0, 0.0] · 원점 [0.0, 277.7, 903.9] mm | RI85 제작건:4 출력 디스크 실측(STEP) | **불일치** | 축 각도차 1.37° · 축선 거리 0.9 mm — 공칭(직교 · 거울) 채택, A1 편차 회신 대기(S9) |
| 관절 원점 | right_shoulder_pitch_joint | 축 [0.0, 1.0, 0.0] · 원점 [0.0, -169.8, 1200.0] mm | RI85 제작건:6 출력 디스크 실측(STEP) | 일치 | 축 각도차 0.00° · 축선 거리 0.0 mm |
| 관절 원점 | right_shoulder_roll_joint | 축 [-1.0, 0.0, 0.0] · 원점 [0.0, -277.7, 1180.0] mm | RI85 제작건:5 출력 디스크 실측(STEP) | 일치 | 축 각도차 0.01° · 축선 거리 0.1 mm |
| 관절 원점 | right_shoulder_yaw_joint | 축 [0.0, 0.0, -1.0] · 원점 [0.0, -277.7, 997.7] mm | RI85 제작건:7 출력 디스크 실측(STEP) | **불일치** | 축 각도차 1.37° · 축선 거리 7.5 mm — 공칭(직교 · 거울) 채택, A1 편차 회신 대기(S9) |
| 관절 원점 | right_elbow_joint | 축 [1.0, 0.0, 0.0] · 원점 [0.0, -277.7, 903.9] mm | RI85 제작건:8 출력 디스크 실측(STEP) | **불일치** | 축 각도차 1.37° · 축선 거리 7.4 mm — 공칭(직교 · 거울) 채택, A1 편차 회신 대기(S9) |
| 좌표계 | base_link 축 | REP-103 (x 전방 · y 좌 · z 상) | ICD 3.1 | 일치 |  |
| 좌표계 | CAD → base 전방 방향 | +z_CAD = 전방(cad_to_base 고정 변환 1개) | A1 정면 확정 | **A팀 확인 필요** | S7 가정 — 바뀌면 cad_to_base.R 한 줄 |
| 좌표계 | 영점 · 축 부호 | 팔 내린 자세 + 팔꿈치 전방 굽힘, 안 A 거울 | 팀장 10/14 · 10/16 확정 | 일치 | 구동기 출력과 반대 4관절은 B2 드라이버에서 부호 반전 |
| 좌표계 | 센서 프레임(IMU · 카메라) | 없음 | ICD 4 센서 배치 | **A팀 확인 필요** | 위치 미수령 |
| 구동기 | shoulder_pitch | TQ 정격 118.8 / 피크 381.7 N·m (case a2_doc) | STEP = RI85 × 8 · A2 사양서 10/19 판 | **불일치** | A2 사양서 case(어깨 TQ) — STEP 은 RI85. 팀장 확정 대기, 두 case 모두 20 % 통과(동결 freeze_cdr.md) |
| 구동기 | shoulder_roll | TQ 정격 118.8 / 피크 381.7 N·m (case a2_doc) | STEP = RI85 × 8 · A2 사양서 10/19 판 | **불일치** | A2 사양서 case(어깨 TQ) — STEP 은 RI85. 팀장 확정 대기, 두 case 모두 20 % 통과(동결 freeze_cdr.md) |
| 구동기 | shoulder_yaw | TQ 정격 118.8 / 피크 381.7 N·m (case a2_doc) | STEP = RI85 × 8 · A2 사양서 10/19 판 | **불일치** | A2 사양서 case(어깨 TQ) — STEP 은 RI85. 팀장 확정 대기, 두 case 모두 20 % 통과(동결 freeze_cdr.md) |
| 구동기 | elbow | RI85 정격 72.6 / 피크 181.5 N·m (case a2_doc) | STEP = RI85 × 8 · A2 사양서 10/19 판 | 일치 |  |
| 구동기 | armature | 0.219 (어깨) · 0.098 (팔꿈치) kg·m² | A2 로터 관성(기어열 미포함) | **A팀 확인 필요** | 기어열 관성 → 식별 리허설 E6 으로 측정 예정 |
| 구동기 | 마찰 · 감쇠 | frictionloss 0.0 · damping 0.5 | 실측(다이나모, S4) | **A팀 확인 필요** | sysid_plan v0.3 E5 |
| 통신 | 관절 ↔ 드라이버 주소(CAN ID 등) | 모델에 없음(이름만) | A2 · B2 통신 규약 | **A팀 확인 필요** | 트윈 API 메시지 필드는 ICD 이름 사용(박종진 twin_interface) |
| 통신 | 제어 주기 | 관절 1 kHz · WBC 500 Hz · 계획 50 Hz (params.yaml control) | 기획서 | 일치 | 지연 한계 = 박종진 11주차 실험 대기 |

- 불일치는 모두 「알고 고른 차이」: 관절 4개 = CAD 편차(1.37° · 최대 7.5 mm)를 공칭(직교 · 거울)으로 둠(팀장 10/14), 구동기 = 어깨 case 미확정(두 case 모두 토크 통과)
- A팀 회신이 오면: 질량 · 관절은 박종진 `inputs/*.json`, case · 가정값은 `config/params.yaml` 한 줄 → `python tools/rebuild_and_test.py`
