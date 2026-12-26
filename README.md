# 캡스톤디자인 — 함태훈 개인 기여 저장소

> 2026학년도 캡스톤디자인 · **홀로노믹 모바일 베이스 기반 전신 휴머노이드 로봇 개발**
> TEAM B / 서브팀 **B1 (모델링 · 시뮬레이션)** · 담당 대학원생 김이겸

| 항목 | 내용 |
|---|---|
| 이름 / 학번 | 함태훈 / 22212334 |
| 팀 / 서브팀 | TEAM B / B1 (모델링 · 시뮬레이션) |
| 주요 도구 | MuJoCo 3.15 · FreeCAD 1.0.2 · cadquery-ocp(OpenCascade) · trimesh · URDF/MJCF/USD · (PC 배정 후) Ubuntu 24.04 · CUDA 12 · Isaac Sim 5.1 · Isaac Lab 2.3.2 |
| 저장소 용도 | 주차별 **개인 기여 로그**, 주차 보고, 학습 정리, 시뮬레이션 코드·결과 보관 |

---

## 주차별 기록 (Weekly Index)

| 주차 | 게이트 | 핵심 목표 | 기여 로그 | 태그 |
|---|---|---|---|---|
| 1주 | – | Isaac Sim / Lab 개요·개념·데모 파악 | [week01](logs/week01.md) | – (저장소 개설 전, 노션으로 대체 인정) |
| 2주 | **SRR (×2)** | MuJoCo 설치 · G1 joint 표 · 2링크 팔 URDF/MJCF 비교 · 관성 실험 · 하체 실측표 | [week02](logs/week02.md) | `week02` |
| 3주 | – | MJCF 심화(default·include·mjSpec attach) · position 액추에이터 계단 응답(kp·kv·armature) · URDF↔MJCF 대응표 · URDF 로딩 옵션 · 파이프라인 그림 | [week03](logs/week03.md) | `week03` |
| 4주 | – | 우리 로봇 STEP → 링크 분할표(9링크, 팔 4-DOF) · 링크별 STL · 질량/관성 표(FreeCAD 1.0.2 일치) · inertial 블록 · v0 URDF(planar 베이스 + 양팔) MuJoCo 로드 · 박종진 관절 표 대조 (STEP·BOM 원본 커밋 금지) | [week04](logs/week04.md) | `week04` |
| 5주 | – | v1(양팔 + 평면 베이스, 박종진 빌드) MJCF 덧붙이기 값 · 근거: 액추에이터 파라미터표(컴파일 kv · 실효 감쇠비), 검증 ① 질량 · ② 정지 유지(중력보상 2방식) · ③ 중력 토크 vs 정격 52 N·m(10/19, 통과) — 검증 5종 통과(④⑤ 박종진), A2 사양 영향 분석, armature 실험, 미러 점검 17항목, 링크 원점 = 관절점, 노트북 재현 · 뷰어 캡처 | [week05](logs/week05.md) | `week05` |
| 6주 | **PDR (×2)** | 관절별 kp · kv 튜닝(고정 kv, armature 반영), 집기 시나리오(박종진 IK + 5차 궤적, 짐 0 ~ 3 kg · 피드포워드 · 베이스 동시) · GIF, 토크 예산표(최소 여유율 3 kg 170 % / RI85 66 %), Isaac Lab 액추에이터표 | [week06](logs/week06.md) | `week06` |
| 7주 | – | 게인 통일(MuJoCo ↔ Isaac 한 벌) · 검증 ② 재기록, 짐 0 · 3 kg 계단응답 · 짐 질량 중력보상 비교(모르는 짐 · FF · 적분 · 추정), 베이스 + 팔 전신 가중 DLS resolved-rate 직선 추종 · GIF, 베이스 가감속 포함 토크 예산 | [week07](logs/week07.md) | `week07` |
| 8주 | – | 그리퍼 · 접촉 모델 분석(solref · solimp · impratio · condim · dt 스윕, seed 1080 발산 원인 = dt → 0.5 ms 로 3 kg 9 → 19/20 · 수집 100/100), 시연 데이터 형식 명세 v1.0 · 검사/변환 도구 · 재생 검증(16/16 차 0), action 관절 vs 끝점 비교, 파지 중 토크 예산(3 kg + 그리퍼 0.9 kg) | [week08](logs/week08.md) | `week08` |
| 9주 | – | 도메인 랜덤화 · 민감도(파라미터 17개 하나씩 ×1 · ×2 + 동시, Top 3 = 테이블 높이 · 손가락 μ · 물체 위치 편향, 경계 이론 일치), 동시 ×1 98 · ×2 72/100, Isaac Lab Event 매핑표, 시스템 식별 계획서, 박종진 BC × 랜덤화(18 → 4/50, BC Top 3 = 테이블 높이 · 지연 · 팔 질량) | [week09](logs/week09.md) | `week09` |
| 10주 | – | 토크 결정 자료(여유율 = (정격 − 필요)/필요 ≥ 20 %, case 2 × 짐 0 ~ 3 kg 전부 통과 · 최소 RI85 49.1 %, m_max RI85 4.88 · TQ 11.04 kg, r_max 3 kg 제한 불필요), `config/params.yaml` 단일 원본 · 회귀 테스트 15 · 재빌드 파이프라인 | [week10](logs/week10.md) | `week10` |
| 11주 | – | 토크 모드(motor + 외부 PD + 중력 FF, 1 kHz) vs position 비교(같은 게인이면 0.745° = 0.745°, q̇_des 넣으면 0.071°, 감쇠 상한 kd < 2M/Δt), 식별 리허설 `sysid/`(1축 J +0.4 %, 2관절 기저 22/26 · 2단계 식별 J_e +1.2 % · 여기 없음 −39 %), 식별 계획서 v0.3, 회귀 19/19 | [week11](logs/week11.md) | `week11` |
| 12주 | **CDR (×2)** | 모델 동결 `cdr-b1`(최악 자세 국소 최적화: 3 kg pitch 48.85 · roll 47.65 N·m, 최소 여유 RI85 48.6 %, m_max RI85 4.85 kg, 팔 질량 +41.7 % 까지 여유), 회귀 20/20, ICD 최종 대조(일치 20 · 불일치 7 · 확인 필요 8), B1 리스크표 · MTR 일정 조건, CDR 슬라이드(자료 1 · 3 · 5) | [week12](logs/week12.md) | `week12` · `cdr-b1` |
| 13주 | – | 1 ~ 12주차 정리([docs/summary.md](docs/summary.md), 태그별 파일 대조 18/18), 재현 회귀 20/20, 1축 식별 × 지연 비교, 리스크 등급 기준 보완 | [week13](logs/week13.md) | `week13` |

전체 누적표는 [`logs/contribution_log.md`](logs/contribution_log.md) 참고.

---

## 폴더 구조

```
.
├── README.md                  ← 지금 이 파일 (주차 인덱스)
├── logs/
│   ├── contribution_log.md    ← 누적 기여 로그 (매주 한 줄 추가)
│   ├── week01.md              ← 주차별 기여 로그 (주차별 1개)
│   ├── week02.md
│   ├── week02_base_measurement.md  ← SRR 하체 실측표 (보류)
│   ├── week03.md
│   ├── week04.md
│   ├── week05.md
│   ├── week06.md
│   ├── week07.md
│   ├── week08.md
│   ├── week09.md
│   ├── week10.md
│   ├── week11.md
│   ├── week12.md
│   └── week13.md
├── reports/                   ← 제출한 주간활동보고서(docx) 사본
├── notes/                     ← 학습 정리
│   ├── 01_isaac_install.md    (Isaac Sim/Lab 설치, 노션 기준)
│   ├── 02_isaaclab_core_concepts.md
│   ├── 03_isaaclab_demos.md
│   ├── 04_g1_arm_joints.md    (G1 어깨·팔꿈치 joint 표)
│   ├── 05_urdf_mjcf_mapping.md          (URDF ↔ MJCF 속성 대응표)
│   ├── 06_mjcf_actuator_step_response.md (액추에이터 · 계단 응답 · 구술)
│   ├── 07_mjcf_structure_urdf_loading.md (MJCF 구성 · include · attach · URDF 로딩 옵션)
│   ├── 08_step_to_urdf_inertial_procedure.md (STEP → STL · 질량 · 관성 → URDF inertial 변환 절차서)
│   ├── 09_our_robot_link_split_v0.md     (우리 로봇 링크 분할 · 질량 · 관성 · 관절 원점 · v0 URDF)
│   ├── 10_v1_mjcf_actuator_sensor_validation.md (v1 MJCF 덧붙이기 · 액추에이터 근거 · qfrc_bias · armature · 검증 ①②③)
│   ├── 11_trajectory_tracking_torque_budget.md (kp · kv 튜닝 · 집기 궤적 추종 · 토크 예산 · Isaac 액추에이터)
│   ├── 12_wholebody_rrc_payload_comp.md (게인 통일 · 짐 질량 중력보상 · 전신 resolved-rate · 베이스 가감속 토크)
│   ├── 13_contact_model_dataset_action.md (solref · solimp · 마찰 · 발산 원인, 데이터 형식, action 형식)
│   ├── 14_domain_randomization_sensitivity_bc.md (도메인 랜덤화 · 민감도 · BC 공변량 이동 · Isaac Event · CDR 강건성 초안)
│   ├── 15_torque_mode_sysid.md (암시 vs 명시 PD · 감쇠 상한 · 식별 회귀 · 여기 궤적 · 조건수 · 11주차 구술)
│   └── 16_cdr_freeze_icd.md (게이트 근거 · 최악 자세 최적화 · ICD · 12주차 구술)
├── config/                   ← params.yaml(단일 원본: case · 가정값 · 플래그 · 회귀 기준 · 토크 모드 · 센서) + params.py
├── tests/                    ← pytest 회귀(검증 5 · 토크 · 토크 모드), tools/rebuild_and_test.py 가 실행
├── sysid/                    ← week11: 식별 리허설(가짜 실측 · 1축 · 2관절), results/
├── sim/
│   ├── w13/                   ← week13: 1 ~ 12주차 정리 대조 · 1축 식별 × 지연, results/
│   ├── w12/                   ← week12: CDR 동결(최악 자세 최적화 · BOM 질량 여유) · ICD 최종 대조 · 검증 5종 값, results/
│   ├── w11/                   ← week11: 토크 모드 인터페이스(w11_common.TorqueCtl) · position vs torque 비교, results/
│   ├── w10/                   ← week10: 토크 결정 자료 · m_max · r_max · 시나리오 스윕 · 파이프라인 시연, results/
│   ├── w09/                   ← week09: randomize.py(랜덤화 · 민감도) · randomize_report.py · w09_clearance.py · bc_baseline.py(BC 평가 하네스), results/ (박종진 552614e scenarios/ 사용)
│   ├── w08/                   ← week08: 접촉 스윕 · seed 1080 원인 표 · 데이터 형식 v1.0 검사/변환(b1_dataset.py) · 재생 검증 · action 형식 비교 · 파지 토크 예산, results/ (박종진 week08 scenarios/ 사용)
│   ├── w07/                   ← week07: 게인 통일 · 중력보상 비교 · 전신 resolved-rate · 베이스 가속 토크, wb_jac.py, proposal/(빌드 패치), results/, b1_snapshot/(패치 빌드 사본)
│   ├── w06/                   ← week06: kp · kv 튜닝 · 집기 시나리오 · 토크 예산표 · docs/actuator_params.md, results/, b1_snapshot/(박종진 d6d6304 사본)
│   ├── v1/                    ← week05: B1 공용 v1 위 함태훈 몫 — 액추에이터표 · 검증 ①②③ · armature · 미러 점검 스크립트, results/, handoff/(박종진 전달), b1_snapshot/(재현용 사본)
│   ├── robot_v1/              ← week05: 링크 원점 = 관절점 메시 · 관성 (link_inertials_v1.json)
│   ├── robot/                 ← 우리 로봇 v0: linkmap · 질량 CSV · inertial · meshes · our_robot_v0.urdf → robot.xml → robot_actuated.xml → scene.xml
│   ├── test_cad/              ← 손계산 정답이 있는 테스트 STEP 결과 (STEP 은 make_test_step.py 로 생성)
│   ├── urdf/                  ← URDF 모델 (two_link_arm.urdf, G1 inertial 예)
│   ├── mjcf/                  ← MJCF 모델 (two_link_arm.xml, two_link_arm_v2.xml + scene.xml, arm_on_base.xml)
│   ├── scripts/               ← 실험 스크립트·결과 (compare_urdf_mjcf.py, step_response.py, attach_arm_to_base.py)
│   └── configs/               ← 환경/로봇 설정 파일
├── assets/screenshots/weekNN/ ← 실행 확인 스크린샷 (주차별 폴더)
└── docs/
    ├── GIT_RULES.md           ← 저장소 운영 규칙 (커밋·태그)
    ├── summary.md             ← 1 ~ 12주차 정리표 (week13, 여기부터 읽으면 됨)
    ├── dataset_spec.md        ← B1 시연 데이터 형식 명세 v1.0 (week08)
    ├── isaaclab_event_mapping.md ← 랜덤화 → Isaac Lab EventTerm 매핑표 (week09)
    ├── sysid_plan.md          ← 실기 시스템 식별 계획서 v0.1 (week09)
    ├── pipeline_cad_urdf_mjcf.png  ← CAD → URDF → MJCF 파이프라인 그림 (.dot 원본)
    └── templates/weekly_report_template.md
```

---

## 운영 규칙 요약 (상세: [docs/GIT_RULES.md](docs/GIT_RULES.md))

1. **매주 기여 로그 필수** — 로그가 없는 주차는 평가 항목 ④(문서화)가 **척도 1(3점)** 로 처리됨.
2. **주차별 태그** — 그 주 작업을 마감하면 `weekNN` 태그 (예: `week02`, `week10`).
3. **재현 가능하게** — 보고서에는 수치 · 파일 경로 · 실행 명령 · 태그를 함께 적는다 (척도 4 기준).
4. **스크린샷·로그는 `assets/screenshots/weekNN/`** 에, 파일명은 `weekNN_내용.jpg`(또는 .png).
