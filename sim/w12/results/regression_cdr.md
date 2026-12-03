# 회귀 요약 (자동 생성 — tools/rebuild_and_test.py)

- 일시 2026-12-02 23:50 · params `config/params.yaml` · shoulder_case **a2_doc** · payload_limit False · reach_limit False
- 빌드: 박종진 build_v1.py (B1_A2_CASE=a2_doc) · b1.xml md5 b4a314ad5c (저장소 원본과 같음)
- pytest: **20 passed in 4.82s**

| 테스트 | 결과 |
|---|---|
| test_torque.py::test_margin_definition | PASSED |
| test_torque.py::test_need_regression | PASSED |
| test_torque.py::test_both_cases_pass_at_target[a2_doc] | PASSED |
| test_torque.py::test_both_cases_pass_at_target[cad_ri85] | PASSED |
| test_torque.py::test_configured_case_with_flags | PASSED |
| test_torque.py::test_mmax_regression_and_linear[TQ-a2_doc] | PASSED |
| test_torque.py::test_mmax_regression_and_linear[RI85-cad_ri85] | PASSED |
| test_torque.py::test_payload_limit_flag | PASSED |
| test_torque.py::test_reach_limit_flag | PASSED |
| test_torque.py::test_hand_check_slope | PASSED |
| test_torque.py::test_frozen_worst_need | PASSED |
| test_torque_mode.py::test_torque_hold | PASSED |
| test_torque_mode.py::test_no_ff_sag_theory | PASSED |
| test_torque_mode.py::test_same_hold_torque_as_position | PASSED |
| test_torque_mode.py::test_sensor_matches_params | PASSED |
| test_validation5.py::test_1_mass | PASSED |
| test_validation5.py::test_2_hold_forward | PASSED |
| test_validation5.py::test_3_gravity_torque | PASSED |
| test_validation5.py::test_4_range_sweep_no_self_collision | PASSED |
| test_validation5.py::test_5_mirror | PASSED |
