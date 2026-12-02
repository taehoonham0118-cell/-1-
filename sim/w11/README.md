# week11 — 토크 모드 전환 (함태훈, B1)

| 파일 | 내용 |
|---|---|
| `w11_common.py` | **토크 모드 인터페이스**: `to_torque_xml()`(팔 position → motor, gravcomp 제거 — 디스크 b1.xml 은 그대로), `load(mode)`, `TorqueCtl`(외부 PD + 중력 FF, 1 kHz ZOH, 피크 포화), `set_plant_friction()` |
| `w11_torque_mode.py` | E1 정지 유지 · E2 7주차 직선 추종 · E3 집기 1회 · E4 명시 PD 감쇠 상한 → `results/torque_mode.{md,json}`, `assets/screenshots/week11/week11_torque_mode.png` (~20 s) |
| `results/regression_week11.md` | `tools/rebuild_and_test.py` 결과 19/19 (검증 5 + 토크 10 + 토크 모드 4) |

## 트윈 API `torque` 모드 연결 (박종진 `twin/` 용)

```python
from w11_common import load, TorqueCtl
m = load("torque")                 # 플랜트(실제 로봇 역할): 팔 motor, gravcomp 없음
ctl = TorqueCtl(m, load("torque"), ff="grav")   # 제어기 모델(짐 모름) — ff: grav | none | id
tau = ctl.update(d, q_des, qd_des)  # 1 kHz 마다. 8개 = left pitch·roll·yaw·elbow, right 같은 순서. d.ctrl 에 바로 씀
```

- 단위: q [rad], q̇ [rad/s], kp [N·m/rad], kd [N·m·s/rad], τ [N·m]. 게인 기본 = 통일 게인(`actuator_params.json` joint_gains)
- τ = clip(kp(q_des − q) + kd(q̇_des − q̇) + τ_ff, ±피크), τ_ff = 제어기 모델 g(q) (qfrc_bias, q̇ = 0). 측정 토크 = `qfrc_actuator`(클립 후)
- `sense(d) → (qpos, qvel)` 자리에 지연 · 양자화 모델을 끼움(기본 = 참값)

## 결과 요약 (`results/torque_mode.md`)

- 같은 게인이면 torque(q̇_des = 0) = position: 직선 추종 관절 오차 **0.745° = 0.745°**, 집기 4.16 vs 4.20° → 「암시 vs 명시」 차이는 1 kHz 에서 거의 없음
- 차이는 **속도 기준**: position 액추에이터는 −kv·q̇(목표 속도 없음) → torque 에 q̇_des 를 넣으면 0.745 → **0.071°**, 집기 seed 6(3 kg) 4.20 → **1.16°**, 둘 다 성공
- FF 없음 처짐 pitch 3.63° = 이론 τ_g/kp = 25.40/400 → 3.64°. 3 kg 모름 2.50° = 17.51/400 → 2.51°
- 쿨롱 마찰 2 N·m(가정): 관절 오차 position 1.04° · torque 0.38°
- 명시 PD 감쇠 상한 kd < 2M/Δt (elbow M 0.1585 → 1 ms 317 · 2 ms 158): 2 ms 에서 kd 154 부터 position 과 갈라지고 440 에서 발산. position(암시 적분)은 같은 kd 에서 안정
