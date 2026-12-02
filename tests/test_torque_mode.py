# 토크 모드 회귀 테스트 (week11, 함태훈) — sim/w11/w11_common.py (motor + 외부 PD + 중력 FF, 1 kHz)
#   ① 중력 FF 로 검증 ② 정지 유지 ≤ 0.5°  ② FF 없음 처짐 = τ_g/kp (이론, 5 % 이내)  ③ 같은 정지 토크(position 모드와 0.05 N·m 이내)
#   ④ sysid 센서 설정이 params.yaml control.sensor 와 같음(가짜 실측 · 트윈이 같은 값을 쓰는지)
import os,sys,numpy as np,mujoco,pytest
ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,os.path.join(ROOT,"sim","w11")); sys.path.insert(0,os.path.join(ROOT,"sysid"))
os.environ.setdefault("W07_OUT",os.path.join(ROOT,"build","w11_test")); os.environ.setdefault("W07_IMG",os.path.join(ROOT,"build","w11_test"))
from w11_common import load,TorqueCtl,arm_q,arm_d,arm_u,arm_torque,GAINS
Q=np.radians([-90,0,0,0]); DT=0.001
def hold(mode,ff="grav",T=2.0):
    m=load(mode,timestep=DT); d=mujoco.MjData(m); qa=arm_q(m,"left"); d.qpos[qa]=Q; mujoco.mj_forward(m,d); ctl=None
    if mode=="position": d.ctrl[arm_u(m,"left")]=Q
    else: ctl=TorqueCtl(m,load("torque"),ff=ff)
    e=0
    for _ in range(int(T/DT)):
        if ctl: ctl.update(d,np.r_[Q,np.zeros(4)])
        mujoco.mj_step(m,d); e=max(e,np.degrees(np.abs(d.qpos[qa]-Q)).max())
    return e,d.qpos[qa]-Q,arm_torque(m,d,arm_d(m,"left")),m,d

def test_torque_hold(par):
    e,*_=hold("torque"); assert e<=par["regression"]["hold_err_deg_max"]

def test_no_ff_sag_theory():
    e,dq,tau,m,d=hold("torque",ff="none",T=4.0)
    ms=load("torque",timestep=DT); ds=mujoco.MjData(ms); ds.qpos[arm_q(ms,"left")]=Q; mujoco.mj_forward(ms,ds); tg=ds.qfrc_bias[arm_d(ms,"left")][0]
    assert abs(np.degrees(dq[0]))==pytest.approx(abs(np.degrees(tg/GAINS["shoulder_pitch"][0])),rel=0.05)

def test_same_hold_torque_as_position():
    *_,tp,_,_=hold("position"); *_,tt,_,_=hold("torque")
    assert np.abs(tp-tt).max()<=0.05

def test_sensor_matches_params(par):
    from sysid_common import SENSOR
    S=par["control"]["sensor"]
    assert SENSOR["delay_s"]==S["delay_s"] and SENSOR["enc_bits"]==S["enc_bits"] and SENSOR["tau_sigma"]==S["tau_sigma_Nm"]
