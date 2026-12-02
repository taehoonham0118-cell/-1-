# 함태훈 week11 공통: 팔 관절 토크 모드(motor + 외부 PD + 중력보상 FF) — 박종진 v1 빌드(b1.xml)를 디스크에서 고치지 않고 메모리에서 바꿈
#   position 모드(암시적, 9주차까지) : <position kp kv> — 시뮬이 매 스텝 내부에서 PD 를 풀고(implicitfast = kv 항 암시 적분),
#                                     중력은 body gravcomp + actuatorgravcomp 로 「모델이 아는 만큼 정확히」 상쇄 (Isaac ImplicitActuator 와 같은 구분)
#   torque 모드(명시적, 11주차)     : <motor> + 이 파일의 TorqueCtl — 관절 루프 1 kHz(ZOH)에서 τ = kp(q_des − q) + kd(q̇_des − q̇) + τ_ff,
#                                     τ_ff = 제어기 모델의 중력 토크 g(q)(qfrc_bias, q̇ = 0), 구동기 피크(joint actuatorfrcrange)에서 포화 (Isaac IdealPDActuator)
#   gravcomp 속성은 torque 모드에서 전부 지움(시뮬이 공짜로 중력을 지워 주면 안 됨) → 중력은 제어기 FF 로만 보상
#   게인 = 같은 kp · kv(통일 게인 pitch 400·31 / roll 350·27.5 / yaw 300·15 / elbow 300·11, actuator_params.json joint_gains) → 두 모드 차이 = 구현 방식만
#   plant 마찰: frictionloss [N·m](쿨롱) · damping [N·m·s/rad](점성) 을 컴파일 후 m.dof_* 로 넣음 — 제어기 모델은 모름(실기와 같은 조건)
import os,sys,re,numpy as np,mujoco
HERE=os.path.dirname(os.path.abspath(__file__)); ROOT=os.path.dirname(os.path.dirname(HERE))
PJJ=os.environ.get("PJJ",os.path.join(ROOT,"..","PJJ0337"))
os.environ.setdefault("B1_V1",os.path.join(PJJ,"b1","models","v1"))          # 공용 v1 빌드(10주차 동결 전 기준)
os.environ.setdefault("W07_OUT",os.path.join(HERE,"results")); os.environ.setdefault("W07_IMG",os.path.join(ROOT,"assets","screenshots","week11"))
sys.path.insert(0,os.path.join(ROOT,"sim","w07"))
import w07_common as W7
from w07_common import ARM,SIDES,G,arm_q,arm_d,arm_u
OUT=os.environ["W07_OUT"]; IMG=os.environ["W07_IMG"]; os.makedirs(OUT,exist_ok=True); os.makedirs(IMG,exist_ok=True)
GAINS=W7.GAINS                                                              # {joint: (kp, kv)}

def to_torque_xml(x,sides=SIDES):
    """b1.xml 문자열: 팔 position → motor, gravcomp 제거. 베이스 velocity · 손가락은 그대로"""
    x=x.replace(' gravcomp="1"',"").replace(' actuatorgravcomp="true"',"")
    for s in sides:
        for a in ARM:
            x,n=re.subn(r'<position class="\w+" name="%s_%s" joint="%s_%s_joint" kp="[\d.]+" kv="[\d.]+" />'%(s,a,s,a),
                        '<motor name="%s_%s" joint="%s_%s_joint" />'%(s,a,s,a),x); assert n==1,(s,a)
    return x                                                                # 포화 = joint actuatorfrcrange(피크 381.7 · 181.5) 그대로

def load(mode="position",payload=0.0,payload_gc=0.0,timestep=None,**kw):
    """w07 load 와 같은 장면(scene.xml) — mode='torque' 면 팔 motor · gravcomp 없음"""
    a=W7.assets(); x=W7.edit_b1(a["b1.xml"].decode("utf-8"),payload=payload,payload_gc=payload_gc if mode=="position" else 0.0,**kw)
    if mode=="torque": x=to_torque_xml(x)
    a["b1.xml"]=x.encode("utf-8")
    m=mujoco.MjModel.from_xml_string(open(os.path.join(W7.V1,"mjcf","scene.xml"),encoding="utf-8").read(),assets=a)
    if timestep: m.opt.timestep=timestep
    return m

def set_plant_friction(m,coulomb=0.0,viscous=None,sides=SIDES):
    """plant(실제 로봇 역할)의 팔 관절 마찰 — 쿨롱 frictionloss [N·m], 점성 damping [N·m·s/rad](None = 빌드값 0.5 유지)"""
    for s in sides:
        for a in ARM:
            j=m.joint(f"{s}_{a}_joint").id; dof=m.jnt_dofadr[j]; m.dof_frictionloss[dof]=coulomb
            if viscous is not None: m.dof_damping[dof]=viscous

class TorqueCtl:
    """외부 PD + 중력보상 FF (관절 루프). m_ctl = 제어기가 아는 모델(보통 짐 모름) — plant 와 같은 구조여야 qpos 를 그대로 넘길 수 있음
       ff: 'grav'(기본) | 'none'(PD 만) | 'id'(중력 + 관성 · 코리올리 = 역동역학, q̈_des 필요)
       sense(d) → (qpos, qvel) 측정 모델(지연 · 양자화) 을 끼울 자리 — 기본은 참값"""
    def __init__(s,m_plant,m_ctl,sides=SIDES,ff="grav",gains=GAINS,sense=None):
        s.m=m_plant; s.mc=m_ctl; s.dc=mujoco.MjData(m_ctl); s.ff=ff; s.sense=sense
        s.u=np.concatenate([arm_u(m_plant,x) for x in sides]); s.qa=np.concatenate([arm_q(m_plant,x) for x in sides])
        s.da=np.concatenate([arm_d(m_plant,x) for x in sides]); s.qac=np.concatenate([arm_q(m_ctl,x) for x in sides]); s.dac=np.concatenate([arm_d(m_ctl,x) for x in sides])
        s.kp=np.array([gains[a][0] for _ in sides for a in ARM]); s.kd=np.array([gains[a][1] for _ in sides for a in ARM])
        jid=[m_plant.joint(f"{x}_{a}_joint").id for x in sides for a in ARM]; s.lim=m_plant.jnt_actfrcrange[jid,1]
        s.tau=np.zeros(len(s.u)); s.tff=np.zeros(len(s.u)); s.sat=0
    def gravity(s,qpos):
        dc=s.dc; dc.qpos[:]=qpos[:s.mc.nq]; dc.qvel[:]=0; mujoco.mj_forward(s.mc,dc); return dc.qfrc_bias[s.dac].copy()
    def inv_dyn(s,qpos,qvel,qacc_arm):
        dc=s.dc; dc.qpos[:]=qpos[:s.mc.nq]; dc.qvel[:]=0; dc.qvel[s.dac]=qvel; dc.qacc[:]=0; dc.qacc[s.dac]=qacc_arm
        mujoco.mj_inverse(s.mc,dc); return dc.qfrc_inverse[s.dac].copy()
    def update(s,d,q_des,qd_des=None,qdd_des=None):
        qpos,qvel=(d.qpos,d.qvel) if s.sense is None else s.sense(d)
        q=qpos[s.qa]; dq=qvel[s.da]; qd_des=np.zeros_like(q) if qd_des is None else qd_des
        if s.ff=="grav": s.tff=s.gravity(qpos)
        elif s.ff=="id": s.tff=s.inv_dyn(qpos,qd_des,np.zeros_like(q) if qdd_des is None else qdd_des)
        else: s.tff=np.zeros_like(q)
        t=s.kp*(np.asarray(q_des)-q)+s.kd*(qd_des-dq)+s.tff
        s.sat+=int(np.any(np.abs(t)>s.lim)); s.tau=np.clip(t,-s.lim,s.lim); d.ctrl[s.u]=s.tau; return s.tau

def arm_torque(m,d,dofs):
    """관절 구동 토크(측정값 역할) = qfrc_actuator — position 모드는 PD + actuatorgravcomp 보상분, torque 모드는 motor 출력"""
    return d.qfrc_actuator[dofs].copy()
