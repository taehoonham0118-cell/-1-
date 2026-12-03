# week12 | 검증 5종 실제 값(동결 모델) — tests/test_validation5.py 와 같은 정의, 테스트는 통과 여부만 남기므로 CDR 표용 값을 따로 기록 (함태훈)
#   출력: results/validate5_cdr.json     실행: python sim/w12/w12_validate_values.py (~5 s)
import os,sys,json,itertools,numpy as np,mujoco
HERE=os.path.dirname(os.path.abspath(__file__)); ROOT=os.path.dirname(os.path.dirname(HERE))
PJJ=os.environ.get("PJJ",os.path.join(ROOT,"..","PJJ0337")); V1=os.environ.get("B1_V1",os.path.join(PJJ,"b1","models","v1"))
sys.path.insert(0,os.path.join(V1,"scripts")); from v1_mjio import load_model
sc=os.path.join(V1,"mjcf","scene.xml"); mb=load_model(sc); ms=load_model(sc,strip_gravcomp=True)
ARM=["shoulder_pitch","shoulder_roll","shoulder_yaw","elbow"]
def adr(m,s): return np.array([m.jnt_qposadr[m.joint(f"{s}_{a}_joint").id] for a in ARM])
R={}
R["mass_kg"]=float(ms.body_mass.sum())
m=mb; d=mujoco.MjData(m); qa=adr(m,"left"); q=np.array([-np.pi/2,0,0,0]); d.qpos[qa]=q; mujoco.mj_forward(m,d)
for i,a in enumerate(ARM): d.ctrl[m.actuator(f"left_{a}").id]=q[i]
e=0.0
for _ in range(int(5.0/m.opt.timestep)): mujoco.mj_step(m,d); e=max(e,float(np.degrees(np.abs(d.qpos[qa]-q)).max()))
R["hold_err_deg"]=e
m=ms; d=mujoco.MjData(m); da=np.array([m.jnt_dofadr[m.joint(f"left_{a}_joint").id] for a in ARM]); ee=m.site("left_ee").id
jid=[m.joint(f"left_{a}_joint").id for a in ARM]; lo,hi=m.jnt_range[jid,0],m.jnt_range[jid,1]
grids=[np.radians(np.arange(np.ceil(np.degrees(lo[i])/15)*15,np.degrees(hi[i])+1e-6,15)) for i in range(4)]; w=np.zeros(4)
for qq in itertools.product(*grids):
    d.qpos[:]=0; d.qpos[qa]=qq; mujoco.mj_forward(m,d); jp=np.zeros((3,m.nv)); mujoco.mj_jacSite(m,d,jp,None,ee); w=np.maximum(w,np.abs(d.qfrc_bias[da]+3*9.81*jp[2,da]))
R["grav3kg_ee_Nm"]=w.round(2).tolist()
floor=[i for i in range(m.ngeom) if m.geom_type[i]==mujoco.mjtGeom.mjGEOM_PLANE]; bad=0; n=0
for s in ("left","right"):
    for a in ARM:
        j=m.joint(f"{s}_{a}_joint").id
        for x in np.arange(m.jnt_range[j,0],m.jnt_range[j,1]+1e-9,np.radians(1.0)):
            d.qpos[:]=m.qpos0; d.qpos[m.jnt_qposadr[j]]=x; mujoco.mj_forward(m,d); n+=1
            bad+=sum(1 for c in d.contact[:d.ncon] if c.geom1 not in floor and c.geom2 not in floor)
R["self_contacts"]=bad; R["sweep_poses"]=n
L=adr(m,"left"); Rr=adr(m,"right"); eL=m.site("left_ee").id; eR=m.site("right_ee").id; rng=np.random.default_rng(1); mx=0.0
for _ in range(200):
    qq=lo+(hi-lo)*rng.random(4); d.qpos[:]=m.qpos0; d.qpos[L]=qq; d.qpos[Rr]=qq; mujoco.mj_forward(m,d)
    a,b=d.site_xpos[eL],d.site_xpos[eR]; mx=max(mx,abs(a[0]-b[0])*1e3,abs(a[2]-b[2])*1e3,abs(a[1]+b[1])*1e3)
R["mirror_mm"]=mx
os.makedirs(os.path.join(HERE,"results"),exist_ok=True); json.dump(R,open(os.path.join(HERE,"results","validate5_cdr.json"),"w"),indent=1); print(R)
