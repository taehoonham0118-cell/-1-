# sysid 리허설 ② 어깨 pitch + 팔꿈치 2관절 — 질량 · COM(1차 모멘트) · 관성 · 마찰 (week11, 함태훈)
#   plant = 공용 v1 토크 모드(w11_common.load("torque")) + 「참」 마찰(pitch τc 3.0 · b 0.8, elbow τc 1.5 · b 0.5 — 가정, 모델 공칭 0 · 0.5 와 다르게)
#           베이스 고정(식별은 베이스를 묶고 함), roll · yaw = 0 유지(PD), 오른팔 영점 유지. 외부 PD + 중력 FF(식별 전 공칭 모델) 1 kHz, 시뮬 0.5 ms
#   회귀: τ = Y(q, q̇, q̈) π,  π = [그룹1(pitch · roll · yaw 링크 강체) 10, 그룹2(elbow 링크 + 그리퍼) 10] + 관절별 [armature, b, τc] × 2 = 26
#         10 = [m, m·c (3), 원점 기준 관성 Ixx Iyy Izz Ixy Ixz Iyz] (그룹 프레임 = pitch 링크 · elbow 링크 body 프레임)
#         Y 의 열은 MuJoCo 역동역학(mj_inverse)이 π 에 정확히 선형이라는 성질로 수치 계산: Y_j = τ(π0 + e_j) − τ(π0)
#         식별 불가능한 조합(축 방향 성분 등) → SVD 로 기저 파라미터 r 개만(최소 노름 최소자승)
#   비교: (a) 푸리에 여기(관절당 5고조파, f0 0.1 Hz, 후보 중 조건수 최소) vs (b) 여기 없음(집기 같은 점 사이 5차 이동)
#   평가: 조건수, 중력 토크 예측 오차(작업 범위 격자 — COM 이 맞았는지), elbow 그룹 1차 모멘트 · COM(질량은 저울로 안다고 가정) 오차, 마찰, 검증 궤적 토크 RMS
#   출력: sysid/results/sysid_2joint.{md,json}, assets/screenshots/week11/week11_sysid.png      실행: python sysid/sysid_2joint.py (~2 분)
import sys,os,json,time,numpy as np,mujoco
HERE=os.path.dirname(os.path.abspath(__file__)); ROOT=os.path.dirname(HERE)
sys.path.insert(0,HERE); sys.path.insert(0,os.path.join(ROOT,"sim","w11"))
from sysid_common import *
from w11_common import load,TorqueCtl,arm_q,arm_d,set_plant_friction,ARM,IMG,W7
TSIM=0.0005; DT=0.001; DS=10                                     # 회귀 표본 = 100 Hz (1 kHz 기록을 걸러서 10개마다)
FRIC=dict(shoulder_pitch=(3.0,0.8),elbow=(1.5,0.5))             # 참 (τc, b)
J2=("shoulder_pitch","elbow"); G1=["left_shoulder_pitch_link","left_shoulder_roll_link","left_shoulder_yaw_link"]; G2=["left_elbow_link","left_tool0","left_gripper_link"]
PN=["m","hx","hy","hz","Ixx","Iyy","Izz","Ixy","Ixz","Iyz"]
def lock_base(m):
    for j in ("base_planar_joint_TX","base_planar_joint_TY","base_planar_joint_RZ"): m.dof_damping[m.jnt_dofadr[m.joint(j).id]]=1e7

def plant():
    m=load("torque",timestep=TSIM); lock_base(m)
    for a,(tc,b) in FRIC.items(): dof=m.jnt_dofadr[m.joint(f"left_{a}_joint").id]; m.dof_frictionloss[dof]=tc; m.dof_damping[dof]=b
    return m
def run(qr,dqr):
    """기준(pitch, elbow) 추종 → 1 kHz 참값 기록(q, τ)"""
    m=plant(); d=mujoco.MjData(m); ctl=TorqueCtl(m,load("torque")); qa=arm_q(m,"left"); da=arm_d(m,"left")
    d.qpos[qa]=[qr[0,0],0,0,qr[0,1]]; mujoco.mj_forward(m,d); dec=int(round(DT/TSIM)); Q=[];T=[];bad=0; run.lock_dev=0.0
    for k in range(len(qr)):
        qd=np.zeros(8); qd[[0,3]]=qr[k]; vd=np.zeros(8); vd[[0,3]]=dqr[k]; ctl.update(d,qd,vd)
        Q.append(d.qpos[qa[[0,3]]].copy()); T.append(d.qfrc_actuator[da[[0,3]]].copy())
        for _ in range(dec): mujoco.mj_step(m,d)
        run.lock_dev=max(run.lock_dev,float(np.degrees(np.abs(d.qpos[qa[[1,2]]])).max()))
        bad+=sum(1 for c in d.contact[:d.ncon] if m.body(m.geom_bodyid[c.geom1]).name.startswith("left") or m.body(m.geom_bodyid[c.geom2]).name.startswith("left"))
    return np.array(Q),np.array(T),bad

# ---------- 회귀 모델(그룹을 프레임 body 하나에 몰고 나머지 0, 마찰 · armature 0 → 열로 따로) ----------
def composite(m,d,names):
    f=m.body(names[0]).id; R0=d.xmat[f].reshape(3,3); p0=d.xpos[f]; M=0; h=np.zeros(3); I=np.zeros((3,3))
    for n in names:
        b=m.body(n).id; mb=m.body_mass[b]; c=R0.T@(d.xipos[b]-p0); Rb=R0.T@d.ximat[b].reshape(3,3)
        I+=Rb@np.diag(m.body_inertia[b])@Rb.T+mb*(c@c*np.eye(3)-np.outer(c,c)); h+=mb*c; M+=mb
    return np.r_[M,h,I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]]
def set_body(m,b,p):
    M=p[0]; c=p[1:4]/M; IO=np.array([[p[4],p[7],p[8]],[p[7],p[5],p[9]],[p[8],p[9],p[6]]]); IC=IO-M*(c@c*np.eye(3)-np.outer(c,c))
    w,V=np.linalg.eigh(IC); V=V*np.sign(np.linalg.det(V)); qt=np.zeros(4); mujoco.mju_mat2Quat(qt,V.flatten())
    m.body_mass[b]=M; m.body_ipos[b]=c; m.body_iquat[b]=qt; m.body_inertia[b]=w
mr=load("torque"); lock_base(mr); dr=mujoco.MjData(mr); qar=arm_q(mr,"left"); dar=arm_d(mr,"left")
mujoco.mj_forward(mr,dr); PI_G=np.r_[composite(mr,dr,G1),composite(mr,dr,G2)]
for n in G1[1:]+G2[1:]: b=mr.body(n).id; mr.body_mass[b]=1e-12; mr.body_inertia[b]=1e-12
for a in ARM: dof=dar[ARM.index(a)]; mr.dof_armature[dof]=0; mr.dof_damping[dof]=0; mr.dof_frictionloss[dof]=0
FB=[mr.body(G1[0]).id,mr.body(G2[0]).id]
def id_tau(q,qd,qdd):
    out=np.zeros((len(q),2))
    for k in range(len(q)):
        dr.qpos[:]=mr.qpos0; dr.qvel[:]=0; dr.qacc[:]=0
        dr.qpos[qar[[0,3]]]=q[k]; dr.qvel[dar[[0,3]]]=qd[k]; dr.qacc[dar[[0,3]]]=qdd[k]; mujoco.mj_inverse(mr,dr); out[k]=dr.qfrc_inverse[dar[[0,3]]]
    return out
def Y_of(q,qd,qdd):
    """(2N × 26) 회귀 행렬 — 행 순서 [pitch 전부; elbow 전부]"""
    def setall(p): set_body(mr,FB[0],p[:10]); set_body(mr,FB[1],p[10:])
    setall(PI_G); t0=id_tau(q,qd,qdd); cols=[]
    for j in range(20):
        p=PI_G.copy(); p[j]+=1.0; setall(p); cols.append((id_tau(q,qd,qdd)-t0).T.reshape(-1))
    setall(PI_G); n=len(q); Z=np.zeros(n)
    for i in range(2):                                                # armature · 점성 · 쿨롱 (관절 i 행에만)
        for f in (qdd[:,i],qd[:,i],np.sign(qd[:,i])): cols.append(np.r_[f,Z] if i==0 else np.r_[Z,f])
    return np.array(cols).T
PI_TRUE=np.r_[PI_G,0.219,FRIC["shoulder_pitch"][1],FRIC["shoulder_pitch"][0],0.098,FRIC["elbow"][1],FRIC["elbow"][0]]
NAMES=[f"G1.{x}" for x in PN]+[f"G2.{x}" for x in PN]+["pitch.arm","pitch.b","pitch.tc","elbow.arm","elbow.b","elbow.tc"]

# ---------- 궤적 ----------
C0=np.array([-0.8,0.6]); AMP=np.array([0.9,0.55]); VMAX=1.2; TT=30.0
def traj_fourier(seed,ncand=40,f0=0.1,vmax=VMAX):
    t=np.arange(0,TT,DT); r=np.random.default_rng(seed); best=None; ts=t[::50]
    for _ in range(ncand):
        c=r.normal(0,1,(2,5,2)); Q=[];D=[];A=[]
        for i in range(2): q,dq,ddq=fourier(c[i],0.0,f0,t); Q.append(q);D.append(dq);A.append(ddq)
        Q,D,A=np.array(Q).T,np.array(D).T,np.array(A).T
        s=np.min(np.r_[AMP/np.abs(Q).max(0),vmax/np.abs(D).max(0)]); Q,D,A=Q*s+C0,D*s,A*s
        Yb=Y_of(Q[::50],D[::50],A[::50]); s_=np.linalg.svd(Yb/np.linalg.norm(Yb,axis=0).clip(1e-12),compute_uv=False); cn=s_[0]/s_[RANK-1]
        if best is None or cn<best[0]: best=(cn,Q,D)
    return best[1],best[2]
def traj_plain():
    Q,D,_=quintic_path([(-0.3,0.3),(-0.9,0.9),(-0.6,0.5),(-1.1,1.1),(-0.4,0.6),(-0.3,0.3)],2.5,0.5,DT); return Q,D

# 기저 파라미터 개수 = 넓은 무작위 자세 · 속도 · 가속의 Y 계수(rank) — 궤적과 무관한 구조적 식별 가능 차수
rg=np.random.default_rng(7); n=400; Qr=C0+AMP*(2*rg.random((n,2))-1); Yr=Y_of(Qr,rg.normal(0,1,(n,2)),rg.normal(0,3,(n,2)))
sv=np.linalg.svd(Yr/np.linalg.norm(Yr,axis=0).clip(1e-12),compute_uv=False); RANK=int((sv/sv[0]>1e-8).sum())
print("구조적 식별 가능 차수",RANK,"/ 26")

FIX=np.r_[0:4,10:14,21,22,24,25]                                           # 2단계 식별 때 1단계 값으로 고정: 질량 · 1차 모멘트(중력) + 점성 · 쿨롱
def identify(Qm,Tm,shift,fix=None):
    qf,qd,qdd,tf=derive(Qm,Tm,DT,shift=shift); sl=slice(200,len(qf)-200,DS)
    q,qd,qdd,tf=qf[sl],qd[sl],qdd[sl],tf[sl]; k=(np.abs(qd)>0.02).all(1)        # 정지 마찰 구간 제외
    Y=Y_of(q[k],qd[k],qdd[k]); y=np.r_[tf[k,0],tf[k,1]]; free=np.ones(26,bool); p0=np.zeros(26)
    if fix is not None: free[FIX]=False; p0[FIX]=fix[FIX]; y=y-Y[:,FIX]@fix[FIX]          # 2단계: 고정 열을 빼고 나머지(관성 · armature)만
    Yf=Y[:,free]; sc=np.linalg.norm(Yf,axis=0).clip(1e-12); U,s,Vt=np.linalg.svd(Yf/sc,full_matrices=False)
    r=RANK if fix is None else int((s/s[0]>1e-8).sum())
    pz=p0.copy(); pz[free]=(Vt[:r].T@((U[:,:r].T@y)/s[:r]))/sc                 # 기저 r 개만 쓰는 최소 노름 해
    return pz,float(s[0]/s[r-1])

# 평가 격자(작업 범위 — 중력 토크)
gp,ge=np.meshgrid(np.linspace(C0[0]-AMP[0],C0[0]+AMP[0],15),np.linspace(C0[1]-AMP[1],C0[1]+AMP[1],15)); QG=np.c_[gp.ravel(),ge.ravel()]
YG=Y_of(QG,np.zeros_like(QG),np.zeros_like(QG)); TG=YG@PI_TRUE; NG=len(QG)
def grav_err(p): e=(YG@p-TG).reshape(2,NG); return np.sqrt((e**2).mean(1))
m2=PI_TRUE[10]
def com2(p): return p[11:14]/m2                                             # elbow 그룹 COM(질량은 저울 실측값을 쓴다고 가정)

T0=time.time(); R=dict(rank=RANK,true=dict(zip(NAMES,PI_TRUE.tolist())),sensor=SENSOR,fric=FRIC)
Qv,Dv=traj_fourier(99,ncand=10); Qv_,Tv,_=run(Qv,Dv); qf,qd,qdd,_=derive(Qv_,Tv,DT); slv=slice(200,len(qf)-200,DS); Yv=Y_of(qf[slv],qd[slv],qdd[slv]); yv=np.r_[Tv[slv,0],Tv[slv,1]]
SH=int(round(SENSOR["delay_s"]*SENSOR["rate_hz"]))
for name,(Q,D) in {"fourier":traj_fourier(1),"plain":traj_plain(),"fast":traj_fourier(1,f0=0.2,vmax=2.5)}.items():
    Qt,Tt,bad=run(Q,D); rows=[]; lock_dev=run.lock_dev
    for sd in range(5):
        Qm,Tm=measure(Qt,Tt,np.random.default_rng(sd)); p,cn=identify(Qm,Tm,SH); rows.append((p,cn))
    if name=="fourier": P_SLOW=np.array([r[0] for r in rows])
    if name=="fast":                                                            # 2단계: 같은 빠른 데이터 + 느린 푸리에(1단계) 중력 · 마찰 고정
        rows2=[]
        for sd in range(5):
            Qm,Tm=measure(Qt,Tt,np.random.default_rng(sd)); rows2.append(identify(Qm,Tm,SH,fix=P_SLOW[sd]))
        STAGE2=(np.array([r[0] for r in rows2]),float(np.mean([r[1] for r in rows2])),Qt,Tt,bad)
    P=np.array([r[0] for r in rows]); pm=P.mean(0); ge_=np.array([grav_err(p) for p in P]); c2=np.array([com2(p) for p in P])*1e3; c2t=com2(PI_TRUE)*1e3
    ev=Yv@pm-yv; nv=len(yv)//2
    R[name]=dict(cond=float(np.mean([r[1] for r in rows])),contacts=bad,lock_dev_deg=lock_dev,grav_rms=ge_.mean(0).tolist(),grav_rms_std=ge_.std(0).tolist(),
                 grav_ref=np.sqrt((TG.reshape(2,NG)**2).mean(1)).tolist(),com2_mm=c2.mean(0).tolist(),com2_std=c2.std(0).tolist(),com2_true=c2t.tolist(),
                 fric=dict(pitch_b=[P[:,21].mean(),P[:,21].std()],pitch_tc=[P[:,22].mean(),P[:,22].std()],elbow_b=[P[:,24].mean(),P[:,24].std()],elbow_tc=[P[:,25].mean(),P[:,25].std()]),
                 val_rms=[float(np.sqrt((ev[:nv]**2).mean())),float(np.sqrt((ev[nv:]**2).mean()))],
                 val_ref=[float(np.sqrt((yv[:nv]**2).mean())),float(np.sqrt((yv[nv:]**2).mean()))],
                 q_range=[Q.min(0).tolist(),Q.max(0).tolist()],qdd_rms=float(np.sqrt((np.gradient(D,DT,axis=0)**2).mean())),
                 Je=[float((P[:,23]+P[:,14]).mean()),float((P[:,23]+P[:,14]).std())],Je_true=float(PI_TRUE[23]+PI_TRUE[14]),
                 Jqdd_rms=float((PI_TRUE[23]+PI_TRUE[14])*np.sqrt((np.gradient(D[:,1],DT)**2).mean())))
    if name=="fourier": QF=Q
    elif name=="plain": QP=Q
    print(name,json.dumps(R[name],ensure_ascii=False,default=float)[:600])
P,cn2,Qt,Tt,bad=STAGE2; ge_=np.array([grav_err(p) for p in P]); c2=np.array([com2(p) for p in P])*1e3; pm=P.mean(0); ev=Yv@pm-yv; nv=len(yv)//2
R["staged"]=dict(R["fast"]); R["staged"].update(cond=cn2,grav_rms=ge_.mean(0).tolist(),grav_rms_std=ge_.std(0).tolist(),com2_mm=c2.mean(0).tolist(),com2_std=c2.std(0).tolist(),
    fric=dict(pitch_b=[P[:,21].mean(),P[:,21].std()],pitch_tc=[P[:,22].mean(),P[:,22].std()],elbow_b=[P[:,24].mean(),P[:,24].std()],elbow_tc=[P[:,25].mean(),P[:,25].std()]),
    val_rms=[float(np.sqrt((ev[:nv]**2).mean())),float(np.sqrt((ev[nv:]**2).mean()))],Je=[float((P[:,23]+P[:,14]).mean()),float((P[:,23]+P[:,14]).std())])
# 지연 영향(푸리에, 보정 안 함): 박종진 실험 격자 0 · 2 · 5 · 10 ms
Qt,Tt,_=run(*traj_fourier(1)); R["delay"]=[]
for dl in (0.0,0.002,0.005,0.010):
    S=dict(SENSOR,delay_s=dl); Qm,Tm=measure(Qt,Tt,np.random.default_rng(0),S)
    for comp in (0,1):
        p,cn=identify(Qm,Tm,int(round(dl*1000))*comp); R["delay"].append(dict(delay_ms=dl*1e3,comp=comp,grav_rms=grav_err(p).tolist(),
                                                     elbow_b=float(p[24]),elbow_tc=float(p[25]),pitch_b=float(p[21])))
R["run_s"]=round(time.time()-T0,1); json.dump(R,open(os.path.join(OUT,"sysid_2joint.json"),"w",encoding="utf-8"),ensure_ascii=False,indent=1,default=float)

plt=W7.plot_style(); fig,ax=plt.subplots(1,2,figsize=(10,3.4))
ax[0].plot(QF[:,0],QF[:,1],color="#2a78d6",lw=1,label="푸리에 여기"); ax[0].plot(QP[:,0],QP[:,1],color="#eb6834",lw=2,label="여기 없음(점 사이 이동)")
ax[0].scatter(QG[:,0],QG[:,1],s=4,color="#8a8986",label="평가 격자"); ax[0].set_xlabel("어깨 pitch rad"); ax[0].set_ylabel("팔꿈치 rad"); ax[0].set_title("관절 공간 궤적")
ks=["fourier","fast","staged","plain"]; kl=["느린 푸리에","빠른 푸리에","2단계","여기 없음"]; x=np.arange(4); w=0.38
je=[(R[k]["Je"][0]/R[k]["Je_true"]-1)*100 for k in ks]; jes=[R[k]["Je"][1]/R[k]["Je_true"]*100 for k in ks]
pb=[(R[k]["fric"]["pitch_b"][0]/FRIC["shoulder_pitch"][1]-1)*100 for k in ks]; pbs=[R[k]["fric"]["pitch_b"][1]/FRIC["shoulder_pitch"][1]*100 for k in ks]
ax[1].bar(x-w/2,je,w,yerr=jes,capsize=3,color="#2a78d6",label="팔꿈치 축 관성 J_e"); ax[1].bar(x+w/2,pb,w,yerr=pbs,capsize=3,color="#eb6834",label="어깨 pitch 점성 b")
ax[1].axhline(0,color="#52514e",lw=0.8); ax[1].set_xticks(x,kl); ax[1].set_ylabel("식별 오차 % (± 표준편차, 잡음 시드 5)"); ax[1].set_title("여기 궤적별 관성 · 마찰 식별 오차"); ax[1].legend(loc="lower left")
ax[0].legend(loc="lower right",fontsize=7,frameon=True,facecolor="white")
fig.tight_layout(); fig.savefig(os.path.join(IMG,"week11_sysid.png"),dpi=130)

lab={"fourier":"푸리에 여기(0.1 Hz · ≤ 1.2 rad/s)","plain":"여기 없음(점 사이 5차 이동)","fast":"푸리에 빠른 여기(0.2 Hz · ≤ 2.5 rad/s)","staged":"**2단계**: 느린 푸리에 → 중력 · 마찰 고정 → 빠른 여기로 관성만"}
L=["# 식별 리허설 ② 어깨 pitch + 팔꿈치 2관절 — 질량 · COM · 마찰 (week11, 함태훈) — 자동 생성 `sysid/sysid_2joint.py`","",
   f"plant = 공용 v1 토크 모드, 베이스 고정 · roll · yaw 0 유지, 외부 PD + 공칭 중력 FF 1 kHz. 참 마찰 pitch τc {FRIC['shoulder_pitch'][0]} · b {FRIC['shoulder_pitch'][1]}, elbow τc {FRIC['elbow'][0]} · b {FRIC['elbow'][1]}(가정).",
   f"가짜 실측 = 지연 {SENSOR['delay_s']*1e3:g} ms(보정) · 엔코더 {SENSOR['enc_bits']} bit · 토크 σ {SENSOR['tau_sigma']} N·m, 필터 {FC:g} Hz, 100 Hz 표본, 잡음 시드 5개. 30 s, 속도 ≤ {VMAX} rad/s",
   f"π 26개(그룹 2 × 10 + 관절 2 × [armature · b · τc]) 중 **구조적으로 식별 가능한 기저 파라미터 {RANK}개**(나머지 = 회전축 방향 성분 등, 어떤 궤적으로도 안 보임) → SVD 로 {RANK}개만 최소자승","",
   "| 궤적 | 조건수(열 정규화, 기저) | 중력 토크 예측 RMS N·m pitch · elbow (기준 RMS) | elbow 그룹 COM y · z mm (참값) | elbow 축 관성 J_e kg·m² (참값) | pitch b · τc | elbow b · τc | 검증 토크 RMS N·m pitch · elbow |","|---|---|---|---|---|---|---|---|"]
for nm in ("fourier","fast","staged","plain"):
    o=R[nm]; f=o["fric"]
    L.append(f"| {lab[nm]} | {o['cond']:.0f} | {o['grav_rms'][0]:.3f} · {o['grav_rms'][1]:.3f} ({o['grav_ref'][0]:.1f} · {o['grav_ref'][1]:.1f}) | "
             f"{o['com2_mm'][1]:.2f} ± {o['com2_std'][1]:.2f} · {o['com2_mm'][2]:.2f} ± {o['com2_std'][2]:.2f} ({o['com2_true'][1]:.2f} · {o['com2_true'][2]:.2f}) | "
             f"{o['Je'][0]:.4f} ± {o['Je'][1]:.4f} ({o['Je_true']:.4f}) | "
             f"{f['pitch_b'][0]:.3f} ± {f['pitch_b'][1]:.3f} · {f['pitch_tc'][0]:.3f} ± {f['pitch_tc'][1]:.3f} | {f['elbow_b'][0]:.3f} ± {f['elbow_b'][1]:.3f} · {f['elbow_tc'][0]:.3f} ± {f['elbow_tc'][1]:.3f} | {o['val_rms'][0]:.2f} · {o['val_rms'][1]:.2f} ({o['val_ref'][0]:.1f} · {o['val_ref'][1]:.1f}) |")
L+=["",f"- 푸리에 J_e 치우침 {(R['fourier']['Je'][0]/R['fourier']['Je_true']-1)*100:+.1f} % = 0.1 Hz · 속도 ≤ 1.2 rad/s 라 팔꿈치 관성 토크 J_e·q̈ RMS {R['fourier']['Jqdd_rms']:.2f} N·m 가 토크 잡음 σ {SENSOR['tau_sigma']} N·m 보다 작음 → 실측 때는 f0 · 속도 상한을 올려 관성 열을 잡음보다 크게(J_e·q̈ ≥ 3σ)",f"- 빠른 여기 단독: J_e {(R['fast']['Je'][0]/R['fast']['Je_true']-1)*100:+.1f} % 로 맞지만 조건수 {R['fast']['cond']:,.0f} → pitch b {(R['fast']['fric']['pitch_b'][0]/FRIC['shoulder_pitch'][1]-1)*100:+.0f} % · 중력 RMS pitch {R['fast']['grav_rms'][0]:.3f} N·m 로 나빠짐(고정한 roll · yaw 처짐 최대 {R['fast']['lock_dev_deg']:.3f}° 라 이것이 원인은 아님 — 원인 미확정, 속도 · 가속 열끼리 닮아짐으로 추정)",
    f"- **2단계(채택)**: 느린 푸리에로 중력 · 마찰 → 고정 → 같은 빠른 데이터로 관성 · armature 만 → 중력 · 마찰은 느린 값 그대로, J_e {(R['staged']['Je'][0]/R['fast']['Je_true']-1)*100:+.1f} %",
    "- COM = elbow 그룹 프레임, 질량은 저울 실측(참값)을 안다고 가정. **x(팔꿈치 회전축 방향) 성분은 식별 불가**: elbow 토크에 안 보이고, pitch 토크에서는 그룹 1 의 같은 방향 성분과 합(m₁c₁ₓ + m₂c₂ₓ)으로만 보임 → 표에서 뺌. J_e = elbow armature + 그룹 2 축 관성(각각도 식별되지만 모델에 들어가는 건 합). 반면 pitch armature 와 그룹 1 Iyy 는 합으로만 보임(식별 불가 4개 중 하나)",
    f"- 여기 없음 궤적은 pitch {R['plain']['q_range'][0][0]:.2f} ~ {R['plain']['q_range'][1][0]:.2f}, elbow {R['plain']['q_range'][0][1]:.2f} ~ {R['plain']['q_range'][1][1]:.2f} rad 대각선 위만 지나감(pitch · elbow 가 같이 움직임) + 가속이 작고 정지가 많음 → 조건수 {R['plain']['cond']/R['fourier']['cond']:.1f}배. **중력(COM) 항은 두 궤적 다 맞음**(자세만 다양하면 됨 — 정적 토크) · **관성 J_e · 점성 b 는 여기 없으면 흩어짐 · 치우침**(속도 · 가속 열이 작고 서로 닮음)",
    "","## 지연 영향(푸리에, 시드 0) — 박종진 지연 격자","","| 지연 ms | 보정 | 중력 RMS pitch · elbow N·m | pitch b | elbow b · τc |","|---|---|---|---|---|"]
for r in R["delay"]: L.append(f"| {r['delay_ms']:g} | {'함' if r['comp'] else '안 함'} | {r['grav_rms'][0]:.3f} · {r['grav_rms'][1]:.3f} | {r['pitch_b']:.2f} | {r['elbow_b']:.2f} · {r['elbow_tc']:.2f} |")
L+=["",f"그림 `assets/screenshots/week11/week11_sysid.png` · 실행 {R['run_s']} s"]
open(os.path.join(OUT,"sysid_2joint.md"),"w",encoding="utf-8").write("\n".join(L)+"\n"); print("\n".join(L))
