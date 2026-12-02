# sysid 리허설 ① 1축 벤치 (week11, 함태훈) — B2 「1축 벤치 제어 시험」 구성: RI85 + 원판 부하, 수직축(중력 토크 0)
#   참값(시뮬이 알고 있는 값): J = armature 0.098(A2 RI85 로터) + 원판 0.045 = 0.143 kg·m², 점성 b 0.30 N·m·s/rad, 쿨롱 τc 1.00 N·m (MuJoCo frictionloss)
#   실험: 토크 모드(외부 PD kp 300 · kd 11, 1 kHz)로 기준 궤적 추종 → 측정 τ · q 기록(가짜 실측) → τ = J q̈ + b q̇ + τc sgn(q̇) 최소자승
#   궤적: (a) 푸리에 여기(5고조파, f0 0.2 Hz, 후보 200개 중 조건수 최소) (b) 여기 없음 = 점 사이 5차 이동(집기 같은 일반 동작)
#   잡음 시드 10개 반복 → 평균 ± 표준편차, 검증 궤적(다른 푸리에)에서 토크 예측 RMS. 지연 보정 유무도 비교
#   출력: sysid/results/sysid_1axis.{md,json}     실행: python sysid/sysid_1axis.py (~1 분)
import sys,os,json,time,numpy as np,mujoco
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); from sysid_common import *
TRUE=dict(J=0.098+0.045,b=0.30,tc=1.00); DT=0.001; TSIM=0.0005; KP,KD=300.0,11.0; PEAK=181.5
XML=f'''<mujoco><option timestep="{TSIM}" integrator="implicitfast"/><worldbody><body name="disk">
<joint name="j" type="hinge" axis="0 0 1" armature="0.098" damping="{TRUE['b']}" frictionloss="{TRUE['tc']}"/>
<inertial pos="0 0 0" mass="4" diaginertia="0.0229 0.0229 0.045"/></body></worldbody>
<actuator><motor name="m" joint="j" ctrllimited="true" ctrlrange="-{PEAK} {PEAK}"/></actuator></mujoco>'''
def run(qr,dqr):
    m=mujoco.MjModel.from_xml_string(XML); d=mujoco.MjData(m); d.qpos[0]=qr[0]; dec=int(round(DT/TSIM)); Q=[];T=[]
    for k in range(len(qr)):
        tau=np.clip(KP*(qr[k]-d.qpos[0])+KD*(dqr[k]-d.qvel[0]),-PEAK,PEAK); d.ctrl[0]=tau
        Q.append(d.qpos[0]); T.append(d.actuator_force[0])
        for _ in range(dec): mujoco.mj_step(m,d)
    return np.array(Q)[:,None],np.array(T)[:,None]
def regress(q,qd,qdd,tau,vmin=0.02):
    k=np.abs(qd[:,0])>vmin; Y=np.c_[qdd[k,0],qd[k,0],np.sign(qd[k,0])]
    p,*_=np.linalg.lstsq(Y,tau[k,0],rcond=None); return p,Y
def traj_fourier(seed,Tt=30.0,vmax=3.0):
    t=np.arange(0,Tt,DT); best=None; r=np.random.default_rng(seed)
    for _ in range(200):
        c=r.normal(0,1,(5,2)); q,dq,ddq=fourier(c,0.0,0.2,t); s=vmax/np.abs(dq).max(); s=min(s,1.5/np.abs(q).max())
        q,dq,ddq=q*s,dq*s,ddq*s; k=np.abs(dq)>0.02; cn=cond_scaled(np.c_[ddq[k],dq[k],np.sign(dq[k])])
        if best is None or cn<best[0]: best=(cn,q,dq)
    return best
def traj_plain():
    q,dq,_=quintic_path([0,1.0,0.2,1.2,0.0,0.8,0.0],2.0,0.5,DT); return q[:,0],dq[:,0]
T0=time.time(); R={}
_,qv,dqv=traj_fourier(99); qv_,tv=run(qv,dqv)
for name,(q,dq) in {"fourier":traj_fourier(1)[1:],"plain":traj_plain()}.items():
    qt,tt=run(q,dq); rows=[]
    for sd in range(10):
        rng=np.random.default_rng(sd); qm,tm=measure(qt,tt,rng)
        for comp in (0,1):
            qf,qd_,qdd,tf=derive(qm,tm,DT,shift=int(round(SENSOR["delay_s"]*SENSOR["rate_hz"]))*comp)
            p,Y=regress(qf,qd_,qdd,tf); rows.append(dict(seed=sd,comp=comp,p=p.tolist(),cond=cond_scaled(Y)))
    out={}
    for comp in (0,1):
        P=np.array([r["p"] for r in rows if r["comp"]==comp]); cn=np.mean([r["cond"] for r in rows if r["comp"]==comp])
        # 검증: 다른 푸리에 궤적의 참 토크(잡음 없음)를 식별값으로 예측
        rngv=np.random.default_rng(123); qm,tm=measure(qv_,tv,rngv); qf,qd_,qdd,_=derive(qm,tm,DT,shift=int(round(SENSOR["delay_s"]*SENSOR["rate_hz"]))*comp)
        pm=P.mean(0); pred=pm[0]*qdd[:,0]+pm[1]*qd_[:,0]+pm[2]*np.sign(qd_[:,0]); k=np.abs(qd_[:,0])>0.02
        rms=float(np.sqrt(np.mean((pred[k]-tv[k,0])**2))); ref=float(np.sqrt(np.mean(tv[k,0]**2)))
        out[f"comp{comp}"]=dict(mean=pm.tolist(),std=P.std(0).tolist(),err_pct=((pm-np.array([TRUE['J'],TRUE['b'],TRUE['tc']]))/np.array([TRUE['J'],TRUE['b'],TRUE['tc']])*100).tolist(),
                                cond=float(cn),val_rms=rms,val_rms_pct=rms/ref*100)
    out["qdd_rms"]=float(np.sqrt(np.mean(np.gradient(dq,DT)**2))); out["dq_max"]=float(np.abs(dq).max()); R[name]=out
R["true"]=TRUE; R["sensor"]=SENSOR; R["run_s"]=round(time.time()-T0,1)
json.dump(R,open(os.path.join(OUT,"sysid_1axis.json"),"w",encoding="utf-8"),ensure_ascii=False,indent=1)
lab={"fourier":"푸리에 여기(5고조파 · 0.2 Hz, 조건수 최소)","plain":"여기 없음(점 사이 5차 이동 · 정지)"}
L=["# 식별 리허설 ① 1축 벤치 — 관성 · 점성 · 쿨롱 (week11, 함태훈) — 자동 생성 `sysid/sysid_1axis.py`","",
   f"구성: RI85(armature 0.098) + 원판 4 kg(0.045 kg·m²), 수직축. 참값 J {TRUE['J']:.3f} kg·m² · b {TRUE['b']:.2f} N·m·s/rad · τc {TRUE['tc']:.2f} N·m. 토크 모드 PD kp {KP:g} · kd {KD:g}, 1 kHz, 30 s",
   f"가짜 실측: 지연 {SENSOR['delay_s']*1e3:g} ms · 엔코더 {SENSOR['enc_bits']} bit · 토크 잡음 σ {SENSOR['tau_sigma']} N·m(임시 가정 — 박종진 모델 대기), 필터 4차 {FC:g} Hz 영위상, |q̇| > 0.02 rad/s 표본만. 잡음 시드 10개 평균 ± 표준편차","",
   "| 궤적 | 지연 보정 | J 식별 (오차 %) | b 식별 (오차 %) | τc 식별 (오차 %) | 조건수(열 정규화) | 검증 토크 RMS N·m (%) |","|---|---|---|---|---|---|---|"]
for nm in ("fourier","plain"):
    for comp in (1,0):
        o=R[nm][f"comp{comp}"]; mn,sd,e=o["mean"],o["std"],o["err_pct"]
        L.append(f"| {lab[nm]} | {'함' if comp else '안 함'} | {mn[0]:.4f} ± {sd[0]:.4f} ({e[0]:+.1f}) | {mn[1]:.3f} ± {sd[1]:.3f} ({e[1]:+.1f}) | {mn[2]:.3f} ± {sd[2]:.3f} ({e[2]:+.1f}) | {o['cond']:.2f} | {o['val_rms']:.3f} ({o['val_rms_pct']:.1f} %) |")
L+=["",f"- q̈ RMS: 푸리에 {R['fourier']['qdd_rms']:.2f} vs 여기 없음 {R['plain']['qdd_rms']:.2f} rad/s² — 관성 J 는 q̈ 열로만 보이므로 가속이 작고 한쪽으로 몰리면 J 와 마찰 열이 섞임(조건수 ↑)",
    f"실행 {R['run_s']} s"]
open(os.path.join(OUT,"sysid_1axis.md"),"w",encoding="utf-8").write("\n".join(L)+"\n"); print("\n".join(L))
