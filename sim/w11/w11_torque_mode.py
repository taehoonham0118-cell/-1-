# week11 | 토크 모드 전환 — position(암시적) vs motor + 외부 PD + 중력보상 FF(명시적) 비교 (함태훈, B1)
#  실험 (모두 같은 통일 게인, 어깨 a2_doc, 관절 루프 1 kHz):
#   E1 검증 ② 정지 유지: 왼팔 앞으로 수평 [−90, 0, 0, 0]° 5 s — 짐 0 / 3 kg(제어기 모름), FF 없음(PD 만) 포함 → 처짐 = τ_g / kp 이론 검산
#   E2 7주차 직선 추종: 경로 A(z 0.75 m 전방 x 0.30 → 0.80 m), 전신 W 10, CLIK 100 Hz — 짐 0 / 3 kg(아는 짐 FF), plant 쿨롱 마찰 0 / 2 N·m(가정)
#   E3 집기 1회: 박종진 expert(8주차) seed 6(상자, 질량 3 kg 고정) — 시뮬 0.5 ms, 팔 목표 50 Hz, 토크 모드 관절 루프 1 kHz(2 스텝마다), 물체 질량은 제어기 모름
#   E4 명시 PD 의 감쇠 상한: elbow kd 를 키우며 발산 확인 — 이산 명시 감쇠 안정 조건 kd < 2·M_ii/Δt (암시 position 은 무조건 안정)
#  출력: results/torque_mode.{md,json}, assets/screenshots/week11/week11_torque_mode.png
#  실행: python sim/w11/w11_torque_mode.py   (~2 분)
import sys,json,time,csv
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))) if "os" in dir() else None
import os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from w11_common import *
W7q=W7.quintic
T0=time.time(); DTJ=0.001; RES={}

# ---------------- E1 정지 유지 ----------------
def hold(mode,ff="grav",payload=0.0,T=5.0):
    m=load(mode,payload=payload,payload_gc=0.0,timestep=DTJ,sides=("left",)) ; d=mujoco.MjData(m)
    qa=arm_q(m,"left"); da=arm_d(m,"left"); q=np.radians([-90,0,0,0]); d.qpos[qa]=q; mujoco.mj_forward(m,d)
    ctl=None
    if mode=="position": d.ctrl[arm_u(m,"left")]=q
    else: ctl=TorqueCtl(m,load("torque",timestep=DTJ),ff=ff)            # 제어기 모델 = 짐 없음(모름)
    E=[];TQ=[]
    for k in range(int(T/DTJ)):
        if ctl: ctl.update(d,np.r_[q,np.zeros(4)])
        mujoco.mj_step(m,d); E.append(np.degrees(d.qpos[qa]-q)); TQ.append(arm_torque(m,d,da))
    E=np.array(E);TQ=np.array(TQ)
    return dict(err_max_deg=float(np.abs(E).max()),err_end_deg=np.round(E[-1],3).tolist(),tau_end=np.round(TQ[-1],2).tolist(),tau_max=np.round(np.abs(TQ).max(0),2).tolist(),sat=(ctl.sat if ctl else 0))
E1={}
for key,(mode,ff,pay) in {"pos_0":("position","-",0),"tq_0":("torque","grav",0),"tqnoff_0":("torque","none",0),
                          "pos_3":("position","-",3),"tq_3":("torque","grav",3)}.items():
    E1[key]=hold(mode,ff,pay)
# 이론: FF 없음 처짐 = τ_g/kp (pitch), 짐 모름 처짐 ≈ m g r / kp (pitch, 작은 각)
mth=load("position",timestep=DTJ,sides=("left",)); dth=mujoco.MjData(mth); qa=arm_q(mth,"left"); dth.qpos[qa]=np.radians([-90,0,0,0]); mujoco.mj_forward(mth,dth)
ms=load("torque",timestep=DTJ); ds=mujoco.MjData(ms); ds.qpos[arm_q(ms,"left")]=np.radians([-90,0,0,0]); mujoco.mj_forward(ms,ds)
tg=ds.qfrc_bias[arm_d(ms,"left")]; jp=np.zeros((3,ms.nv)); mujoco.mj_jacSite(ms,ds,jp,None,ms.site("left_ee").id)
t3=3*G*jp[2,arm_d(ms,"left")]
E1["theory"]=dict(tau_g=np.round(tg,2).tolist(),sag_noff_pitch_deg=float(np.degrees(tg[0]/GAINS["shoulder_pitch"][0])),
                  tau_3kg=np.round(t3,2).tolist(),sag_3kg_pitch_deg=float(np.degrees(t3[0]/GAINS["shoulder_pitch"][0])))
RES["E1"]=E1; print("E1",json.dumps(E1,ensure_ascii=False)[:900])

# ---------------- E2 직선 추종 (7주차 w07_wb_rrc run 과 같은 CLIK, 관절 구동만 바꿈) ----------------
sys.path.insert(0,os.path.join(W7.V1,"scripts")); import ik
from wb_ik import wb_jacobian,wb_weights,wdls,limit_avoid
P0,P1=np.array([0.30,0.2867,0.75]),np.array([0.80,0.2867,0.75]); DT_C=0.01; KCL=10.0; LAM=0.03; T_SET,T_PATH,T_HOLD=0.5,4.0,1.0
def line(mode,payload=0.0,fric=0.0,w=10,dt=DTJ,vff=True):
    m=load(mode,payload=payload,payload_gc=1.0,timestep=dt,sides=("left",)) if payload else load(mode,timestep=dt)
    if fric: set_plant_friction(m,fric)
    d=mujoco.MjData(m); qi=arm_q(m,"left"); u=arm_u(m,"left"); bu=W7.base_u(m); dofs=arm_d(m,"left")
    r=ik.solve_ik(m,d,"left",P0); q=r.q.copy(); d.qpos[qi]=q; mujoco.mj_forward(m,d)
    ctl=None
    if mode=="position": d.ctrl[u]=q
    else:
        mc=load("torque",payload=payload,sides=("left",)) if payload else load("torque")   # 아는 짐 = 제어기 모델에 짐 body(7주차 payload_gc 1 과 같은 뜻)
        ctl=TorqueCtl(m,mc)
    L=np.linalg.norm(P1-P0); dv=(P1-P0)/L; W=wb_weights(True,w,w); sid=m.site("left_ee").id
    nsub=int(round(DT_C/dt)); qd=np.zeros(4); E=[];EQ=[];TQ=[];TT=[]
    jid=[m.joint(f"left_{a}_joint").id for a in ARM]
    for kc in range(int((T_SET+T_PATH+T_HOLD)/DT_C)):
        t=kc*DT_C; s_,sd_,_=W7q(0.0,1.0,T_PATH,max(t-T_SET,0.0)); xr=P0+dv*L*s_; xdr=dv*L*sd_ if t>=T_SET else np.zeros(3)
        xc=xdr+KCL*(xr-d.site_xpos[sid]); J,_=wb_jacobian(m,d,"left",True); Jw=wdls(J,W,LAM)
        qdot=Jw@xc+(np.eye(len(W))-Jw@J)@limit_avoid(m,d,"left",True,k=0.5)
        sc=max(np.abs(qdot[-4:]).max()/3.0,np.linalg.norm(qdot[:2])/1.5,abs(qdot[2])/(np.pi/2),1.0); qdot/=sc
        q=np.clip(q+qdot[-4:]*DT_C,m.jnt_range[jid,0],m.jnt_range[jid,1]); qd=qdot[-4:]; d.ctrl[bu]=qdot[:3]
        if ctl is None: d.ctrl[u]=q
        for k in range(nsub):
            if ctl is not None: ctl.update(d,np.r_[q,np.zeros(4)],np.r_[qd if vff else np.zeros(4),np.zeros(4)])
            mujoco.mj_step(m,d)
        if T_SET<t<=T_SET+T_PATH:
            E.append(np.linalg.norm(d.site_xpos[sid]-xr)); EQ.append(np.degrees(np.abs(d.qpos[qi]-q)))
        TQ.append(arm_torque(m,d,dofs)); TT.append(t+DT_C)
    E=np.array(E)*1e3; EQ=np.array(EQ); TQ=np.array(TQ)
    fin=np.linalg.norm(d.site_xpos[sid]-P1)*1e3
    return dict(e_max_mm=float(E.max()),e_rms_mm=float(np.sqrt((E**2).mean())),e_final_mm=float(fin),q_err_max_deg=float(EQ.max()),
                tau_max=np.round(np.abs(TQ).max(0),2).tolist(),tau_rms=np.round(np.sqrt((TQ**2).mean(0)),2).tolist(),sat=(ctl.sat if ctl else 0)),(np.array(TT),TQ)
E2={}; TR={}
for key,args in {"pos_ref2ms":("position",0,0,10,0.002),"pos":("position",0,0,10,DTJ),"tq":("torque",0,0,10,DTJ),"tq_nov":("torque",0,0,10,DTJ,False),
                 "pos_3":("position",3,0,10,DTJ),"tq_3":("torque",3,0,10,DTJ),"pos_f2":("position",0,2.0,10,DTJ),"tq_f2":("torque",0,2.0,10,DTJ)}.items():
    E2[key],TR[key]=line(*args)
RES["E2"]=E2; print("E2",json.dumps(E2,ensure_ascii=False)[:1500])

# ---------------- E3 집기 1회 (박종진 expert, seed 6 · 3 kg) ----------------
sys.path.insert(0,os.path.join(PJJ,"scenarios"))
import pick_env as PE, expert as EX
def pick(mode,seed=6,mass=3.0,vff=True):
    if mode=="torque":
        orig=PE._assets
        def ta(sc):
            a=orig(sc); a["b1.xml"]=to_torque_xml(a["b1.xml"].decode("utf-8")).encode("utf-8"); return a
        PE._assets=ta
        try: m=PE.build(); mc=PE.build()
        finally: PE._assets=orig
    else: m=PE.build()
    d=mujoco.MjData(m); task=PE.sample_task(seed); task["mass"]=mass; I=PE.reset(m,d,task); ex=EX.Expert(m,d,task,I)
    ctl=TorqueCtl(m,mc) if mode=="torque" else None
    qi=arm_q(m,"left"); dofs=arm_d(m,"left"); QE=[];TQ=[];n=0; dec=int(round(DTJ/m.opt.timestep))
    while not ex.done and n*EX.DT<40.0:
        act=ex.step(d); qdes=act[3:7]; qd=ex.xd[3:7]
        for k in range(EX.NSUB):
            if ctl is not None and k%dec==0: ctl.update(d,np.r_[qdes,np.zeros(4)],np.r_[qd if vff else np.zeros(4),np.zeros(4)])
            mujoco.mj_step(m,d)
        QE.append(np.degrees(np.abs(d.qpos[qi]-qdes))); TQ.append(arm_torque(m,d,dofs)); n+=1
    if not ex.done: ex._fail("approach_timeout",d); ex._judge(d)
    r=ex.result; QE=np.array(QE); TQ=np.array(TQ)
    return dict(success=r["success"],fail=r["fail"],goal_err_mm=r["goal_err_mm"],t_total=r["t_total"],q_err_max_deg=float(QE.max()),
                q_err_rms_deg=float(np.sqrt((QE**2).mean())),tau_max=np.round(np.abs(TQ).max(0),2).tolist(),sat=(ctl.sat if ctl else 0))
E3={"position":pick("position"),"torque":pick("torque"),"torque_nov":pick("torque",vff=False)}; RES["E3"]=E3; print("E3",E3)

# ---------------- E4 명시 PD 감쇠 상한 (elbow) ----------------
def kd_test(mode,mult,dt):
    m=load(mode,timestep=dt); d=mujoco.MjData(m); qa=arm_q(m,"left"); q=np.radians([-90,0,0,30]); d.qpos[qa]=q; d.qpos[qa[3]]+=np.radians(5); mujoco.mj_forward(m,d)
    g=dict(GAINS); g["elbow"]=(GAINS["elbow"][0],GAINS["elbow"][1]*mult)
    if mode=="position":
        mm=W7.load(gains={"elbow":g["elbow"]}); mm.opt.timestep=dt; m=mm; d=mujoco.MjData(m); d.qpos[qa]=q; d.qpos[qa[3]]+=np.radians(5); mujoco.mj_forward(m,d); d.ctrl[arm_u(m,"left")]=q; ctl=None
    else: ctl=TorqueCtl(m,load("torque"),gains=g)
    e=0
    for k in range(int(1.0/dt)):
        if ctl: ctl.update(d,np.r_[q,np.zeros(4)])
        mujoco.mj_step(m,d)
        if not np.isfinite(d.qpos).all(): return 99.0
        if k*dt>0.5: e=max(e,abs(np.degrees(d.qpos[qa[3]]-q[3])))
        if abs(np.degrees(d.qpos[qa[3]]-q[3]))>30: return 99.0
    return float(e)
m=load("torque",timestep=DTJ); d=mujoco.MjData(m); qa=arm_q(m,"left"); d.qpos[qa]=np.radians([-90,0,0,30]); mujoco.mj_forward(m,d)
M=np.zeros((m.nv,m.nv)); mujoco.mj_fullM(m,d,M); de=arm_d(m,"left")[3]; Mii=float(M[de,de])
E4=dict(M_ii=Mii,kd0=GAINS["elbow"][1],rows=[])
for dt in (0.001,0.002):
    lim=2*Mii/dt
    for mult in (1,10,14,15,20,28,30,40):
        E4["rows"].append(dict(dt=dt,mult=mult,kd=GAINS["elbow"][1]*mult,kd_lim=lim,tq_err_deg=kd_test("torque",mult,dt),pos_err_deg=kd_test("position",mult,dt)))
RES["E4"]=E4; print("E4",E4)
RES["run_s"]=round(time.time()-T0,1)
json.dump(RES,open(os.path.join(OUT,"torque_mode.json"),"w",encoding="utf-8"),ensure_ascii=False,indent=1,default=float)

# ---------------- 그림 ----------------
plt=W7.plot_style(); fig,ax=plt.subplots(1,2,figsize=(10,3.4))
for key,lab,c in (("pos","position(암시)","#2a78d6"),("tq","torque(명시 PD + 중력 FF)","#eb6834")):
    t,T=TR[key]; ax[0].plot(t,T[:,0],color=c,label=lab+" pitch"); ax[0].plot(t,T[:,3],color=c,ls="--",label=lab+" elbow")
ax[0].set_xlabel("시간 s"); ax[0].set_ylabel("관절 토크 N·m"); ax[0].set_title("E2 직선 추종(경로 A, 전신 W 10) 관절 토크"); ax[0].legend(fontsize=7)
rows=[("유지 0 kg",E1["pos_0"]["err_max_deg"],E1["tq_0"]["err_max_deg"]),("유지 3 kg(모름)",E1["pos_3"]["err_max_deg"],E1["tq_3"]["err_max_deg"])]
x=np.arange(3); w=0.27
grp=[("position(암시)","#2a78d6",[E2["pos"]["q_err_max_deg"],E2["pos_3"]["q_err_max_deg"],E3["position"]["q_err_max_deg"]]),
     ("torque(q̇_des 포함)","#eb6834",[E2["tq"]["q_err_max_deg"],E2["tq_3"]["q_err_max_deg"],E3["torque"]["q_err_max_deg"]]),
     ("torque(q̇_des = 0)","#1baf7a",[E2["tq_nov"]["q_err_max_deg"],np.nan,E3["torque_nov"]["q_err_max_deg"]])]
for i,(lab,c,v) in enumerate(grp): ax[1].bar(x+(i-1)*w,v,w,color=c,label=lab)
ax[1].set_xticks(x,["직선 0 kg","직선 3 kg(아는 짐)","집기 seed 6 · 3 kg"]); ax[1].set_ylabel("관절 추종 오차 최대 °"); ax[1].set_title("관절 추종 오차: 차이는 속도 기준 q̇_des 에서"); ax[1].legend(loc="upper left")
fig.tight_layout(); fig.savefig(os.path.join(IMG,"week11_torque_mode.png"),dpi=130)

# ---------------- 표 ----------------
J=lambda v:" · ".join(f"{x:.2f}" for x in v)
L=["# 토크 모드 전환 — position(암시) vs motor + 외부 PD + 중력보상 FF(명시) (week11, 함태훈) — 자동 생성 `w11_torque_mode.py`","",
   f"같은 통일 게인(pitch {GAINS['shoulder_pitch'][0]:g}·{GAINS['shoulder_pitch'][1]:g} / roll {GAINS['shoulder_roll'][0]:g}·{GAINS['shoulder_roll'][1]:g} / yaw {GAINS['shoulder_yaw'][0]:g}·{GAINS['shoulder_yaw'][1]:g} / elbow {GAINS['elbow'][0]:g}·{GAINS['elbow'][1]:g}), 어깨 a2_doc(TQ 정격 118.8 / 피크 381.7, elbow RI85 72.6 / 181.5 N·m), 관절 루프 1 kHz(ZOH), 시뮬 1 ms(집기 0.5 ms). 토크 열 = pitch · roll · yaw · elbow [N·m]","",
   "## E1 검증 ② 앞으로 수평 5 s 정지 유지","","| 조건 | 최대 오차 ° | 5 s 끝 토크 N·m | 비고 |","|---|---|---|---|"]
for k,lab in (("pos_0","position 0 kg"),("tq_0","torque PD + 중력 FF 0 kg"),("tqnoff_0","torque PD 만(FF 없음) 0 kg"),("pos_3","position 3 kg @ ee(모름)"),("tq_3","torque 3 kg @ ee(모름)")):
    L.append(f"| {lab} | {E1[k]['err_max_deg']:.3f} | {J(E1[k]['tau_end'])} | 포화 {E1[k]['sat']} |")
th=E1["theory"]
L+=["",f"- 이론 검산: 로봇 중력 τ_g(pitch) {th['tau_g'][0]:.2f} N·m → FF 없음 처짐 τ_g/kp = {th['sag_noff_pitch_deg']:.2f}°(시뮬 {E1['tqnoff_0']['err_max_deg']:.2f}°). 3 kg 모름 → 추가 {th['tau_3kg'][0]:.2f} N·m / kp = {th['sag_3kg_pitch_deg']:.2f}°(작은 각 근사, 시뮬 pitch {abs(E1['tq_3']['err_end_deg'][0]):.2f}°)",
    "","## E2 7주차 직선 추종(경로 A, 전신 W 10, CLIK 100 Hz)","","| 조건 | 이동 중 오차 최대 / RMS mm | 끝 오차 mm | 관절 추종 오차 최대 ° | 토크 최대 N·m | 토크 RMS N·m |","|---|---|---|---|---|---|"]
for k,lab in (("pos_ref2ms","position, 시뮬 2 ms(7주차 설정)"),("pos","position 1 ms"),("tq","torque 1 kHz (q̇_des 포함)"),("tq_nov","torque 1 kHz (q̇_des = 0)"),("pos_3","position 3 kg(아는 짐 FF)"),("tq_3","torque 3 kg(아는 짐 FF)"),("pos_f2","position + 쿨롱 2 N·m"),("tq_f2","torque + 쿨롱 2 N·m")):
    r=E2[k]; L.append(f"| {lab} | {r['e_max_mm']:.2f} / {r['e_rms_mm']:.2f} | {r['e_final_mm']:.2f} | {r['q_err_max_deg']:.3f} | {J(r['tau_max'])} | {J(r['tau_rms'])} |")
L+=["","## E3 집기 1회(박종진 expert seed 6 · 상자 3 kg, 물체 질량은 제어기 모름)","","| 모드 | 결과 | 목표 오차 mm | 시간 s | 관절 추종 오차 최대 / RMS ° | 토크 최대 N·m |","|---|---|---|---|---|---|"]
for k,lab in (("position","position(암시)"),("torque","torque(q̇_des 포함)"),("torque_nov","torque(q̇_des = 0, position 과 같은 감쇠)")):
    r=E3[k]; L.append(f"| {lab} | {'성공' if r['success'] else '실패 '+str(r['fail'])} | {r['goal_err_mm']} | {r['t_total']} | {r['q_err_max_deg']:.2f} / {r['q_err_rms_deg']:.3f} | {J(r['tau_max'])} |")
L+=["",f"## E4 명시 PD 감쇠 상한(elbow, 자세 [−90, 0, 0, 30]°, M_ii {E4['M_ii']:.4f} kg·m², 5° 계단 후 0.5 ~ 1 s 오차 °, 99 = 발산)","","| Δt ms | kd 배수 | kd | 이론 상한 2M/Δt | torque 오차 ° | position 오차 ° |","|---|---|---|---|---|---|"]
for r in E4["rows"]: L.append(f"| {r['dt']*1e3:g} | ×{r['mult']} | {r['kd']:.0f} | {r['kd_lim']:.0f} | {r['tq_err_deg']:.3g} | {r['pos_err_deg']:.3g} |")
L+=["",f"그림 `assets/screenshots/week11/week11_torque_mode.png` · 실행 {RES['run_s']} s"]
open(os.path.join(OUT,"torque_mode.md"),"w",encoding="utf-8").write("\n".join(L)+"\n"); print("\n".join(L))
