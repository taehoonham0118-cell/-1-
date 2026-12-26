# 13주차 (함태훈): 1축 식별 리허설 × 지연 0 · 2 · 5 · 10 ms — 내 임시 측정 모델 vs 박종진 트윈 SensorModel
#   내 measure()      : 엔코더 q 만 토크보다 늦음(상대 지연) → 식별 오차에 보임
#   박종진 SensorModel: t · q · dq · τ 를 같이 늦춤(제어 루프용) → 상대 지연이 없어 식별 오차에는 안 보여야 함
#   플랜트 · 푸리에 궤적 · 회귀는 11주차 sysid/sysid_1axis.py 의 정의부를 그대로 읽어 씀(결과 파일은 안 건드림)
#   실행: PJJ=<박종진 저장소> python sim/w13/w13_sysid_delay.py (~5 초)   출력: sim/w13/results/sysid_delay_w13.{md,json}
import os,sys,json,importlib.util,numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); ROOT=os.path.dirname(os.path.dirname(HERE)); PJJ=os.environ.get("PJJ",os.path.join(ROOT,"..","PJJ0337"))
f=os.path.join(ROOT,"sysid","sysid_1axis.py"); src=open(f,encoding="utf-8").read().split("T0=time.time()")[0]
sys.path.insert(0,os.path.join(ROOT,"sysid")); exec(compile(src,f,"exec"),globals())
RES=os.path.join(ROOT,"sim","w13","results"); os.makedirs(RES,exist_ok=True)      # sysid_common 이 HERE · OUT 을 덮어써서 따로 둠
sp=importlib.util.spec_from_file_location("pjj_sensor",os.path.join(PJJ,"twin","sensor.py")); ps=importlib.util.module_from_spec(sp); sp.loader.exec_module(ps)
def pjj_measure(q,dq,tau,delay,seed):
    s=ps.SensorModel(DT,delay,SENSOR["enc_bits"],SENSOR["tau_sigma"],seed); Q=[];T=[]
    for k in range(len(q)): s.push(k*DT,q[k],dq[k],tau[k]); _,a,_,b=s.read(); Q.append(a); T.append(b)
    return np.array(Q),np.array(T)
_,qr,dqr=traj_fourier(1); qt,tt=run(qr,dqr); dqt=np.gradient(qt,DT,axis=0); TV=np.array([TRUE["J"],TRUE["b"],TRUE["tc"]]); R=[]
for dl in (0,2,5,10):
    for mode in ("내 모델 · 보정 안 함","내 모델 · 보정","박종진 SensorModel · 보정 안 함"):
        P=[]
        for sd in range(10):
            if mode.startswith("내"): qm,tm=measure(qt,tt,np.random.default_rng(sd),dict(SENSOR,delay_s=dl/1000))
            else: qm,tm=pjj_measure(qt,dqt,tt,dl/1000,sd)
            p,_=regress(*derive(qm,tm,DT,shift=dl if mode.endswith("· 보정") else 0)); P.append(p)
        P=np.array(P); R.append(dict(delay_ms=dl,mode=mode,mean=P.mean(0).tolist(),std=P.std(0).tolist(),err_pct=((P.mean(0)/TV-1)*100).tolist()))
json.dump(dict(true=TRUE,sensor=SENSOR,rows=R),open(os.path.join(RES,"sysid_delay_w13.json"),"w",encoding="utf-8"),ensure_ascii=False,indent=1)
L=["# 1축 식별 × 지연 — 임시 모델 vs 박종진 SensorModel (week13, 함태훈) — 자동 생성 `sim/w13/w13_sysid_delay.py`","",
"푸리에 여기 30 s(5고조파 · 0.2 Hz · ≤ 3 rad/s), 1 kHz, 엔코더 14 bit, 토크 잡음 σ 0.5 N·m, 잡음 시드 10개 평균. 참값 J 0.143 kg·m² · b 0.30 N·m·s/rad · τc 1.00 N·m","",
"| 지연 ms | 측정 모델 | J 오차 % | b 오차 % | τc 오차 % |","|---|---|---|---|---|"]
for r in R: L.append(f"| {r['delay_ms']} | {r['mode']} | "+" | ".join(f"{e:+.1f}" for e in r["err_pct"])+" |")
qf,qd,qdd,_=derive(*measure(qt,tt,np.random.default_rng(0),dict(SENSOR,delay_s=0)),DT); w2=float((qdd**2).mean()/(qd**2).mean()); d=0.01
get=lambda dl,m: next(r["mean"] for r in R if r["delay_ms"]==dl and r["mode"]==m); a=get(10,"내 모델 · 보정 안 함"); z=get(0,"내 모델 · 보정 안 함")
L+=["",f"- 이론 검산(1차 근사, 지연 d = 10 ms): τ = J q̈ + b q̇ 에 q(t) ≈ q_m + d q̇_m 을 넣으면 J 변화 = +b·d = {TRUE['b']*d:+.4f}, b 변화 = −J·d·ω² = {-TRUE['J']*d*w2:+.4f} (ω² = q̈² / q̇² 평균 = {w2:.1f}). 시뮬 변화 J {a[0]-z[0]:+.4f} · b {a[1]-z[1]:+.4f}",
"- 박종진 SensorModel(2b57b3e 기준)은 모든 채널이 같이 늦어 지연을 키워도 식별값이 지연 0 과 같음 → 제어 루프 시험용으로는 맞고, 식별용에는 채널별 지연이 있어야 지연 효과가 보임",
"- 지연을 알고 보정하면 0 ~ 10 ms 에서 오차가 같음 → 실기에서는 지연 측정(E9)이 식별보다 먼저"]
open(os.path.join(RES,"sysid_delay_w13.md"),"w",encoding="utf-8").write("\n".join(L)+"\n"); print("\n".join(L))
