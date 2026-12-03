# week12 | CDR 모델 동결 — 최악 자세를 국소 최적화로 고정 (함태훈, B1)
#   10주차 필요 토크 = 무작위 3,000 자세 최대(48.69) 는 정확한 최악점을 빗겨감(정확한 팔 수평 48.85). CDR 숫자는 이 스크립트 값으로 고정
#   방법: 관절마다 |τ_g(q) + m·S_z(q)| 를 관절 범위 안에서 최대화 — 무작위 3,000 자세 중 상위 8개에서 L-BFGS-B(경계 = 관절 범위) 출발, 가장 큰 값
#         필요 = 최대 + 베이스 설계 가속 추가분(7주차 add_at_worst, 상수) — 10주차 · 8주차와 같은 정의(방법만 표본 → 최적화)
#   m_max = 20 % 를 지키는 최대 짐: 짐마다 최악 자세를 다시 최적화 + 이분법(0.001 kg)
#   출력: results/freeze_cdr.{md,json}     실행: python sim/w12/w12_freeze.py  (~10 s)
import os,sys,json,numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,os.path.join(HERE,"..","w10"))
import w10_common as C
from scipy.optimize import minimize
OUT=os.path.join(HERE,"results"); os.makedirs(OUT,exist_ok=True)
A=C.Arm(); Q=A.sample(3000,0); T=[A.terms(q) for q in Q]
TG=np.array([t[0] for t in T]); SZ=np.array([t[1] for t in T]); ADD=np.array([C.ADD_W07[a] for a in C.ARM])
B=list(zip(A.lo,A.hi))
def worst(i,m):
    f=np.abs(TG[:,i]+m*SZ[:,i]); best=(float(f.max()),Q[f.argmax()].copy(),"sample")
    for k in np.argsort(-f)[:8]:
        r=minimize(lambda q:-abs(A.terms(q)[0][i]+m*A.terms(q)[1][i]),Q[k],method="L-BFGS-B",bounds=B)
        if -r.fun>best[0]: best=(float(-r.fun),r.x.copy(),"opt")
    return best
def need(i,m): v,q,_=worst(i,m); return v+ADD[i],q
R=dict(joints={},mmax={},cases={})
for i,a in enumerate(C.ARM):
    s3=float((np.abs(TG[:,i]+3*SZ[:,i])).max()+ADD[i]); n0,q0=need(i,0.0); n3,q3=need(i,3.0)
    t=A.terms(q3); R["joints"][a]=dict(sample3=round(s3,2),need0=round(n0,2),need3=round(n3,2),q3_deg=[round(float(x),1) for x in np.degrees(q3)],
                                     rho3=round(float(t[4]),3),add=float(ADD[i]),diff_pct=round((n3/s3-1)*100,2))
for act in ("TQ","RI85"):
    lim=C.RATED[act]/C.SF
    for i,a in enumerate(C.ARM[:2]):
        lo,hi=0.0,30.0
        while hi-lo>0.001:
            mid=(lo+hi)/2
            if need(i,mid)[0]<=lim: lo=mid
            else: hi=mid
        R["mmax"][f"{act}.{a}"]=round(lo,3)
for case,acts in C.CASES.items():
    R["cases"][case]={a:dict(act=acts[a],rated=C.RATED[acts[a]],peak=C.PEAK[acts[a]],need3=R["joints"][a]["need3"],required=round(R["joints"][a]["need3"]*C.SF,2),
                             margin=round(C.margin(C.RATED[acts[a]],R["joints"][a]["need3"]),1)) for a in C.ARM}
# 손 검산(pitch, 팔 수평): 필요 ≈ |τ_g| + 3 g ρ_eff + 가속 — ρ_eff = 짐 몫 / (3 g)
qh=np.array(R["joints"]["shoulder_pitch"]["q3_deg"]); th=A.terms(np.radians(qh)); jp=A.m.joint("left_shoulder_pitch_joint").id
rv=th[5]-A.d.xanchor[jp]; lever=float(np.cross(rv,[0,0,-1])@A.d.xaxis[jp])                 # 수직 하중의 pitch 축 레버(= 축에 수직인 수평 거리)
R["hand"]=dict(tau_g=round(abs(float(th[0][0])),2),payload=round(abs(float(3*th[1][0])),2),rho=round(float(th[4]),3),lever=round(lever,3),y_off=round(float(rv[1]),3),
               hand_payload=round(3*C.G*lever,2),add=float(ADD[0]),
               total=round(abs(float(th[0][0]+3*th[1][0]))+float(ADD[0]),2))
# 4. BOM 질량 리스크: 왼팔 링크 + 그리퍼 질량 · 관성을 k 배 했을 때 pitch 20 % 가 깨지는 k (3 kg, 최악 자세 재최적화, 베이스 가속분은 상수 유지)
mdl=A.m; ids=[i for i in range(mdl.nbody) if mdl.body(i).name.startswith(("left_shoulder","left_elbow","left_gripper","left_finger"))]; m0=mdl.body_mass.copy(); I0=mdl.body_inertia.copy()
def need_k(k):
    mdl.body_mass[ids]=m0[ids]*k; mdl.body_inertia[ids]=I0[ids]*k
    r=minimize(lambda q:-abs(A.terms(q)[0][0]+3*A.terms(q)[1][0]),np.radians(R["joints"]["shoulder_pitch"]["q3_deg"]),method="L-BFGS-B",bounds=B); return float(-r.fun)+ADD[0]
R["mass_k"]={}
for act in ("RI85","TQ"):
    lim=C.RATED[act]/C.SF; lo,hi=1.0,4.0
    while hi-lo>0.001:
        mid=(lo+hi)/2; lo,hi=(mid,hi) if need_k(mid)<=lim else (lo,mid)
    R["mass_k"][act]=round(lo,3)
mdl.body_mass[:]=m0; mdl.body_inertia[:]=I0
R["mass_k_lin"]=round(1+(C.RATED["RI85"]/C.SF-R["joints"]["shoulder_pitch"]["need3"])/R["hand"]["tau_g"],3)
json.dump(R,open(os.path.join(OUT,"freeze_cdr.json"),"w",encoding="utf-8"),ensure_ascii=False,indent=1)
J=R["joints"]; h=R["hand"]
L=["# CDR 동결 — 최악 자세 국소 최적화 (week12, 함태훈) — 자동 생성 `sim/w12/w12_freeze.py`","",
   "필요 토크 = 파지 중 정적 최악(왼팔, 짐 @ 파지 중심, 그리퍼 0.9 kg) + 베이스 설계 가속 추가분(1 m/s² · 1.57 rad/s², 7주차). 여유율 = (정격 − 필요)/필요 ≥ 20 %. 정격 TQ 118.8 / 피크 381.7, RI85 72.6 / 181.5 N·m (A2 사양서 10/19 판)","",
   "## 1. 필요 토크 — 무작위 표본(10주차) vs 국소 최적화(CDR 고정값)","","| 관절 | 짐 0 kg | 3 kg 표본 3,000 (10주차) | **3 kg 최적화 (CDR)** | 차 % | 최악 자세 ° (pitch · roll · yaw · elbow) | 가속 추가분 |","|---|---|---|---|---|---|---|"]
for a,j in J.items(): L.append(f"| {a} | {j['need0']:.2f} | {j['sample3']:.2f} | **{j['need3']:.2f}** | {j['diff_pct']:+.2f} | {' · '.join(str(x) for x in j['q3_deg'])} | {j['add']:.2f} |")
L+=["",f"- 손 검산(pitch, 팔 앞으로 수평): 로봇 중력 {h['tau_g']} + 짐 {h['payload']} N·m(손 계산 3 · 9.81 · 레버 {h['lever']} m = {h['hand_payload']} — 레버 = 파지 중심의 앞쪽 거리, ρ {h['rho']} m 에는 pitch 축 방향 {h['y_off']} m 가 섞여 있어 레버가 아님) + 가속 {h['add']} = **{h['total']} N·m**",
    "- roll 은 팔을 옆으로 수평(roll 상한 85.9°)일 때 최악 — 무작위 표본이 상한 근처를 덜 뽑아 2 % 낮게 나왔음","",
    "## 2. 여유율 (3 kg, CDR 고정)","","| case | 관절 | 구동기 | 정격 / 피크 | 필요 | 요구 정격(× 1.2) | 여유율 | 판정 |","|---|---|---|---|---|---|---|---|"]
for case,d in R["cases"].items():
    for a,x in d.items(): L.append(f"| {case} | {a} | {x['act']} | {x['rated']} / {x['peak']} | {x['need3']:.2f} | {x['required']:.2f} | {x['margin']:.1f} % | {'OK' if x['margin']>=20 else 'NG'} |")
L+=["","## 3. 20 % 를 지키는 최대 짐 m_max (짐마다 최악 자세 재최적화)","","| 구동기 | pitch kg | roll kg |","|---|---|---|"]
for act in ("TQ","RI85"): L.append(f"| {act} | {R['mmax'][act+'.shoulder_pitch']:.3f} | {R['mmax'][act+'.shoulder_roll']:.3f} |")
L+=["","- 10주차(표본) m_max pitch RI85 4.88 · TQ 11.04 kg → 결론(3 kg 통과, 제한 불필요) 같음"]
L+=["","## 4. BOM 질량 리스크 — 팔 질량이 얼마나 늘어도 20 % 를 지키나 (3 kg, pitch)","",
    f"- 왼팔 링크 4개 + 그리퍼 질량 · 관성을 k 배: **RI85 k ≤ {R['mass_k']['RI85']} (+{(R['mass_k']['RI85']-1)*100:.1f} %) · TQ k ≤ {R['mass_k']['TQ']}** (최악 자세 재최적화, 베이스 가속분 상수)",
    f"- 선형 검산: 1 + (60.5 − 필요 {R['joints']['shoulder_pitch']['need3']}) / 로봇 중력 {R['hand']['tau_g']} = {R['mass_k_lin']} — 같은 자세면 로봇 중력이 질량에 비례"]
open(os.path.join(OUT,"freeze_cdr.md"),"w",encoding="utf-8").write("\n".join(L)+"\n"); print("\n".join(L))
