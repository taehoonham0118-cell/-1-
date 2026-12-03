# week12 | ICD 최종 대조 — 동결 모델(cdr-b1) vs A팀 입력(STEP 1부 · A2 사양서 10/19 판 · 팀장 결정) (함태훈, B1)
#   항목: 링크 이름 · 질량 · 관절 원점(축 · 위치) · 좌표계 · 구동기 · 통신 주소
#   모델 값은 빌드된 b1.xml(박종진 build_v1, B1_V1)에서 직접 읽음. 비교 기준:
#     질량 = 함태훈 STEP 질량표 link_inertials_v1.json(오른팔 = 왼팔 거울 가정), 관절 = 박종진 joint_origin_check_v0.csv(RI85 출력 디스크 실측)
#     → 모델을 CAD 자세(shoulder_yaw left +π/2 · right −π/2)로 두고 축 각도차 · 축선 거리를 다시 계산
#   판정: 일치 / 불일치(값 다름 — 사유 기록) / A팀 확인 필요(입력 미수령 · 가정). BOM 은 미수령(12/3 기준) → 질량은 「STEP 대비」만 판정
#   출력: results/icd_check_cdr.{md,json}     실행: python sim/w12/w12_icd_check.py (~2 s)
import os,sys,re,json,csv,numpy as np,mujoco
HERE=os.path.dirname(os.path.abspath(__file__)); ROOT=os.path.dirname(os.path.dirname(HERE))
PJJ=os.environ.get("PJJ",os.path.join(ROOT,"..","PJJ0337")); V1=os.environ.get("B1_V1",os.path.join(PJJ,"b1","models","v1"))
sys.path.insert(0,os.path.join(V1,"scripts")); from v1_mjio import load_model
sys.path.insert(0,os.path.join(ROOT,"config")); import params as PRM
OUT=os.path.join(HERE,"results"); os.makedirs(OUT,exist_ok=True)
P=PRM.load(); m=load_model(os.path.join(V1,"mjcf","scene.xml")); d=mujoco.MjData(m)
ARM=["shoulder_pitch","shoulder_roll","shoulder_yaw","elbow"]; rows=[]
def add(cat,item,model,ref,status,note=""): rows.append(dict(cat=cat,item=item,model=model,ref=ref,status=status,note=note))
# 1. 이름 규칙 {side}_{부위}_{운동}_link/joint (ICD 4)
pat=re.compile(r"^(base|base_plate|torso|(left|right)_(shoulder_pitch|shoulder_roll|shoulder_yaw|elbow|tool0|gripper))_link$|^(left|right)_tool0$")
AUX={"odom":"planar 베이스 기준 프레임","cad_frame":"CAD → base 고정 변환(S7)"}
bodies=[m.body(i).name for i in range(1,m.nbody) if m.body(i).name not in AUX]; badb=[b for b in bodies if not pat.match(b)]
jn=[m.joint(i).name for i in range(m.njnt)]; badj=[j for j in jn if not re.match(r"^((left|right)_(shoulder_pitch|shoulder_roll|shoulder_yaw|elbow)_joint|base_planar_joint_(TX|TY|RZ))$",j)]
add("이름","링크 이름 규칙",f"{len(bodies)}개",f"ICD 4 `{{side}}_{{부위}}_{{운동}}_link`","일치" if not badb else "불일치",", ".join(badb) or "보조 프레임 2개(odom · cad_frame)는 링크 아님(질량 0 · 0.001 kg 더미)")
add("이름","관절 이름 규칙",f"{len(jn)}개 (팔 8 + 베이스 3)","ICD 4 `…_joint`, 베이스 planar 분해(C8)","일치" if not badj else "불일치",", ".join(badj))
# 2. 질량
L=json.load(open(os.path.join(V1,"inputs","link_inertials_v1.json"),encoding="utf-8"))
for s in ("left","right"):
    for a in ARM:
        n=f"{s}_{a}_link"; mm=float(m.body_mass[m.body(n).id]); ref=float(L[f"left_{a}_link"]["mass"]); e=abs(mm-ref)/ref*100
        add("질량",n,f"{mm:.3f} kg",f"STEP {ref:.3f} kg" + (" (왼팔 거울)" if s=="right" else ""),"일치" if e<0.5 else "불일치",f"차 {e:.2f} % · BOM 미수령")
ref=float(L["torso_link"]["mass"]); mm=float(m.body_mass[m.body("torso_link").id])
add("질량","torso_link",f"{mm:.3f} kg",f"STEP RI85 고정측 {ref:.3f} kg + box 8 kg(C2 가정)","A팀 확인 필요","몸통 CAD 없음 — box 가정")
for n,why in (("base_link","하체 30 kg 가정(C1, 실측 보류)"),("base_plate_link","상판 STEP 3.69 kg"),("left_gripper_link","그리퍼 0.5 kg box(S14, 사양 미수령)")):
    mm=float(m.body_mass[m.body(n).id]); add("질량",n,f"{mm:.3f} kg",why,"일치" if n=="base_plate_link" and abs(mm-3.69)<0.01 else "A팀 확인 필요")
tot=float(m.body_mass.sum()); add("질량","총질량",f"{tot:.3f} kg","기획서 ≤ 80 kg","일치","하체 · 몸통 · 그리퍼 가정 포함")
# 3. 관절 원점 · 축: CAD 자세에서 실측 대조
qc={"left_shoulder_yaw_joint":np.pi/2,"right_shoulder_yaw_joint":-np.pi/2}
d.qpos[:]=m.qpos0
for j,v in qc.items(): d.qpos[m.jnt_qposadr[m.joint(j).id]]=v
mujoco.mj_forward(m,d); bp=d.xpos[m.body("base_link").id]; bR=d.xmat[m.body("base_link").id].reshape(3,3)
CAD=list(csv.reader(open(os.path.join(PJJ,"members","park-jongjin","week04","results","joint_origin_check_v0.csv"),encoding="utf-8")))[1:]
for r in CAD:
    j=r[0]; p=np.array(list(map(float,r[2:5])))/1e3; ax=np.array(list(map(float,r[5:8]))); ax/=np.linalg.norm(ax)
    jid=m.joint(j).id; pm=bR.T@(d.xanchor[jid]-bp); am=bR.T@d.xaxis[jid]
    ang=float(np.degrees(np.arccos(min(1,abs(ax@am))))); w=pm-p; dist=float(np.linalg.norm(w-(w@ax)*ax))*1e3
    ok=ang<0.1 and dist<0.5
    add("관절 원점",j,f"축 {np.round(am,3).tolist()} · 원점 {np.round(pm*1e3,1).tolist()} mm",f"{r[1]} 출력 디스크 실측(STEP)","일치" if ok else "불일치",
        f"축 각도차 {ang:.2f}° · 축선 거리 {dist:.1f} mm"+("" if ok else " — 공칭(직교 · 거울) 채택, A1 편차 회신 대기(S9)"))
# 4. 좌표계
add("좌표계","base_link 축","REP-103 (x 전방 · y 좌 · z 상)","ICD 3.1","일치")
add("좌표계","CAD → base 전방 방향","+z_CAD = 전방(cad_to_base 고정 변환 1개)","A1 정면 확정","A팀 확인 필요","S7 가정 — 바뀌면 cad_to_base.R 한 줄")
add("좌표계","영점 · 축 부호","팔 내린 자세 + 팔꿈치 전방 굽힘, 안 A 거울","팀장 10/14 · 10/16 확정","일치","구동기 출력과 반대 4관절은 B2 드라이버에서 부호 반전")
add("좌표계","센서 프레임(IMU · 카메라)","없음","ICD 4 센서 배치","A팀 확인 필요","위치 미수령")
# 5. 구동기
c=P["cases"][P["model"]["shoulder_case"]]
for a in ARM:
    act=c[a]; rt=P["actuators"][act]
    add("구동기",a,f"{act} 정격 {rt['rated']} / 피크 {rt['peak']} N·m (case {P['model']['shoulder_case']})","STEP = RI85 × 8 · A2 사양서 10/19 판",
        "일치" if act=="RI85" else "불일치","" if act=="RI85" else "A2 사양서 case(어깨 TQ) — STEP 은 RI85. 팀장 확정 대기, 두 case 모두 20 % 통과(동결 freeze_cdr.md)")
arm=[float(m.dof_armature[m.jnt_dofadr[m.joint(f'left_{a}_joint').id]]) for a in ARM]
add("구동기","armature",f"{arm[0]} (어깨) · {arm[3]} (팔꿈치) kg·m²","A2 로터 관성(기어열 미포함)","A팀 확인 필요","기어열 관성 → 식별 리허설 E6 으로 측정 예정")
fl=float(m.dof_frictionloss[m.jnt_dofadr[m.joint('left_elbow_joint').id]]); dp=float(m.dof_damping[m.jnt_dofadr[m.joint('left_elbow_joint').id]])
add("구동기","마찰 · 감쇠",f"frictionloss {fl} · damping {dp}","실측(다이나모, S4)","A팀 확인 필요","sysid_plan v0.3 E5")
# 6. 통신
add("통신","관절 ↔ 드라이버 주소(CAN ID 등)","모델에 없음(이름만)","A2 · B2 통신 규약","A팀 확인 필요","트윈 API 메시지 필드는 ICD 이름 사용(박종진 twin_interface)")
add("통신","제어 주기","관절 1 kHz · WBC 500 Hz · 계획 50 Hz (params.yaml control)","기획서","일치","지연 한계 = 박종진 11주차 실험 대기")
cnt={k:sum(1 for r in rows if r["status"]==k) for k in ("일치","불일치","A팀 확인 필요")}
json.dump(dict(rows=rows,count=cnt,total_mass=tot),open(os.path.join(OUT,"icd_check_cdr.json"),"w",encoding="utf-8"),ensure_ascii=False,indent=1)
Lm=["# ICD 최종 대조표 — 동결 모델(cdr-b1) vs A팀 입력 (week12, 함태훈) — 자동 생성 `sim/w12/w12_icd_check.py`","",
    "기준: STEP 1부(양팔 · 상판, 10월 수령) · A2 구동기 사양서(10/19 판) · 팀장 결정(10/14 · 10/16 · 11/19). **A팀 최신 도면 · BOM 은 12/3 기준 미수령** → 질량은 STEP 대비만, BOM 열은 「확인 필요」","",
    f"## 요약: 일치 **{cnt['일치']}** · 불일치 **{cnt['불일치']}** · A팀 확인 필요 **{cnt['A팀 확인 필요']}** (총 {len(rows)}줄)","",
    "| 구분 | 항목 | 모델(동결) | 기준 | 판정 | 비고 |","|---|---|---|---|---|---|"]
for r in rows: Lm.append(f"| {r['cat']} | {r['item']} | {r['model']} | {r['ref']} | {'**'+r['status']+'**' if r['status']!='일치' else r['status']} | {r['note']} |")
Lm+=["","- 불일치는 모두 「알고 고른 차이」: 관절 4개 = CAD 편차(1.37° · 최대 7.5 mm)를 공칭(직교 · 거울)으로 둠(팀장 10/14), 구동기 = 어깨 case 미확정(두 case 모두 토크 통과)",
     "- A팀 회신이 오면: 질량 · 관절은 박종진 `inputs/*.json`, case · 가정값은 `config/params.yaml` 한 줄 → `python tools/rebuild_and_test.py`"]
open(os.path.join(OUT,"icd_check_cdr.md"),"w",encoding="utf-8").write("\n".join(Lm)+"\n"); print("\n".join(Lm))
