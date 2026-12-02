# sysid 리허설 공통 (week11, 함태훈) — 「가짜 실측」 측정 모델 · 여기 궤적 · 회귀 도우미
#   측정 모델 SENSOR = 박종진 11주차 지연 · 양자화 모델 자리. 값이 오면 이 dict 만 바꾼다(현재 = 임시 가정, 출처 열 참고)
#     delay_s     : 엔코더 각도가 토크(전류) 기록보다 늦게 찍히는 시간(통신 · 버퍼). 식별 때 알면 시간 이동으로 보정
#     enc_bits    : 출력축 엔코더 분해능 [bit/rev] → 양자화 2π/2^bits
#     tau_sigma   : 토크(= K_t · 전류) 측정 잡음 표준편차 [N·m], tau_lsb 양자화 [N·m]
#     rate_hz     : 기록 주기(관절 루프 1 kHz)
#   미분: 기록 후 오프라인 영위상 Butterworth(4차, fc) 로 q 를 거른 뒤 중앙차분 → q̇, q̈ (τ 도 같은 필터 = 위상 일치)
import os,numpy as np
from scipy.signal import butter,filtfilt
HERE=os.path.dirname(os.path.abspath(__file__)); OUT=os.path.join(HERE,"results"); os.makedirs(OUT,exist_ok=True)
SENSOR=dict(delay_s=0.002,enc_bits=14,tau_sigma=0.5,tau_lsb=0.01,rate_hz=1000,
            source="임시 가정(박종진 11주차 지연 · 양자화 모델 대기): 지연 2 ms = 박종진 실험 격자 0 · 2 · 5 · 10 ms 의 최소 0 초과값, 14 bit = 0.022°, 토크 잡음 0.5 N·m ≈ TQ 정격 0.4 %")
FC=15.0

def measure(q,tau,rng,S=SENSOR):
    """참값 기록(1 kHz) → 가짜 실측: q 는 지연 · 양자화, τ 는 잡음 · 양자화"""
    n=int(round(S["delay_s"]*S["rate_hz"])); lsb=2*np.pi/2**S["enc_bits"]
    qd=np.vstack([np.repeat(q[:1],n,0),q[:len(q)-n]]) if n else q.copy()
    qm=np.round(qd/lsb)*lsb
    tm=np.round((tau+rng.normal(0,S["tau_sigma"],tau.shape))/S["tau_lsb"])*S["tau_lsb"]
    return qm,tm

def derive(qm,tm,dt,shift=0,fc=FC):
    """영위상 필터 + 중앙차분. shift = 알려진 지연 샘플 수(앞당겨 보정)"""
    if shift: qm=np.vstack([qm[shift:],np.repeat(qm[-1:],shift,0)])
    b,a=butter(4,fc*2*dt); qf=filtfilt(b,a,qm,axis=0); tf=filtfilt(b,a,tm,axis=0)
    qd=np.gradient(qf,dt,axis=0); qdd=np.gradient(qd,dt,axis=0)
    return qf,qd,qdd,tf

def fourier(coef,q0,f0,t):
    """유한 푸리에 급수 여기 궤적 (Swevers 형식): q = q0 + Σ a_l/(ω l) sin(ω l t) − b_l/(ω l) cos(ω l t). coef = (L, 2) [a, b] [rad/s]"""
    w=2*np.pi*f0; q=np.full_like(t,q0,dtype=float); dq=np.zeros_like(t); ddq=np.zeros_like(t)
    for l,(a,b) in enumerate(coef,1):
        q+=a/(w*l)*np.sin(w*l*t)-b/(w*l)*np.cos(w*l*t); dq+=a*np.cos(w*l*t)+b*np.sin(w*l*t); ddq+=-a*w*l*np.sin(w*l*t)+b*w*l*np.cos(w*l*t)
    return q,dq,ddq

def quintic_path(pts,T,hold,dt):
    """점 사이 5차 이동(정지 · 이동 반복) — 「여기 없음」: 집기 같은 일반 동작"""
    Q=[];D=[];A=[]
    for p0,p1 in zip(pts[:-1],pts[1:]):
        p0=np.atleast_1d(p0).astype(float); p1=np.atleast_1d(p1).astype(float)
        for t in np.arange(0,T,dt):
            s=t/T; Q.append(p0+(p1-p0)*(10*s**3-15*s**4+6*s**5)); D.append((p1-p0)*(30*s**2-60*s**3+30*s**4)/T); A.append((p1-p0)*(60*s-180*s**2+120*s**3)/T**2)
        for t in np.arange(0,hold,dt): Q.append(p1); D.append(0*p1); A.append(0*p1)
    return np.array(Q),np.array(D),np.array(A)

def cond_scaled(Y):
    """열 정규화 조건수 σmax/σmin (단위 차이 제거 → 열끼리 얼마나 비슷한가 = 공선성)"""
    Yn=Y/np.linalg.norm(Y,axis=0,keepdims=True); s=np.linalg.svd(Yn,compute_uv=False); return float(s[0]/s[-1])
