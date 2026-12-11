import sys, json, math, os, glob, numpy as np, cv2
sys.path.insert(0,'/home/pa4/waffle-mpx-lyrical/lessons/13-react')
import capture_pose_v2_search as CPS
poses=json.load(open('/home/pa4/waffle-mpx-lyrical/arm_poses.json'))
OFF=[float(poses['_j1_front'])]+[float(v) for v in poses['_offsets']]
def fit(dep,K):
    fx,fy,cx,cy=K[0],K[4],K[2],K[5]
    H,W=dep.shape
    vs,us=np.mgrid[100:H:3,0:W:3]
    m=np.ones_like(vs,bool)
    m&=~((vs>180)&(us>40)&(us<400))   # 그리퍼
    m&=~((vs>170)&(us>570))           # 오른쪽 손가락
    z=dep[vs,us].astype(float)/1000; m&=(z>0.2)&(z<1.2)
    u,v,z=us[m],vs[m],z[m]
    P=np.c_[(u-cx)/fx*z,(v-cy)/fy*z,z]
    best=None
    rng=np.random.default_rng(0)
    for _ in range(200):
        s=P[rng.choice(len(P),3,replace=False)]
        n=np.cross(s[1]-s[0],s[2]-s[0]); nn=np.linalg.norm(n)
        if nn<1e-9: continue
        n/=nn; d=-n@s[0]; inl=np.abs(P@n+d)<0.008
        if best is None or inl.sum()>best[0]: best=(inl.sum(),inl)
    Q=P[best[1]]; c=Q.mean(0); _,_,vt=np.linalg.svd(Q-c); n=vt[2]
    if n[1]>0: n=-n          # 광학 y 아래 → 바닥 법선(위)은 -y 쪽
    h=abs(n@c)
    pitch=math.degrees(math.asin(np.clip(-n[2],-1,1)))   # 광축(z)과 바닥면 사이 각 = 아래로 숙인 각
    return pitch,h,best[0]/len(P)
rows=[]
for p in sorted(glob.glob(sys.argv[1])):
    js=json.load(open(p)); jp=p.replace('.json','_depth.png')
    if not os.path.exists(jp) or 'joints' not in js: continue
    dep=cv2.imread(jp,cv2.IMREAD_UNCHANGED); K=js['K']
    j=js['joints']; q=[j['joint1']-OFF[0], j['joint2']-OFF[1], j['joint3']-OFF[2], j['joint4']-OFF[3]]
    T=np.array(CPS.fk(q,'camera_color_optical_frame'),float)
    model=math.degrees(math.asin(-T[2,2]))
    pr,h,frac=fit(dep,K)
    rows.append((os.path.basename(p)[:24],js.get('t'),round(model,1),round(pr,1),round(model-pr,1),round(h,3),round(T[2,3],3),round(frac,2),[round(v,3) for v in q]))
for r in rows: print(r)
d=[r[4] for r in rows]; print('모형−실제 각 평균 %.2f° (sd %.2f, %d장), CAM_PITCH_FIX 4.35°' % (np.mean(d), np.std(d), len(d)))
