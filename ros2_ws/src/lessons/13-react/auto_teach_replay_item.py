import sys, json, math, os, numpy as np, cv2
from collections import Counter
sys.path.insert(0,'/home/pa4/waffle-mpx-lyrical/lessons/13-react'); sys.path.insert(0,'/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi')
sys.argv=['x']
import search_spin as SS
import capture_pose_v2_search as CPS
OAR=SS.OAR
poses=json.load(open('/home/pa4/waffle-mpx-lyrical/arm_poses.json'))
OFF=[float(poses['_j1_front'])]+[float(v) for v in poses['_offsets']]
OAR.TOP_MIN, OAR.TOP_MAX = max(0.02, .133-.035), .133+.035
D='/home/pa4/waffle-mpx-lyrical/artifacts/auto_teach_data/20261210T191729/'
fix=float(sys.argv[1]) if len(sys.argv)>1 else SS.CAM_PITCH_FIX_DEG
for ep in ('ep_001','ep_002'):
    K=np.array(json.load(open(D+ep+'/photos/'+[f for f in os.listdir(D+ep+'/photos') if f.endswith('.json')][0]))['K'])
    fr=[json.loads(l) for l in open(D+ep+'/approach/frames.jsonl')]
    cnt=Counter(); cand=0; ex=[]
    for r in fr:
        p=D+ep+f"/approach/frames/{r['i']:06d}_depth.png"
        if not os.path.exists(p): continue
        dep=cv2.imread(p,cv2.IMREAD_UNCHANGED)
        j=r['joints']; q=[j['joint1']-OFF[0], j['joint2']-OFF[1], j['joint3']-OFF[2], j['joint4']-OFF[3]]
        Tb=np.array(CPS.fk(q,'camera_color_optical_frame'),float)
        x,y,yaw=r['odom']; c,s=math.cos(yaw),math.sin(yaw)
        To=np.array([[c,-s,0,x],[s,c,0,y],[0,0,1,0],[0,0,0,1.]])
        T=SS.cam_fix((To@Tb).tolist(), fix)
        f=OAR.find_roi(SS.cut_range_edges(dep,K,T),K,T,(x,y))
        cs=f.get('candidates') or []
        if cs: cand+=1
        # 빨간 코크 쪽(가장 가까운 거리 .5~1.0) 거부 사유
        for c_ in f.get('rejected') or []:
            if c_.get('dist') is not None and 0.5<c_['dist']<1.05 and c_.get('width',0)<0.12:
                cnt[tuple(c_['why'])]+=1
                if len(ex)<4: ex.append((r['i'],c_.get('dist'),c_.get('top'),c_.get('width'),c_['why']))
    print(ep,'fix',fix,'장',len(fr),'후보 있는 장',cand,'코크 크기 거부 사유',dict(cnt)); print('  예',ex)
