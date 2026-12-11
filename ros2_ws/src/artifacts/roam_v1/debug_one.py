import json, math, sys, os
sys.argv=['x']; exec(open('artifacts/roam_v1/replay_hints.py').read().split('out = []')[0])
sys.path.insert(0, 'lessons/13-react/yolo_near'); import yolo_near_extract as Y
ep = sys.argv_ep if hasattr(sys,'argv_ep') else os.environ['EP']
e = json.load(open(f'{ep}/episode.json')); L=[json.loads(l) for l in open(f'{ep}/frames.jsonl')]
tgt = next((l['target_odom'] for l in L if l.get('target_odom')), None)
lo, hi = SS.item_top_lim(e['item'], e['orientation'], 0.035, SS.STANDING_TOP_MIN); OAR.TOP_MIN, OAR.TOP_MAX = lo, hi; OAR.R_MAX = 2.0
for l in L:
    if l.get('phase') != 'bin_search': continue
    j=l['joints']; q=[j['joint1']-OFF[0], j['joint2']-OFF[1], j['joint3']-OFF[2], j['joint4']-OFF[3]]
    dp=f'{ep}/frames/{l["i"]:06d}_depth.png'
    if not os.path.exists(dp): continue
    dep=cv2.imread(dp, cv2.IMREAD_UNCHANGED); K=[float(v) for v in e['camera']['K']]
    Tb=np.array(CPS.fk(q,'camera_color_optical_frame'),float); x,y,yaw=l['odom']; c,s=math.cos(yaw),math.sin(yaw)
    T=SS.cam_fix((np.array([[c,-s,0,x],[s,c,0,y],[0,0,1,0],[0,0,0,1.]])@Tb).tolist())
    b,cut = Y.cylinder_box(np.array(T), K, dep.shape[1], dep.shape[0], tgt[0], tgt[1], 0.0, 0.133, 0.02625) if tgt else (None,None)
    f=SS.find_roi_split(SS.cut_range_edges(dep,K,T),K,T,(x,y))
    near=[(cc.get('why'), round(cc.get('dist',-1),2), round(cc.get('top',-1),3), round(cc.get('width',-1),3)) for cc in (f.get('candidates') or [])+(f.get('rejected') or []) if cc.get('xy') is not None and tgt and math.dist(cc['xy'],tgt)<0.2]
    print(l['i'], 'j4', round(q[3],3), 'odom', [round(v,2) for v in l['odom']], 'coke box', b, cut, 'dist', round(math.dist((x,y),tgt),2) if tgt else None, 'blobs near tgt', near, 'n blobs', len(f.get('candidates') or [])+len(f.get('rejected') or []))
