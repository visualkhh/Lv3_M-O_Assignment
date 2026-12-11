exec(open('/tmp/claude-1000/s/587435592703/scratchpad/floorpatch_cmp.py').read().split('LIMS =')[0])
OAR.fit_floor = low
for k, v in dict(TOP_MIN=0.098, TOP_MAX=0.168).items(): setattr(OAR, k, v)
tgt = {'cokeremeasure_2612101431': (0.617, 0.194)}
for nm in ['run143012/cokeremeasure_2612101431']:
    nm = '/tmp/claude-1000/s/587435592703/scratchpad/' + nm
    m = json.load(open(nm + '.json')); dep = np.asarray(Image.open(nm + '_depth.png')).astype(np.uint16)
    j = m['joints']; q = [j['joint1'] - .7563, j['joint2'] - .0245, j['joint3'] - .6243, j['joint4'] - .0276]
    Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
    x, y, yaw = m['odom_xyyaw']; c, s = math.cos(yaw), math.sin(yaw)
    T = np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]]) @ Tb
    f = OAR.find_roi(ns['cut_range_edges'](dep, m['K'], T), m['K'], T, (x, y))
    near = tgt[nm.split('/')[-1]]
    cs = [c for c in f.get('rejected', []) if c.get('why') and set(c['why']) <= {'그리퍼 자리', '거리'}
          and ('거리' not in c['why'] or c.get('dist', 9) < OAR.R_MIN) and math.dist(c['xy'], near) < 0.08]
    print('accepted', [(c['roi'], c['width'], c['top'], c['dist'], [round(v, 3) for v in c['xy']], round(math.dist(c['xy'], near), 3)) for c in cs])
