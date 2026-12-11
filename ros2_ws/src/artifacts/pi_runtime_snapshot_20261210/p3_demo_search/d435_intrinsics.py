#!/usr/bin/env python3
"""[12-09] D435 공장 내부값 읽기(Pi, 읽기만). launch가 꺼져 카메라를 아무도 안 쓸 때 실행한다. 팔·바퀴·그리퍼 명령 0.

팀 결정(12-09 정정): 컬러 640×360@30 + 깊이 424×240@30(컬러 정렬). 이 해상도의 camera_info 주 값은 드라이버 공장값이다.
  (컬러에 정렬하면 정렬된 깊이는 컬러 640×360 내부값을 쓴다 — 원본 깊이 424×240 내부값도 함께 남긴다.)
방법(앞에서 되는 것 하나):
  1) pyrealsense2가 있으면 스트림을 켜지 않고 프로파일별 내부값을 읽는다(컬러·깊이 전부).
  2) 없으면 rs-enumerate-devices -c 출력을 그대로 저장한다(PATH와 /opt/ros/*/bin에서 찾음).
  3) 둘 다 없으면 realsense2_camera 노드를 이 프로세스 그룹으로 20 s만 켜서 컬러 640×360 camera_info 1개를 받고 끈다.
저장: ~/p3_demo_search/reports/d435_intrinsics_<시각>.json (+ 2)면 .txt). 끝 줄에 640×360·640×480 컬러 fx fy cx cy를 출력.
"""
import glob, json, os, shutil, signal, subprocess, sys, time
from pathlib import Path

WANT = [(640, 360), (640, 480), (424, 240), (1280, 720)]


def via_pyrealsense():
    import pyrealsense2 as rs  # noqa: F401
    ctx = rs.context()
    devs = list(ctx.query_devices())
    if not devs:
        raise RuntimeError('D435 없음(USB?)')
    out = []
    d = devs[0]
    info = {k: d.get_info(getattr(rs.camera_info, k)) for k in ('name', 'serial_number', 'firmware_version') if d.supports(getattr(rs.camera_info, k))}
    for s in d.query_sensors():
        for p in s.get_stream_profiles():
            if not p.is_video_stream_profile():
                continue
            v = p.as_video_stream_profile()
            if (v.width(), v.height()) not in WANT or p.fps() != 30:
                continue
            i = v.get_intrinsics()
            out.append(dict(stream=str(p.stream_type()).split('.')[-1], fmt=str(p.format()).split('.')[-1], w=i.width, h=i.height,
                            fps=p.fps(), fx=i.fx, fy=i.fy, cx=i.ppx, cy=i.ppy, model=str(i.model).split('.')[-1], coeffs=list(i.coeffs)))
    return dict(method='pyrealsense2', device=info, profiles=out)


def find_rs_enum():
    p = shutil.which('rs-enumerate-devices')
    if p:
        return p
    c = sorted(glob.glob('/opt/ros/*/bin/rs-enumerate-devices'))
    return c[0] if c else None


def via_rs_enum(txt_path):
    exe = find_rs_enum()
    if not exe:
        raise RuntimeError('rs-enumerate-devices 없음')
    r = subprocess.run([exe, '-c'], capture_output=True, text=True, timeout=60)
    Path(txt_path).write_text(r.stdout + '\n--- stderr ---\n' + r.stderr)
    if r.returncode != 0 or 'Intrinsic' not in r.stdout:
        raise RuntimeError(f'rs-enumerate-devices 실패 rc={r.returncode}')
    return dict(method='rs-enumerate-devices -c', exe=exe, txt=str(txt_path), parsed=parse_rs_enum(r.stdout))


def parse_rs_enum(text):
    """'Intrinsic of "Color" / 640x360 / {...}' 블록에서 PPX·PPY·Fx·Fy를 뽑는다(형식이 달라도 원문 txt는 남김)."""
    out = []; cur = None
    for line in text.splitlines():
        s = line.strip()
        if s.startswith('Intrinsic of'):
            cur = dict(head=s); out.append(cur)
        elif cur is not None and ':' in s:
            k, v = [x.strip() for x in s.split(':', 1)]
            if k in ('Width', 'Height', 'PPX', 'PPY', 'Fx', 'Fy', 'Distortion', 'Coeffs'):
                cur[k] = v
    return out


def via_ros_node():
    """realsense2_camera 노드를 자기 프로세스 그룹으로 켜고 camera_info 1개만 받고 그 그룹만 끈다."""
    cmd = ['ros2', 'run', 'realsense2_camera', 'realsense2_camera_node', '--ros-args', '-r', '__ns:=/d435meas',
           '-p', 'rgb_camera.color_profile:=640,360,30', '-p', 'depth_module.depth_profile:=424,240,30',
           '-p', 'enable_depth:=true', '-p', 'align_depth.enable:=true', '-p', 'enable_infra1:=false', '-p', 'enable_infra2:=false']
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import CameraInfo
        rclpy.init(); node = Node('d435_intrinsics_read'); got = {}
        t0 = time.monotonic(); subs = {}
        while time.monotonic() - t0 < 20 and len(got) < 2:
            for name, types in node.get_topic_names_and_types():
                if name.startswith('/d435meas') and name.endswith('camera_info') and name not in subs and 'sensor_msgs/msg/CameraInfo' in types:
                    subs[name] = node.create_subscription(CameraInfo, name, lambda m, n=name: got.setdefault(n, m), 1)
            rclpy.spin_once(node, timeout_sec=0.2)
        res = {n: dict(w=m.width, h=m.height, fx=m.k[0], fy=m.k[4], cx=m.k[2], cy=m.k[5], d=list(m.d), model=m.distortion_model)
               for n, m in got.items()}
        node.destroy_node(); rclpy.shutdown()
        if not res:
            raise RuntimeError('20 s 안에 camera_info 없음')
        return dict(method='realsense2_camera node 640x360 (20 s)', camera_info=res)
    finally:
        try:
            os.killpg(proc.pid, signal.SIGINT); proc.wait(timeout=10)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass


def main():
    out = Path.home() / 'p3_demo_search' / 'reports'; out.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime('%Y%m%dT%H%M%S')
    path, txt = out / f'd435_intrinsics_{stamp}.json', out / f'd435_intrinsics_{stamp}.txt'
    busy = subprocess.run(['pgrep', '-a', '-f', 'realsense2_camera_node'], capture_output=True, text=True).stdout.strip()
    if busy:
        print('카메라 노드가 이미 돌고 있음(launch를 먼저 끄세요):\n' + busy); return 3
    tries = []
    res = None
    for f in (via_pyrealsense, lambda: via_rs_enum(txt), via_ros_node):
        try:
            res = f(); break
        except Exception as e:  # noqa: BLE001
            tries.append(repr(e))
    rec = dict(tool='d435_intrinsics', t=stamp, tries_failed=tries, result=res)
    path.write_text(json.dumps(rec, indent=1, ensure_ascii=False))
    if res is None:
        print('세 방법 모두 실패:', tries); print(json.dumps(dict(status='failed', report=str(path)), ensure_ascii=False)); return 2
    if res['method'] == 'pyrealsense2':
        for p in res['profiles']:
            if (p['stream'].lower().startswith('color') and p['w'] == 640) or (p['stream'].lower().startswith('depth') and p['w'] == 424):
                print(f"{p['stream']} {p['w']}x{p['h']}: fx {p['fx']:.2f} fy {p['fy']:.2f} cx {p['cx']:.2f} cy {p['cy']:.2f}")
    elif res['method'].startswith('rs-enumerate'):
        for b in res['parsed']:
            if '640x360' in b['head'] or '640x480' in b['head'] or '424x240' in b['head']:
                print(b['head'], {k: b.get(k) for k in ('Fx', 'Fy', 'PPX', 'PPY')})
    else:
        for n, c in res['camera_info'].items():
            print(n, f"{c['w']}x{c['h']} fx {c['fx']:.2f} fy {c['fy']:.2f} cx {c['cx']:.2f} cy {c['cy']:.2f}")
    print(json.dumps(dict(status='ok', method=res['method'], report=str(path)), ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
