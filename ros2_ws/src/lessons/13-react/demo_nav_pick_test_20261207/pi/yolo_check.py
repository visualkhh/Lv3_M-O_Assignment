#!/usr/bin/env python3
"""YOLO-LINK-01 Pi 쪽(Lv3 승인, 설계 YOLO_LINK_DESIGN_20261210.md 73193a44): 찾기 확인 단계 후보의 정체를 PC yolo_item_node에 묻는다.

- search_spin이 confirm('item') 통과 후보마다, 그 후보를 본 장 가운데 처음·가운데·끝 3장의 컬러(후보를 만든 깊이와 같은 stamp)를 JPEG로
  /yolo_item/request에 보내고 /yolo_item/result(JSON)를 받는다.
- 판정(RULE_BEFORE_REPLAY.md b7daad7d): 한 장 = 클래스 == --item, conf ≥ τ 상자가 깊이 ROI 넓이의 ≥ .5를 덮으면 '맞음',
  다른 클래스 상자가 그렇게 덮으면 '다른 물품', 아니면 '없음'. 3장 중 2장 맞음 → 통과, 2장 다른 물품 → 뺌(다른 물품), 그 밖 → 뺌.
- fail-closed: 2.0 s 안에 3장 결과가 다 안 옴 / req·stamp·model8·τ·해상도 다름 / JSON 깨짐 → 통과로 치지 않음(뺌).
- YOLO는 후보를 빼기만 한다. 이 모듈은 /yolo_item/request 말고는 아무것도 발행하지 않는다(바퀴·팔 명령 없음).
"""
import json
import time

import numpy as np

CLASSES = ['coke250', 'pokeball_soda220_label', 'pokeball_soda220_nolabel', 'chocoemong190_choco', 'chocoemong190_matcha']
MODEL8 = '826d588a'          # artifacts/yolo_item_v1/train/weights/best.pt sha256 앞 8자리(YOLO-ITEM-01 Lv3 결과 승인)
TAU = 0.62                   # tau.json 9e84e35e(검증 10.5%로만 정함)
COV_MIN = 0.5                # b7daad7d(재생 전 고정)
NSEND = 3
NEED = 2
WAIT_S = 2.0
PING_S = 5.0
JPEG_Q = 90                  # 근거: jpeg_rt.py(품질 90) EB-360 달라진 장 0
REQ_TOPIC = '/yolo_item/request'
RES_TOPIC = '/yolo_item/result'


def cov(roi, box):
    """깊이 ROI(x, y, w, h) 넓이 중 상자(x1, y1, x2, y2)가 덮는 비율."""
    x, y, w, h = roi
    ix = max(0.0, min(x + w, box[2]) - max(x, box[0]))
    iy = max(0.0, min(y + h, box[3]) - max(y, box[1]))
    return ix * iy / max(1.0, float(w) * float(h))


def frame_verdict(dets, roi, item, tau=TAU):
    """한 장 → ('match'|'other'|'none', 덮은 다른 클래스 또는 None, 같은 클래스 최대 cov)."""
    same = [cov(roi, d[2:6]) for d in dets if d[0] == item and d[1] >= tau]
    best_same = max(same, default=0.0)
    if best_same >= COV_MIN:
        return 'match', None, round(best_same, 3)
    other = [(cov(roi, d[2:6]), d[0]) for d in dets if d[0] != item and d[1] >= tau]
    o = max(other, default=(0.0, None))
    if o[0] >= COV_MIN:
        return 'other', o[1], round(best_same, 3)
    return 'none', None, round(best_same, 3)


def candidate_verdict(per):
    """per = [frame_verdict 결과 …] (fail-closed로 빠진 장은 호출 전에 걸러짐) → (통과?, 'match'|'other'|'none', 이유)."""
    n_m = sum(v[0] == 'match' for v in per)
    others = [v[1] for v in per if v[0] == 'other']
    if n_m >= NEED:
        return True, 'match', f'YOLO {len(per)}장 중 맞음 {n_m}'
    if len(others) >= NEED:
        top = max(set(others), key=others.count)
        return False, 'other', f'다른 물품(YOLO: {top}, {len(others)}/{len(per)}장)'
    return False, 'none', f'YOLO로 확인 안 됨(맞음 {n_m}/{len(per)}장)'


def pick_frames(n_total, n=NSEND):
    """후보를 본 장 번호 0..n_total-1 가운데 처음·가운데·끝(겹치면 줄어듦)."""
    if n_total <= 0:
        return []
    if n_total <= n:
        return list(range(n_total))
    return sorted({0, (n_total - 1) // 2, n_total - 1})


def bgr_of(msg):
    """sensor_msgs/Image(rgb8·bgr8) → BGR 배열(cv2용), 아니면 None. save_photo와 같은 변환."""
    if msg is None or getattr(msg, 'encoding', '') not in ('rgb8', 'bgr8'):
        return None
    h, w = msg.height, msg.width
    img = np.frombuffer(bytes(msg.data), np.uint8).reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3)
    return np.ascontiguousarray(img[:, :, ::-1] if msg.encoding == 'rgb8' else img)


def check_result(r, req, stamp, hw):
    """받은 JSON(dict) → (dets 또는 None, 이유). stamp = (sec, nanosec), hw = (h, w)."""
    if not isinstance(r, dict):
        return None, 'JSON 아님'
    if r.get('req') != req:
        return None, 'req 다름'
    if list(r.get('stamp') or []) != [int(stamp[0]), int(stamp[1])]:
        return None, f'stamp 다름({r.get("stamp")} ≠ {list(stamp)})'
    if r.get('model8') != MODEL8:
        return None, f'모델 다름({r.get("model8")} ≠ {MODEL8})'
    try:
        if abs(float(r.get('tau')) - TAU) > 1e-9:
            return None, f'τ 다름({r.get("tau")} ≠ {TAU})'
    except (TypeError, ValueError):
        return None, 'τ 없음'
    if r.get('err'):
        return None, f'노드 오류({r.get("err")})'
    if list(r.get('res') or []) != [int(hw[0]), int(hw[1])]:
        return None, f'해상도 다름({r.get("res")} ≠ {list(hw)})'
    dets = r.get('dets')
    if not isinstance(dets, list):
        return None, 'dets 없음'
    out = []
    for d in dets:
        if not (isinstance(d, (list, tuple)) and len(d) == 6 and d[0] in CLASSES):
            return None, 'dets 형식 다름'
        out.append([d[0], float(d[1])] + [float(v) for v in d[2:6]])
    return out, ''


class YoloClient:
    """search_spin 노드에 붙는 요청기. spin(sec)은 search_spin의 spin(콜백 처리)."""

    def __init__(self, node, spin, run_id, log=print):
        import cv2
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String
        self.cv2, self.CI = cv2, CompressedImage
        self.spin, self.run, self.log = spin, run_id, log
        self.pub = node.create_publisher(CompressedImage, REQ_TOPIC, 10)
        node.create_subscription(String, RES_TOPIC, self._on, 10)
        self.got = {}
        self.seq = 0

    def _on(self, msg):
        try:
            r = json.loads(msg.data)
        except Exception:   # noqa: BLE001  깨진 JSON은 무시(받은 것 없음 = fail-closed)
            return
        if isinstance(r, dict) and isinstance(r.get('req'), str) and r['req'].startswith(self.run + ':'):
            self.got[r['req']] = r

    def _send(self, cmsg):
        img = bgr_of(cmsg)
        if img is None:
            return None, '영상 없음(인코딩)'
        t0 = time.monotonic()
        ok, buf = self.cv2.imencode('.jpg', img, [self.cv2.IMWRITE_JPEG_QUALITY, JPEG_Q])
        enc_ms = (time.monotonic() - t0) * 1000
        if not ok:
            return None, 'JPEG 실패'
        self.seq += 1
        req = f'{self.run}:{self.seq}'
        m = self.CI()
        m.header.stamp = cmsg.header.stamp
        m.header.frame_id = req
        m.format = 'jpeg'
        m.data = buf.tobytes()
        self.pub.publish(m)
        st = (cmsg.header.stamp.sec, cmsg.header.stamp.nanosec)
        return dict(req=req, stamp=st, hw=img.shape[:2], jpeg=m.data, enc_ms=round(enc_ms, 1)), ''

    def _wait(self, sent, wait_s):
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait_s and not all(s['req'] in self.got for s in sent):
            self.spin(0.02)
        return round((time.monotonic() - t0) * 1000)

    def check(self, frames, item, wait_s=WAIT_S):
        """frames = [(컬러 메시지, 깊이 ROI), …](같은 후보, 같은 stamp 짝) → 기록 dict(ok, verdict, why, per_frame, wait_ms, sent)."""
        self.got.clear()   # 앞 요청에 늦게 온 결과는 버림(req가 달라 섞이지는 않지만 쌓이지 않게)
        sent, per, rec = [], [], dict(item=item, n=len(frames))
        for cmsg, roi in frames:
            s, why = self._send(cmsg)
            if s is None:
                rec.update(ok=False, verdict='fail', why=f'YOLO 요청 못 보냄({why}) → 뺌(fail-closed)', per_frame=[], wait_ms=0, sent=[])
                return rec
            s['roi'] = [int(v) for v in roi]
            sent.append(s)
        rec['wait_ms'] = self._wait(sent, wait_s)
        bad = []
        for s in sent:
            dets, why = check_result(self.got.pop(s['req'], None), s['req'], s['stamp'], s['hw']) if s['req'] in self.got else (None, f'{wait_s:g} s 안에 응답 없음')
            if dets is None:
                bad.append(why)
                per.append(dict(req=s['req'], stamp=list(s['stamp']), roi=s['roi'], fail=why))
                continue
            v = frame_verdict(dets, s['roi'], item)
            per.append(dict(req=s['req'], stamp=list(s['stamp']), roi=s['roi'], verdict=v[0], other=v[1], cov=v[2],
                            dets=[[d[0], round(d[1], 3)] + [round(x, 1) for x in d[2:6]] for d in dets]))
        rec['per_frame'] = per
        rec['sent'] = [dict(req=s['req'], enc_ms=s['enc_ms'], jpeg_b=len(s['jpeg'])) for s in sent]
        rec['_jpeg'] = [s['jpeg'] for s in sent]   # search_spin이 사진으로 저장하고 기록에서는 뺌
        if bad:
            rec.update(ok=False, verdict='fail', why=f'YOLO {bad[0]} → 뺌(fail-closed, {len(bad)}/{len(sent)}장)')
            return rec
        ok, verdict, why = candidate_verdict([(p['verdict'], p['other'], p['cov']) for p in per])
        rec.update(ok=ok, verdict=verdict, why=why)
        return rec

    def ping(self, cmsg, wait_s=PING_S):
        """시작 확인: 1장 요청 → (응답 맞음?, 이유)."""
        self.got.clear()
        s, why = self._send(cmsg)
        if s is None:
            return False, why
        self._wait([s], wait_s)
        if s['req'] not in self.got:
            return False, f'{wait_s:g} s 안에 응답 없음'
        dets, why = check_result(self.got.pop(s['req']), s['req'], s['stamp'], s['hw'])
        return dets is not None, why or f'응답 맞음(검출 {len(dets)})'
