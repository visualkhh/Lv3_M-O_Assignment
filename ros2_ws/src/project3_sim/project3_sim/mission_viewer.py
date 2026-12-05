"""분리수거 미션 실시간 웹 뷰어.

Docker 안에서 ROS 토픽을 구독해 브라우저용 HTTP 서버로 내보낸다.
맥에서는 `http://localhost:8080`만 열면 된다.

    - /            대시보드 HTML
    - /state       현재 상태 JSON (미션·로봇·맵·검출·VLA·이벤트)
    - /camera.jpg  손목 카메라 JPEG (검출 박스 오버레이)
    - /health      헬스 체크

발행/구독은 읽기 전용이다. 미션 노드에 명령을 보내지 않는다.
"""

from __future__ import annotations

import io
import json
import math
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from PIL import Image as PilImage
from PIL import ImageDraw
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState, LaserScan
from std_msgs.msg import Bool, String

from project3_interfaces.msg import (
    ApproachGoal,
    MissionStatus,
    Selection,
    TargetDetection,
    VlaCommand,
)

from .kinematic_view import ITEM_GEOMETRY, forward_kinematics
from .world import BINS, ITEMS, START_POSE, WALL_SEGMENTS

ITEM_COLORS = {
    "can": "#ef4444",
    "paper": "#22c55e",
    "pet": "#3b82f6",
}

HTML = """<!doctype html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>분리수거 미션 라이브</title>
<style>
:root {
  --bg: #0a101c; --card: #111a2b; --line: #22304a; --text: #e8eef8;
  --muted: #8ea0bd; --green: #34d399; --red: #f87171; --amber: #fbbf24;
  --blue: #60a5fa;
}
* { box-sizing: border-box; }
body {
  margin: 0; color: var(--text); min-height: 100vh;
  background: radial-gradient(1100px 700px at 15% -10%, #172640 0, var(--bg) 55%);
  font-family: -apple-system, BlinkMacSystemFont, "Apple SD Gothic Neo",
    "Pretendard", "Noto Sans KR", sans-serif;
}
header {
  max-width: 1440px; margin: 0 auto; padding: 22px 24px 8px;
  display: flex; align-items: center; gap: 16px; flex-wrap: wrap;
}
header h1 { font-size: 22px; margin: 0; letter-spacing: -.02em; }
header .sub { color: var(--muted); font-size: 13px; }
.spacer { flex: 1; }
.joint-bars {
  display: grid; grid-template-columns: repeat(5, minmax(0, 1fr)); gap: 12px;
}
.joint .jname { font-size: 11px; color: var(--muted); margin-bottom: 5px; }
.joint .jbar {
  height: 8px; border-radius: 999px; background: #0a1220;
  border: 1px solid #1b2940; overflow: hidden;
}
.joint .jbar i {
  display: block; height: 100%; border-radius: 999px;
  background: linear-gradient(90deg, #60a5fa, #34d399);
}
.joint .jval {
  margin-top: 5px; font-size: 12px;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}
.badge {
  display: inline-flex; align-items: center; gap: 8px;
  border: 1px solid var(--line); background: #0e1727;
  border-radius: 999px; padding: 8px 14px; font-size: 13px;
  font-weight: 700; letter-spacing: .02em;
}
.badge .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--muted); }
.badge.running .dot { background: var(--amber); box-shadow: 0 0 10px var(--amber); }
.badge.done .dot { background: var(--green); box-shadow: 0 0 10px var(--green); }
.badge.fail .dot { background: var(--red); box-shadow: 0 0 10px var(--red); }
main {
  max-width: 1440px; margin: 0 auto; padding: 12px 24px 40px;
  display: grid; grid-template-columns: minmax(0, 1.1fr) minmax(340px, .9fr);
  gap: 16px;
}
.card {
  background: linear-gradient(180deg, rgba(255,255,255,.025), transparent),
    var(--card);
  border: 1px solid var(--line); border-radius: 14px; padding: 14px 16px;
  box-shadow: 0 18px 40px rgba(0,0,0,.18); min-width: 0;
}
.card-head { display: flex; align-items: baseline; gap: 10px; margin-bottom: 10px; }
.card-head h2 { font-size: 14px; margin: 0; letter-spacing: .01em; }
.card-head .meta { margin-left: auto; color: var(--muted); font-size: 12px; }
.camera-card { grid-column: 1; grid-row: 1 / span 2; }
.map-card { grid-column: 2; grid-row: 1; }
.vla-card { grid-column: 2; grid-row: 2; }
.progress-card { grid-column: 1; grid-row: 3; }
.events-card { grid-column: 2; grid-row: 3; }
.manip-card { grid-column: 1 / -1; grid-row: 4; }
.camera-wrap {
  position: relative; border-radius: 10px; overflow: hidden;
  background: #05080f; border: 1px solid #1b2940; aspect-ratio: 16 / 9;
}
.camera-wrap img { width: 100%; height: 100%; object-fit: contain; display: block; }
.cam-tag {
  position: absolute; left: 10px; top: 10px; z-index: 2;
  padding: 4px 8px; border-radius: 6px; font-size: 11px; font-weight: 800;
  letter-spacing: .04em; color: var(--amber);
  background: rgba(8, 12, 20, .74); border: 1px solid rgba(255,255,255,.14);
}
.cam-tag.real { color: var(--blue); }
.det-row {
  display: flex; gap: 18px; flex-wrap: wrap; margin-top: 10px;
  color: var(--muted); font-size: 12px;
}
.det-row b { color: var(--text); font-weight: 600; }
.mission-strip {
  display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 12px;
}
.mission-strip .box {
  border: 1px solid #1b2940; border-radius: 9px; padding: 9px 11px;
  background: #0d1625; min-width: 0;
}
.mission-strip .k { color: var(--muted); font-size: 11px; margin-bottom: 3px; }
.mission-strip .v {
  font-size: 12px; overflow: hidden; text-overflow: ellipsis;
  white-space: nowrap;
}
.mission-strip .wide { grid-column: 1 / -1; }
.mono { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }
#map { width: 100%; height: 320px; display: block; }
.map-legend {
  display: flex; gap: 14px; flex-wrap: wrap; margin-top: 6px;
  color: var(--muted); font-size: 11px;
}
.map-legend span { display: inline-flex; align-items: center; gap: 5px; }
.map-legend i { width: 8px; height: 8px; border-radius: 50%; display: inline-block; }
.chips { display: flex; gap: 10px; flex-wrap: wrap; }
.chip {
  border: 1px solid var(--line); border-radius: 10px; padding: 9px 12px;
  min-width: 108px; color: var(--muted); background: #0d1625;
}
.chip .name { color: var(--text); font-weight: 700; font-size: 13px; }
.chip .sub { font-size: 11px; margin-top: 2px; }
.chip.done { border-color: rgba(52,211,153,.5); }
.chip.done .sub { color: var(--green); }
.chip.active { border-color: var(--amber); box-shadow: 0 0 0 1px rgba(251,191,36,.25); }
.chip.active .sub { color: var(--amber); }
.events { list-style: none; margin: 0; padding: 0; max-height: 176px; overflow: auto; }
.events li {
  display: flex; gap: 10px; padding: 5px 0; border-bottom: 1px dashed #1a2740;
  font-size: 12px; color: #c8d4e6;
}
.events li:last-child { border-bottom: 0; }
.events .t { color: var(--muted); font-family: ui-monospace, Menlo, monospace; }
.vla-grid { display: grid; grid-template-columns: 92px 1fr; gap: 7px 12px; font-size: 13px; }
.vla-grid .k { color: var(--muted); }
.vla-grid .v { overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
.pill { border-radius: 6px; padding: 2px 7px; font-size: 11px; font-weight: 700; }
.pill.ok { background: rgba(52,211,153,.16); color: var(--green); }
.pill.no { background: rgba(248,113,113,.16); color: var(--red); }
#result {
  position: fixed; left: 50%; bottom: 22px; transform: translateX(-50%);
  min-width: 320px; max-width: min(760px, 92vw); padding: 14px 22px;
  border-radius: 12px; font-size: 15px; font-weight: 700; text-align: center;
  border: 1px solid var(--line); background: #101a2b;
  box-shadow: 0 20px 50px rgba(0,0,0,.45); z-index: 9;
}
#result.ok { border-color: rgba(52,211,153,.55); color: var(--green); }
#result.bad { border-color: rgba(248,113,113,.55); color: var(--red); }
#result .detail { display: block; margin-top: 5px; font-size: 12px;
  font-weight: 500; color: var(--muted); }
.hidden { display: none; }
@media (max-width: 900px) {
  main { grid-template-columns: 1fr; }
  .camera-card, .map-card, .vla-card, .progress-card, .events-card,
  .manip-card {
    grid-column: 1; grid-row: auto;
  }
  .joint-bars { grid-template-columns: repeat(2, minmax(0, 1fr)); }
}
</style>
</head>
<body>
<header>
  <div>
    <h1>분리수거 미션 라이브</h1>
    <div class="sub">TurtleBot3 Waffle Pi + OpenMANIPULATOR-X · 시뮬레이션</div>
  </div>
  <div class="spacer"></div>
  <div id="state-badge" class="badge"><span class="dot"></span><span id="state-text">IDLE</span></div>
  <div class="badge mono"><span id="round-text">round -</span></div>
</header>
<main>
  <section class="card camera-card">
    <div class="card-head">
      <h2>손목 카메라</h2>
      <span id="det-meta" class="meta">검출 대기</span>
    </div>
    <div class="camera-wrap">
      <img id="camera" alt="wrist camera">
      <span id="camera-source" class="cam-tag">kinematic</span>
    </div>
    <div class="det-row">
      <div>종류 <b id="det-kind">-</b></div>
      <div>대상 <b id="det-item">-</b></div>
      <div>거리 <b id="det-dist">-</b></div>
      <div>중심 오차 <b id="det-center">-</b></div>
      <div>신뢰도 <b id="det-conf">-</b></div>
    </div>
    <div class="mission-strip">
      <div class="box wide">
        <div class="k">지시</div><div class="v" id="mission-instruction">-</div>
      </div>
      <div class="box">
        <div class="k">목표</div><div class="v" id="mission-goal">-</div>
      </div>
      <div class="box">
        <div class="k">선택</div><div class="v" id="mission-selection">-</div>
      </div>
      <div class="box">
        <div class="k">상태 세부</div><div class="v" id="mission-detail">-</div>
      </div>
      <div class="box">
        <div class="k">수거함</div><div class="v" id="mission-bin">-</div>
      </div>
      <div class="box">
        <div class="k">place 확인</div><div class="v" id="mission-place">-</div>
      </div>
    </div>
  </section>

  <section class="card map-card">
    <div class="card-head">
      <h2>미로 맵 · 로봇 위치</h2>
      <span id="pose-text" class="meta mono">x - y - θ -</span>
    </div>
    <canvas id="map"></canvas>
    <div class="map-legend">
      <span><i style="background:#fbbf24"></i>로봇</span>
      <span><i style="background:#60a5fa"></i>LiDAR</span>
      <span><i style="background:#8ea0bd"></i>벽</span>
      <span><i style="background:#ef4444"></i>캔</span>
      <span><i style="background:#22c55e"></i>종이팩</span>
      <span><i style="background:#3b82f6"></i>페트병</span>
    </div>
  </section>

  <section class="card vla-card">
    <div class="card-head"><h2>VLA 명령</h2><span id="vla-meta" class="meta">대기</span></div>
    <div class="vla-grid">
      <div class="k">단계</div><div class="v" id="vla-phase">-</div>
      <div class="k">판정</div><div class="v" id="vla-accepted">-</div>
      <div class="k">모델</div><div class="v mono" id="vla-model">-</div>
      <div class="k">명령값</div><div class="v mono" id="vla-values">-</div>
      <div class="k">사유</div><div class="v" id="vla-reason">-</div>
    </div>
  </section>

  <section class="card progress-card">
    <div class="card-head"><h2>품목 진행</h2><span id="progress-meta" class="meta">0 / 3</span></div>
    <div id="chips" class="chips"></div>
  </section>

  <section class="card events-card">
    <div class="card-head"><h2>이벤트</h2><span class="meta">최근 12개</span></div>
    <ul id="events" class="events"></ul>
  </section>

  <section class="card manip-card">
    <div class="card-head">
      <h2>매니퓰레이터</h2>
      <span id="arm-meta" class="meta mono">cam - · ee -</span>
    </div>
    <div id="joint-bars" class="joint-bars"></div>
  </section>
</main>
<div id="result" class="hidden"></div>

<script>
const camera = document.getElementById('camera');
let lastState = null;
let stateFail = 0;

function badge(state) {
  const el = document.getElementById('state-badge');
  el.className = 'badge ' + (
    state === 'DONE' ? 'done' : state === 'ABORTED' ? 'fail' :
    state === 'IDLE' ? '' : 'running'
  );
}

function fmt(v, digits = 2) {
  return Number.isFinite(v) ? v.toFixed(digits) : '-';
}

function render(s) {
  lastState = s;
  document.getElementById('state-text').textContent = s.mission.state;
  badge(s.mission.state);
  document.getElementById('round-text').textContent =
    s.mission.round_id ? ('round ' + s.mission.round_id) : 'round -';

  const source = document.getElementById('camera-source');
  source.textContent = s.camera_source;
  source.className = 'cam-tag' + (s.camera_source.toLowerCase().includes('r4') ? ' real' : '');

  const det = s.detection;
  const kind = det.target_kind === 'bin' ? '수거함' : '품목';
  document.getElementById('det-kind').textContent =
    det.target_kind ? kind : '-';
  document.getElementById('det-item').textContent = det.item_id || '-';
  document.getElementById('det-meta').textContent =
    det.visible
      ? (det.target_kind === 'bin' ? '수거함 인지 중' : '대상 추적 중')
      : (det.item_id ? '대상 미검출' : '검출 대기');
  document.getElementById('det-dist').textContent =
    det.visible ? (fmt(det.distance_m) + ' m') : '-';
  document.getElementById('det-center').textContent =
    det.visible ? fmt(det.center_x_norm) : '-';
  document.getElementById('det-conf').textContent =
    det.visible ? fmt(det.confidence) : '-';

  const selection = s.selection;
  document.getElementById('mission-instruction').textContent =
    selection.instruction || '-';
  document.getElementById('mission-goal').textContent = s.goal.phase
    ? goalLabel +
      (s.goal.x !== null ? ` (${fmt(s.goal.x)}, ${fmt(s.goal.y)})` : '')
    : '-';
  document.getElementById('mission-selection').textContent =
    selection.decision
      ? `${selection.decision} · ${selection.item_id || '-'} (${selection.reason || '-'})`
      : '-';
  document.getElementById('mission-detail').textContent =
    s.mission.detail || '-';
  document.getElementById('mission-bin').textContent =
    selection.target_bin || '-';
  const place = s.place_confirmed;
  document.getElementById('mission-place').textContent = place.received
    ? (place.confirmed ? '비전 확인' : '실패')
    : (s.mission.state === 'APPROACH_PLACE' || s.mission.state === 'PLACE'
      ? '대기' : '-');

  const robot = s.robot;
  document.getElementById('pose-text').textContent =
    `x ${fmt(robot.x)}  y ${fmt(robot.y)}  θ ${fmt(robot.yaw)}`;

  const goalLabel = s.goal.phase
    ? (s.goal.phase + (s.goal.item_id ? ' · ' + s.goal.item_id : ''))
    : '대기';
  const vla = s.vla;
  document.getElementById('vla-meta').textContent = goalLabel;
  document.getElementById('vla-phase').textContent = vla.phase || '-';
  const accepted = document.getElementById('vla-accepted');
  if (vla.received) {
    accepted.innerHTML = vla.accepted
      ? '<span class="pill ok">ACCEPTED</span>'
      : '<span class="pill no">REJECTED</span>';
  } else {
    accepted.textContent = '-';
  }
  document.getElementById('vla-model').textContent = vla.model_name || '-';
  document.getElementById('vla-values').textContent = vla.values.length
    ? vla.values.map(v => Number(v).toFixed(2)).join(', ') : '-';
  document.getElementById('vla-reason').textContent = vla.reject_reason || '-';

  const order = s.progress.order;
  const done = new Set(s.progress.done);
  document.getElementById('chips').innerHTML = order.map(id => {
    const info = s.map.items.find(item => item.id === id) || {label: id};
    const isDone = done.has(id);
    const active = s.progress.current === id;
    const sub = isDone ? '완료' : active ? '진행 중' : '대기';
    return `<div class="chip ${isDone ? 'done' : ''} ${active ? 'active' : ''}">
      <div class="name">${info.label}</div><div class="sub">${sub}</div></div>`;
  }).join('');
  document.getElementById('progress-meta').textContent =
    `${done.size} / ${order.length}` +
    (s.goal.phase === 'home' && !s.result.done ? ' · 복귀 중' : '');

  const events = document.getElementById('events');
  events.innerHTML = s.events.slice().reverse().map(e =>
    `<li><span class="t">${e.time}</span><span>${e.text}</span></li>`).join('');

  const joints = s.joints;
  const positions = joints.positions || {};
  const jointOrder = [
    {key: 'joint1', label: 'joint1', min: -2.827, max: 2.827, deg: true},
    {key: 'joint2', label: 'joint2', min: -1.791, max: 1.571, deg: true},
    {key: 'joint3', label: 'joint3', min: -0.942, max: 1.382, deg: true},
    {key: 'joint4', label: 'joint4', min: -1.791, max: 2.042, deg: true},
    {key: 'gripper_left_joint', label: 'gripper', min: -0.010, max: 0.019,
     deg: false},
  ];
  document.getElementById('joint-bars').innerHTML = jointOrder.map(joint => {
    const value = Number(positions[joint.key] || 0);
    const ratio = Math.max(0, Math.min(1,
      (value - joint.min) / (joint.max - joint.min)));
    const shown = joint.deg
      ? (value * 180 / Math.PI).toFixed(1) + '°'
      : (value * 1000).toFixed(1) + ' mm';
    return `<div class="joint">
      <div class="jname">${joint.label}</div>
      <div class="jbar"><i style="width:${(ratio * 100).toFixed(1)}%"></i></div>
      <div class="jval">${shown}</div></div>`;
  }).join('');
  const cam = joints.camera_xyz || [0, 0, 0];
  const ee = joints.ee_xyz || [0, 0, 0];
  document.getElementById('arm-meta').textContent =
    `cam (${fmt(cam[0])}, ${fmt(cam[1])}, ${fmt(cam[2])}) · ` +
    `ee (${fmt(ee[0])}, ${fmt(ee[1])}, ${fmt(ee[2])})`;

  const result = document.getElementById('result');
  if (s.result.done) {
    result.className = s.result.success ? 'ok' : 'bad';
    result.innerHTML = (s.result.success ? '미션 성공 · 시작 위치 복귀' : '미션 실패') +
      `<span class="detail">${s.result.detail || ''}</span>`;
  } else {
    result.className = 'hidden';
  }
  drawMap(s);
}

async function poll() {
  try {
    const response = await fetch('/state', {cache: 'no-store'});
    if (!response.ok) throw new Error('state');
    render(await response.json());
    stateFail = 0;
  } catch (error) {
    stateFail += 1;
    if (stateFail === 3) {
      document.getElementById('state-text').textContent = 'DISCONNECTED';
      badge('ABORTED');
    }
  }
}

function refreshCamera() {
  camera.src = '/camera.jpg?t=' + Date.now();
}

function drawMap(s) {
  const canvas = document.getElementById('map');
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const width = Math.max(1, Math.round(rect.width * dpr));
  const height = Math.max(1, Math.round(rect.height * dpr));
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const W = rect.width, H = rect.height;
  ctx.clearRect(0, 0, W, H);

  const map = s.map;
  const pad = 24;
  const scale = Math.min(
    (W - pad * 2) / map.width,
    (H - pad * 2) / map.height
  );
  const ox = (W - map.width * scale) / 2;
  const oy = (H - map.height * scale) / 2;
  const X = x => ox + x * scale;
  const Y = y => oy + (map.height - y) * scale;

  ctx.fillStyle = '#0a1220';
  ctx.fillRect(ox, oy, map.width * scale, map.height * scale);

  ctx.strokeStyle = 'rgba(142,160,189,.12)';
  ctx.lineWidth = 1;
  for (let x = 0; x <= map.width + 1e-6; x += 0.5) {
    ctx.beginPath(); ctx.moveTo(X(x), Y(0)); ctx.lineTo(X(x), Y(map.height)); ctx.stroke();
  }
  for (let y = 0; y <= map.height + 1e-6; y += 0.5) {
    ctx.beginPath(); ctx.moveTo(X(0), Y(y)); ctx.lineTo(X(map.width), Y(y)); ctx.stroke();
  }

  const start = map.start;
  ctx.strokeStyle = '#8ea0bd';
  ctx.lineWidth = 2;
  ctx.setLineDash([4, 4]);
  ctx.beginPath();
  ctx.arc(X(start[0]), Y(start[1]), 13, 0, Math.PI * 2);
  ctx.stroke();
  ctx.setLineDash([]);

  ctx.strokeStyle = '#5b6f92';
  ctx.lineWidth = 4;
  ctx.lineCap = 'round';
  for (const wall of map.walls) {
    ctx.beginPath();
    ctx.moveTo(X(wall[0][0]), Y(wall[0][1]));
    ctx.lineTo(X(wall[1][0]), Y(wall[1][1]));
    ctx.stroke();
  }

  for (const bin of map.bins) {
    ctx.fillStyle = 'rgba(142,160,189,.16)';
    ctx.strokeStyle = 'rgba(142,160,189,.7)';
    ctx.lineWidth = 1.5;
    const size = 18;
    ctx.fillRect(X(bin.x) - size / 2, Y(bin.y) - size / 2, size, size);
    ctx.strokeRect(X(bin.x) - size / 2, Y(bin.y) - size / 2, size, size);
    ctx.fillStyle = '#a9b8d0';
    ctx.font = '11px -apple-system, "Apple SD Gothic Neo", sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(bin.label, X(bin.x), Y(bin.y) - 16);
  }

  for (const item of map.items) {
    ctx.beginPath();
    ctx.arc(X(item.x), Y(item.y), 7, 0, Math.PI * 2);
    ctx.fillStyle = item.color;
    ctx.fill();
    ctx.strokeStyle = 'rgba(255,255,255,.65)';
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.fillStyle = '#c8d4e6';
    ctx.font = '11px -apple-system, "Apple SD Gothic Neo", sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(item.label, X(item.x), Y(item.y) + 20);
  }

  if (s.detection.visible && s.detection.target_kind === 'bin') {
    const seen = map.bins.find(bin => bin.id === s.detection.item_id);
    if (seen) {
      ctx.strokeStyle = 'rgba(56,189,248,.95)';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(X(seen.x), Y(seen.y), 15, 0, Math.PI * 2);
      ctx.stroke();
    }
  }

  if (s.goal.x !== null && s.goal.y !== null) {
    ctx.strokeStyle = 'rgba(251,191,36,.85)';
    ctx.lineWidth = 2;
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    ctx.arc(X(s.goal.x), Y(s.goal.y), 11, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  ctx.fillStyle = 'rgba(96,165,250,.55)';
  for (const point of s.scan) {
    ctx.fillRect(X(point[0]) - 1, Y(point[1]) - 1, 2, 2);
  }

  if (s.robot.trail.length > 1) {
    ctx.strokeStyle = 'rgba(251,191,36,.55)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    s.robot.trail.forEach((point, index) => {
      if (index === 0) ctx.moveTo(X(point[0]), Y(point[1]));
      else ctx.lineTo(X(point[0]), Y(point[1]));
    });
    ctx.stroke();
  }

  const robot = s.robot;
  ctx.save();
  ctx.translate(X(robot.x), Y(robot.y));
  ctx.rotate(-robot.yaw);
  ctx.beginPath();
  ctx.moveTo(13, 0);
  ctx.lineTo(-9, 8);
  ctx.lineTo(-9, -8);
  ctx.closePath();
  ctx.fillStyle = '#fbbf24';
  ctx.fill();
  ctx.strokeStyle = '#fff7d6';
  ctx.lineWidth = 1;
  ctx.stroke();
  ctx.restore();
}

setInterval(poll, 300);
setInterval(refreshCamera, 250);
poll();
refreshCamera();
</script>
</body>
</html>
"""


class _ViewerServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, viewer: "MissionViewer") -> None:
        self.viewer = viewer
        super().__init__(address, _Handler)


class _Handler(BaseHTTPRequestHandler):
    server: _ViewerServer

    def log_message(self, format, *args) -> None:  # noqa: A002
        pass

    def _send(self, status: int, content_type: str, body: bytes) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802 - BaseHTTPRequestHandler API
        path = self.path.split("?", 1)[0]
        viewer = self.server.viewer
        if path == "/":
            self._send(200, "text/html; charset=utf-8", HTML.encode("utf-8"))
        elif path == "/state":
            body = json.dumps(viewer.state_payload(), ensure_ascii=False)
            self._send(200, "application/json; charset=utf-8", body.encode())
        elif path == "/camera.jpg":
            try:
                image = viewer.camera_jpeg()
            except Exception as error:  # noqa: BLE001 - never break the image tag
                viewer.get_logger().warning(f"camera jpeg failed: {error}")
                image = viewer.placeholder_jpeg()
            self._send(200, "image/jpeg", image)
        elif path == "/health":
            self._send(200, "application/json", b'{"ok": true}')
        else:
            self._send(404, "text/plain; charset=utf-8", b"not found")


class MissionViewer(Node):
    def __init__(self) -> None:
        super().__init__("mission_viewer")

        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8080)
        self.declare_parameter("trail_min_step_m", 0.01)
        self.declare_parameter("scan_stride", 3)
        self.declare_parameter("use_real_ai", False)

        self._host = str(self.get_parameter("host").value)
        self._port = int(self.get_parameter("port").value)
        self._trail_min_step = float(
            self.get_parameter("trail_min_step_m").value
        )
        self._scan_stride = max(1, int(self.get_parameter("scan_stride").value))
        self._camera_source = (
            "R4 DATASET REPLAY"
            if bool(self.get_parameter("use_real_ai").value)
            else "KINEMATIC SIM"
        )

        self._lock = threading.Lock()
        self._camera: np.ndarray | None = None
        self._camera_stamp = 0.0
        self._mission = {
            "state": "IDLE",
            "detail": "",
            "round_id": "",
        }
        self._goal = {
            "phase": "",
            "item_id": "",
            "x": None,
            "y": None,
        }
        self._detection = {
            "item_id": "",
            "target_kind": "",
            "visible": False,
            "center_x_norm": 0.0,
            "center_y_norm": 0.0,
            "bbox_width_norm": 0.0,
            "distance_m": 0.0,
            "confidence": 0.0,
        }
        self._selection = {
            "decision": "",
            "reason": "",
            "item_id": "",
            "instruction": "",
            "target_bin": "",
        }
        self._vla = {
            "received": False,
            "phase": "",
            "accepted": False,
            "model_name": "",
            "values": [],
            "reject_reason": "",
        }
        self._robot = {
            "x": START_POSE[0],
            "y": START_POSE[1],
            "yaw": START_POSE[2],
        }
        self._joints: dict[str, float] = {}
        self._trail: list[list[float]] = [[START_POSE[0], START_POSE[1]]]
        self._scan: list[list[float]] = []
        self._events: deque[dict[str, str]] = deque(maxlen=12)
        self._result = {"done": False, "success": False, "detail": ""}
        self._place_confirmed = {"received": False, "confirmed": False}
        self._done_items: set[str] = set()
        self._current_item = ""

        self.create_subscription(
            MissionStatus, "/project3/mission_status", self._on_status, 10
        )
        self.create_subscription(
            ApproachGoal, "/project3/approach_goal", self._on_goal, 10
        )
        self.create_subscription(
            TargetDetection,
            "/project3/target_detection",
            self._on_detection,
            10,
        )
        self.create_subscription(
            Selection, "/project3/selection", self._on_selection, 10
        )
        self.create_subscription(
            VlaCommand, "/project3/vla_command", self._on_vla, 10
        )
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(
            JointState, "/joint_states", self._on_joints, 10
        )
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(
            Image, "/camera/color/image_raw", self._on_camera, 10
        )
        self.create_subscription(
            Bool, "/project3/place_confirmed", self._on_place_confirmed, 10
        )
        self.create_subscription(
            Bool, "/project3/sim_result", self._on_result, 10
        )
        self.create_subscription(
            String, "/project3/sim_result_detail", self._on_result_detail, 10
        )

        self._placeholder = self._make_placeholder()
        self._httpd = _ViewerServer((self._host, self._port), self)
        self._http_thread = threading.Thread(
            target=self._httpd.serve_forever, daemon=True
        )
        self._http_thread.start()
        self._log_event(f"viewer ready: http://localhost:{self._port}")
        self.get_logger().info(
            f"mission_viewer ready on http://{self._host}:{self._port}"
        )

    # ------------------------------------------------------------- callbacks

    def _log_event(self, text: str) -> None:
        with self._lock:
            self._events.append(
                {"time": time.strftime("%H:%M:%S"), "text": text}
            )

    def _on_status(self, message: MissionStatus) -> None:
        previous = self._mission["state"]
        if message.state == "IDLE" and previous != "IDLE":
            # 새 미션 컨테이너가 뜨면 이전 회차의 결과/진행을 지운다.
            with self._lock:
                self._result = {"done": False, "success": False, "detail": ""}
                self._place_confirmed = {
                    "received": False,
                    "confirmed": False,
                }
                self._done_items.clear()
                self._current_item = ""
                self._events.clear()
                self._trail = [
                    [self._robot["x"], self._robot["y"]]
                ]
        with self._lock:
            self._mission = {
                "state": message.state,
                "detail": message.detail,
                "round_id": message.round_id,
            }
        if message.state == previous:
            return
        detail = f" ({message.detail})" if message.detail else ""
        self._log_event(f"{message.state}{detail}")
        if message.state == "DONE" and self._current_item:
            with self._lock:
                self._done_items.add(self._current_item)

    def _on_goal(self, message: ApproachGoal) -> None:
        x = (
            message.target_pose.pose.position.x
            if message.target_pose is not None
            else None
        )
        y = (
            message.target_pose.pose.position.y
            if message.target_pose is not None
            else None
        )
        with self._lock:
            self._goal = {
                "phase": message.phase,
                "item_id": message.item_id,
                "x": float(x) if x is not None else None,
                "y": float(y) if y is not None else None,
            }
            if message.item_id:
                self._current_item = message.item_id
        self._log_event(
            f"approach {message.phase or '-'} {message.item_id or 'home'}"
        )

    def _on_detection(self, message: TargetDetection) -> None:
        with self._lock:
            self._detection = {
                "item_id": message.item_id,
                "target_kind": message.target_kind,
                "visible": bool(message.visible),
                "center_x_norm": float(message.center_x_norm),
                "center_y_norm": float(message.center_y_norm),
                "bbox_width_norm": float(message.bbox_width_norm),
                "distance_m": float(message.distance_m),
                "confidence": float(message.confidence),
            }

    def _on_selection(self, message: Selection) -> None:
        with self._lock:
            self._selection = {
                "decision": message.decision,
                "reason": message.reason,
                "item_id": message.target_item_id,
                "instruction": message.instruction,
                "target_bin": message.target_bin,
            }
        self._log_event(
            f"selection {message.decision or '-'} "
            f"{message.target_item_id or '-'}"
        )

    def _on_vla(self, message: VlaCommand) -> None:
        with self._lock:
            self._vla = {
                "received": True,
                "phase": message.phase,
                "accepted": bool(message.accepted),
                "model_name": message.model_name,
                "values": [float(value) for value in message.command_values],
                "reject_reason": message.reject_reason,
            }
        verdict = "accepted" if message.accepted else "rejected"
        self._log_event(f"VLA {message.phase or '-'} {verdict}")

    def _on_joints(self, message: JointState) -> None:
        with self._lock:
            self._joints = {
                name: float(position)
                for name, position in zip(message.name, message.position)
            }

    def _on_odom(self, message: Odometry) -> None:
        q = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        x = float(message.pose.pose.position.x)
        y = float(message.pose.pose.position.y)
        with self._lock:
            self._robot = {"x": x, "y": y, "yaw": yaw}
            last = self._trail[-1]
            if math.hypot(x - last[0], y - last[1]) >= self._trail_min_step:
                self._trail.append([x, y])
                if len(self._trail) > 500:
                    del self._trail[:100]

    def _on_scan(self, message: LaserScan) -> None:
        with self._lock:
            x = self._robot["x"]
            y = self._robot["y"]
            yaw = self._robot["yaw"]
        points: list[list[float]] = []
        for index in range(0, len(message.ranges), self._scan_stride):
            distance = float(message.ranges[index])
            if not math.isfinite(distance) or distance < message.range_min:
                continue
            if distance > message.range_max:
                continue
            angle = message.angle_min + index * message.angle_increment + yaw
            points.append(
                [
                    round(x + distance * math.cos(angle), 3),
                    round(y + distance * math.sin(angle), 3),
                ]
            )
        with self._lock:
            self._scan = points

    def _on_camera(self, message: Image) -> None:
        frame = self._decode_image(message)
        if frame is None:
            return
        with self._lock:
            self._camera = frame
            self._camera_stamp = time.time()

    def _on_place_confirmed(self, message: Bool) -> None:
        with self._lock:
            self._place_confirmed = {
                "received": True,
                "confirmed": bool(message.data),
            }
        self._log_event(
            "place confirmed" if message.data else "place not confirmed"
        )

    def _on_result(self, message: Bool) -> None:
        with self._lock:
            if self._result["done"]:
                return
            self._result["done"] = True
            self._result["success"] = bool(message.data)
        self._log_event(
            "RESULT success" if message.data else "RESULT failure"
        )

    def _on_result_detail(self, message: String) -> None:
        with self._lock:
            self._result["detail"] = message.data

    # --------------------------------------------------------------- payload

    @staticmethod
    def _decode_image(message: Image) -> np.ndarray | None:
        encoding = message.encoding.lower()
        if encoding not in ("rgb8", "bgr8"):
            return None
        height = int(message.height)
        width = int(message.width)
        row = int(message.step)
        if height <= 0 or width <= 0 or row < width * 3:
            return None
        data = np.frombuffer(message.data, dtype=np.uint8)
        if data.size < height * row:
            return None
        frame = (
            data[: height * row]
            .reshape(height, row)[:, : width * 3]
            .reshape(height, width, 3)
        )
        if encoding == "bgr8":
            frame = frame[:, :, ::-1]
        return np.ascontiguousarray(frame)

    def _make_placeholder(self) -> bytes:
        image = PilImage.new("RGB", (640, 360), (10, 14, 24))
        draw = ImageDraw.Draw(image)
        draw.text((24, 24), "waiting for camera...", fill=(142, 160, 189))
        buffer = io.BytesIO()
        image.save(buffer, format="JPEG", quality=80)
        return buffer.getvalue()

    def placeholder_jpeg(self) -> bytes:
        return self._placeholder

    def camera_jpeg(self) -> bytes:
        with self._lock:
            frame = None if self._camera is None else self._camera.copy()
            detection = dict(self._detection)
        if frame is None:
            return self._placeholder

        image = PilImage.fromarray(frame)
        draw = ImageDraw.Draw(image)
        width, height = image.size
        center_x = int(width / 2)
        center_y = int(height / 2)
        draw.line(
            [(center_x, 0), (center_x, height)], fill=(80, 90, 110), width=1
        )
        draw.line(
            [(0, center_y), (width, center_y)], fill=(80, 90, 110), width=1
        )

        if detection["visible"]:
            cx = (0.5 + 0.5 * detection["center_x_norm"]) * width
            cy = (0.5 + 0.5 * detection["center_y_norm"]) * height
            box_width = max(10.0, detection["bbox_width_norm"] * width)
            box_height = min(height * 0.6, box_width * 1.8)
            left = max(0.0, cx - box_width / 2.0)
            right = min(float(width - 1), cx + box_width / 2.0)
            top = max(0.0, cy - box_height / 2.0)
            bottom = min(float(height - 1), cy + box_height / 2.0)
            bin_seen = detection.get("target_kind") == "bin"
            color = (56, 189, 248) if bin_seen else (52, 211, 153)
            draw.rectangle([left, top, right, bottom], outline=color, width=3)
            draw.text(
                (left + 4, max(2.0, top - 14)),
                f"{detection['item_id']} {detection['distance_m']:.2f}m",
                fill=color,
            )

        buffer = io.BytesIO()
        image.save(buffer, format="JPEG", quality=82)
        return buffer.getvalue()

    def state_payload(self) -> dict:
        with self._lock:
            mission = dict(self._mission)
            goal = dict(self._goal)
            detection = dict(self._detection)
            selection = dict(self._selection)
            place_confirmed = dict(self._place_confirmed)
            vla = dict(self._vla)
            robot = dict(self._robot)
            trail = [list(point) for point in self._trail]
            scan = [list(point) for point in self._scan]
            events = list(self._events)
            result = dict(self._result)
            done_items = sorted(self._done_items)
            current_item = self._current_item
            joints = dict(self._joints)

        items = [
            {
                "id": item.item_id,
                "label": item.label,
                "x": item.pickup_xy[0],
                "y": item.pickup_xy[1],
                "color": ITEM_COLORS.get(item.item_id, "#8ea0bd"),
            }
            for item in ITEMS.values()
        ]
        bins = [
            {
                "id": bin_info.bin_id,
                "label": bin_info.label,
                "x": bin_info.pose_xy[0],
                "y": bin_info.pose_xy[1],
            }
            for bin_info in BINS.values()
        ]
        transforms = forward_kinematics(
            robot["x"], robot["y"], robot["yaw"], joints
        )
        return {
            "camera_source": self._camera_source,
            "place_confirmed": place_confirmed,
            "mission": mission,
            "goal": goal,
            "detection": detection,
            "selection": selection,
            "vla": vla,
            "robot": {"x": robot["x"], "y": robot["y"], "yaw": robot["yaw"],
                      "trail": trail},
            "scan": scan,
            "joints": {
                "positions": joints,
                "camera_xyz": [
                    float(value) for value in transforms["camera"][:3, 3]
                ],
                "ee_xyz": [
                    float(value)
                    for value in transforms["end_effector"][:3, 3]
                ],
            },
            "events": events,
            "result": result,
            "progress": {
                "order": list(ITEMS.keys()),
                "done": done_items,
                "current": current_item,
            },
            "map": {
                "width": 2.4,
                "height": 2.0,
                "start": [START_POSE[0], START_POSE[1]],
                "walls": [
                    [
                        [segment[0][0], segment[0][1]],
                        [segment[1][0], segment[1][1]],
                    ]
                    for segment in WALL_SEGMENTS
                ],
                "items": items,
                "bins": bins,
            },
        }

    def destroy_node(self) -> bool:
        self._httpd.shutdown()
        self._httpd.server_close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
