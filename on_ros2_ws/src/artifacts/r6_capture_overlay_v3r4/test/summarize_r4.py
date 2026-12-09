"""ARM-SMOOTH R4 summary for one pty case (fw.jsonl + launch.log): ordering of heartbeat / disconnect / wheels / IMU / arm."""
import json, struct, sys
o = sys.argv[1]; L = [json.loads(x) for x in open(o + '/fw.jsonl')]
t_launch = float(open(o + '/launch_t0').read())
w = [x for x in L if 'addr' in x and 'data' in x and 'event' not in x]   # real WRITE packets only
ev = lambda name: [x for x in L if x.get('event') == name]
first = lambda rows: rows[0]['t'] if rows else None
hb = [x for x in w if x['addr'] == 19]
imu = [x for x in L if x.get('event') == 'loop_blocked' and x.get('why') == 'imu']
goals = ev('wheel_goal'); disc = ev('disconnected')
pk = [x for x in L if 't' in x and ('addr' in x or x.get('event') in ('ping',))]
t_first_pkt = first(pk)
def goal_nonzero_after(t):
    """seconds after t during which the fake WHEEL GOAL was non-zero (not a wheel speed / braking time) (from the start goal and wheel_goal events)."""
    start = [x for x in L if x.get('event') == 'start'][0]
    g_nonzero = bool(goals and goals[0]['reason'] == 'disconnected_motor_step')   # the first change zeroes a start goal
    t_prev, total = t, 0.
    for x in goals:
        if x['t'] < t:
            g_nonzero = any(abs(v) > 0 for v in x['goal']); continue
        if g_nonzero:
            total += x['t'] - t_prev
        t_prev = x['t']; g_nonzero = any(abs(v) > 0 for v in x['goal'])
    return round(total, 3), g_nonzero
lines = [l.rstrip() for l in open(o + '/launch.log')]
import re
# Lv3 (12-08): the ctrl-c marker counts only if it follows the HARNESS SIGINT: run_r4_case.sh records RUN in
# harness_sigint_after_s and timeout sends SIGINT at launch_t0 + RUN; the first signal_handler(signum=2) line after the
# marker must carry a ROS time within [-0.3, +3] s of that instant. Otherwise (no file, no marker, other time) every
# FATAL/ERROR line counts as fatal (fail-closed).
shut, shut_why = len(lines), 'no marker'
_m = next((i for i, l in enumerate(lines) if 'user interrupted with ctrl-c' in l), None)
try:
    _t_sig = t_launch + float(open(o + '/harness_sigint_after_s').read())
except (OSError, ValueError):
    _t_sig = None; shut_why = 'no harness_sigint_after_s'
if _m is not None and _t_sig is not None:
    _h = next((l for l in lines[_m:] if 'signal_handler(signum=2)' in l), None)
    _ht = None
    if _h:
        _mm = re.search(r'\] \[(\d{9,}\.\d+)\]', _h); _ht = float(_mm.group(1)) if _mm else None
    if _ht is not None and -0.3 <= _ht - _t_sig <= 3.0:
        shut, shut_why = _m, 'harness SIGINT +%.3f s' % (_ht - _t_sig)
    else:
        shut_why = 'marker not at harness SIGINT (%s)' % (None if _ht is None else round(_ht - _t_sig, 3))
def ros_t(l):
    m_ = re.search(r'\] \[(\d{9,}\.\d+)\]', l)
    return float(m_.group(1)) if m_ else None
# Codex R4 recheck 2 E2 (12-09): a valid marker only says WHERE the harness SIGINT shows in the merged output. Every
# FATAL/ERROR line is now judged on its own:
#  - with a ROS time: fatal if that time is before the signal reached its process. Per process ([name-N] prefix) the
#    threshold is max(harness SIGINT instant, that process's own first signal_handler(signum=2) time). Print order is
#    not used. Codex R4 recheck 3 E3 (12-09): if the line's process cannot be identified, or that process has no own
#    signal_handler line, the signal time of that process is UNKNOWN -> fatal ('signal_time_unknown'); another
#    process's handler is never used in its place.
#  - without a ROS time: fatal, except the narrow expected end of a process by the signal itself:
#    launch "[ERROR] [<name>-N]: process has died [pid N, exit code -2|-15, ...]" printed after the marker.
#  - activation / profile / controller evidence counts only from lines before the marker (inside the run).
# The fatal list is split: startup = before the controllers were reported active (by time, or by position for a line
# without time before the marker), running = after that.
FATAL_KEYS = ('FATAL', 'ERROR]')
is_err = lambda l: any(k in l for k in FATAL_KEYS)
proc_of = lambda l: (re.match(r'^\[([\w.-]+-\d+)\] ', l) or [None, None])[1]
EXPECTED_END = re.compile(r'^\[ERROR\] \[[\w.-]+-\d+\]: process has died \[pid \d+, exit code -(2|15), ')
valid_marker = shut < len(lines)
handler_t = {}
if valid_marker:
    for l in lines[shut:]:
        if 'signal_handler(signum=2)' in l and ros_t(l) is not None:
            handler_t.setdefault(proc_of(l), ros_t(l))
first_h = min(handler_t.values()) if handler_t else None
def threshold(l):
    """max(harness SIGINT, own handler) or None when the process or its own handler is unknown (E3)."""
    pr = proc_of(l)
    own = handler_t.get(pr) if pr is not None else None
    if own is None or _t_sig is None:
        return None
    return max(_t_sig, own)
pre = lines[:shut]
act_i = next((i for i, l in enumerate(pre) if 'Configured and activated' in l), None)
act_t = ros_t(pre[act_i]) if act_i is not None else None
fatal_rows, shutdown_rows = [], []
for i, l in enumerate(lines):
    if not is_err(l):
        continue
    t = ros_t(l)
    if i < shut:      # inside the run (or no valid marker: everything is inside, fail-closed)
        kind = 'in_run'
    elif t is not None:
        th = threshold(l)
        kind = 'signal_time_unknown' if th is None else ('pre_signal_late_print' if t < th else 'after_signal')
    else:
        kind = 'expected_signal_exit' if EXPECTED_END.match(l) else 'untimed_after_marker'
    if kind in ('after_signal', 'expected_signal_exit'):
        shutdown_rows.append((kind, l)); continue
    if act_i is None:
        phase = 'startup'
    elif t is not None and act_t is not None:
        phase = 'startup' if t < act_t else 'running'
    else:
        phase = 'startup' if i < act_i else 'running'
    fatal_rows.append((kind, phase, l))
r = dict(
    case=o,
    t_first_packet=round(t_first_pkt - t_launch, 3) if t_first_pkt else None,
    t_first_heartbeat=round(hb[0]['t'] - t_launch, 3) if hb else None,
    heartbeat_values=[x['data'][0] for x in hb][:6], heartbeat_writes=len(hb),
    t_disconnected=[round(x['t'] - t_launch, 3) for x in disc],
    t_imu=[round(x['t'] - t_launch, 3) for x in imu], imu_wheel_goal=[x.get('wheel_goal') for x in imu],
    wheel_goal_events=[(round(x['t'] - t_launch, 3), x['goal'], x['reason']) for x in goals],
    wheel_goal_nonzero_s_after_first_packet=goal_nonzero_after(t_first_pkt) if t_first_pkt else None,
    t_wheels_still_pass=[round(ros_t(l) - t_launch, 3) for l in lines if 'wheels still:' in l and ros_t(l)][:2],
    commits=[(round(x.get('t', 0) - t_launch, 3) if 't' in x else None, x['accepted'], x['goals']) for x in ev('commit_joints')][:4],
    commit_count=len(ev('commit_joints')), commits_all_accepted=all(x['accepted'] for x in ev('commit_joints')),
    servo_moving=ev('servo_moving'),
    arm_torque_writes=[x['data'][0] for x in w if x['addr'] == 199],
    writes_before_first_hb=sorted({x['addr'] for x in w if not hb or x['t'] < hb[0]['t']}),
    stale=ev('stale_reply_injected'), loop_blocked=[(x.get('why'), x.get('s')) for x in ev('loop_blocked')],
    r4_lines=[l[l.find('P3_R4'):][:260] for l in lines if 'P3_R4' in l][:24],
    fatal=[l[-260:] for _, _, l in fatal_rows][:6], fatal_count=len(fatal_rows),
    fatal_startup=[l[-200:] for _, ph, l in fatal_rows if ph == 'startup'][:4],
    fatal_running=[l[-200:] for _, ph, l in fatal_rows if ph == 'running'][:4],
    fatal_kinds=sorted({k for k, _, _ in fatal_rows}),
    fatal_late_printed=[l[-200:] for k, _, l in fatal_rows if k != 'in_run'][:4],
    shutdown_errors=[l[-200:] for _, l in shutdown_rows][:6], shutdown_errors_count=len(shutdown_rows),
    shutdown_kinds=sorted({k for k, _ in shutdown_rows}), shutdown_split=shut_why,
    # Lv3 (12-09): a hold refused for a late 220 reply may still have applied the 220 (goal = present)
    hold_220_applied_unknown=any('220 applied state unknown' in l for l in lines),
    # Codex R4-E (12-08): "R4 checks passed" is NOT activation. Activated = the plugin's last on_activate line
    # ("System starting") AND the profile read-back verified AND the spawner reports every controller active AND no
    # hardware activation failure / refusal line anywhere.
    r4_passed=any('P3_R4 recovery checks passed' in l for l in lines),
    profile_verified=any('verified=1' in l and 'P3_CAPTURE_V3 profile' in l for l in pre),
    controllers_active=any('Configured and activated' in l for l in pre),
    activation_failure_lines=[l[-200:] for l in lines if any(k in l for k in ('Failed to activate', 'Refuse activation', 'activation refused', 'initialisation FAILED'))][:4],
    activated=None,
    launch_exit=[l for l in lines if l.startswith('launch_exit')],
    end=dict((k, L[-1].get(k)) for k in ('wheel_goal', 'connected', 'torque_joints', 'torque_wheels')))
r['activated'] = (any('System starting' in l for l in pre) and r['profile_verified'] and r['controllers_active']
                  and not r['activation_failure_lines'])
json.dump(r, open(o + '/summary.json', 'w'), indent=1); print(json.dumps(r, indent=1, ensure_ascii=False))
