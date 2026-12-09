#!/usr/bin/env python3
"""Codex R4 recheck 2 E2 (12-09): judge (summarize_r4.py + check_r4.t8_ok) on small hand-made launch logs.
Codex's fixtures are COPIED (its evidence folder is never written). Writes only under ./e2_fixtures/."""
import json, re, shutil, subprocess, sys
from pathlib import Path
H = Path(__file__).resolve().parent; T = H.parent
CODEX = H.parents[2] / 'codex_arm_smooth_r4_recheck2_20261209/shutdown_pre_fault_fixture'
CODEX3 = H.parents[2] / 'codex_arm_smooth_r4_recheck3_20261209/missing_own_handler_fixture'
src = (T / 'check_r4.py').read_text()
ns = {}; exec(re.search(r'^def t8_ok\(s\):.*?\n(?=\S)', src, re.S | re.M).group(0), ns); t8_ok = ns['t8_ok']
D = H / 'e2_fixtures'; shutil.rmtree(D, ignore_errors=True); D.mkdir()
GOOD = ["[ros2_control_node-2] [WARN] [1800000001.900] [p3_capture_hardware]: P3_CAPTURE_V3 profile after verified=1",
        "[ros2_control_node-2] [INFO] [1800000002.000] [p3_capture_hardware]: System starting",
        "[spawner-3] [INFO] [1800000002.100] [spawner_arm_controller]: Configured and activated arm_controller"]
MARK = ["[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)",
        "[robot_state_publisher-1] [INFO] [1800000030.005] [rclcpp]: signal_handler(signum=2)",
        "[ros2_control_node-2] [INFO] [1800000030.040] [rclcpp]: signal_handler(signum=2)"]
RSP_EXIT = "[ERROR] [robot_state_publisher-1]: process has died [pid 1234, exit code -2, cmd '/opt/ros/x -r /joint_states:=/joint_states_urdf']."
CASES = {  # name: (launch lines, want T8, want fatal kinds, want shutdown count)
    'codex_pre_fault_copy': (None, False, ['signal_time_unknown'], 0),   # its FATAL line has no [proc-N] prefix (E3: unknown, still fatal)
    'late_printed_pre_signal_fatal': (GOOD + MARK + ["[ros2_control_node-2] [FATAL] [1800000029.900] [p3_capture_hardware]: Can't control joints"], False, ['pre_signal_late_print'], 0),
    'own_process_not_yet_signalled': (GOOD + MARK[:2] + ["[ros2_control_node-2] [ERROR] [1800000030.020] [p3_capture_hardware]: write failed"] + MARK[2:], False, ['pre_signal_late_print'], 0),
    'untimed_hw_error_after_marker': (GOOD + MARK + ["[ros2_control_node-2] [1;31m[ERROR] [DynamixelSDKWrapper] [TxRxResult] There is no status packet![0m"], False, ['untimed_after_marker'], 0),
    'crash_exit_after_marker': (GOOD + MARK + ["[ERROR] [ros2_control_node-2]: process has died [pid 99, exit code -11, cmd 'x']."], False, ['untimed_after_marker'], 0),
    'normal_signal_exit': (GOOD + MARK + [RSP_EXIT, "[ros2_control_node-2] [ERROR] [1800000030.100] [controller_manager]: deactivate on shutdown"], True, [], 2),
    'running_fatal_before_marker': (GOOD + ["[ros2_control_node-2] [FATAL] [1800000010.000] [p3_capture_hardware]: Can't control joints"] + MARK, False, ['in_run'], 0),
    'evidence_only_after_marker': (MARK + GOOD, False, [], 0),
    'no_harness_file_rsp_exit_counts': ('nofile', False, ['in_run'], 0),
    # Codex R4 recheck 3 E3 (12-09)
    'codex_missing_own_handler_copy': ('codex3', False, ['signal_time_unknown'], 0),
    'own_handler_missing_other_has': (GOOD + MARK[:2] + ["[ros2_control_node-2] [FATAL] [1800000030.020] [p3_capture_hardware]: Can't control joints"], False, ['signal_time_unknown'], 0),
    'own_handler_later_after_signal': (GOOD + MARK + ["[ros2_control_node-2] [ERROR] [1800000030.060] [controller_manager]: deactivate on shutdown"], True, [], 1),
    'no_process_prefix_timed_error': (GOOD + MARK + ["[FATAL] [1800000030.100] [p3_capture_hardware]: Can't control joints"], False, ['signal_time_unknown'], 0),
    'normal_signal_exit_only': (GOOD + MARK + [RSP_EXIT], True, [], 1),
}
fails = 0; out = {}
for name, (lines, want_t8, want_kinds, want_shut) in CASES.items():
    d = D / name
    if lines is None:
        shutil.copytree(CODEX, d)
    elif lines == 'codex3':
        shutil.copytree(CODEX3, d)
    else:
        d.mkdir(); shutil.copy(CODEX / 'fw.jsonl', d); (d / 'launch_t0').write_text('1800000000.0')
        if lines == 'nofile':
            lines = GOOD + MARK + [RSP_EXIT]
        else:
            (d / 'harness_sigint_after_s').write_text('30')
        (d / 'launch.log').write_text('\n'.join(lines) + '\n')
    subprocess.run([sys.executable, str(T / 'summarize_r4.py'), str(d)], check=True, capture_output=True)
    s = json.load(open(d / 'summary.json'))
    got = dict(t8=t8_ok(s), activated=s['activated'], fatal_kinds=s['fatal_kinds'], startup=len(s['fatal_startup']),
               running=len(s['fatal_running']), shutdown=s['shutdown_errors_count'], split=s['shutdown_split'])
    ok = got['t8'] == want_t8 and got['fatal_kinds'] == want_kinds and got['shutdown'] == want_shut
    if name == 'running_fatal_before_marker':
        ok = ok and got['running'] == 1 and got['startup'] == 0
    if name == 'evidence_only_after_marker':
        ok = ok and not got['activated']
    out[name] = dict(pass_=ok, **got); fails += not ok
    print('PASS' if ok else 'FAIL', name, got)
json.dump(dict(all_pass=not fails, cases=out), open(H / 'e2_fixture_results.json', 'w'), indent=1)
print('ALL PASS' if not fails else 'SOME FAILED'); sys.exit(fails != 0)
