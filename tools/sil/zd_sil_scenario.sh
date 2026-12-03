#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Option B SIL scenario: micro-ROS agent and ROS 2 Jazzy in containers (host
# network), tools/sil zd_uros_sil_node on the host. Checks the Option B topic
# set, /cmd_vel forward/reverse/rotate/zero, malformed commands, the 200 ms
# stale-command entry, /debug/tune, /debug/enc_cal and a link drop with
# reconnect. Writes OUT_DIR/{node.log,ros.log,topics.txt,summary.json}.
#
# usage: zd_sil_scenario.sh NODE_BIN OUT_DIR [PORT]
set -euo pipefail
node_bin=$1
out=$2
port=${3:-8899}
agent_img=microros/micro-ros-agent:jazzy
ros_img=ros:jazzy-ros-base
mkdir -p "$out"
cleanup() {
    docker rm -f zd_sil_agent >/dev/null 2>&1 || true
    [[ -n "${node_pid:-}" ]] && kill "$node_pid" 2>/dev/null || true
    rm -f "$out/node.in"
}
trap cleanup EXIT
docker rm -f zd_sil_agent >/dev/null 2>&1 || true
docker run -d --rm --name zd_sil_agent --net host "$agent_img" udp4 -p "$port" >/dev/null
sleep 2
rm -f "$out/node.in"; mkfifo "$out/node.in"
"$node_bin" 127.0.0.1 "$port" < "$out/node.in" > "$out/node.log" 2>&1 &
node_pid=$!
exec 7> "$out/node.in"
ros() { docker run --rm --net host "$ros_img" bash -c "source /opt/ros/jazzy/setup.bash; $*"; }
pubtwist() { # topic lx ly lz ax ay az [times]
    ros "ros2 topic pub -t ${8:-1} -r 20 /$1 geometry_msgs/msg/Twist \
      '{linear: {x: $2, y: $3, z: $4}, angular: {x: $5, y: $6, z: $7}}'" >/dev/null 2>&1
}
sleep 4
{
    echo "== topic list"
    ros "for i in 1 2 3 4 5; do ros2 topic list -t > /tmp/t; grep -q /debug/enc_cal /tmp/t && break; sleep 2; done; cat /tmp/t"
    for t in /odom/unfiltered /debug/left /cmd_vel; do
        echo "== $t info"
        # A fresh container has no daemon: retry once if discovery was slow.
        ros "ros2 topic info -v $t || (sleep 2; ros2 topic info -v $t)" \
            | grep -E "Type:|Reliability|Durability|Node name" || true
    done
} > "$out/topics.txt" 2>&1
echo "phase forward" >> "$out/ros.log"
pubtwist cmd_vel 0.2 0 0 0 0 0 80
ros "timeout 5 ros2 topic echo --once /odom/unfiltered" >> "$out/ros.log" 2>&1 || true
ros "timeout 5 ros2 topic echo --once --qos-reliability best_effort /debug/left" >> "$out/ros.log" 2>&1 || true
ros "timeout 5 ros2 topic hz -w 50 /odom/unfiltered & sleep 4; kill %1" >> "$out/ros.log" 2>&1 || true
echo "phase stale" >> "$out/ros.log"; sleep 1
echo "phase reverse" >> "$out/ros.log"
pubtwist cmd_vel -0.2 0 0 0 0 0 60
echo "phase rotate" >> "$out/ros.log"
pubtwist cmd_vel 0 0 0 0 0 0.5 60
echo "phase zero" >> "$out/ros.log"
pubtwist cmd_vel 0 0 0 0 0 0 20
echo "phase malformed" >> "$out/ros.log"
pubtwist cmd_vel nan 0 0 0 0 0 3
pubtwist cmd_vel 0 0 0 0 0 inf 3
pubtwist cmd_vel 5.0 0 0 0 0 0 3
pubtwist cmd_vel 0.1 0.1 0 0 0 0 3
echo "phase tune" >> "$out/ros.log"
pubtwist debug/tune 2.5 0.1 0.1 1.05 0 92 1
pubtwist debug/tune -1 0.1 0.1 0 0 0 1
echo "phase enc_cal" >> "$out/ros.log"
ros "ros2 topic pub -t 1 /debug/enc_cal std_msgs/msg/Float32MultiArray '{data: [$(python3 -c 'print(",".join(["1.0"]*72))')]}'" >/dev/null 2>&1
ros "ros2 topic pub -t 1 /debug/enc_cal std_msgs/msg/Float32MultiArray '{data: [$(python3 -c 'print(",".join(["1.0"]*71+["3.0"]))')]}'" >/dev/null 2>&1
echo "phase linkdrop" >> "$out/ros.log"
echo linkdrop >&7
sleep 12
pubtwist cmd_vel 0.1 0 0 0 0 0 40
sleep 2
echo quit >&7
exec 7>&-
wait "$node_pid" || true
node_pid=
python3 - "$out" <<'EOF'
import json, sys, os, re
out = sys.argv[1]
def parse(l):
    # The node prints C nan/inf for the malformed commands it received.
    l = re.sub(r'(?<![A-Za-z])-?nan(?![A-Za-z])', 'NaN', l)
    l = re.sub(r'(?<![A-Za-z])inf(?![A-Za-z])', 'Infinity', l)
    return json.loads(l)
lines = [parse(l) for l in open(os.path.join(out, 'node.log')) if l.startswith('{')]
reports = [l for l in lines if 'uros_state' in l]
cmds = [l for l in lines if 'cmd_vel' in l]
tunes = [l for l in lines if 'tune' in l]
cals = [l for l in lines if 'enc_cal' in l]
last = reports[-1] if reports else {}
topics = open(os.path.join(out, 'topics.txt')).read()
want = ['/cmd_vel', '/odom/unfiltered', '/debug/left', '/debug/right', '/debug/pwm',
        '/debug/tune', '/debug/enc_cal', '/imu/data_raw', '/imu/mag']
summary = {
    'topics_present': {t: (t + ' [') in topics for t in want},
    'max_x': max((r['x'] for r in reports), default=0),
    'max_yaw': max((r['yaw'] for r in reports), default=0),
    'max_rpm_l': max((r['rpm_l'] for r in reports), default=0),
    'min_rpm_l': min((r['rpm_l'] for r in reports), default=0),
    'cmd_results': sorted(set(c['result'] for c in cmds)),
    'rejected_kinds': sorted(set(c['result'] for c in cmds if c['result'] != 0)),
    'tune_rc': [t['rc'] for t in tunes],
    'enc_cal_rc': [c['rc'] for c in cals],
    'final': last,
}
ok = (all(summary['topics_present'].values()) and summary['max_x'] > 0.2
      and summary['min_rpm_l'] < -10 and summary['max_yaw'] > 0.2
      and set(summary['rejected_kinds']) >= {1, 2, 3}
      and summary['tune_rc'][:2] == [1, 0] if len(summary['tune_rc']) >= 2 else False)
ok = ok and summary['enc_cal_rc'][:2] == [1, 0] and last.get('losses', 0) >= 1 \
     and last.get('sessions', 0) >= 2 and last.get('host_down', 0) >= 1 \
     and last.get('host_up', 0) >= 2 and last.get('stale', 0) >= 1 \
     and last.get('both_dirs', 1) == 0 and last.get('arena_fail', 1) == 0
summary['ok'] = bool(ok)
json.dump(summary, open(os.path.join(out, 'summary.json'), 'w'), indent=1)
print(json.dumps(summary, indent=1))
sys.exit(0 if ok else 1)
EOF
