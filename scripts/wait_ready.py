#!/usr/bin/env python3
"""Readiness checks used by start_major_project.sh. Exits 0 when every condition holds, 1 on timeout.

    wait_ready.py --timeout 120 --topic /clock --topic /scan \
                  --action /navigate_to_pose nav2_msgs/action/NavigateToPose \
                  --service /task/submit mm_interfaces/srv/SubmitCommand \
                  --localization-ok --http http://127.0.0.1:8000/api/health
"""
import argparse
import sys
import time
import urllib.request

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_action, get_message, get_service


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--topic', action='append', default=[], help='wait for one message')
    ap.add_argument('--action', nargs=2, action='append', default=[], metavar=('NAME', 'TYPE'))
    ap.add_argument('--service', nargs=2, action='append', default=[], metavar=('NAME', 'TYPE'))
    ap.add_argument('--localization-ok', action='store_true')
    ap.add_argument('--http', action='append', default=[])
    a = ap.parse_args()
    rclpy.init()
    n = Node('wait_ready')
    pending = {f'topic {t}' for t in a.topic}
    got = set()
    subs = []
    end = time.monotonic() + a.timeout

    def resolve_type(topic):
        for name, types in n.get_topic_names_and_types():
            if name == topic and types:
                return types[0]
        return None

    for t in a.topic:                      # subscribe once the type is known (publisher exists)
        while time.monotonic() < end:
            typ = resolve_type(t)
            if typ:
                subs.append(n.create_subscription(get_message(typ), t,
                                                  lambda _m, k=f'topic {t}': got.add(k),
                                                  qos_profile_sensor_data))
                break
            rclpy.spin_once(n, timeout_sec=0.2)
    loc = {}
    if a.localization_ok:
        pending.add('localization OK')
        mtype = get_message('mm_interfaces/msg/LocalizationStatus')
        subs.append(n.create_subscription(mtype, '/localization/status',
                                          lambda m: loc.update(state=m.state, reason=m.reason), 10))
    clients = [(f'action {name}', ActionClient(n, get_action(typ), name)) for name, typ in a.action]
    srvs = [(f'service {name}', n.create_client(get_service(typ), name)) for name, typ in a.service]
    pending |= {k for k, _ in clients} | {k for k, _ in srvs} | {f'http {u}' for u in a.http}

    while time.monotonic() < end and pending - got:
        rclpy.spin_once(n, timeout_sec=0.1)
        for k, c in clients:
            if k not in got and c.server_is_ready():
                got.add(k)
        for k, c in srvs:
            if k not in got and c.service_is_ready():
                got.add(k)
        if a.localization_ok and loc.get('state') == 'OK':
            got.add('localization OK')
        for u in a.http:
            if f'http {u}' not in got:
                try:
                    with urllib.request.urlopen(u, timeout=1.0) as r:
                        if r.status == 200:
                            got.add(f'http {u}')
                except Exception:      # noqa: BLE001 - not up yet
                    pass
    missing = sorted(pending - got)
    if missing:
        extra = f" (last localization: {loc.get('state')}: {loc.get('reason')})" if loc else ''
        print(f'NOT READY after {a.timeout:.0f} s: {", ".join(missing)}{extra}')
    else:
        print('ready: ' + ', '.join(sorted(got)))
    n.destroy_node()
    rclpy.shutdown()
    return 1 if missing else 0


if __name__ == '__main__':
    sys.exit(main())
