#!/usr/bin/env python3
"""Who talks to whom? Asks the ROS graph of a run that is going on (start a scenario first, then: source scripts/env.sh; scripts/connections.py).
The hub may only publish its messages to the robots, and is not part of the robots' own channel /fleet/peers. Each agent may only touch topics of its own robot, plus the two hub topics and /fleet/peers. Writes results/hub_connections.json"""
import json
import subprocess
import sys
import time

import rclpy

from routes import ROOT

rclpy.init(); n = rclpy.create_node('connections'); end = time.time()+15; own = {'/rosout', '/parameter_events', '/clock'}
while time.time() < end and not (nodes := [x for x in n.get_node_names() if x == 'hub']):
    rclpy.spin_once(n, timeout_sec=.2)
time.sleep(2); names = sorted(set(n.get_node_names_and_namespaces())); agents = sorted((a, ns) for a, ns in names if a.startswith('agent')); topics = lambda a, ns, what: sorted({t for t, _ in getattr(n, f'get_{what}_names_and_types_by_node')(a, ns)}-own)
hub = {'publishes': topics('hub', '/', 'publisher'), 'listens': topics('hub', '/', 'subscriber')}; bad = [t for t in hub['publishes'] if t != '/fleet/robots']+[t for t in hub['listens'] if t != '/fleet/hub']; table = {}
for a, ns in agents:
    k = next(p for p in (ns+'/'+a).replace('_', '/').split('/') if p.startswith('R0')); table[k] = {'publishes': topics(a, ns, 'publisher'), 'listens': topics(a, ns, 'subscriber')}
    bad += [f'{k}: {t}' for t in table[k]['publishes']+table[k]['listens'] if not t.startswith(f'/{k}/') and t not in ('/fleet/hub', '/fleet/robots', '/fleet/peers')]
bad += [f'{k} is not on /fleet/peers' for k, v in table.items() if '/fleet/peers' not in v['publishes'] or '/fleet/peers' not in v['listens']]
procs = len([ln for ln in subprocess.run(['pgrep', '-af', ROOT+'|scripts/agent.py'], capture_output=True, text=True).stdout.splitlines() if 'scripts/agent.py' in ln and 'bash' not in ln])
res = {'result': 'PASS' if nodes and agents and not bad and procs >= len(agents) else 'FAIL', 'hub_publishes': hub['publishes'], 'hub_listens': hub['listens'], 'agents': len(agents), 'agent_processes': procs, 'not_allowed': bad, 'agent_topics': table}; json.dump(res, open(ROOT+'/results/hub_connections.json', 'w'), indent=1); print(json.dumps(res, indent=1)[:1800]); sys.exit(res['result'] != 'PASS')
