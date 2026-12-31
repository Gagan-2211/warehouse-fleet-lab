#!/usr/bin/env python3
"""Live dashboard of a run on this machine only: http://127.0.0.1:8090. usage: dashboard.py RUN_DIR   (launch.sh --dashboard starts it; works on finished runs too)
http://127.0.0.1:8090/auctions shows one auction at a time as a page that stands still long enough to read; any earlier auction can be chosen from the list.
It reads the files the hub writes, twice a second. It cannot send anything to the hub or the robots."""
import io
import json
import signal
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import card
from board import PARTS, Board

PAGE = '''<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Fleet hub</title><style>
:root{--bg:#fff;--card:#f6f6f4;--ink:#1c1c1c;--soft:#5f5f5f;--line:#dcdcd8;--fill:#7a7a7a;--p0:#257de0;--p1:#f47230;--p2:#00b894;--p3:#f2a600;--p4:#ee7fac;--p5:#008a17}
@media(prefers-color-scheme:dark){:root{--bg:#191919;--card:#232323;--ink:#efefef;--soft:#a8a8a8;--line:#3a3a3a;--fill:#c8c8c8;--p0:#338ced;--p1:#e76624;--p2:#00a888;--p3:#d28e05;--p4:#e24d8b;--p5:#0aac23}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.45 system-ui,"DejaVu Sans",sans-serif}main{max-width:1280px;margin:auto;padding:20px 24px 40px}
h1{font-size:24px;margin:0}h2{font-size:17px;margin:28px 0 8px}p{margin:4px 0;color:var(--soft)}header{display:flex;justify-content:space-between;gap:24px;align-items:baseline;flex-wrap:wrap}#clock{font-variant-numeric:tabular-nums;font-size:18px}
#kpi{display:grid;grid-template-columns:repeat(auto-fit,minmax(125px,1fr));gap:10px;margin:18px 0 0;padding:0}#kpi div{background:var(--card);border-radius:8px;padding:10px 14px}#kpi dd{margin:0;font-size:26px;font-weight:650;font-variant-numeric:tabular-nums}#kpi dt{color:var(--soft);font-size:13px}#kpi div{display:flex;flex-direction:column-reverse;justify-content:flex-end}#won{width:auto}#won th,#won td{padding-right:26px}
.legend{display:flex;flex-wrap:wrap;gap:4px 18px;color:var(--soft);font-size:13px;margin:6px 0 10px}.legend i,.bar i{display:inline-block}.legend i{width:12px;height:12px;border-radius:3px;margin-right:6px;vertical-align:-1px}
.row{display:grid;grid-template-columns:150px 1fr 64px 64px;gap:12px;align-items:center;min-height:32px}.row.head{color:var(--soft);font-size:13px;min-height:20px}.bar{display:flex;align-items:center;gap:2px;height:20px}.bar i{height:20px}.bar i:last-of-type{border-radius:0 4px 4px 0}.bar b{margin-left:8px}.bar .why{margin-left:8px;min-width:0;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}.num{text-align:right;font-variant-numeric:tabular-nums}.why{color:var(--soft)}
.tag{display:inline-block;min-width:40px;text-align:center;border-radius:5px;padding:1px 6px;font-weight:650;font-size:13px;margin-right:8px}.two{display:grid;grid-template-columns:repeat(auto-fit,minmax(480px,1fr));gap:0 36px}.wide{overflow-x:auto}
table{border-collapse:collapse;width:100%;font-size:14px}th{text-align:left;color:var(--soft);font-weight:500;font-size:13px}th,td{padding:5px 10px 5px 0;border-bottom:1px solid var(--line);white-space:nowrap}#log td:last-child,#loads td{white-space:normal;vertical-align:top}td.num,th.num{text-align:right}.over{color:var(--soft)}
.cell{display:inline-block;width:84px;height:10px;border-radius:3px;background:var(--line);margin-right:8px;overflow:hidden}.cell i{display:block;height:10px;background:var(--fill)}summary{cursor:pointer;color:var(--soft);margin-top:8px}#lost{display:none;background:#b3261e;color:#fff;padding:8px 14px;border-radius:8px;margin-top:14px}
@media(max-width:560px){.two{grid-template-columns:1fr}.row{grid-template-columns:110px 1fr 50px 48px}main{padding:16px}}</style></head><body><main>
<header><div><h1>Fleet hub</h1><p id="title"></p></div><div><a href="/auctions">Auctions in detail</a> &nbsp; <span id="clock"></span></div></header><div id="lost" role="alert">The connection to the run is lost. The figures below are old.</div><dl id="kpi"></dl>
<h2 id="auction" aria-live="polite">No auction yet</h2><p id="result"></p><p id="why"></p><div class="legend" id="legend"></div><div id="bids"></div><details><summary>Show the bids as numbers</summary><div class="wide"><table id="numbers"></table></div></details>
<div class="two"><section><h2>Robots</h2><div class="wide"><table id="robots"></table></div></section><section><h2>Tasks</h2><div class="wide"><table id="tasks"></table></div></section></div><div class="two"><section id="loads_"><h2>Loads</h2><div class="wide"><table id="loads"></table></div></section><section><h2>Latest decisions</h2><p>Newest first, from the log of the run.</p><div class="wide"><table id="log"></table></div></section></div><h2>Awards so far</h2><div class="wide"><table id="won"></table></div>
<p>Battery, recharging and the work at the stations are simulated. The driving is real robot navigation inside the Gazebo simulation. Where a load is comes from what robot, rails and hub have reported, not from the simulator.</p></main><script>
const PARTS=__PARTS__,COLOUR=__COLOUR__,$=i=>document.getElementById(i),el=(t,c,x)=>{const e=document.createElement(t);if(c)e.className=c;if(x!==undefined)e.append(x);return e};
const STATE={IDLE:'free',BIDDING:'bidding',RESERVED:'reserved',BUSY:'busy',RETURNING:'going home',CHARGING:'recharging',OFFERED:'offers help',DISABLED:'cannot drive',TOWING:'towing',TOWED:'is towed',REPAIR:'in repair',CHECK:'health check',FAULT:'out of service'},TASK={QUEUED:'waiting',AUCTION:'in auction',AWARDED:'awarded','UNDER WAY':'on the way','IN SERVICE':'in service',DONE:'done',FAILED:'failed',CANCELLED:'cancelled',UNREACHABLE:'no open road',PLANNED:'planned'},ASIDE={'NO LOAD':'load not there','NO CAMERA':'no working robot has a camera','NO FORK':'no working robot has a fork',HANDLING:'handling failed',DOCKING:'docking failed','NO PARTNER':'no second robot',BATTERY:'too far for the batteries','NO WAY OUT':'no way out of the bays','NO PROGRESS':'no progress'};
const tag=k=>{const e=el('span','tag',k),c=COLOUR[k];e.style.background=`rgb(${c})`;e.style.color=c[0]+c[1]+c[2]>420?'#111':'#fff';return e};
function table(id,heads,rows){const t=$(id),h=el('tr');heads.forEach(x=>{const e=el('th',x[1],x[0]);e.scope='col';h.append(e)});t.replaceChildren(h,...rows.map(r=>{const e=el('tr',r.cls||'');r.forEach((c,i)=>e.append(el('td',heads[i][1],c)));return e}))}
PARTS.forEach((p,i)=>{const s=el('span'),k=el('i');k.style.background=`var(--p${i})`;s.append(k,p[1]);$('legend').append(s)});let top_=2;
function show(d){$('title').textContent=d.title+'. Winner: '+(d.policy=='cost'?'lowest total cost':'nearest robot')+'.';$('clock').textContent=(d.ended?'finished after ':'')+Math.round(d.clock_s)+' s simulated';
$('kpi').replaceChildren(...Object.entries({'tasks done':d.kpi.done,waiting:d.kpi.waiting,'under way':d.kpi['under way'],'failed or cancelled':d.kpi.failed+d.kpi.cancelled,'deadlines missed':d.kpi.late,'mean time to done':d.kpi['mean completion s']==null?'–':d.kpi['mean completion s']+' s','left out by battery':d.kpi['left out: battery'],recharges:d.kpi.recharges,'handed over':d.kpi.handovers,helpers:d.kpi.helpers,'back from repair':d.kpi.repaired}).map(([k,v])=>{const e=el('div');e.append(el('dt','',k),el('dd','',String(v)));return e}));
const a=d.auction;if(a){const h=`${{normal:'Auction',handover:'Handover auction',assist:'Helper auction',recovery:'Recovery auction'}[a.type]} ${a.id}: ${a.task}, ${a.kind} at ${a.station}`;if($('auction').textContent!=h)$('auction').textContent=h;$('result').textContent=a.winner?`${a.winner} (${d.robots[a.winner].controller}) wins: ${a.rule}.`:a.nobody?'Nobody can take it now. It waits.':'Bids are coming in.';$('why').textContent=a.why;
top_=Math.max(top_,...Object.values(a.bids).map(b=>b.total*1.22));const head=el('div','row head');head.append(el('span','','robot'),el('span','','predicted cost'),el('span','num','points'),el('span','num','way'));
$('bids').replaceChildren(head,...Object.keys(d.robots).map(k=>{const r=el('div','row'),n=el('span'),b=a.bids[k];n.append(tag(k),d.robots[k].controller);r.append(n);if(!b){const w=el('span','why',k==a.by?'asks the others':a.passes[k]?'no bid: '+a.passes[k]:'…');r.append(w);return r}
const bar=el('span','bar');PARTS.forEach((p,i)=>{if(b.parts[p[0]]>.004){const s=el('i');s.style.cssText=`background:var(--p${i});width:${100*b.parts[p[0]]/top_}%`;s.title=`${k}, ${p[1]}: ${b.parts[p[0]].toFixed(2)} of ${b.total.toFixed(2)} points`;bar.append(s)}});if(a.winner==k)bar.append(el('b','','wins'));else if(a.out[k]){const s=el('span','why',a.out[k].replace(/cannot leave its bay now, ([^ ]+) is in the way/,'blocked by $1'));s.title=a.out[k];bar.append(s)}
const v=el('span','num',b.total.toFixed(2)),m=el('span','num',Math.round(b.distance_m)+' m');if(a.winner==k)v.style.fontWeight=650;r.append(bar,v,m);return r}));
table('numbers',[['robot'],...PARTS.map(p=>[p[1],'num']),['total','num'],['way, m','num'],['arrival in, s','num']],Object.entries(a.bids).map(([k,b])=>[tag(k),...PARTS.map(p=>b.parts[p[0]].toFixed(3)),b.total.toFixed(3),b.distance_m.toFixed(1),b.eta_s.toFixed(0)]))}
table('robots',[['robot'],['controller'],['state'],['battery (simulated)'],['task'],['station']],Object.entries(d.robots).map(([k,r])=>{const b=el('span'),c=el('span','cell'),f=el('i');f.style.width=r.pct+'%';c.append(f);b.append(c,Math.round(r.pct)+' %');return[tag(k),r.controller,(r.waits&&r.state!='FAULT'?'waits, ':'')+(r.refuge&&r.state=='RETURNING'?'off the lanes at '+r.refuge:STATE[r.state])+(r.load?', '+(r.load[0]=='+'?'extra load '+r.load.slice(1):'no battery reading'):'')+(r.hand&&r.state=='BUSY'?', fork at '+r.hand:r.cargo?', carries '+r.cargo:''),b,r.task,r.station]}));
table('tasks',[['task'],['work'],['station'],['priority','num'],['due, s','num'],['state'],['robot']],d.tasks.slice().reverse().map(q=>{const r=[q.id,q.kind,q.load?`${q.load}: ${q.station} → ${q.to}`:q.station,String(q.priority),q.due?String(Math.round(q.due)):'',q.state=='UNREACHABLE'&&ASIDE[q.code]||TASK[q.state],q.robot?tag(q.robot):''];if(['DONE','FAILED','CANCELLED'].includes(q.state))r.cls='over';return r}));
$('loads_').style.display=d.loads.length?'':'none';table('loads',[['load'],['where'],['state'],['task'],['goes to']],d.loads.map(p=>[p.id,p.robot?tag(p.robot):p.place||'nobody knows',p.state,p.task,p.to]));
table('log',[['s','num'],['decision']],d.log.map(e=>[String(Math.round(e.t)),e.text]));
table('won',[['auction','num'],['task'],['station'],['winner'],[d.policy=='cost'?'points':'way, m','num'],['bids','num'],['nearest bidder?']],d.won.map(w=>[String(w.auction),w.task,w.station,tag(w.robot),w.value.toFixed(2),String(w.bids),w.nearest?'yes':'no']))}
async function loop(){try{const r=await fetch('/data');if(!r.ok)throw 0;show(await r.json());$('lost').style.display='none'}catch(e){$('lost').style.display='block'}setTimeout(loop,500)}loop()</script></body></html>'''
DETAIL = '''<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Auctions in detail</title><style>
body{margin:0;background:#191919;color:#efefef;font:15px/1.4 system-ui,"DejaVu Sans",sans-serif;display:grid;grid-template-columns:290px 1fr;height:100vh}nav{overflow-y:auto;border-right:1px solid #3a3a3a;padding:14px}main{display:flex;flex-direction:column;min-width:0;padding:12px}
img{max-width:100%;max-height:calc(100vh - 70px);object-fit:contain;margin:auto}button{display:block;width:100%;text-align:left;background:#232323;color:inherit;border:1px solid transparent;border-radius:7px;padding:7px 10px;margin:0 0 6px;font:inherit;cursor:pointer}button:focus-visible{outline:2px solid #fff}button[aria-current=true]{border-color:#efefef}small{color:#a8a8a8;display:block}a{color:#9cc7f5}#bar{display:flex;gap:18px;align-items:baseline;min-height:30px}#follow{width:auto;margin:0}
</style></head><body><nav><p><a href="/">Back to the overview</a></p><div id="list"></div></nav><main><div id="bar"><span id="state" aria-live="polite"></span><button id="follow">Follow the newest</button></div><img id="card" alt=""></main><script>
const HOLD=9000,$=i=>document.getElementById(i);let L=[],now=null,since=0,held=false;const NAME={normal:'Task',handover:'Handover',assist:'Helper',recovery:'Recovery'};
function show(a){if(!a)return;const v=a.id+'|'+a.end;if(now&&now.v===v)return;if(!now||now.id!==a.id)since=Date.now();now={...a,v};$('card').src='/card/'+encodeURIComponent(a.id)+'?'+a.end;$('card').alt=a.text}
function draw(){$('list').replaceChildren(...L.slice().reverse().map(a=>{const b=document.createElement('button'),s=document.createElement('small');b.append(NAME[a.type]+' '+a.id+': '+a.task);s.textContent=Math.round(a.t)+' s, '+a.text;b.append(s);b.setAttribute('aria-current',now&&now.id===a.id);b.onclick=()=>{held=true;show(a);draw()};return b}));
$('follow').style.display=held?'':'none';$('state').textContent=!now?'No auction yet':held?'Held. The run goes on behind it.':'Every decision stays for '+HOLD/1000+' s. The run does not wait for it.'}
$('follow').onclick=()=>{held=false;show(L[L.length-1]);draw()};
async function loop(){try{L=await(await fetch('/list')).json();const i=now?L.findIndex(a=>a.id===now.id):-1;if(i>=0)show(L[i]);if(!held&&L.length&&(!now||Date.now()-since>HOLD&&i<L.length-1))show(L[now?Math.max(i+1,L.length-3):L.length-1]);draw()}catch(e){$('state').textContent='The connection to the run is lost.'}setTimeout(loop,500)}loop()</script></body></html>'''


def serve(run, port=8090):
    b = Board(run); lock = threading.Lock(); import yaml; colour = {k: r['colour'] for k, r in yaml.safe_load(open(run+'/fleet.yaml'))['robots'].items()}; page = PAGE.replace('__PARTS__', json.dumps(PARTS)).replace('__COLOUR__', json.dumps(colour)).encode()

    drawn = {}

    def picture(name):
        r = card.Run(run); a = next((a for i, a in r.auctions().items() if str(i) == name), None)
        if a is None:
            return None
        if drawn.get(name, (None,))[0] != a['end']:
            f = io.BytesIO(); card.card(r, a).save(f, 'PNG'); drawn[name] = a['end'], f.getvalue()
        return drawn[name][1]

    class Page(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == '/list':
                r = card.Run(run); out, kind = json.dumps([{'id': str(i), 'type': a['type'], 'task': a['ask']['task'], 't': a['t']-r.t0, 'end': round(a['end'], 3), 'text': f"{a['award']['robot']} gets it" if a['award'] else 'no robot can take it' if a['nobody'] else 'open'} for i, a in r.auctions().items()]).encode(), 'application/json'
            elif self.path.startswith('/card/'):
                with lock:
                    out, kind = picture(self.path[6:].split('?')[0]), 'image/png'
                if out is None:
                    return self.send_error(404)
            elif self.path == '/auctions':
                out, kind = DETAIL.encode(), 'text/html; charset=utf-8'
            elif self.path == '/data':
                with lock:
                    b.read(); out, kind = json.dumps(b.at()).encode(), 'application/json'
            elif self.path == '/':
                out, kind = page, 'text/html; charset=utf-8'
            else:
                return self.send_error(404)
            self.send_response(200); self.send_header('Content-Type', kind); self.send_header('Content-Length', str(len(out))); self.send_header('Cache-Control', 'no-store'); self.end_headers(); self.wfile.write(out)

        def log_message(self, *_):
            pass
    ThreadingHTTPServer.allow_reuse_address = True; ThreadingHTTPServer(('127.0.0.1', port), Page).serve_forever()


if __name__ == '__main__':
    signal.signal(signal.SIGINT, lambda *_: sys.exit(0)); serve(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 8090)
