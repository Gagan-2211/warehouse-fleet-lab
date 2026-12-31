#!/usr/bin/env python3
import math,xml.etree.ElementTree as ET
from make_run import fork,carrier,stand,handler
from payload import FORK,PAY
_,_,stages=fork();tree=ET.fromstring('<root>'+stages+'</root>');d=tree.find("link[@name='fork_stage_3']");r=FORK['retention'];h,thick,width,inside=[r[x] for x in ('height','thickness','width','inner_x')]
assert len(d.findall('collision'))==3 and len(tree.findall('.//collision'))==9
assert math.isclose(FORK['below']-h,.004,abs_tol=1e-8) and inside+thick<=FORK['stage'][0]/2 and width<=FORK['stage'][1]
for n,sign in [('near',-1),('far',1)]:
 c=d.find(f"collision[@name='retain_{n}']");v=d.find(f"visual[@name='retain_{n}']");assert c is not None and v is not None
 assert all(math.isclose(float(a),b,abs_tol=1e-5) for a,b in zip(c.findtext('pose').split(),[sign*(inside+thick/2),0,FORK['stage'][2]/2+h/2,0,0,0]))
 assert all(math.isclose(float(a),b,abs_tol=1e-5) for a,b in zip(c.findtext('geometry/box/size').split(),[thick,width,h]))
m=ET.fromstring(carrier('KLT-1',{'at':'RCV-1D'}).strip());assert m.findtext('allow_auto_disable')=='false' and m.find('static') is None and not m.findall('joint')
assert not m.findall('.//plugin') and float(m.findtext('link/inertial/mass'))==5
plugin=ET.fromstring(handler('/tmp/not-executed','R01',{'loads':{'KLT-1':{}},'places':['RCV-1D']}).strip())
for k,v in FORK['parking'].items():assert float(plugin.findtext(k))==v
print('PASS: actual visible distal retention stop SDF, free always-awake carrier, original 4mm pass-under clearance, declared finite wheel brake parameters')
