#!/usr/bin/env python3
import math,xml.etree.ElementTree as ET
from make_run import fork,robot,CFG
from payload import FORK
p=FORK['support'];s=robot('R01',(0,0,0),'',fork());m=ET.fromstring(s.strip());r=CFG['robot']['radius']
assert len([j for j in m.findall('joint') if j.attrib['name'].startswith('support_joint_')])==4
assert math.hypot(p['x']+p['sx']/2,p['y']+p['sy']/2)<r
assert p['clearance']>0 and p['stroke']>p['clearance'] and p['clearance']+p['sz']<.03
for i in range(4):
 link=m.find(f"link[@name='support_{i}']");j=m.find(f"joint[@name='support_joint_{i}']")
 assert link is not None and j.findtext('parent')=='base' and j.findtext('axis/xyz')=='0 0 -1' and j.attrib['type']=='prismatic'
 assert j.findtext('child')==link.attrib['name'] and math.isclose(float(j.findtext('axis/limit/upper')),p['stroke']) and float(j.findtext('axis/limit/effort'))==p['force_N']
 assert float(link.findtext('inertial/mass'))==p['mass_kg'] and link.find('collision') is not None and link.find('visual') is not None
assert not any(j.findtext('parent')=='world' for j in m.findall('joint'))
print('PASS four real deployable pads inside body radius, stowed floor clearance, finite stroke/effort, free mobile chassis, no anchors')
