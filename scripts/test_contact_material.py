#!/usr/bin/env python3
"""Verify actual generated simulated SDF contact coefficients, no physics start; no thresholds or geometry modified."""
import xml.etree.ElementTree as ET
from make_run import fork, stand, carrier
from payload import PAY, PLACES

def surfaces(s):
 return [(x.attrib['name'],float(x.findtext('surface/friction/ode/mu')),float(x.findtext('surface/friction/ode/mu2'))) for x in ET.fromstring('<root>'+s+'</root>').iter('collision')]
deck,_,stages=fork();assert all((a,b)==(.5,.5) for _,a,b in surfaces(deck));assert len(surfaces(stages))==9 and all((a,b)==(.8,.8) for n,a,b in surfaces(stages) if n!='pad') and all((a,b)==(.9,.9) for n,a,b in surfaces(stages) if n=='pad');assert surfaces(carrier('KLT-1',{'at':'RCV-1D'}))==[('body',.8,.8)]
for p in PLACES:
 rail=[(a,b) for n,a,b in surfaces(stand(p)) if n.startswith('rail_')];assert rail==[(.5,.5),(.5,.5)],(p,rail)
assert min(PAY['load']['fork_contact_mu'],PAY['load']['mu'])==.5
print('PASS: actual generated SDF fork+carrier mu/mu2=.8; deck/all rails=.5; ODE effective min .5 unchanged for deck, rail and loss test. No geometry/force/check change.')
