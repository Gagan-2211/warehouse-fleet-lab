#!/usr/bin/env python3
"""Exercise actual native Body methods with a deterministic clock; no ROS needed.
Trace: stop ack at 61.26, reserve back-out grants immediately, accepted callbacks
used to cancel at 61.66,61.76,61.88,61.98 while 1.5 s brake was still active.
"""
import ast,math,sys
from pathlib import Path
from types import SimpleNamespace
import unittest

SOURCE=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).with_name('agent.py')
tree=ast.parse(SOURCE.read_text())
body=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Body')
names={'drive','resume_drive','brake','accepted'}
methods={n.name:n for n in body.body if isinstance(n,ast.FunctionDef) and n.name in names}
clock=SimpleNamespace(t=0.0,monotonic=lambda:clock.t)
goal_status=SimpleNamespace(STATUS_SUCCEEDED=4)
env={'time':clock,'math':math,'GoalStatus':goal_status}
exec(compile(ast.Module(body=list(methods.values()),type_ignores=[]),str(SOURCE),'exec'),env)

class FakeHandle:
    accepted=True
    def __init__(self):self.cancels=0;self.callback=None
    def cancel_goal_async(self):self.cancels+=1
    def get_result_async(self):return self
    def add_done_callback(self,fn):self.callback=fn

class FakeBody:
    drive=env['drive'];resume_drive=env['resume_drive'];brake=env['brake'];accepted=env['accepted']
    def __init__(self):
        self.halt=0.;self.pending_drive=None;self.goal=None;self.eye=None;self.seq=0;self.sent=[]
        self.bot=SimpleNamespace(state='RETURNING',m=None,empty=False)
    def _send_drive(self,m,end):self.sent.append((clock.t,m,end))

def mission():
    return SimpleNamespace(busy=True,end=99,i=51,auth=99,cap=None,result=None,
        rev=0,sec=1,left=False,cancelled=False,finished=False,at=None,r=SimpleNamespace(key=('route',),dock=-1,sec=[(0,40,False),(41,99,True)]))

class TestGuard(unittest.TestCase):
    def setUp(self):
        clock.t=61.22;self.body=FakeBody();self.m=mission();self.body.bot.m=self.m
    def test_exact_native_failure_race(self):
        b,m=self.body,self.m
        # Use the actual observed wall-event clock, not the simulated clock.
        clock.t=7578.5166;b.brake();deadline=b.halt
        self.assertAlmostEqual(deadline,7580.0166)
        for t in (7578.5486,7578.9401,7579.0309,7579.1418,7579.2327,7580.0066):
            clock.t=t;b.drive(m,99);b.resume_drive()
            self.assertEqual(b.sent,[]);self.assertIsNone(m.result)
        clock.t=deadline;b.resume_drive();b.resume_drive()
        self.assertEqual(b.sent,[(deadline,m,99)])
    def test_new_brake_revokes_pending(self):
        b,m=self.body,self.m;b.brake();b.drive(m,99)
        clock.t=62.;b.brake();self.assertIsNone(b.pending_drive);self.assertFalse(m.busy);self.assertEqual(m.end,m.i)
        clock.t=80.;b.resume_drive();self.assertEqual(b.sent,[])
    def test_new_mission_invalidates_pending(self):
        b,m=self.body,self.m;b.brake();b.drive(m,99)
        b.bot.m=mission();clock.t=80.;b.resume_drive();self.assertEqual(b.sent,[])
    def test_fault_disabled_towed_repair_empty(self):
        for state in ('FAULT','DISABLED','TOWED','REPAIR','EMPTY'):
            b,m=FakeBody(),mission();b.bot.m=m;clock.t=61.22;b.brake();b.drive(m,99)
            if state=='EMPTY': b.bot.empty=True
            else:b.bot.state=state
            clock.t=80.;b.resume_drive();self.assertEqual(b.sent,[],state)
    def test_permanent_halt_never_resumes(self):
        b,m=self.body,self.m;b.halt=math.inf;b.drive(m,99)
        self.assertIsNone(b.pending_drive);clock.t=80;b.resume_drive();self.assertEqual(b.sent,[])
    def test_cap_or_route_change_must_replan(self):
        for change in (lambda m:setattr(m,'cap',60),lambda m:setattr(m,'rev',1),lambda m:setattr(m,'auth',60),lambda m:setattr(m,'sec',0),lambda m:setattr(m.r,'key',('replacement',))):
            b,m=FakeBody(),mission();b.bot.m=m;clock.t=61.22;b.brake();b.drive(m,99)
            change(m);clock.t=80;b.resume_drive();self.assertEqual(b.sent,[])
            self.assertFalse(m.busy);self.assertEqual(m.end,m.i)
    def test_deferred_docking_cancel_does_not_restart(self):
        b,m=self.body,self.m;m.r.dock=1;b.brake();b.drive(m,99)
        m.cancelled=True;clock.t=80;b.resume_drive()
        self.assertEqual(b.sent,[]);self.assertFalse(m.busy);self.assertEqual(m.end,m.i)
    def test_newest_authorized_goal_only(self):
        b,m=self.body,self.m;b.brake();b.drive(m,99);m.end=m.auth=70;b.drive(m,70)
        clock.t=80;b.resume_drive();self.assertEqual(b.sent,[(80,m,70)])
    def test_late_accepted_handle_guard_retained(self):
        b,m=self.body,self.m;b.seq=7;b.brake();clock.t=61.66
        h=FakeHandle();b.accepted(7,m,h);self.assertEqual(h.cancels,1)
        self.assertIsNotNone(h.callback)
        clock.t=80.;b.accepted(7,m,h);self.assertEqual(h.cancels,1)
    def test_normal_drive_without_brake(self):
        b,m=self.body,self.m;b.drive(m,99);self.assertEqual(b.sent,[(61.22,m,99)])

if __name__=='__main__':unittest.main(argv=[sys.argv[0]],verbosity=2)
