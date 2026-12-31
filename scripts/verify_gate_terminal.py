#!/usr/bin/env python3
"""Independent terminal event check for the two gate scenarios.
Accepts a JSON array or native JSONL event file. Does not replace the physics
scorer or audit. A test is not a native PASS unless all requisite scores pass.
"""
import argparse,json
from pathlib import Path

def check(events, scenario):
    errors=[]
    tasks={e["task"] for e in events if e.get("event")=="TASK"}
    states={}
    for e in events:
        if e.get("task") in tasks and e.get("event") in {"DONE","FAILED","UNREACHABLE","CANCELLED","REOPENED","REQUEUE"}:
            states[e["task"]]=e["event"]
    by=lambda name:[e for e in events if e.get("event")==name]
    if scenario=="out_of_reach":
        if states != {"T01":"UNREACHABLE","T02":"UNREACHABLE"}: errors.append(f"terminal tasks: {states}")
        if len(by("DISABLED"))!=1: errors.append("expected exactly one breakdown")
        if len(by("ABANDONED"))!=1 or by("ABANDONED")[0].get("needs")!="PERSON": errors.append("expected one explicit human intervention")
        if by("COUPLED"): errors.append("unexpected physical coupling")
    else:
        if len(tasks)!=5 or any(states.get(t)!="DONE" for t in tasks): errors.append(f"incomplete tasks: {states}")
        if len(by("COUPLED"))!=1 or len(by("HEALTHY"))!=1: errors.append("expected one coupling and repair")
        if by("ABANDONED"): errors.append("reachable robot abandoned")
        repaired={e.get("robot") for e in by("HEALTHY")}
        if not any(e.get("robot") in repaired and e.get("kind")=="reentry" for e in by("HOME")): errors.append("repaired robot did not return")
    return errors

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("scenario",choices=["gates_blocked","out_of_reach"])
    p.add_argument("events",type=Path)
    a=p.parse_args()
    text=a.events.read_text()
    if text.lstrip().startswith(("[","{")):
        try:
            data=json.loads(text); events=data["events"] if isinstance(data,dict) and "events" in data else data if isinstance(data,list) else [data]
        except json.JSONDecodeError:
            events=[json.loads(l) for l in text.splitlines() if l.strip()]
    else:
        events=[json.loads(l) for l in text.splitlines() if l.strip()]
    errors=check(events,a.scenario)
    print("FAIL: "+str(errors) if errors else "PASS: independent terminal-event check")
    raise SystemExit(bool(errors))
