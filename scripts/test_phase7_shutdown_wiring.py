#!/usr/bin/env python3
"""Offline AST/stub integration: test real setup()'s required-exit wiring, including both Phase7 camera processes."""
from pathlib import Path
from types import SimpleNamespace
import argparse, ast, io, json, os, re

class Shutdown:
    def __init__(self, *, reason):
        self.reason=reason

class Node:
    def __init__(self, **kw):
        self.kw=kw

def extract(source, docking):
    tree=ast.parse(source.read_text())
    body=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in ('_required_exit_handler','setup')]
    conf={'R01':{'controller':'pure_pursuit'},'R02':{'controller':'baseline'}}
    eyes={'R01':{'camera':{'translation.x':.21},'estimator':{},'supervisor':{}}}
    run='/in-memory-run'
    fakeopen=lambda p:io.StringIO(json.dumps(conf if p.endswith('controllers.json') else eyes))
    path=SimpleNamespace(join=os.path.join,exists=lambda p:docking and p.endswith('docking.json'))
    env=dict(os=SimpleNamespace(path=path,listdir=lambda p:['R01.yaml','R02.yaml','notes.txt']),re=re,json=json,open=fakeopen,ROOT='/project',Shutdown=Shutdown,Node=Node,ExecuteProcess=Node,ComposableNodeContainer=Node,ComposableNode=Node)
    exec(compile(ast.Module(body=body,type_ignores=[]),str(source),'exec'),env)
    actions=env['setup'](SimpleNamespace(launch_configurations={'run':run,'seed':'1'}))
    return actions

def stamp(actions):
    # Compare every original process and nested compositor's parameters except
    # callbacks themselves; the two corrections must not remove docking wiring.
    def terms(o):
        if isinstance(o,Node):
            return {k:terms(v) for k,v in o.kw.items() if k!='on_exit'}
        if isinstance(o,list):
            return [terms(v) for v in o]
        return o
    return terms(actions)

def required(actions):
    return [x.kw['on_exit'] for x in actions if 'on_exit' in x.kw]

def dispatch(f,ctx):
    return f(None,ctx) if callable(f) else [f]

def unit_check(candidate,baseline=None):
    running=SimpleNamespace(is_shutdown=False)
    stopping=SimpleNamespace(is_shutdown=True)
    for dock in (False,True):
        make=lambda:extract(candidate,dock)
        a=make(); w=required(a); n=len(w)
        assert n==6+2*dock,(dock,n)
        if dock:
            camera={x.kw.get('package') for x in a if x.kw.get('package','').startswith('wdl_')}
            assert camera=={'wdl_perception','wdl_docking'}
        if baseline:
            before=extract(baseline,dock)
            assert stamp(before)==stamp(a),'non-shutdown process descriptors changed'
            old=required(before)
            assert len(old)==n
            assert len(dispatch(old[0],running))+len(dispatch(old[1],stopping))==2
        # Each possible required process is entitled to request a first stop,
        # but nobody else (including docking processes) can duplicate it.
        for first in range(n):
            workers=required(make())
            events=dispatch(workers[first],running)
            assert len(events)==1 and isinstance(events[0],Shutdown)
            for i,f in enumerate(workers):
                assert dispatch(f,running)==[] and dispatch(f,stopping)==[],(dock,first,i)
        assert all(dispatch(f,stopping)==[] for f in required(make()))
        # Independent setups cannot accidentally inherit the previous stop state.
        assert len(dispatch(required(make())[0],running))==1
        print(f"PASS: {n} required exits ({'camera enabled' if dock else 'no camera'}); every possible first exit, duplicate/same-handler reentry, external teardown, independent setup. Process descriptors unchanged.")
if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--baseline',type=Path)
    ap.add_argument('--launch',type=Path,default=Path(__file__).resolve().parents[1]/'launch/fleet.launch.py')
    args=ap.parse_args(); unit_check(args.launch,args.baseline)
