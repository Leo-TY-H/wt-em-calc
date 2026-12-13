"""Read-only shared references; writes belong only to this workstream."""
import hashlib
import importlib
import json
from pathlib import Path
import sys

BINARY_SHA256 = 'fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6'
BUILD = '2.61.0.69'
ROOT = Path(__file__).resolve().parents[3]

def references(repo):
    repo = Path(repo).resolve()
    sys.path.insert(0, str(repo/'scripts'))
    sys.path.insert(0, str(repo/'research/missiles'))
    BaseBudget=importlib.import_module('benchmark_output').OutputBudget
    class TaskBudget(BaseBudget):
        def __init__(self,root,run,limits=None,reason=None):
            owned=ROOT/'outputs/seeker-cm';path=Path(root).resolve()
            plan=owned/'connected-mechanisms-plan.json'
            if limits is None and path==owned.resolve() and plan.exists():
                data=json.loads(plan.read_text());ceiling=data['ceiling_bytes']
                if type(ceiling)is not int or not 0<ceiling<=150000000:
                    raise ValueError('Connected-mechanisms retained ceiling requires review')
                ledger=owned/'.benchmark-output.json'
                if ledger.exists() and json.loads(ledger.read_text()).get('total_limit',100000000)>ceiling:
                    raise ValueError('Temporary import/build budget is active; wait for root to restore the retained ceiling')
                limits={'summary':1000000,'diagnostic':25000000,'total':ceiling}
                reason=reason or data['purpose']
            super().__init__(root,run,limits=limits,reason=reason)
    return importlib.import_module('native').PE,TaskBudget

def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''): h.update(b)
    return h.hexdigest()

def current_pe(repo,binary):
    PE,_=references(repo)
    pe=PE(binary)
    if pe.sha256!=BINARY_SHA256:
        raise ValueError('Binary differs from the audited 2.61.0.69; rediscover addresses before executing')
    return pe
