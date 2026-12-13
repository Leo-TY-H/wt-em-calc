"""One final validation session: original instructions, C++, WASM, browser, hashes.

Pilot measures saved bytes before expanding the same deterministic corpus. Every
case is calculated; bounded diagnostics never change counts or acceptance.
"""
import argparse
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
from common import BUILD,BINARY_SHA256,ROOT,references,sha
from corpus import cases,errors,SEED
from native_oracle import Oracle,FUNCTIONS

def wsl(p):
    p=str(Path(p).resolve()).replace('\\','/')
    return '/mnt/'+p[0].lower()+p[2:]

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for key in ('references','binary','out','clang','playwright'):ap.add_argument('--'+key,type=Path,required=True)
    ap.add_argument('--replay',action='store_true',help='No game executable or emulation; reuse exact original outputs')
    a=ap.parse_args(); a.out=a.out.resolve()
    _,Budget=references(a.references); budget=Budget(a.out,'signature-validation')
    source=ROOT/'fm-port/seeker-cm'; flags=['-std=c++17','-O2','-ffp-contract=off','-fno-fast-math','-fno-math-errno']
    report={'build':BUILD,'binary_sha256':BINARY_SHA256,'corpus_seed':SEED,'flags':flags,'replay':a.replay,
            'scope':'Loaded property signature provider; thermal disabled; finite inputs; MXCSR=0x1f80; no engagement claim',
            'dependencies':{k:importlib.metadata.version(k) for k in ('unicorn','capstone','numpy')},'checks':{},'failures':[]}
    report['sources']={str(p.relative_to(ROOT)):sha(p) for p in source.rglob('*') if p.is_file() and '__pycache__' not in str(p)}
    expected_path=a.out/'native-expected.bin'; fixture_path=a.out/'fixtures.tmp.bin'
    records=list(cases()); rejected=list(errors())
    single_masks={1:set(),3:set(),4:set()}
    for _,_,q in records:
        family,mask=struct.unpack_from('<2I',q)
        if mask and mask&(mask-1)==0:single_masks[family].add(mask)
    for family in (1,3,4):
        if not {1<<i for i in range(18)}<=single_masks[family]:
            raise ValueError('Corpus lacks independent single-band coverage')
    report['single_band_masks']={str(k):sorted(v) for k,v in single_masks.items()}
    oracle=None if a.replay else Oracle(a.references,a.binary)
    # Same retained scalar answers for replay; cases regenerated from the source above.
    old=expected_path.read_bytes() if a.replay else None
    if a.replay:
        original=json.loads((a.out/'validation.json').read_text())
        if sha(expected_path)!=original['expected_sha256']: raise ValueError('Expected evidence changed')
        if report['sources']!=original['sources']: raise ValueError('Source identity differs from accepted native run')
    expected=bytearray(); fixtures=bytearray(); pilot=128
    for i,(name,p,q) in enumerate(records):
        result=old[i*64:(i+1)*64] if a.replay else struct.pack('<I',0)+oracle.evaluate(p,q)
        expected.extend(result);fixtures.extend(p);fixtures.extend(q)
        if i+1==pilot:
            projected=(len(records)+len(rejected))*(64+940)
            report['preflight']={'pilot_cases':pilot,'answer_bytes':len(expected),'fixture_bytes':len(fixtures),
                                 'projected_bytes':projected,'workers':1,'repetitions':1}
            if projected>25_000_000:raise ValueError('Redesign retained fixture representation before scaling')
    for name,p,q,status in rejected:
        expected.extend(struct.pack('<I',status)+b'\xa5'*60); fixtures.extend(p);fixtures.extend(q)
    if a.replay and expected!=old: raise ValueError('Replay oracle length or rejection evidence differs')
    if not a.replay: budget.write(expected_path,lambda f:f.write(expected),kind='diagnostic')
    budget.write(fixture_path,lambda f:f.write(fixtures),kind='diagnostic')
    report['original_cases']=len(records); report['rejection_cases']=len(rejected)
    report['input_sha256']=hashlib.sha256(fixtures).hexdigest();report['expected_sha256']=sha(expected_path)
    def run(name,cmd,env=None):
        # Each known command has bounded normal output; retain only compact failures.
        result=subprocess.run(cmd,capture_output=True,text=True,env=env,timeout=180)
        row={'command':cmd,'returncode':result.returncode}
        try:row['result']=json.loads(result.stdout)
        except ValueError:row['output']=result.stdout[-4000:]
        if result.stderr:row['stderr']=result.stderr[-4000:]
        report['checks'][name]=row
        if result.returncode:report['failures'].append(name)
        return result.returncode==0
    wasm=a.out/'signature.wasm';native=a.out/'native-check'
    # Output binaries are small (<1 MB preflight ceiling each); no copied runtime.
    cmd=[str(a.clang),'--target=wasm32','-mcpu=mvp','-mmutable-globals','-msign-ext','-mbulk-memory',
         '-nostdlib','-ffreestanding','-fno-exceptions','-fno-rtti',*flags,
         str(source/'signature.cpp'),'-Wl,--no-entry','-Wl,--export=wt_signature_properties',
         '-Wl,--export=wt_signature_query','-Wl,--export=wt_signature_record',
         '-Wl,--export=wt_signature_evaluate','-o',str(wasm)]
    if run('wasm_compile',cmd):
        if wasm.stat().st_size>1_000_000:raise ValueError('Unexpected WASM size')
        env=os.environ.copy()
        env['PLAYWRIGHT_BROWSERS_PATH']=str(a.playwright.parent.parent/'browsers')
        run('wasm_node_browser',['node',str(source/'tools/wasm_check.cjs'),str(wasm),str(fixture_path),str(expected_path),str(a.playwright)],env)
    cmd=['wsl.exe','--','g++',*flags,str(wsl(source/'signature.cpp')),str(wsl(source/'tools/native_check.cpp')),'-o',wsl(native)]
    if run('native_compile',cmd):run('native_cpp',['wsl.exe','--',wsl(native),wsl(fixture_path),wsl(expected_path)])
    for p in (wasm,native):
        if p.exists():report.setdefault('binaries',{})[p.name]={'bytes':p.stat().st_size,'sha256':sha(p)}
    report['status']='pass' if not report['failures'] else 'fail'
    report['required_evidence_omissions']=[]
    budget.json(a.out/('replay.json' if a.replay else 'validation.json'),report)
    # Retain fixtures on failure for debugging; delete only this owned exact file on success.
    if not report['failures'] and fixture_path.resolve().parent==a.out:fixture_path.unlink()
    print(json.dumps(report))
    return max(bool(report['failures']),budget.finish())
if __name__=='__main__':raise SystemExit(main())
