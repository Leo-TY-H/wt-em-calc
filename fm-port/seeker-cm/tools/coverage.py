"""Enumerate every supplied live aircraft/profile, without asserting missing support.

The input live checkout is read-only and may contain uncommitted work. The unit
list and profile index define this table's scope, not a guessed list of game units.
"""
import argparse
import csv
import io
import json
from pathlib import Path
import re
from common import references,sha,BUILD

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--live',type=Path,required=True);ap.add_argument('--references',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    _,Budget=references(a.references);b=Budget(a.out,'coverage')
    units_path=a.live/'app/live/fm/units.json'
    index_path=a.live/'scripts/missile_model/launch-profiles/index.json'
    units=json.loads(units_path.read_text())['units'];index=json.loads(index_path.read_text())
    rows=[];inputs={str(p.resolve()):sha(p) for p in (units_path,index_path)}
    version_path=a.live/'references/data-version.json'
    version=json.loads(version_path.read_text())
    inputs[str(version_path.resolve())]=sha(version_path)
    def present(p):
        if not p.exists() and p.is_relative_to(a.live/'references'):
            fallback=a.references/'references'/p.relative_to(a.live/'references')
            if fallback.exists():p=fallback
        if p.exists():inputs[str(p.resolve())]=sha(p);return str(p.resolve())
        return 'MISSING'
    for u in units:
        unit=u['id'];fm=a.live/'references/jet-catalog/fm'/f'{unit}.blkx'
        vehicle=a.live/'references/prop-vehicles'/f'{unit}.blkx'
        if vehicle.exists():
            fm_file=json.loads(vehicle.read_text()).get('fmFile')
            if fm_file:
                fm=a.live/'references/jet-catalog/fm'/(Path(fm_file).stem+'.blkx')
        rows.append(dict(kind='aircraft',id=unit,name=u['name'],family='',
            signature='open',seeker='open',countermeasures='open',warnings='open',
            evidence='UNVERIFIED for current binary/live scene',source=present(vehicle),
            fm_source=present(fm),blockers='A1;A2;C1;C2;C3;L2;I1'))
    for p in index['profiles']:
        profile=a.live/'scripts/missile_model/launch-profiles'/p['path']
        asset=a.live/'references/missile-sources'/p['asset']
        rows.append(dict(kind='missile_profile',id=p['asset'].removesuffix('.blkx'),name='',family=p['family'],
            signature='open',seeker='open',countermeasures='open',warnings='open',
            evidence='Geometric seeker exists; current signature/decoy interaction UNVERIFIED',source=present(asset),
            fm_source=present(profile),blockers='S1;S2;C2;C3;L1;L2;I1;V1'))
    if len({r['id'] for r in rows if r['kind']=='aircraft'})!=len(units):raise ValueError('Duplicate aircraft')
    if len({r['id'] for r in rows if r['kind']=='missile_profile'})!=len(index['profiles']):raise ValueError('Duplicate profile')
    buf=io.StringIO(newline='');writer=csv.DictWriter(buf,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    b.write(a.out/'coverage.csv',lambda s:s.write(buf.getvalue().encode()),kind='summary')
    summary={'binary_build':BUILD,'aircraft_count':len(units),'profile_count':len(index['profiles']),
        'scope':'Every row in live units.json and launch profile index; NOT every newest-datamine missile',
        'asset_resolution':'Read live references first, then shared reference repository; hashes record actual paths. No current-build equivalence implied.',
        'data_version':{k:version[k] for k in ('version','commit')},'profile_binary_sha256':index['binary_sha256'],
        'status_meanings':{'open':'missing or unverified for this current live integration',
            'modelled':'implementation exists at stated boundary','verified':'matching-build numerical/domain evidence; never whole-game by implication'},
        'component_separate_from_fleet':{'signature.cpp':'modelled; acceptance in validation.json; no aircraft or seeker row promoted'},
        'input_sha256':inputs,'missing_files':sum(r[k]=='MISSING' for r in rows for k in ('source','fm_source'))}
    b.json(a.out/'coverage.json',summary)
    print(json.dumps({k:v for k,v in summary.items() if k!='input_sha256'}))
    return b.finish()
if __name__=='__main__':raise SystemExit(main())
