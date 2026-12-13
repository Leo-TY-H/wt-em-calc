"""Bounded static audit. Never attaches to a game or modifies Ghidra/shared sources."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import sys
from common import BUILD, BINARY_SHA256, current_pe, references

KEYS = ('emissionProfile','isCloud','bandMaskToReject','dopplerSpeedWidthMult',
        'chaffCloudRcsMaxRadius','chaffCloudMaxRadius','chaffDispersionFromSpeed',
        'chaffDispersionFromAirViscosity','chaffDispersionSpeedFromAirViscosity',
        'thrustKgsToInfraRedBrightness','infraRedBrightness','radarCrossSection',
        'heatVisibility','afterburnerHeatVisibility','rangeBand','dopplerSpeed',
        'groundClutter','angleMax','fov','rateMax','lockTimeOut','trackRate',
        'uncageBeforeLaunch','lockAfterLaunch','inertialNavigation','datalink',
        'flare','chaff','RWR','MAW','countermeasure','flareCount','chaffCount',
        'engineInfraRedBrightnessAspectMultFront','engineInfraRedBrightnessAspectMultSide',
        'engineInfraRedBrightnessAspectMultRear','engineAfterburnerInfraRedBrightnessAspectMultFront',
        'engineAfterburnerInfraRedBrightnessAspectMultSide','engineAfterburnerInfraRedBrightnessAspectMultRear',
        'enginesInfraRedBrightnessMult','airframeInfraRedBrightnessMult','sunInfraRedBrightnessMult',
        'radarCrossSectionAspectMultFront','radarCrossSectionAspectMultSide','radarCrossSectionAspectMultRear',
        'airframeRadarCrossSectionSourcesMask','engineInfraRedBrightnessSourcesMask',
        'engineAfterburnerInfraRedBrightnessSourcesMask','airframeInfraRedBrightnessSourcesMask',
        'airframeInfraRedTemperatureRatioToBrightnessPwr','airframeInfraRedTemperatureMachBase',
        'minAngleToSun','lockAngleMax','timeOut','targetsResolution','beamWidth','dopplerSpeedMin',
        'dopplerSpeedMax','groundClutterMax','groundClutterMult','multipath','activeRadar',
        'warmUpTime','workTime','flareKey','chaffKey')
FOCUSED=(0x14387efe0,0x14387f550,0x143881b20,0x1438824a0)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--references',type=Path,required=True)
    ap.add_argument('--binary',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    a=ap.parse_args(); pe=current_pe(a.references,a.binary)
    _,Budget=references(a.references); budget=Budget(a.out,'current-static-audit')
    strings=list(pe.strings('^('+'|'.join(KEYS)+')$'))
    refs=pe.references([row['address'] for row in strings])
    result={'build':BUILD,'binary':str(a.binary.resolve()),'sha256':BINARY_SHA256,
            'method':'PE bytes, unwind function ranges, decoded RIP-relative xrefs (Capstone); Ghidra unavailable',
            'key_references':[], 'functions':[], 'unlocated_keys':[]}
    for key in KEYS:
        hits=[row for row in strings if row['text']==key]
        if not hits: result['unlocated_keys'].append(key)
        for hit in hits:
            result['key_references'].append({'key':key,'string_va':hex(hit['address']),
                'references':[{k:hex(v) if isinstance(v,int) else v for k,v in r.items()} for r in refs if r['target']==hit['address']]})
    for address in FOCUSED:
        start,end=pe.function(address)
        if start!=address: raise ValueError(f'Not a function entry: {address:x}, {start:x}')
        raw=pe.read(start,end-start)
        result['functions'].append({'start':hex(start),'end':hex(end),'sha256':hashlib.sha256(raw).hexdigest(),
                                    'bytes':len(raw),'assembly':f'static/{start:x}.asm'})
        budget.write(a.out/f'static/{start:x}.asm',lambda stream,s=start,e=end:stream.write(pe.disassembly(s,e).encode()),kind='diagnostic')
    result['constants']=[{'address':hex(v),'bytes':pe.read(v,4).hex(),'f32':struct.unpack('<f',pe.read(v,4))[0]}
                         for v in (0x1472a9270,0x147b27878,0x147b2787c)]
    budget.json(a.out/'static-audit.json',result)
    print(json.dumps({'functions':result['functions'],'keys_found':len(result['key_references']),
                      'unlocated_keys':result['unlocated_keys'],'budget':budget.status()}))
    return budget.finish()
if __name__=='__main__': raise SystemExit(main())
