"""Produce current radar property images from original loaders, for root end batch."""
import argparse,gzip,hashlib,json,struct,sys
from pathlib import Path
from common import ROOT,references,sha,BUILD,BINARY_SHA256
from radar_properties_oracle import RadarPropertiesOracle
def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('references',type=Path);ap.add_argument('binary',type=Path);ap.add_argument('--pilot',action='store_true');args=ap.parse_args();ref=args.references;binary=args.binary;out=ROOT/'outputs/seeker-cm';_,Budget=references(ref)
 plan=json.loads((out/'connected-mechanisms-plan.json').read_text());ledger=json.loads((out/'.benchmark-output.json').read_text())
 if ledger['total_limit']!=plan['ceiling_bytes']:raise ValueError('Wait for the retained budget after Ghidra')
 budget=Budget(out,'current-radar-properties',limits={'summary':1000000,'diagnostic':25000000,'total':plan['ceiling_bytes']},reason=plan['purpose'])
 assets=json.loads((out/'installed-assets.json').read_text());optical=json.loads((out/'optical-properties.json').read_text())
 gp=assets['assets']['config/gameplay.blk'];raw=gzip.decompress((out/gp['path']).read_bytes())
 if hashlib.sha256(raw).hexdigest()!=gp['sha256']:raise ValueError('Gameplay identity')
 gameplay=json.loads(raw);sensors=gameplay['sensorsConstants'];radar=gameplay['radarCommon'];bands=[]
 for j in range(5):
  key='radarFrequencyBandCrossSection'+str(j);fallback='radarFrequencyBandsProperties'+str(j);row=sensors.get(key,sensors.get(fallback,{}));override=radar.get('frequencyBandsProperties'+str(j))
  if override is not None:raise ValueError('Current override branch must be executed before normalizing band globals')
  mask=0
  for k in range(18):
   value=row.get('band'+str(k),False)
   if not isinstance(value,bool):raise ValueError('Band declaration is not a decoded Boolean')
   if value:mask|=1<<k
  bands.append({'mask':mask,'cross_section':row.get('crossSectionMult',1.),'source_key':key if key in sensors else fallback})
 globals_={'bands':bands,'multipath_distance':radar['mainLobeMultipathDistance'],'multipath_multiplier':radar['mainLobeMultipathMultiplier'],'reset_time':optical['globals']['reset_time'],'target_search_beam_width_mult':gameplay.get('radarSeeker',{}).get('targetSearchBeamWidthMult',1000.)}
 oracle=RadarPropertiesOracle(ref,binary);rows=[];packets=bytearray();failures=[];found=0;keys=set();different=0
 try:
  for name,info in sorted(assets['assets'].items()):
   if not name.startswith('gamedata/weapons/rocketguns/'):continue
   if args.pilot and ('aim120' not in name.lower().replace('_','') or found):continue
   raw=gzip.decompress((out/info['path']).read_bytes())
   if hashlib.sha256(raw).hexdigest()!=info['sha256']:raise ValueError('Radar asset identity')
   config=json.loads(raw).get('rocket',{}).get('guidance',{}).get('radarSeeker')
   if not config:continue
   found+=1;row={'asset':name,'source_sha256':info['sha256'],'offset':len(packets)}
   try:
    data=[oracle.load_radar(config,globals_,dispatch) for dispatch in (0,1)];keys.update(oracle.reads)
    count=struct.unpack_from('<I',data[0],16)[0]
    if not 1<=count<=2:raise ValueError('Invalid native radar mode count')
    search_cosines=[];query_cosines=[];f32=lambda value:struct.unpack('<f',struct.pack('<f',value))[0]
    for dispatch,image in enumerate(data):
     values=[];queries=[]
     for channel in range(count):
      a=struct.unpack_from('<f',image,channel*0x1c0+0x78)[0];b=struct.unpack_from('<f',image,channel*0x1c0+0x90)[0]
      cosine=oracle.math.scalar('cos',a if a>b else b,dispatch);limit=struct.unpack_from('<f',image,0x398)[0];values.append(cosine if cosine>limit else limit)
      query_angle=min(f32((a if a>b else b)*f32(globals_['target_search_beam_width_mult'])),3.1415927410125732);queries.append(oracle.math.scalar('cos',query_angle,dispatch))
     search_cosines.append(values)
     query_cosines.append(queries)
    row['search_cosine_by_dispatch']=search_cosines
    row['query_cosine_by_dispatch']=query_cosines
    row.update(mode_count=count,family=struct.unpack_from('<I',data[0])[0],semi_active=data[0][4],dispatch_equal=data[0]==data[1],status='original_loader_output');different+=data[0]!=data[1]
    packets.extend(data[0]);packets.extend(data[1]);rows.append(row)
   except Exception as exc:
    from unicorn import x86_const as x
    failures.append({'asset':name,'cause':str(exc)[:700],'rip':hex(oracle.m.reg_read(x.UC_X86_REG_RIP))})
 finally:oracle.math.close()
 prefix='radar-properties-pilot' if args.pilot else 'radar-properties'
 if not budget.write(out/(prefix+'.bin'),lambda f:f.write(packets),kind='diagnostic'):raise ValueError('Radar property images not retained')
 report={'status':'complete' if found>0 and found==len(rows) and not failures else 'incomplete','binary_build':BUILD,'binary_sha256':BINARY_SHA256,'resource_version':assets['resource_version'],'record_bytes':0x408,'row_bytes':0x810,'dispatch_order':['SSE','AVX/FMA'],'found':found,'loaded':len(rows),'dispatch_different_profiles':different,'profiles':rows,'failures':failures,'lookup_keys':sorted(keys),'globals':globals_,
  'global_provenance':{'band_masks':'140e9899b..140e98e61; sensorsConstants legacy band-class loader before optional radarCommon overrides','band_cross_sections':'140e98e6b onward; receiver consumer14413a65c','multipath':'144138bdd..144138c1b; explicit current radarCommon values','reset_time':optical['global_provenance']['reset_time'],'search_cosine_by_dispatch':'144159446..14415945c; original146c70360(max(loaded+78,loaded+90)), max with loaded+398','query_cosine_by_dispatch':'144155d63..144155d7f; multiply native beam maximum by global147b29834 and clamp at1472ab078, then original146c70360','target_search_beam_width_mult':'140e9c034..140e9c1a3; gameplay/radarSeeker/targetSearchBeamWidthMult, default float1000 at140e9c18a'},
  'original_code_sha256':oracle.hashes,'scalar_math_sha256':oracle.math.scalar_hashes,'scalar_math_calls':oracle.math.scalar_calls,'fp_status_calls':oracle.fp_status_calls,'packet_sha256':hashlib.sha256(packets).hexdigest(),'gameplay_sha256':gp['sha256'],
  'scope':'Original current property loader and scalar math with explicit decoded DataBlock/name/format/allocation services; raw BLK parser and named radar registry are outside this packet generator. Fresh destination, current five band classes and authored multipath globals. No complete engagement claim.',
  'sources':{str(p.relative_to(ROOT)):sha(p) for p in (Path(__file__),Path(__file__).with_name('radar_properties_oracle.py'))}}
 report['pilot']=args.pilot
 report['repeated_vector_lookup']='1430a85b0..85c3 chooses first parameter with matching name;1430a85fb checks Point4 tag6 and falls back on wrong type.'
 report['harness_failure_history']=[{'stage':'pilot selection','cause':'Initial filter searched aim120 while installed names use aim_120; zero rows were incorrectly labelled complete. No original loader cases ran.','resolution':'Normalize underscores for selection and require found>0 for complete.'},{'stage':'original-loader pilot','cause':'UC_ERR_READ_UNMAPPED at146c184c0; indexed image-base table was absent from RIP-only dependency mapper.','resolution':'Map original146c7d408..146c7d438 bytes for146c184c0/cd.'}]
 report['harness_failure_history'].append({'stage':'full collection','cause':'Seven AIM-54 assets have repeated multipathEffect Point4 parameters; inherited scalar dictionary getter mistook the list of vectors for one vector.172/179 loaded before correction.','resolution':'Use first matching decoded parameter per1430a85b0..85c3, correct tag/type fallback per1430a85fb.'})
 budget.json(out/(prefix+'.json'),report);print(json.dumps({'status':report['status'],'loaded':len(rows),'found':found,'packet_bytes':len(packets),'failures':failures}));return max(budget.finish(),report['status']!='complete')
if __name__=='__main__':raise SystemExit(main())
