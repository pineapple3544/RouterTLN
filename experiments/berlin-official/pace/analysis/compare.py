"""Read-only, paired analysis of the two unmodified panels for the local experiment."""
from pathlib import Path
import json,csv,hashlib,sys,statistics as st,subprocess as sp,ast
BASE=Path('experiments/berlin-official/lidar-only')
RAW=Path('../RouterTLN-Berlin/runs/lidar/gates-release-j')
MODES=('regular','official','continuous')
def read(f):return json.loads(f.read_text())
def write(f,rows):
 with f.open('w',newline='')as w:
  writer=csv.DictWriter(w,fieldnames=rows[0])
  writer.writeheader()
  writer.writerows(rows)
def forward(base,mode,n):
 d=read(base/mode/f'stage{n}.json');assert d['passed']
 return {(r['count'],r['seed']):r for r in d['rows']}
def validate_scripts(af,bf):
 # The published reference predates an annotation and three additional
 # telemetry fields. Pin the archived code and verify each difference.
 scripts=['experiments/berlin-official/noisy_scan.py','scripts/official_berlin_trial.py']
 known=['4c041a68a4d7dbe4b1c63e115effd1d9f9d122d1','01eec9b1e2606ba87045c4dcd309f665e4d05f46']
 for name,h in zip(scripts,known):
  fn='/workspace/'+name
  old=sp.check_output(['git','show',h+':'+name])
  new=Path(name).read_bytes()
  assert hashlib.sha256(old).hexdigest()==af[fn]
  assert hashlib.sha256(new).hexdigest()==bf[fn]
  audit=new.decode()
  if name.endswith('official_berlin_trial.py'):
   audit=audit.replace('"rviz2", "manual_relocalization"','"rviz2"')
   audit=audit.replace('lidar_noise=args.lidar_noise,noisy_scan_frames=', 'noisy_scan_frames=')
   audit=audit.replace('        snapshot["raw_scan_publishers"] = sorted(p.node_name for p in node.get_publishers_info_by_topic("/scan"))','')
  assert ast.dump(ast.parse(old))==ast.dump(ast.parse(audit)),name
 assert {k for k in set(af)|set(bf)if af.get(k)!=bf.get(k)}=={'/workspace/'+f for f in scripts}
def check_inputs(root,baseline=BASE):
 for mode in MODES:
  a,b=(read(root0/mode/'deployment.json') for root0 in (baseline,root))
  af,bf=a['files'],b['files']
  uid=af.pop('/build/el_controller');vid=bf.pop('/build/el_controller')
  if mode=='regular':
   if af!=bf:validate_scripts(af,bf)
   before=af.copy();after=bf.copy()
   tags=('misys:final_demo','geopilot:demo-076b4582')
   for tag in tags:
    result=sp.check_output(['docker','run','--rm','--network','none','--pull=never','--entrypoint','sha256sum',tag,*bf,'/build/el_controller'],text=True)
    installed={name:sha for sha,name in [line.split()for line in result.splitlines()]}
    assert installed.pop('/build/el_controller')==uid and installed==bf
  else:assert af==before and bf==after
  m1,m2=(read(root0/mode/'manifest.json')for root0 in (baseline,root))
  def validate(cfg,files,controller):
   assert cfg.pop('controller')==controller
   assert cfg['lidar_noise'] and not cfg['controller_model'] and cfg['max_speed_mps']==8.1
   assert cfg.pop('noise_script')==files['/workspace/experiments/berlin-official/noisy_scan.py']
   assert cfg.pop('invocation')==files['/workspace/scripts/official_berlin_trial.py']
  for m,files,h in [(m1,af,uid),(m2,bf,vid)]:
   for item in ([m] if mode=='regular'else m['inputs'].values()):validate(item,files,h)
  assert m1==m2,mode
 return uid,vid
def summarize(rows,prefix,k):
 laps=[t for r in rows for t in r['laps']]
 exact=[t for r in rows for t,c in zip(r['laps'],r['actual_counts']) if c==k]
 first=[r.get('first_attempt',r)for r in rows];all0=first+[r for r in rows if 'first_attempt' in r]
 assert all(r['completed'] and len(r['laps'])==len(r['actual_counts'])==10 and not r['collisions'] and not r['teleports'] for r in rows)
 count=lambda records:sum(bool(r['completed']) for r in records)
 result=dict(laps=len(laps),min_s=min(laps),mean_s=round(st.mean(laps),6),max_s=max(laps),
    exact_count_laps=len(exact),exact_count_mean_s=round(st.mean(exact),6) if exact else '',
    completed=count(rows),first_completed=count(first),first_laps=sum(len(r['laps'])for r in first),
    attempts=len(all0),attempts_pct=round(100*count(all0)/len(all0),4),
    crashes_all=sum(r['collisions']for r in all0),teleports_all=sum(r['teleports']for r in all0),
    compute_ms=round(sum(r['compute_sum_ms']for r in rows)/sum(r['cycles']for r in rows),6))
 return {prefix+'_'+a:b for a,b in result.items()}
def compare(root,stage):
 summary=[];pairs=[];failures=[]
 for n in (3,5,10):
  if n>stage: break
  for mode in MODES:
   old,new=forward(BASE,mode,n),forward(root,mode,n)
   assert old.keys()==new.keys()
   for k in (1,3,5):
    keys=[case for case in old if case[0]==k]
    assert len(keys)==n
    x=summarize([old[key]for key in keys],'before',k)
    y=summarize([new[key]for key in keys],'pace',k)
    delta=[];exact=[]
    for key in keys:
     a,b=old[key],new[key]
     assert a['settings_sha256']==b['settings_sha256']
     for ver,r in [('before',a),('pace',b)]:
      if 'first_attempt'in r:
       f=r['first_attempt']
       failures.append(dict(version=ver,stage=n,mode=mode,count=k,seed=r['seed'],first_laps=len(f['laps']),first_end=f['reason'],first_collisions=f['collisions'],retry_laps=len(r['laps']),retry_mean_s=round(st.mean(r['laps']),6)))
     delta.append(st.mean(a['laps'])-st.mean(b['laps']))
     for i,(ta,tb,ca,cb) in enumerate(zip(a['laps'],b['laps'],a['actual_counts'],b['actual_counts']),1):
      if ca==cb==k:exact.append(ta-tb)
      pairs.append(dict(stage=n,mode=mode,requested=k,seed=b['seed'],lap=i,before_s=ta,pace_s=tb,saved_s=round(ta-tb,6),before_count=ca,pace_count=cb,before_attempt=1+int('first_attempt'in a),pace_attempt=1+int('first_attempt'in b)))
    row=dict(stage=n,mode=mode,count=k,saved_s=round(st.mean(delta),6),matched_exact_laps=len(exact),matched_exact_saved_s=round(st.mean(exact),6)if exact else '',faster_seeds=sum(z>0 for z in delta),**x,**y)
    summary.append(row)
    print(f'{mode:10s} {n:2d}x{k} {x["before_mean_s"]:8.5f} -> {y["pace_mean_s"]:8.5f} save {row["saved_s"]:.4f}s ({y["pace_first_completed"]}/{n} first)')
 return summary,pairs,failures
if __name__=='__main__':
 root=Path(sys.argv[1])
 print('Controller IDs:',check_inputs(root))
 summary,pairs,failed=compare(root,int(sys.argv[2]))
 if len(sys.argv)>=4:
  out=Path(sys.argv[3]);out.mkdir(exist_ok=True)
  write(out/'comparison.csv',summary)
  write(out/'paired-laps.csv',pairs)
  if failed:write(out/'incomplete-attempts.csv',failed)
