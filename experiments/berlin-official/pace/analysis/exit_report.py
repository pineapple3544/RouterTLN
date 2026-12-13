"""Compare the car's measured speed as it crosses boxes tracked by LiDAR.
Only for analysis after a session. No simulator or map obstacle positions are read.
The crossing is relative to the estimated body axis, not a collision flag.
"""
import csv,json,math,statistics as st,sys,bisect,itertools
from pathlib import Path
from collections import defaultdict
from compare import RAW,forward,write
def passages(run):
 obs=defaultdict(list)
 with (run/'drive/control.csv.boxes.csv').open() as f:
  for r in csv.DictReader(f):
   obs[int(r['step'])].append(tuple(float(r[col]) for col in ('x_m','y_m','side_m','stamp')))
 score=json.loads(next(run.glob('race_result*.json')).read_text())
 start=score['timing_started_epoch'];times=list(itertools.accumulate(lap['time'] for lap in score['laps']));end=start+times[-1]
 events=[]
 tracks=[]
 with (run/'drive/control.csv').open() as f:
  for row in csv.DictReader(f):
   t=float(row['stamp'])
   if t<start:continue
   if t>end:break
   tracks=[a for a in tracks if t-a['stamp']<=.95]
   for bx,by,w,ts in obs[int(row['step'])]:
    hit=min(tracks,key=lambda a:math.hypot(a['x']-bx,a['y']-by),default=None)
    if hit is None or math.hypot(hit['x']-bx,hit['y']-by)>.26:
     hit={'seen':False,'samples':{}};tracks.append(hit)
    hit.update(x=bx,y=by,w=w,stamp=ts)
   x,y,h,v,cmd=[float(row[k])for k in ('x','y','yaw_rad','speed','target_speed')]
   co=math.cos(h);si=math.sin(h)
   for b in tracks:
    dx,dy=b['x']-x,b['y']-y
    behind=-dx*co-dy*si;across=abs(-dx*si+dy*co)
    if b.get('closed') or across>1.10:continue
    if -1.20<=behind<=-.25:b['seen']=True
    if not b['seen']:continue
    if 'stamp0' not in b and 0<=behind<=.18:
     b['stamp0']=t
     b['samples'].update(lap=1+bisect.bisect_left(times,t-start),x=b['x'],y=b['y'],stamp=t-start)
    if 'stamp0' not in b:continue
    for j,target in enumerate((0.,.50,.75,1.00)):
     if j not in b['samples'] and target<=behind<=target+.18:
      b['samples'][j]=(v,cmd,t-b['stamp0'],across)
    if all(index in b['samples'] for index in range(4)):
     events.append(b['samples']);b['closed']=True
 return events
def per_run(root,n,count,seed,row):
 name=f's{n}-{count}-{seed}'+('-retry' if 'first_attempt'in row else '')
 return passages(root/'regular'/name)
def aggregate(path,stage):
 rows=[];runs={}
 for name,root in [('before',RAW),('pace',path)]:
  data=forward(root,'regular',stage)
  for count in (1,3,5):
   samples=[]
   for (c,seed),record in data.items():
    if c==count:
     runs[name,count,seed]=per_run(root,stage,count,seed,record)
     samples.extend(runs[name,count,seed])
   for j,dist in enumerate((0.,.50,.75,1.0)):
    q=dict(version=name,count=count,behind_m=dist,observed_crossings=len(samples))
    for k,field in enumerate(('speed_mps','target_mps','elapsed_s','lateral_m')):
     q[field]=round(st.mean(s[j][k] for s in samples),5)
    if samples:
     q['speed_delta_since_abeam_mps']=round(st.mean(s[j][0]-s[0][0] for s in samples),5)
     q['target_above_estimate_pct']=round(100*st.mean(s[j][1]>s[j][0] for s in samples),3)
     q['below_3mps_pct']=round(100*st.mean(s[j][0]<3. for s in samples),3)
     q['accelerated_by_0_3mps_pct']=round(100*st.mean(s[j][0]-s[0][0]>=.30 for s in samples),3)
    rows.append(q)
 return rows,runs

def match(runs):
 matches=[]
 distance=lambda a,b:math.hypot(a['x']-b['x'],a['y']-b['y'])
 for name,k,seed in runs:
  if name!='before':continue
  before=runs[name,k,seed];after=runs['pace',k,seed]
  def unique_nearby(b,alt):
   return [a for a in alt if a['lap']==b['lap']and distance(a,b)<=.25]
  for a in before:
   c=unique_nearby(a,after)
   if len(c)!=1 or len(unique_nearby(c[0],before))!=1:continue
   b=c[0]
   row=dict(requested=k,seed=seed,lap=a['lap'],estimated_separation_m=round(distance(a,b),5),
           before_race_s=round(a['stamp'],5),pace_race_s=round(b['stamp'],5))
   for j,d in enumerate(('0','50','75','100')):
    for field,index in [('speed_mps',0),('target_mps',1),('elapsed_s',2)]:
     row['before_'+d+'cm_'+field]=round(a[j][index],6)
     row['pace_'+d+'cm_'+field]=round(b[j][index],6)
   matches.append(row)
 summary=[]
 for k in (1,3,5):
  group=[r for r in matches if r['requested']==k]
  if not group:continue
  for d in ('0','50','75','100'):
   record=dict(requested=k,behind_m=int(d)/100,matched_passages=len(group),seed_count=len(set(r['seed']for r in group)))
   for ver in ('before','pace'):
    for field in ('speed_mps','target_mps','elapsed_s'):
     record[ver+'_'+field]=round(st.mean(r[ver+'_'+d+'cm_'+field]for r in group),6)
    record[ver+'_speed_gain_mps']=round(st.mean(r[ver+'_'+d+'cm_speed_mps']-r[ver+'_0cm_speed_mps']for r in group),6)
    record[ver+'_target_above_estimate_pct']=round(100*st.mean(r[ver+'_'+d+'cm_target_mps']>r[ver+'_'+d+'cm_speed_mps']for r in group),4)
   summary.append(record)
 return matches,summary
if __name__=='__main__':
 if sys.argv[1]=='pilot':
  for arg in sys.argv[2:]:
   events=passages(Path(arg));print(arg,len(events),[[round(st.mean(s[j][k]for s in events),3)for k in (0,1,2)]for j in range(4)]if events else '-')
 else:
  rows,runs=aggregate(Path(sys.argv[1]),int(sys.argv[2]))
  crossings,pairs=match(runs)
  write(Path(sys.argv[3])/'paired-crossings.csv',crossings)
  write(Path(sys.argv[3])/'paired-exit-speeds.csv',pairs)
  write(Path(sys.argv[3])/'exit-speeds.csv',rows)
  for r in rows:
   if r['behind_m'] in (0.,.75):print(*r.values())
