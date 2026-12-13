"""Offline speed profile of regular trials. Use measured controller estimates, never simulator poses."""
import csv,statistics as st, sys, json, math
from pathlib import Path
from collections import defaultdict
from compare import RAW,forward,write
def profile(d):
 scoring=json.loads(next(d.glob('race_result*.json')).read_text())
 t0=scoring['timing_started_epoch']
 duration=sum(l['time'] for l in scoring['laps'])
 t1=t0+duration
 prev=None; v=[];u=[];weight=[];counts=defaultdict(float)
 with (d/'drive/control.csv').open()as f:
  reader=csv.reader(f);keys=next(reader)
  isec,ivel,iref=map(keys.index,('stamp','speed','target_speed'))
  for row in reader:
   t=float(row[isec])
   if t<t0:continue
   if prev:
    dt=max(0.,min(t1,t)-prev)
    speed=v[-1];target=u[-1]
    weight.append(dt)
    if speed<3.:counts['below_3']+=dt
    if speed>=6.5:counts['at_least_6_5']+=dt
    if speed>=7.5:counts['at_least_7_5']+=dt
    if target<=speed-.3:counts['braking']+=dt
    if target>=speed+.3:counts['accelerating']+=dt
    if target>=8.:counts['demand_ge_8']+=dt
   if t>=t1:break
   prev=t;v.append(float(row[ivel]));u.append(float(row[iref]))
 assert abs(sum(weight)-duration)<.30 and max(u)<8.1001 and min(u)>=0,(d,sum(weight)-duration,min(u),max(u))
 return (v[:len(weight)],u[:len(weight)],weight,counts)
def main(data,n):
 groups=[]
 for label,base in (('before',RAW),('pace',data)):
  rows=forward(base,'regular',n)
  for k in [1,3,5]:
   v=[];u=[];w=[];times=defaultdict(float)
   for (count,seed),r in rows.items():
    if count!=k:continue
    d=base/'regular'/(f's{n}-{count}-{seed}'+('-retry' if 'first_attempt'in r else ''))
    vs,us,wt,segments=profile(d)
    v.extend(vs);u.extend(us);w.extend(wt)
    for key,z in segments.items():times[key]+=z
   sec=sum(w)
   average=lambda vals:round(sum(a*b for a,b in zip(vals,w))/sec,6)
   row=dict(version=label,requested=k,stage=n,time_s=round(sec,4),
      mean_est_mps=average(v),peak_est_mps=max(v),mean_target_mps=average(u),peak_target_mps=max(u))
   for name in ('below_3','at_least_6_5','at_least_7_5','braking','accelerating','demand_ge_8'):
    row[name+'_pct_time']=round(100*times[name]/sec,4)
   groups.append(row)
   print(label,k,row['mean_est_mps'],row['peak_target_mps'],row['below_3_pct_time'],row['at_least_6_5_pct_time'])
 return groups
if __name__=='__main__':
 write(Path(sys.argv[3])/'velocity.csv',main(Path(sys.argv[1]),int(sys.argv[2])))
