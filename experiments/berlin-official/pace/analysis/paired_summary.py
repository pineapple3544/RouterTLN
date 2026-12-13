"""Paired run-level diagnostics. All ten laps per selected session stay together."""
import csv,math,statistics as st,sys,json
from pathlib import Path
from compare import BASE,forward,write,MODES
def summary(root,highest):
 items=[];tables=[]
 limits={int(row['requested_obstacles']):float(row['mean_lap_s'])-1 for row in csv.DictReader((BASE/'final-summary.csv').open())if row['mode']=='regular'}
 for n in (3,5,10):
  if n>highest:break
  for mode in MODES:
   old,new=forward(BASE,mode,n),forward(root,mode,n)
   assert set(old)==set(new)
   for k in (1,3,5):
    group=[];exact=[];first=[]
    for count,seed in old:
     if k!=count:continue
     a,b=old[count,seed],new[count,seed]
     assert all(len(r['laps'])==10 and r['highest_lap_count']==10 and r['completed'] and r['noisy_frames']>0 for r in (a,b))
     assert all(not r['runtime']['cpuset'] and r['runtime']['cpu_quota']==0 and r['runtime']['nano_cpus']==0 and r['runtime']['network']=='none' for r in (a,b))
     obs=[x-y for x,y,i,j in zip(a['laps'],b['laps'],a['actual_counts'],b['actual_counts']) if k==i==j]
     exact.extend(obs)
     rec={'stage':n,'mode':mode,'requested':k,'seed':seed}
     for name,r in [('before',a),('pace',b)]:
      rec.update({name+'_first_laps':len(r.get('first_attempt',r)['laps']),name+'_attempt':int('first_attempt'in r)+1,
                  name+'_best_s':min(r['laps']),name+'_avg_s':round(st.mean(r['laps']),6),name+'_worst_s':max(r['laps']),
                  name+'_mean_compute_ms':round(r['compute_ms'],6),name+'_session':r['session']})
     delta=st.mean(a['laps'])-st.mean(b['laps'])
     rec.update(avg_saved_s=round(delta,6),best_saved_s=round(min(a['laps'])-min(b['laps']),6),exact_pairs=len(obs),exact_saved_s=round(st.mean(obs),6) if obs else '')
     if all('first_attempt' not in r for r in (a,b)):first.append(delta)
     items.append(rec);group.append(rec)
    assert len(group)==n
    cap=limits[k] if mode=='regular' else 12.5
    pace=st.mean(r['pace_avg_s']for r in group)
    d=[r['avg_saved_s']for r in group]
    best=[r['best_saved_s']for r in group]
    tab=dict(stage=n,mode=mode,requested=k,pace_mean_s=round(pace,6),
     limit_s=round(cap,6),headroom_s=round(cap-pace,6),mean_saved_s=round(st.mean(d),6),
     median_saved_s=round(st.median(d),6),least_saved_s=round(min(d),6),greatest_saved_s=round(max(d),6),
     faster_seeds=sum(x>0 for x in d),seeds_saving_ge_1s=sum(x>=1 for x in d),
     paired_first_runs=len(first),paired_first_avg_saved_s=round(st.mean(first),6)if first else '',
     exact_obstacle_pairs=len(exact),exact_avg_saved_s=round(st.mean(exact),6)if exact else '',
     before_mean_of_best_s=round(st.mean(r['before_best_s'] for r in group),6),
     pace_mean_of_best_s=round(st.mean(r['pace_best_s'] for r in group),6),mean_of_best_saved_s=round(st.mean(best),6),
     faster_best_seeds=sum(x>0 for x in best))
    tables.append(tab)
    if n==highest:print(mode,k,tab['pace_mean_s'],tab['mean_saved_s'],tab['faster_seeds'],tab['exact_avg_saved_s'],tab['paired_first_avg_saved_s'])
 return items,tables
if __name__=='__main__':
 out=Path(sys.argv[3])
 items,tables=summary(Path(sys.argv[1]),int(sys.argv[2]))
 write(out/'paired-runs.csv',items)
 write(out/'seed-summary.csv',tables)
