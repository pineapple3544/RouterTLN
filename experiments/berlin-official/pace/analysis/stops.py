"""Post-run diagnostics for incomplete attempts using the public track and scan-matched telemetry."""
from pathlib import Path
import math,sys,statistics as st,csv,json,collections
from compare import read,write
def stop_rows(path):
 waypoints=read(Path('maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
 attempts=list(csv.DictReader((path/'attempts.csv').open()))
 rows=[]
 for attempt in attempts:
  if int(attempt['completed']):continue
  folder=Path('runs/pace')/attempt['path']
  meta=read(folder.with_suffix('.json'))
  obs=read(folder/'drive/observations.json')
  assert obs['pose_source']=='scan_matching' and obs['lidar_noise']
  with (folder/'drive/control.csv').open() as stream:
   data=list(csv.DictReader(stream))
  final=data[-1]
  end=float(final['stamp'])
  last=max((n for n,r in enumerate(data) if float(r['speed'])>.5),default=0)
  stretches=[]
  prev=next((i for i,r in enumerate(data)if float(r['speed'])>.5),0)
  for i in range(prev+1,len(data)):
   if float(data[i]['speed'])>.5 or i==len(data)-1:
    if i-prev>1:stretches.append((float(data[i]['stamp'])-float(data[prev]['stamp']),prev,i))
    prev=i
  duration,begin,finish=max(stretches,default=(0,last,last))
  stationary=data[begin+1:finish] or [data[last]]
  resumed=finish<len(data)-1
  stalled_reason=collections.Counter(e['reason'] for e in stationary).most_common(1)[0][0]
  progress=st.median(float(e['progress_m']) for e in stationary)
  slowed=float(data[last]['stamp'])
  tail=[r for r in data if float(r['stamp'])>=end-3]
  x,y,yaw=(st.median(float(r[k]) for r in tail)for k in ('x','y','yaw_rad'))
  wp=min(waypoints,key=lambda w:math.hypot(w['x_m']-x,w['y_m']-y))
  station=wp['s_m']
  heading=math.remainder(yaw-wp['psi_rad'],2*math.pi)
  cross=-(x-wp['x_m'])*math.sin(wp['psi_rad'])+(y-wp['y_m'])*math.cos(wp['psi_rad'])
  ident=('stage','mode','requested_count','seed')
  k=tuple(attempt[h]for h in ident)
  rerun=next((a for a in attempts if tuple(a[h] for h in ident)==k and a['attempt']=='2'),None)
  back=sorted((r for r in data if slowed-.5<=float(r['stamp'])<=slowed),key=lambda r:float(r['stamp']))
  # Revisit both passages shortly before the longest slow period. This coordinate
  # is derived after the run and is never made available to the controller.
  marker=round(progress-.4,1)
  def values(series):
   tick=next((r for r in series if float(r['progress_m'])>=marker),None)
   if tick is None or marker<0:return ('','')
   point=min(waypoints,key=lambda w:math.hypot(w['x_m']-float(tick['x']),w['y_m']-float(tick['y'])))
   error=math.remainder(float(tick['yaw_rad'])-point['psi_rad'],2*math.pi)
   return round(float(tick['speed']),4),round(error,4)
  first_v,first_error=values(data)
  retry_v=retry_error=''
  if rerun:
   with (Path('runs/pace')/rerun['path']/'drive/control.csv').open()as stream:
    retry_v,retry_error=values(csv.DictReader(stream))
  rows.append(dict(zip(ident,k))|dict(first_completed_laps=len(meta['laps']),first_end=meta['reason'],collisions=meta['collisions'],
   longest_speed_le_0_5_s=round(duration,3),resumed_after_slow_period=int(resumed),
   slow_period_progress_m=round(progress,3),slow_period_main_control_reason=stalled_reason,
   tail_speed_le_0_5_s=round(end-slowed,3)if last else '',final_median_speed_mps=round(st.median(float(r['speed'])for r in tail),4),
   final_control_reason=collections.Counter(r['reason']for r in tail).most_common(1)[0][0],
   preceding_0_5s_speed_peak_mps=round(max(float(r['speed'])for r in back),4),
   last_estimated_station_m=round(station,3),last_estimated_offset_m=round(cross,3),last_heading_error_rad=round(heading,4),
   comparison_progress_m=marker,first_speed_mps=first_v,retry_speed_mps=retry_v,
   first_heading_error_rad=first_error,retry_heading_error_rad=retry_error,
   retry_completed_laps=rerun['laps']if rerun else '',retry_mean_s=rerun['mean_s']if rerun else ''))
 return rows
if __name__=='__main__':
 out=Path(sys.argv[1]);rows=stop_rows(out)
 if rows:write(out/'stops.csv',rows)
 print(len(rows),'incomplete first attempts')
