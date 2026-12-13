from pathlib import Path
import sys,json,csv
from decimal import Decimal
base=Path('experiments/berlin-official/lidar-only')
path,n=Path(sys.argv[1]),sys.argv[2]
orig={s['requested_obstacles']:Decimal(s['mean_lap_s']) for s in csv.DictReader((base/'final-summary.csv').open()) if s['mode']=='regular'}
errors=[]
for mode in ('regular','official','continuous'):
 d=json.load(open(path/mode/f'stage{n}.json'),parse_float=Decimal)
 if not d['passed']: errors.append(mode)
 for k in ['1','3','5']:
  e=d['by_count'][k]
  limit=orig[k]-Decimal(1) if mode=='regular' else Decimal('12.5')
  ok=(Decimal(e['lap_s'])<=limit and Decimal(e['compute_ms'])<=15 and e['completed']*100>=99*int(n))
  print(f'Pace gate {n} {mode} obs{k}: {e["lap_s"]:.5f}/{limit:.5f}s, {e["compute_ms"]:.3f}ms, {e["completed"]}/{n}. {ok}')
  if not ok:errors.append((mode,k))
if errors:raise SystemExit('Stopped at pace gate: '+str(errors))
