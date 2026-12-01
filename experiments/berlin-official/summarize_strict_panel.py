"""Compare the same preregistered seeds using official scores and external odometry."""
import argparse
import json
from pathlib import Path
from statistics import mean

from pristine_panel import root
from summarize_clock_repair import summarize

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('panel')
    args=parser.parse_args()
    here=Path(__file__).resolve().parent
    manifest=json.loads((here/'registration-holdout-seeds.json').read_text())
    old=json.loads((here/'registration-holdout-results.json').read_text())['runs']
    baseline={r['seed']:r for r in old}
    pairs=[]
    for case in manifest['cases']:
        seed,count=case['seed'],case['obstacles']
        folder=root/args.panel/f'r1-{seed}-{count}'
        if not (folder/'verdict.json').is_file():
            raise RuntimeError(f'Missing completed run for {seed}')
        row=summarize(folder)
        settings=json.loads((folder/'drive/settings.json').read_text())
        assert row['seed']==seed and baseline[seed]['obstacles']==count
        pairs.append({'obstacles':count,'max_speed':settings['max_speed'],'old':baseline[seed],'new':row})
    assert len(pairs)==len({p['new']['seed'] for p in pairs})==30
    assert len({(p['new']['binary'],p['max_speed']) for p in pairs})==1
    metrics={}
    for count in (1,3,5,'all'):
        group=[p for p in pairs if count=='all' or p['obstacles']==count]
        metrics[count]={}
        for phase in ('old','new'):
            runs=[p[phase] for p in group]
            passed=[r for r in runs if r['passed']]
            metrics[count][phase]={
                'passed':len(passed),'total':len(runs),
                'collisions':sum(r['collisions'] for r in runs),
                'full_180s':sum(r['outcome']=='duration' and r['elapsed_s']>=180 for r in runs),
                'at_least_10_laps':sum(r['laps']>=10 for r in runs),
                'slow_intervals_in_runs':sum(r['slow_s']>0 for r in runs),
                'stationary_intervals_in_runs':sum(r['stationary_s'] is not None and r['stationary_s']>0 for r in runs),
                'min_laps':min(r['laps'] for r in runs),
                'max_laps':max(r['laps'] for r in runs),
                'mean_best_lap_s_among_passes':mean(r['best_lap_s'] for r in passed) if passed else None}
        both=[p for p in group if p['old']['passed'] and p['new']['passed']]
        metrics[count]['paired']={
            'newly_passing':[p['new']['seed'] for p in group if p['new']['passed'] and not p['old']['passed']],
            'newly_failing':[p['new']['seed'] for p in group if p['old']['passed'] and not p['new']['passed']],
            'both_passed':len(both),
            'mean_best_lap_delta_s_on_both_passes':mean(
                p['new']['best_lap_s']-p['old']['best_lap_s'] for p in both) if both else None}
    report={'panel':args.panel,'metrics':metrics,'seed_pairs':pairs}
    data=json.dumps(report,indent=2)+'\n'
    (root/args.panel/'strict-panel-results.json').write_text(data)
    (here/'strict-panel-results.json').write_text(data)
    print(json.dumps(metrics,indent=2))

if __name__=='__main__':
    main()
