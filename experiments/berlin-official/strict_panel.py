import argparse
import hashlib
import json
import subprocess
from pathlib import Path
import pristine_panel as panel
from summarize_clock_repair import summarize

# main 함수는 KN_Yeon 담당 (Git 이력 기준)
def main():
    parser=argparse.ArgumentParser(description="Evaluate one fixed binary against the Berlin regression panel.")
    parser.add_argument('name')
    parser.add_argument('seeds',nargs='*',type=int)
    parser.add_argument('--stop-on-failure',action='store_true')
    parser.add_argument('--max-speed',type=float,help='tracker default 9.0 m/s, other profiles 3.5 m/s')
    parser.add_argument('--control-profile',choices=['v17','tracker','residual'],default='v17')
    parser.add_argument('--transition-smoothing',choices=['off','entry','exit','both'])
    parser.add_argument('--same-side-pairs',choices=['on','off'])
    parser.add_argument('--adaptive-compute', choices=['on','off'], default='off')
    a=parser.parse_args()
    if a.max_speed is None:
        a.max_speed=9.0 if a.control_profile=='tracker' else 3.5
    if a.control_profile=="tracker" and not 0 < a.max_speed <= 9:
        parser.error("tracker max-speed must be in (0, 9]")
    if a.same_side_pairs is not None and a.control_profile!='tracker':
        parser.error("same-side-pairs requires the tracker profile")
    pairs=(a.same_side_pairs or 'on') if a.control_profile=='tracker' else None
    smoothing=a.transition_smoothing or ('both' if a.control_profile=='tracker' else 'off')
    manifest=json.loads(Path(__file__).with_name('registration-holdout-seeds.json').read_text())
    panel.root=panel.root/a.name
    panel.root.mkdir(parents=True,exist_ok=True)
    binary=panel.root/'el_controller'
    current=subprocess.check_output(['docker','exec','router-v3-official-1126','sha256sum','/build/el_controller'],text=True).split()[0]
    if not binary.exists():
        subprocess.run(['docker','cp','router-v3-official-1126:/build/el_controller',str(binary)],check=True)
    assert hashlib.sha256(binary.read_bytes()).hexdigest()==current
    cases={c['seed']:c['obstacles'] for c in manifest['cases']}
    for seed in a.seeds or list(cases):
        count=cases[seed]
        folder=panel.root/f'r1-{seed}-{count}'
        if not folder.exists():
            panel.trial(1,seed,count,True,a.max_speed,a.control_profile,smoothing,pairs,a.adaptive_compute)
        row=summarize(folder)
        assert row['seed']==seed and row['binary']==current
        actual=json.loads((folder/'drive/settings.json').read_text())
        actual=actual.get('params',actual)
        assert actual['max_speed']==a.max_speed
        hybrid=actual.get('scenario_hybrid_control',False)
        with_residual=bool(actual.get('residual_checkpoint'))
        if (hybrid,with_residual)!=(a.control_profile!='v17',a.control_profile=='residual'):
            raise ValueError(f"{folder} already contains a different control profile")
        actual_smoothing=(actual.get('scenario_smooth_entry',False),actual.get('scenario_smooth_exit',False))
        if actual_smoothing!=(smoothing in ('entry','both'),smoothing in ('exit','both')):
            raise ValueError(f"{folder} already contains a different transition setting")
        if actual.get('scenario_same_side_pairs',False)!=(pairs=='on'):
            raise ValueError(f"{folder} already contains a different paired passage setting")
        if actual.get('scenario_adaptive_compute',False)!=(a.adaptive_compute=='on'):
            raise ValueError(f"{folder} already contains a different adaptive compute setting")
        row['adaptive_compute']=a.adaptive_compute=='on'
        row['same_side_pairs']=pairs=='on'
        row['transition_smoothing']=smoothing
        row['control_profile']=a.control_profile
        row['obstacles']=count
        row['max_speed']=a.max_speed
        (folder/'verdict.json').write_text(json.dumps(row,indent=2)+'\n')
        print(seed,count,row['passed'],row['laps'],row['outcome'],row['slow_s'],row['faults'],flush=True)
        if a.stop_on_failure and not row['passed']:
            break

if __name__=='__main__':
    main()
