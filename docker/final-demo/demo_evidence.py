"""Build the home README from official session records, never simulated scores."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'experiments/berlin-official'))
import final_panel as panel


# read 함수는 KN_Yeon 담당 (Git 이력 기준)
def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


# video_score 함수는 KN_Yeon 담당 (Git 이력 기준)
def video_score(race):
    if (race['map'] != 'berlin' or race['time_limit_s'] != 180
            or race['session_max_laps'] != 10):
        raise ValueError('Expected a final Berlin race_manager result')
    _, selected = panel.session_score(race)
    if not selected or not selected['lap_count']:
        raise ValueError('No timed session')
    return race['seed'], selected['lap_count'], selected['best_lap']


# evidence 함수는 KN_Yeon 담당 (Git 이력 기준)
def evidence(regular, media, binary):
    """Optional video takes must include the matching unedited race logs."""
    scores = {}
    if media and (media/'final_demo.mp4').is_file():
        if (media/'final_demo.mp4').stat().st_size < 1024:
            raise ValueError('Empty demonstration video')
        for count in (1, 3, 5):
            folder = media/f'obs{count}'
            result, = folder.glob('race_result*.json')
            score = video_score(read(result))
            artifacts = read(folder/'drive/artifacts.json')
            if (artifacts['files']['/build/el_controller'] != binary
                    or artifacts['seed'] != score[0] or artifacts['obstacle_count'] != count):
                raise ValueError(f'Mismatched demo evidence in {folder}')
            observed = read(folder/'drive/observations.json')
            if observed.get('noisy_scan_frames', 0) <= 0:
                raise ValueError(f'Missing noisy LiDAR evidence in {folder}')
            panel.validate_lidar_graph(observed, require_display=True)
            scores[count] = score
        source = 'final_demo.mp4에 수록된 자체 노이즈 벤치마크의 공식 채점 기록이다. 제출 주행에서는 자체 노이즈를 추가하지 않는다.'
    else:
        source = '영상 미첨부. 아래 값은 이 실행 파일의 일반 노이즈 2차 확장 주행에서 얻은 참고 기록이다.'
        manifest = regular/'manifest.json'
        if manifest.exists() and read(manifest)['controller'] == binary:
            results = read(regular/'stage10.json')
            if not results['passed'] or panel.as_json(panel.stage_report(results['rows'], 10)) != results:
                raise ValueError('Invalid regular panel')
            for k, group in results['by_count'].items():
                scores[int(k)] = group['best_seed'], group['highest_lap_count'], group['best_lap_s']
        else:
            source = '영상 미첨부. 현재 실행 파일과 일치하는 2차 확장 기록이 없어 미측정으로 표시했다.'
    pdf = media/'final_presentation.pdf' if media else None
    if not pdf or not pdf.exists():
        source += ' 발표 PDF 미첨부.'
    else:
        with pdf.open('rb') as f:
            if f.read(5) != b'%PDF-':
                raise ValueError('Invalid presentation file')
    lines = [source, '', '한 세션의 연속 무충돌 랩 수를 우선하고 동률이면 해당 세션의 최단 랩으로 비교했다.', '',
             '| 항목 | 값 | 시드 |', '|---|---:|---:|']
    for count in (1, 3, 5):
        seed, laps, best = scores.get(count, ('—', '미측정', None))
        lap = f'{best:.3f} s' if best is not None else '미측정'
        lines.extend([f'| obs{count}_best_lap_time | {lap} | {seed} |',
                      f'| obs{count}_highest_lap_count | {laps} | {seed} |'])
    return '\n'.join(lines) + '\n'
