"""Summarize measured extents and ROS inputs offline, after all nine groups pass."""
import argparse
import base64
import csv
import io
import json
import math
from pathlib import Path
import re
import statistics
import struct

import final_panel as p
import lidar_panel
import stability_report
import stress_panel as stress


# run_folder 함수는 KN_Yeon 담당 (Git 이력 기준)
def run_folder(root, mode, n, k, seed):
    if mode == 'regular':
        return root/mode/f's{n}-{k}-{seed}'
    return root/mode/str(k)/f'run-{k}-{seed}'


# data_rows 함수는 KN_Yeon 담당 (Git 이력 기준)
def data_rows(path):
    with path.open(encoding='utf-8') as f:
        yield from csv.DictReader(f)


# first_lap 함수는 KN_Yeon 담당 (Git 이력 기준)
def first_lap(drive, events, fresh):
    """Only scan-matched poses and measured obstacle tracks during lap one."""
    start, end = [e['t'] for e in events[:2]]
    poses = []
    for r in data_rows(drive/'control.csv'):
        t = float(r['stamp'])
        if t > end:
            break
        if t >= start:
            poses.append((float(r['x']), float(r['y'])))
    if not poses:
        raise ValueError('No first-lap estimates')
    groups = []
    for r in fresh:
        if not start <= float(r['stamp']) <= end:
            continue
        x, y, side, yaw = (float(r[a]) for a in ('x_m', 'y_m', 'side_m', 'yaw_rad'))
        pitch = float(r['beam_pitch_m'])
        nearest = min(groups, key=lambda g: math.dist(g[-1][:2], (x, y)), default=None)
        if nearest is None or math.dist(nearest[-1][:2], (x, y)) > .5*(nearest[-1][2]+side)+2*pitch:
            nearest = []
            groups.append(nearest)
        nearest.append((x, y, side, yaw))
    boxes = []
    for group in groups:
        x, y, side = [statistics.median(c) for c in list(zip(*group))[:3]]
        yaw = .25 * math.atan2(sum(math.sin(4*t[3]) for t in group),
                               sum(math.cos(4*t[3]) for t in group))
        boxes.append((x, y, side, yaw))
    return poses, boxes


# summary 함수는 KN_Yeon 담당 (Git 이력 기준)
def summary(root):
    first, records, graph, samples = {}, [], None, 0
    for n in stress.STAGES:
        for mode in lidar_panel.MODES:
            rows = stress.read(root/mode/f'stage{n}.json')['rows']
            for row in rows:
                k, seed = row['count'], row['seed']
                drive = p.selected_folder(run_folder(root, mode, n, k, seed), row)/'drive'
                for key, name in [('telemetry', 'observations.json'), ('boxes', 'control.csv.boxes.csv'),
                                  ('control', 'control.csv')]:
                    if p.digest(drive/name) != row[key+'_sha256']:
                        raise ValueError(f'Changed evidence in {drive}')
                obs = stress.read(drive/'observations.json')
                p.validate_lidar_graph(obs)
                for observed in obs['ros_graph']:
                    if graph is None:
                        graph = observed
                    if observed != graph:
                        raise ValueError('Unexpected difference between sampled graphs')
                    samples += 1
                fresh = [r for r in data_rows(drive/'control.csv.boxes.csv') if float(r['age_s']) == 0]
                sizes = sorted(float(r['side_m']) for r in fresh)
                if len(sizes) != row['fresh_fits'] or statistics.median(sizes) != row['median_side_m']:
                    raise ValueError(f'Measurement summary changed in {drive}')
                records.append(dict(mode=mode, stage=n, requested_obstacles=k, seed=seed,
                                    graph_samples=len(obs['ros_graph']), noisy_frames=row['noisy_frames'],
                                    fresh_fits=len(sizes), side_p05_m=sizes[math.ceil(.05*len(sizes))-1],
                                    side_median_m=row['median_side_m'],
                                    side_p95_m=sizes[math.ceil(.95*len(sizes))-1],
                                    median_fit_rms_m=row['median_fit_rms_m']))
                if n == 10 and (mode, k) not in first:
                    first[mode, k] = (seed, row['laps'][0], *first_lap(drive, obs['lap_events'], fresh))
    return first, records, dict(runs=len(records), samples=samples, graph=graph)


# chart 함수는 KN_Yeon 담당 (Git 이력 기준)
def chart(first):
    """Embed the public map raster. No simulator poses or layout files are used."""
    directory = p.ROOT/'maps/berlin'
    meta = (directory/'berlin.yaml').read_text()
    scale = float(re.search(r'resolution:\s*([\d.]+)', meta)[1])
    ox, oy, angle = [float(x) for x in re.findall(r'^\s*-\s+([-\d.]+)', meta, re.M)[:3]]
    image = (directory/'berlin.png').read_bytes()
    w, h = struct.unpack('>II', image[16:24])
    if angle != 0 or w != h:
        raise ValueError('Expected the north-up square Berlin map')
    # project 함수는 KN_Yeon 담당 (Git 이력 기준)
    def project(x, y):
        return (x-ox)/scale, h-(y-oy)/scale
    raster = base64.b64encode(image).decode('ascii')
    lines = ['<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" '
             'width="1440" height="1450" viewBox="0 0 1440 1450" role="img" aria-labelledby="title desc">',
             '<title id="title">Berlin LiDAR estimates</title>',
             '<desc id="desc">First lap of the first run of each final group. Blue shows the '
             'scan-matched trajectory and orange shows measured boxes.</desc>',
             '<defs><clipPath id="tile"><rect width="440" height="364" rx="12"/></clipPath>',
             f'<image id="berlin" width="{w}" height="{h}" xlink:href="data:image/png;base64,{raster}"/></defs>',
             '<rect width="1440" height="1450" fill="#0b1520"/>',
             '<g font-family="DejaVu Sans, sans-serif" fill="#f6fafb">',
             '<text x="40" y="58" font-size="36" font-weight="bold">Berlin   /   LiDAR estimates</text>',
             '<text x="40" y="96" font-size="20" fill="#bed0de">Final stage   ·   First run of each group   ·   Lap 1</text>',
             '<path d="M870 65h42" stroke="#0084b8" stroke-width="5"/>',
             '<text x="927" y="72" font-size="20">Estimated path</text>',
             '<rect x="1135" y="54" width="20" height="20" fill="#ff8b33"/>',
             '<text x="1172" y="72" font-size="20">LiDAR box tracks</text>']
    names = ('Regular', 'Hard first lap', 'Hard every lap')
    for i, mode in enumerate(lidar_panel.MODES):
        y = 149 + 438*i
        lines.append(f'<text x="40" y="{y}" font-size="24" font-weight="bold" fill="#72e4cf">{names[i]}</text>')
        for j, k in enumerate(stress.COUNTS):
            seed, lap, poses, boxes = first[mode, k]
            col = 40 + 460*j
            lines += [f'<g transform="translate({col},{y+16})" clip-path="url(#tile)">',
                      '<rect width="440" height="364" rx="12" fill="#000"/>',
                      '<g transform="translate(437,-53) scale(.72) rotate(90)">',
                      '<use xlink:href="#berlin"/>']
            coords = ' '.join('%.2f,%.2f' % project(*q) for q in poses[::3])
            lines.append(f'<polyline fill="none" stroke="#0084b8" stroke-width="4.4" points="{coords}"/>')
            for x, ybox, side, yaw in boxes:
                px, py = project(x, ybox)
                m = side/scale
                lines.append(f'<g transform="translate({px:.2f},{py:.2f}) rotate({-math.degrees(yaw):.2f})">'
                             f'<rect x="{-m/2:.2f}" y="{-m/2:.2f}" width="{m:.2f}" height="{m:.2f}" '
                             'fill="#ff8b33" stroke="#9c3e07" stroke-width="1.6"/></g>')
            lines += ['</g>', '<path d="M0 309h440v45q0 10-10 10H10q-10 0-10-10z" fill="#182737"/>',
                      f'<text x="16" y="343" font-size="19" font-weight="bold">{k} obs</text>',
                      f'<text x="109" y="343" font-size="17" fill="#b6cbdc">Seed {seed}</text>',
                      f'<text x="423" y="343" font-size="20" text-anchor="end">{lap:.3f} s</text>', '</g>']
    lines.extend(['</g>', '</svg>'])
    return '\n'.join(lines)+'\n'


# render 함수는 KN_Yeon 담당 (Git 이력 기준)
def render(root, output, verify):
    stability_report.export(root, True)
    first, records, graph = summary(root)
    table = io.StringIO()
    writer = csv.DictWriter(table, fieldnames=records[0].keys(), lineterminator='\n')
    writer.writeheader()
    writer.writerows(records)
    for name, text in [('measurements.csv', table.getvalue()), ('first-laps.svg', chart(first)),
                       ('ros-graph.json', json.dumps(graph, indent=2, sort_keys=True)+'\n')]:
        path = output/name
        if verify:
            if path.read_text() != text:
                raise ValueError(f'Changed report {name}')
        else:
            with path.open('x', encoding='utf-8', newline='') as stream:
                stream.write(text)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--verify', action='store_true')
    args = parser.parse_args()
    render(args.root, args.output, args.verify)
