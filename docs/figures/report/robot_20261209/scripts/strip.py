import json, subprocess, sys
from pathlib import Path
import imageio_ffmpeg
ff = imageio_ffmpeg.get_ffmpeg_exe()
data, rows_json, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
rows = json.loads(rows_json.read_text()); tr = json.loads((rows_json.parent / 'traces.json').read_text())
tmp = out.parent / 'strip_tmp'; tmp.mkdir(exist_ok=True)
lines = []
for c in ['pid', 'lqr', 'mpc']:
    rs = sorted([r for r in rows if r['controller'] == c and r['level'] == 'L2'], key=lambda r: r['time_s'])
    r = rs[len(rs) // 2]
    t0 = tr[f"{c}_L2_{r['run']}"]['t0']
    vid = next((data / f'{c}_record').glob(f"L2_{r['run']}_*.mp4"))
    e = subprocess.run([ff, '-i', str(vid)], capture_output=True, text=True).stderr
    hms = e.split('Duration: ')[1].split(',')[0].split(':')
    vdur = float(hms[0]) * 3600 + float(hms[1]) * 60 + float(hms[2])
    frames = []
    for k, f in enumerate([0.0, 0.25, 0.5, 0.75, 1.0]):
        t = min((t0 + f * r['time_s'] + (0.3 if f == 1.0 else 0.0)) * vdur / r['bag_s'], vdur - 0.15)
        fp = tmp / f'{c}_{k}.png'
        subprocess.run([ff, '-y', '-loglevel', 'error', '-ss', f'{t:.2f}', '-i', str(vid), '-frames:v', '1',
                        '-vf', 'crop=720:720:280:0,scale=360:360', str(fp)], check=True)
        frames.append(fp)
    row = tmp / f'{c}_row.png'
    subprocess.run([ff, '-y', '-loglevel', 'error'] + sum([['-i', str(p)] for p in frames], []) +
                   ['-filter_complex', f'hstack=inputs={len(frames)}', str(row)], check=True)
    lines.append(row); print(c, r['run'], vid.name)
subprocess.run([ff, '-y', '-loglevel', 'error'] + sum([['-i', str(p)] for p in lines], []) +
               ['-filter_complex', 'vstack=inputs=3', str(out)], check=True)
