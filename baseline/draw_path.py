#!/usr/bin/env python3
"""
Draw a baseline run's planned path, replan by replan, onto its overhead video.

  python3 baseline/draw_path.py <recording folder> <run folder> <output.mp4>
    recording folder  has demo.mp4 and demo_start.txt (from record_video.py)
    run folder        has paths.json, trace.csv and metrics.json (from spite_driver.py)

Magenta line = current plan, ring = goal. Needs ffmpeg and Pillow.
"""
import csv
import json
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw, ImageFont

PATH, BLOCKED, DARK = (225, 0, 200), (210, 0, 0), (30, 30, 30)


def camera(world_file):
    """(height, horizontal field of view) of the straight-down demo camera."""
    root = ET.parse(world_file).getroot()
    model = next(m for m in root.iter('model') if m.get('name') == 'demo_camera')
    x, y, z = (float(v) for v in model.findtext('pose').split()[:3])
    assert x == y == 0
    return z, float(next(model.iter('horizontal_fov')).text)


def main():
    rec, run, out = sys.argv[1:4]
    repo = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    with open(os.path.join(run, 'metrics.json')) as f:
        result = json.load(f)
    with open(os.path.join(run, 'paths.json')) as f:
        paths = json.load(f)
    with open(os.path.join(run, 'trace.csv')) as f:
        trace = [[float(v) for v in r] for r in list(csv.reader(f))[1:]]
    with open(os.path.join(rec, 'demo_start.txt')) as f:
        t0 = float(f.read())
    with open(os.path.join(repo, 'scenarios', f'{result["scenario"]}.yaml')) as f:
        import yaml
        goal = yaml.safe_load(f)['robot']['goal']
    src = os.path.join(rec, 'demo.mp4')
    w, h, fps = subprocess.check_output(
        ['ffprobe', '-v', 'error', '-select_streams', 'v', '-show_entries', 'stream=width,height,r_frame_rate',
         '-of', 'csv=p=0', src], text=True).strip().split(',')
    w, h, fps = int(w), int(h), float(fps.split('/')[0]) / float(fps.split('/')[1])
    height, fov = camera(os.path.join(repo, 'worlds', f'{result["scenario"]}.sdf'))
    scale = w / 2 / math.tan(fov / 2) / height   # pixels per metre on the floor
    px = lambda p: (w / 2 + scale * p[0], h / 2 - scale * p[1])
    font = ImageFont.load_default(size=20)

    dec = subprocess.Popen(['ffmpeg', '-v', 'error', '-i', src, '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-'],
                           stdout=subprocess.PIPE)
    enc = subprocess.Popen(['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{h}',
                            '-framerate', str(fps), '-i', '-', '-c:v', 'libx264', '-crf', '18',
                            '-pix_fmt', 'yuv420p', out], stdin=subprocess.PIPE)
    start, end, i, j, n = trace[0][0], trace[-1][0], 0, 0, 0
    while len(buf := dec.stdout.read(w * h * 3)) == w * h * 3:
        t = t0 + n / fps
        n += 1
        img = Image.frombytes('RGB', (w, h), buf)
        d = ImageDraw.Draw(img)
        gx, gy = px((goal['x'], goal['y']))
        d.ellipse((gx - 7, gy - 7, gx + 7, gy + 7), outline=PATH, width=2)
        label, color = 'waiting to start', DARK
        if t > end:
            label, color = ('reached goal', DARK) if result['success'] else ('collision', BLOCKED)
        elif t >= start:
            while i + 1 < len(paths) and paths[i + 1][0] <= t:
                i += 1
            while j + 1 < len(trace) and trace[j + 1][0] <= t:
                j += 1
            path = paths[i][1]
            if path:   # from where the robot is now, along what is left of the plan
                here = trace[j][1:3]
                ahead = path[1:]
                while len(ahead) > 1 and math.dist(here, ahead[1]) < math.dist(ahead[0], ahead[1]):
                    ahead.pop(0)
                d.line([px(here)] + [px(p) for p in ahead], fill=PATH, width=3, joint='curve')
                label = 'following plan'
            else:
                label, color = 'no free path: stopped', BLOCKED
        text = f't = {t:4.1f} s   {label}'
        d.rectangle((0, h - 34, d.textlength(text, font=font) + 20, h), fill=(255, 255, 255))
        d.text((10, h - 30), text, fill=color, font=font)
        enc.stdin.write(img.tobytes())
    enc.stdin.close()
    if dec.wait() or enc.wait():
        sys.exit('ffmpeg failed')
    print(f'wrote {out} ({n} frames)')


if __name__ == '__main__':
    main()
