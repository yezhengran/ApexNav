"""Render a FAV Tracer run from archived exposures, occupancy and planner messages.

This module has no ROS, motor or network dependency. Run it after navigation_session exits.
"""
import argparse
from bisect import bisect_right
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont


PROJECT = 'FAV'
WIDTH, HEIGHT = 1920, 1080
RESAMPLE = getattr(Image, 'Resampling', Image)
SIDE = 956
BG, PANEL, INK, MUTED = '#0d1620', '#162534', '#f0f5f8', '#a5bacc'
MINT, GOLD = '#44e0bd', '#ffc45b'
UNKNOWN, FREE, OCCUPIED = (54, 74, 93), (210, 224, 231), (13, 22, 32)


class Stream:
    """Last observed sample at a timestamp, with no look-ahead."""
    def __init__(self, rows):
        self.rows = list(rows)
        self.stamps = [r['stamp_ns'] for r in self.rows]
        if any(b < a for a, b in zip(self.stamps, self.stamps[1:])):
            raise ValueError('Regressed telemetry timestamp')

    def index(self, ns):
        return bisect_right(self.stamps, ns) - 1

    def at(self, ns):
        i = self.index(ns)
        return self.rows[i] if i >= 0 else None


def lines(path):
    if path.exists():
        with path.open() as stream:
            for line in stream:
                if line.strip():
                    yield json.loads(line)


def active_route(route, control, ns):
    # The executor logs accepted routes immediately and status only at 10 Hz.
    # An accepted revision can therefore be one or more updates ahead.
    return (route is not None and control is not None and route['mode'] == 1
            and route['stamp_ns'] <= ns and route['id'] >= control['route_id']
            and 0 <= ns-control['stamp_ns'] <= 300_000_000
            and not any(control.get(k) for k in ('visual_recovery', 'blocked', 'waiting_for_fresh_pose',
                                                 'settling_hold')))


def status(control, route, ns):
    if not control:
        return '静止观测'
    if ns-control['stamp_ns'] > 300_000_000:
        return '无控制记录'
    if control.get('visual_recovery'):
        return '定位与地图恢复'
    if control.get('blocked'):
        return '避障等待'
    if control.get('waiting_for_fresh_pose'):
        return '等待传感器'
    if control.get('settling_hold'):
        return '等待停稳'
    v, w = control['command_mm_mrad_s']
    if not v and not w:
        return '零速等待'
    if route and route['mode'] == 2:
        return '转向补图'
    if v < 0:
        return '受阻后直线退回'
    return '沿路线前进' if v else ('向左转向' if w > 0 else '向右转向')


@lru_cache(maxsize=None)
def font(size, numeric):
    if numeric:
        return ImageFont.truetype('/usr/share/fonts/truetype/noto/NotoSansMono-Regular.ttf', size)
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc', size, index=2)


def label(draw, xy, text, size=22, color=INK, numeric=False, align='lm'):
    draw.text(xy, text, font=font(size, numeric), fill=color, anchor=align)


def dashed(draw, points):
    # Keep spacing independent of how finely the planner samples a polyline.
    offset = 0.
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        def interp(t):
            return tuple(x+(y-x)*t/length for x, y in zip(a, b))
        for i in range(math.floor(offset/23), math.ceil((offset+length)/23)):
            start = max(0., 23*i-offset)
            end = min(length, 23*i+14-offset)
            if end > start:
                segment = (interp(start), interp(end))
                draw.line(segment, BG, 9)
                draw.line(segment, GOLD, 5)
        offset += length


class MapView:
    """Fixed metric viewport. Only the framing uses the full recorded extent."""
    def __init__(self, final, path):
        self.res = float(final['resolution_m'])
        self.origin = np.array(final['origin_xy_m'])
        self.shape = final['grid'].shape
        self.load = int(final['map_load_time_ns'])
        if not math.isfinite(self.res) or self.res <= 0 or len(self.shape) != 2:
            raise ValueError('Invalid grid geometry')
        y, x = np.nonzero(final['grid'] != -1)
        cells = (np.asarray([[0., 0.], *path]) - self.origin) / self.res
        if len(x):
            cells = np.vstack([cells, [x.min(), y.min()], [x.max()+1, y.max()+1]])
        self.width = int(math.ceil(max(np.ptp(cells, axis=0)) + 1.2/self.res))
        self.lower = np.floor((cells.max(0)+cells.min(0)-self.width)/2).astype(int)
        self.scale = SIDE / (self.width*self.res)

    def pixel(self, xy):
        x, y = ((np.asarray(xy)-self.origin)/self.res-self.lower)*SIDE/self.width
        return round(x), round(SIDE-y)

    def raster(self, data, stamp):
        grid = data['grid']
        if (grid.shape != self.shape or float(data['resolution_m']) != self.res
                or not np.array_equal(data['origin_xy_m'], self.origin)
                or int(data['stamp_ns']) != stamp or str(data['frame_id']) != 'world'
                or int(data['map_load_time_ns']) != self.load or not np.isin(grid, [-1, 0, 100]).all()):
            raise ValueError('Map session, stamp or occupancy encoding mismatch')
        crop = np.full((self.width, self.width, 3), UNKNOWN, dtype=np.uint8)
        y, x = np.nonzero(grid != -1)
        u, v = x-self.lower[0], y-self.lower[1]
        valid = (u >= 0) & (v >= 0) & (u < self.width) & (v < self.width)
        crop[v[valid], u[valid]] = np.where(grid[y[valid], x[valid], None] == 0, FREE, OCCUPIED)
        img = Image.fromarray(crop[::-1]).resize((SIDE, SIDE), RESAMPLE.NEAREST)
        draw = ImageDraw.Draw(img, 'RGBA')
        x0, y0 = self.pixel([0.,0.])
        for x in np.arange(x0 % self.scale, SIDE, self.scale):
            draw.line((x,0,x,SIDE), (91,126,148,65), 1)
        for y in np.arange(y0 % self.scale, SIDE, self.scale):
            draw.line((0,y,SIDE,y), (91,126,148,65), 1)
        return img


def camera(frame):
    rgb, depth = frame['rgb'], frame['depth']
    valid = np.isfinite(depth) & (depth > 0)
    gray = np.zeros(depth.shape, np.uint8)
    gray[valid] = np.clip(depth[valid]*51, 0, 255).astype(np.uint8)
    color = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)[:, :, ::-1]
    color[~valid] = 0
    return [Image.fromarray(a).resize((624,468), RESAMPLE.BILINEAR) for a in (rgb, color)]


def clock(t):
    seconds, tenth = divmod(round(t*10), 10)
    return f'{seconds//60:02d}:{seconds%60:02d}.{tenth}'


class Replay:
    def __init__(self, root):
        self.root = root
        self.manifest = json.loads((root/'view/video-manifest.json').read_text())
        source = json.loads((root/'source.json').read_text())
        if not self.manifest['completed'] or not (root/'session.json').exists():
            raise ValueError('Finish the session and RGB-D export first')
        self.indices = self.manifest['video_frame_to_source_index']
        self.fps = self.manifest['fps']
        self.maps = Stream(m for m in lines(root/'maps/maps.jsonl') if m['kind']=='occupancy')
        self.poses = Stream(lines(root/'maps/trajectory.jsonl'))
        self.routes = Stream(lines(root/'executor/routes.jsonl'))
        self.control = Stream(lines(root/'executor/continuous.jsonl'))
        if not self.maps.rows or not self.poses.rows:
            raise ValueError('No time-stamped occupancy or trajectory available')
        if (any(p['frame_id'] != 'world' for p in self.poses.rows)
                or any(r['frame'] != 'world' or r['token'] != source['task_token'] for r in self.routes.rows)):
            raise ValueError('Trajectory or route belongs to another coordinate frame or task')
        points = [p['xy_m'] for p in self.poses.rows] + [p for r in self.routes.rows for p in r['points']]
        with np.load(root/'maps/occupancy.npz', allow_pickle=False) as final:
            self.view = MapView(final, points)
        self.track = [self.view.pixel(row['xy_m']) for row in self.poses.rows]
        self.last_map = self.last_frame = None
        self.layout = self.background(source['target'])

    def background(self, target):
        canvas = Image.new('RGB', (WIDTH, HEIGHT), BG)
        draw = ImageDraw.Draw(canvas)
        label(draw, (32,44), PROJECT, 38, MINT)
        draw.line((136,26,136,63), MUTED, width=2)
        label(draw, (165,45), '实机导航     /     '+target, 30)
        run = self.root.name.split('-')[-1]
        if len(run) == 3 and run.isdecimal():
            label(draw, (642,45), '第 '+run+' 轮', 22, MUTED, align='rm')
        label(draw, (670,45), '占据地图与规划路线', 26)
        label(draw, (1620,45), 'TRACER MINI', 22, MUTED, True, 'rm')
        draw.rounded_rectangle((1642,96,1896,1052), radius=14, fill=PANEL)
        for y, text in [(137,'运动状态'),(262,'累计行程'),(390,'相对航向'),(516,'规划路线编号')]:
            label(draw,(1666,y),text,20,MUTED)
        for y in (227,355,481,609):
            draw.line((1666,y,1872,y),'#334759',1)
        for i,(color,text) in enumerate([(MINT,'实测轨迹'),(GOLD,'规划路线'),(FREE,'空闲区域'),
                                          (OCCUPIED,'已占据'),(UNKNOWN,'未知区域')]):
            y=658+i*54
            if i==0:
                draw.line((1666,y,1710,y),MINT,6)
            elif i==1:
                dashed(draw, [(1666,y),(1710,y)])
            else:
                draw.rectangle((1675,y-11,1699,y+11),color,outline=MUTED,width=1)
            label(draw,(1729,y),text,21)
        draw.ellipse((1677,918,1697,938),BG,outline=GOLD,width=4)
        label(draw,(1729,928),'路线终点',21)
        label(draw,(1666,971),'初始前方朝右',20,MUTED)
        label(draw,(1666,1010),'逆时针为正',20,MUTED)
        return canvas

    def map_at(self, ns, route):
        snap = self.maps.at(ns)
        if not snap:
            image = Image.new('RGB',(SIDE,SIDE),UNKNOWN)
            label(ImageDraw.Draw(image),(SIDE//2,SIDE//2),'等待首张占据地图',28,align='mm')
            return image
        if self.last_map != snap['stamp_ns']:
            with np.load(self.root/'maps'/snap['file'],allow_pickle=False) as data:
                self.grid = self.view.raster(data,snap['stamp_ns'])
            self.last_map = snap['stamp_ns']
        image = self.grid.copy()
        draw = ImageDraw.Draw(image)
        k = self.poses.index(ns)
        if k >= 0:
            if k:
                draw.line(self.track[:k+1],BG,11)
                draw.line(self.track[:k+1],MINT,6)
            x,y = self.track[0]
            draw.ellipse((x-8,y-8,x+8,y+8),MINT,outline=BG,width=3)
            if route and route['points']:
                points = [self.view.pixel(p) for p in route['points']]
                dashed(draw,points)
                x,y = points[-1]
                draw.ellipse((x-9,y-9,x+9,y+9),BG,outline=GOLD,width=5)
            x,y = self.track[k]
            angle = self.poses.rows[k]['yaw_rad']
            c,s = math.cos(angle),math.sin(angle)
            vertices = [(x+c*u+s*v,y-s*u+c*v) for u,v in [(24,0),(-17,-16),(-10,0),(-17,16)]]
            draw.polygon(vertices,MINT,outline=BG,width=4)
        draw.rounded_rectangle((16,16,235,60),8,BG)
        label(draw,(29,37),'地图  '+clock(snap['stamp_ns']/1e9-self.manifest['start_rgb_stamp']),21)
        draw.rounded_rectangle((16,SIDE-61,math.ceil(self.view.scale)+109,SIDE-16),8,BG)
        draw.line((33,SIDE-38,33+self.view.scale,SIDE-38),INK,4)
        label(draw,(49+self.view.scale,SIDE-40),'1 m',20)
        return image

    def frame(self, i):
        elapsed, index = i/self.fps, self.indices[i]
        image = self.layout.copy()
        draw = ImageDraw.Draw(image)
        if index >= 0:
            row = self.manifest['source_frames'][index]
            ns = round(row['depth_stamp']*1e9)
            if index != self.last_frame:
                path = self.root/'sensors'/row['file']
                if hashlib.sha256(path.read_bytes()).hexdigest() != row['sha256']:
                    raise ValueError('RGB-D source hash mismatch')
                with np.load(path,allow_pickle=False) as data:
                    self.images = camera(data)
                self.last_frame = index
            for y, src in zip((96,584), self.images):
                image.paste(src,(24,y))
        else:
            ns = round((self.manifest['start_rgb_stamp']+elapsed)*1e9)
            for y in (330,818):
                label(draw,(336,y),'缺少相机帧',26,align='mm')
        for y,text,w in [(110,'RGB',80),(598,'深度   0–5 m     黑色为无效值',306)]:
            draw.rounded_rectangle((39,y,39+w,y+42),7,BG)
            label(draw,(54,y+20),text,20)
        ctrl, route = self.control.at(ns), self.routes.at(ns)
        active = route if active_route(route,ctrl,ns) else None
        image.paste(self.map_at(ns,active),(668,96))
        pose = self.poses.at(ns)
        label(draw,(1896,45),clock(elapsed)+' / '+clock(len(self.indices)/self.fps),23,INK,True,'rm')
        label(draw,(1666,183),status(ctrl,route,ns),25,MINT)
        label(draw,(1666,310),f"{ctrl['distance_m']:.2f} m" if ctrl else '—',32,INK,True)
        label(draw,(1666,438),f"{math.degrees(pose['yaw_rad']):+.1f}°" if pose else '—',32,INK,True)
        label(draw,(1666,563),f"#{active['id']}" if active else '—',31,GOLD,True)
        draw.rectangle((24,80,1896,83),PANEL)
        draw.rectangle((24,80,24+1872*(i+1)/len(self.indices),83),MINT)
        return image


def export(root, output, ffmpeg):
    if output.exists():
        raise FileExistsError(output)
    replay = Replay(root)
    cv2.setNumThreads(1)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        movie = Path(tmp)/'nav.mp4'
        command = [ffmpeg, '-nostdin', '-hide_banner', '-loglevel', 'error',
                   '-f','rawvideo','-pixel_format','rgb24','-video_size',f'{WIDTH}x{HEIGHT}',
                   '-framerate',str(replay.fps),'-i','pipe:0','-an','-c:v','libx264',
                   '-threads','4','-preset','veryfast','-crf','18','-pix_fmt','yuv420p',
                   '-metadata',f'title={PROJECT} | Tracer Mini | {root.name.split("-")[-1]}',
                   '-movflags','+faststart',str(movie)]
        with subprocess.Popen(command,stdin=subprocess.PIPE) as writer:
            for i in range(len(replay.indices)):
                writer.stdin.write(replay.frame(i).tobytes())
        if writer.returncode:
            raise RuntimeError('FFmpeg failed to encode the navigation video')
        output.hardlink_to(movie)
    return len(replay.indices)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-directory', required=True, type=Path)
    parser.add_argument('--ffmpeg', default='ffmpeg')
    args = parser.parse_args()
    output = args.run_directory/'view/navigation.mp4'
    count = export(args.run_directory, output, args.ffmpeg)
    print(f'{output} ({count} frames)')
