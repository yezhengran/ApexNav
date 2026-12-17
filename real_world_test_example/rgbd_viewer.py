#!/usr/bin/env python3
"""Loopback-only live D435i RGB/aligned-depth viewer. No ROS or CAN control.

Requires pyrealsense2, numpy and Pillow. The stop button releases the camera;
otherwise the session expires after --seconds (default 30 minutes).
"""
import argparse
import html
import io
import json
import secrets
import signal
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

import numpy as np
from PIL import Image

from vlm.real_world_target import target_text


PAGE = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>D435i 实时 RGB-D</title><style>
*{box-sizing:border-box}body{margin:0;background:#101821;color:#e7eef6;font:16px system-ui,sans-serif}
main{max-width:1360px;margin:auto;padding:22px}header{display:flex;justify-content:space-between;align-items:center;gap:16px}
h1{font-size:24px;margin:0 0 6px}.sub{color:#afc1d3;font-size:14px}button{border:1px solid #edaa91;color:#ffd7c9;background:#392a29;padding:10px 16px;border-radius:8px;cursor:pointer}
.labels{display:grid;grid-template-columns:1fr 1fr;gap:16px;margin:24px 0 10px}.labels b{font-size:17px}.labels span{color:#afc1d3;font-size:13px;margin-left:12px}
.view{position:relative;background:#060b10;border:1px solid #39516a;border-radius:10px;overflow:hidden;min-height:100px}
img{width:100%;display:block;cursor:crosshair}.divider{position:absolute;left:50%;top:0;bottom:0;border-left:2px solid #172331;pointer-events:none}
.cross{position:absolute;width:22px;height:22px;border:2px solid white;border-radius:50%;transform:translate(-50%,-50%);pointer-events:none;box-shadow:0 0 2px 1px #000}
.cross:after{content:"";position:absolute;left:7px;top:7px;width:4px;height:4px;background:#fff;border-radius:100%}
.metrics{display:flex;gap:18px;flex-wrap:wrap;padding:16px 0}.metric{padding:13px 18px;background:#1b2a39;border-radius:8px;min-width:160px}.metric small{display:block;color:#afc1d3;margin-bottom:6px}.metric strong{font-size:22px}
#state{font-weight:600;color:#79dfbe}.note{background:#203242;padding:14px 18px;border-radius:8px;line-height:1.7}.legend{height:9px;border-radius:6px;background:linear-gradient(to right,#ff0000,#ffff00,#00ff00,#00ffff,#0000ff);margin:14px 0 5px}.ticks{display:flex;justify-content:space-between;color:#afc1d3;font-size:13px}
.bad{color:#ffba9d!important}#stale{display:none;position:absolute;inset:0;background:#101821b8;align-items:center;justify-content:center;font-size:24px;font-weight:bold;pointer-events:none}
</style><main><header><div><h1>D435i 实时 RGB-D</h1><div class="sub">相机预览 · 不控制底盘 · 仅本机可访问</div></div><button id="stop">停止预览 / 释放相机</button></header>
<div class="labels"><div><b>RGB 彩色画面</b><span>点击任意位置测距</span></div><div><b>对齐深度</b><span>红色近 · 蓝色远 · 黑色无有效深度</span></div></div>
<div class="view"><img id="view" alt="正在等待相机画面"><div class="divider"></div><div id="a" class="cross"></div><div id="b" class="cross"></div><div id="stale">画面已停止更新</div></div>
<div class="legend"></div><div class="ticks"><span>0.2 m</span><span>1.4 m</span><span>2.6 m</span><span>3.8 m</span><span>5 m 及以上</span></div>
<div class="metrics"><div class="metric"><small>选中位置的深度</small><strong id="distance">—</strong></div><div class="metric"><small>有效深度比例</small><strong id="valid">—</strong></div><div class="metric"><small>预览更新频率</small><strong id="fps">—</strong></div><div class="metric"><small>距最近一帧更新</small><strong id="age">—</strong></div></div>
<p id="state">正在连接相机…</p><div class="note">当前任务目标：<b>TARGET_DESCRIPTION</b>。先调整相机，让画面同时包含目标及其周围环境和前方地面，然后锁紧支架。<br>白色圆圈只是测距点，不是识别结果。显示的是沿相机光轴的深度，不是机器人到目标的地面距离。</div></main>
<script>
const view=document.querySelector('#view'), state=document.querySelector('#state');let active=true, u=320,v=240;
function reticles(){document.querySelector('#a').style.cssText=`left:${u/1280*100}%;top:${v/480*100}%`;document.querySelector('#b').style.cssText=`left:${(u+640)/1280*100}%;top:${v/480*100}%`;}
view.onclick=e=>{const r=view.getBoundingClientRect();u=Math.max(0,Math.min(639,Math.floor((e.clientX-r.left)/r.width*1280)%640));v=Math.max(0,Math.min(479,Math.floor((e.clientY-r.top)/r.height*480)));reticles();};reticles();
function refresh(){if(active)view.src='/frame.jpg?t='+Date.now();}view.onload=()=>{view.alt='实时RGB与对齐深度';if(active)setTimeout(refresh,100);};view.onerror=()=>{if(active)setTimeout(refresh,500);};refresh();
async function status(){if(!active)return;try{const r=await fetch(`/status?x=${u}&y=${v}`,{cache:'no-store'});const s=await r.json();const fresh=s.frame_age_s!==null&&s.frame_age_s<1&&!s.error;
document.querySelector('#distance').textContent=fresh&&s.depth_m!==null?s.depth_m.toFixed(2)+' m':'—';document.querySelector('#valid').textContent=fresh?(s.valid_fraction*100).toFixed(1)+'%':'—';document.querySelector('#fps').textContent=fresh?s.fps.toFixed(1)+' fps':'—';document.querySelector('#age').textContent=s.frame_age_s===null?'—':Math.round(s.frame_age_s*1000)+' ms';
state.textContent=s.error?'相机错误：'+s.error:fresh?'实时画面 · 测距像素 ('+u+', '+v+') · '+s.width+'×'+s.height:'等待新画面，请勿把旧画面当作实时画面';state.className=fresh?'':'bad';document.querySelector('#stale').style.display=fresh?'none':'flex';
}catch(e){state.textContent='预览服务已停止或连接中断';state.className='bad';document.querySelector('#stale').style.display='flex';}if(active)setTimeout(status,500);}status();
document.querySelector('#stop').onclick=async()=>{const r=await fetch('/stop',{method:'POST',headers:{'X-Preview-Token':'TOKEN'}});if(r.ok){active=false;state.textContent='预览已停止，相机正在释放';document.querySelector('#stale').style.display='flex';document.querySelector('#stale').textContent='预览已停止';document.querySelector('#stop').disabled=true;}};
</script></html>'''


def depth_colors(depth):
    """Fixed 0.2–5 m color scale; never auto-rescale between frames."""
    ratio = np.clip((depth - .2) / 4.8, 0, 1)
    hue = ratio * 4
    rgb = np.stack((np.clip(2 - hue, 0, 1),
                    np.clip(np.minimum(hue, 4 - hue), 0, 1),
                    np.clip(hue - 2, 0, 1)), axis=-1)
    rgb[~np.isfinite(depth) | (depth <= 0)] = 0
    return (rgb * 255).astype(np.uint8)


class Frames:
    def __init__(self):
        self.lock = threading.Lock()
        self.changed = threading.Condition(self.lock)
        self.latest = None
        self.error = None
        self.stop = threading.Event()
        self.session_id = uuid.uuid4().hex

    def publish(self, data):
        with self.changed:
            self.latest = data
            self.changed.notify_all()

    def capture(self):
        started = False
        try:
            import pyrealsense2 as rs
            pipe = rs.pipeline()
            devices = [d for d in rs.context().query_devices()
                       if d.get_info(rs.camera_info.product_id).upper() == '0B3A']
            if len(devices) != 1:
                raise RuntimeError('Expected exactly one D435i')
            for sensor in devices[0].query_sensors():
                if sensor.supports(rs.option.global_time_enabled):
                    sensor.set_option(rs.option.global_time_enabled, 1)
            config = rs.config()
            config.enable_device(devices[0].get_info(rs.camera_info.serial_number))
            config.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
            config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
            profile = pipe.start(config)
            started = True
            scale = profile.get_device().first_depth_sensor().get_depth_scale()
            align = rs.align(rs.stream.color)
            previous, first, count, previous_number = 0., None, 0, None
            while not self.stop.is_set():
                frames = pipe.wait_for_frames(timeout_ms=1500)
                now = time.monotonic()
                number = frames.get_color_frame().get_frame_number()
                if now - previous < .09 or number == previous_number:
                    continue
                previous, previous_number = now, number
                frames = align.process(frames)
                color, raw = frames.get_color_frame(), frames.get_depth_frame()
                global_time = (color.get_frame_timestamp_domain() == rs.timestamp_domain.global_time
                               and raw.get_frame_timestamp_domain() == rs.timestamp_domain.global_time)
                rgb = np.asanyarray(color.get_data()).copy()
                depth = np.asanyarray(raw.get_data()).astype(np.float32) * scale
                k = color.profile.as_video_stream_profile().get_intrinsics()
                count += 1
                if first is None:
                    first = now
                data = dict(rgb=rgb, depth=depth, stamp=now,
                    wall_stamp=time.time(), frame_number=number,
                    rgb_stamp=color.get_timestamp()/1000. if global_time else float('nan'),
                    depth_stamp=raw.get_timestamp()/1000. if global_time else float('nan'),
                    clock_domain='global_time' if global_time else 'unmapped_hardware_clock',
                    fps=(count-1)/(now-first) if now>first else 0.,
                    intrinsic=[k.fx, 0., k.ppx, 0., k.fy, k.ppy, 0., 0., 1.],
                    distortion=list(k.coeffs), width=k.width, height=k.height,
                    valid_fraction=float(np.count_nonzero(depth)/depth.size))
                self.publish(data)
        except Exception as exc:
            with self.lock:
                self.error = type(exc).__name__ + ': ' + str(exc)
        finally:
            if started:
                pipe.stop()


def handler(frames, token, port, target='桌子上的书包'):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, payload, content_type, code=200):
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(payload)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Options', 'DENY')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def local_host(self):
            return self.headers.get('Host') in (f'127.0.0.1:{port}', f'localhost:{port}')

        def do_GET(self):
            if not self.local_host():
                self.reply(b'Invalid Host', 'text/plain', 403)
                return
            path = urlsplit(self.path)
            with frames.changed:
                if path.path == '/snapshot.npz' and 'X-After-Frame' in self.headers:
                    previous = self.headers['X-After-Frame']
                    # Only the odometry recorder requests this bounded wait.
                    # A timeout returns the unchanged pair with its original timestamps.
                    frames.changed.wait_for(lambda: frames.error or frames.stop.is_set()
                        or not frames.latest or str(frames.latest['frame_number']) != previous, timeout=.12)
                data, error = frames.latest, frames.error
            age = time.monotonic()-data['stamp'] if data else None
            if path.path == '/':
                page = PAGE.replace('TOKEN', token).replace('TARGET_DESCRIPTION', html.escape(target))
                self.reply(page.encode(), 'text/html; charset=utf-8')
            elif path.path == '/status':
                query = parse_qs(path.query)
                try:
                    x, y = int(query.get('x', ['320'])[0]), int(query.get('y', ['240'])[0])
                    if not 0<=x<640 or not 0<=y<480:
                        raise ValueError('Pixel outside image')
                except ValueError:
                    self.reply(b'Invalid pixel', 'text/plain', 400)
                    return
                info = dict(frame_age_s=age, error=error, depth_m=None, fps=0., valid_fraction=0., width=640, height=480)
                if data:
                    values = data['depth'][max(0,y-2):y+3,max(0,x-2):x+3]
                    values = values[np.isfinite(values)&(values>0)]
                    info.update(depth_m=float(np.median(values)) if values.size else None,
                        fps=data['fps'], valid_fraction=data['valid_fraction'], frame_number=data['frame_number'])
                self.reply(json.dumps(info).encode(), 'application/json')
            elif path.path in ('/frame.jpg', '/snapshot.npz'):
                if data is None or age>1 or error:
                    self.reply(b'No fresh camera frame', 'text/plain', 503)
                elif path.path == '/frame.jpg':
                    # Rendering a preview should never delay delivery of a new exposure.
                    combined = Image.fromarray(np.concatenate((data['rgb'], depth_colors(data['depth'])), axis=1))
                    encoded = io.BytesIO()
                    combined.save(encoded, format='JPEG', quality=85)
                    self.reply(encoded.getvalue(), 'image/jpeg')
                else:
                    output = io.BytesIO()
                    np.savez(output, rgb=data['rgb'], depth=data['depth'], intrinsic=data['intrinsic'],
                        distortion=data['distortion'], stamp=data['wall_stamp'], frame_number=data['frame_number'],
                        schema_version=2, session_id=frames.session_id,
                        rgb_stamp=data.get('rgb_stamp', float('nan')),
                        depth_stamp=data.get('depth_stamp', float('nan')),
                        clock_domain=data.get('clock_domain', 'unmapped_hardware_clock'))
                    self.reply(output.getvalue(), 'application/octet-stream')
            else:
                self.reply(b'Not found', 'text/plain', 404)

        def do_POST(self):
            if (not self.local_host() or self.path != '/stop'
                    or not secrets.compare_digest(self.headers.get('X-Preview-Token', ''), token)):
                self.reply(b'Forbidden', 'text/plain', 403)
                return
            self.reply(b'Camera stopping', 'text/plain')
            frames.stop.set()
    return Handler


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--seconds', type=int, default=1800)
    parser.add_argument('--target', type=target_text, default='桌子上的书包',
                        help='Preview label only; does not start recognition')
    args = parser.parse_args(argv)
    if not 1024<=args.port<=65535 or not 1<=args.seconds<=7200:
        parser.error('Use port 1024–65535 and duration 1–7200 seconds')
    frames = Frames()
    server = ThreadingHTTPServer(('127.0.0.1', args.port),
                                handler(frames, secrets.token_urlsafe(24), args.port, args.target))
    camera = threading.Thread(target=frames.capture, daemon=True)
    web = threading.Thread(target=server.serve_forever, daemon=True)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: frames.stop.set())
    camera.start(); web.start()
    print(f'RGB-D viewer: http://127.0.0.1:{args.port} (camera only; expires in {args.seconds}s)', flush=True)
    try:
        frames.stop.wait(args.seconds)
    finally:
        frames.stop.set(); camera.join(timeout=3)
        server.shutdown(); server.server_close(); web.join(timeout=2)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
