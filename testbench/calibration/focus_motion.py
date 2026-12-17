#!/usr/bin/env python3
"""Read V4L2 optics and collect a timed PNG motion sequence through the mast API.
Run on the LattePanda. Does not open VideoCapture or set focus/exposure/calibration.
"""
import argparse
import collections
import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import struct
import sys
import time
import urllib.parse
import urllib.request

CONTROLS = {'focus_auto': 0x009a090c, 'focus_absolute': 0x009a090a, 'zoom_absolute': 0x009a090d}
PNG = b'\x89PNG\r\n\x1a\n'


def write_json(path, obj):
    path.write_text(json.dumps(obj, indent=2, ensure_ascii=False) + '\n')


class API:
    def __init__(self, base):
        u = urllib.parse.urlsplit(base)
        if u.scheme != 'http' or u.hostname not in ('127.0.0.1', 'localhost', '::1'):
            raise ValueError('Run ON the LattePanda, using its localhost mast server')
        self.base = base.rstrip('/')
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def call(self, route, post=False):
        req = urllib.request.Request(self.base + route, data=b'' if post else None,
                                     headers={'Cache-Control': 'no-cache'})
        with self.opener.open(req, timeout=5) as r:
            return json.load(r)


class Optics:
    def __init__(self, device):
        self.device = device
        self.fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK)

    def close(self):
        os.close(self.fd)

    def read(self, ranges=False):
        result = {'device': self.device}
        for name, cid in CONTROLS.items():
            value = bytearray(struct.pack('=Ii', cid, 0))
            try:
                fcntl.ioctl(self.fd, 0xc008561b, value, True)  # VIDIOC_G_CTRL, read only
                result[name] = struct.unpack('=Ii', value)[1]
            except OSError as e:
                result[name] = None
                result[name + '_read_error'] = str(e)
            if ranges:
                query = bytearray(struct.pack('=II32siiiiIII', cid, 0, b'', 0, 0, 0, 0, 0, 0, 0))
                try:
                    fcntl.ioctl(self.fd, 0xc0445624, query, True)  # VIDIOC_QUERYCTRL
                    q = struct.unpack('=II32siiiiIII', query)
                    result[name + '_control'] = dict(name=q[2].split(b'\0')[0].decode(errors='replace'),
                        minimum=q[3], maximum=q[4], step=q[5], default=q[6], flags=q[7])
                except OSError as e:
                    result[name + '_query_error'] = str(e)
        return result


def device_path(config, override):
    dev = str(override if override else config['camera']['device'])
    return '/dev/video' + dev if dev.isdigit() else dev


def check_status(status):
    if not status.get('camera', {}).get('opened'):
        raise ValueError('Mast camera is not open')
    if status.get('mode') == 'calibrate':
        raise ValueError('Finish/cancel checkerboard calibration before recording motion')
    if status.get('block_stream', {}).get('running'):
        raise ValueError('Match publishing is active; use the existing study server for this recording')


def phase_at(t, durations):
    if t < durations[0]:
        return 'still_A'
    if t < durations[0] + durations[1]:
        return 'move'
    return 'still_B'


def record(args, api=None, read_optics=None, announce=print):
    api = api or API(args.url)
    config = api.call('/config')
    before = api.call('/status')
    check_status(before)
    if config.get('detection', {}).get('draw', True):
        raise ValueError('Overlays are enabled. Use the existing config/calibration-study.json server first')
    expected_size = (before['camera']['width'], before['camera']['height'])
    root = args.output.expanduser().resolve()
    if root.exists():
        raise ValueError('Output exists; choose a NEW directory so earlier data is preserved')
    optics = None
    if read_optics is None:
        optics = Optics(device_path(config, args.device))
        read_optics = optics.read
    try:
        initial_optics = read_optics()
        root.mkdir(parents=True, exist_ok=False)
        (root/'frames').mkdir()
        meta = dict(format='mast.motion-sequence/1', status='recording',
            reported_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
            camera_clock_note='Panda calendar clock may be wrong. Timing uses local monotonic clock.',
            config=config, initial_status=before, initial_optics=initial_optics,
            requested_fps=args.fps, durations=dict(still_A=args.still, move=args.move, still_B=args.settle),
            protocol='Keep block still, slide slowly on table while keeping markers visible, release and keep still.',
            timing_note='Snapshot request times bracket server cache-copy time, NOT sensor exposure. Status counters are from separate requests, not exact image IDs. PNG encoding and HTTP can lower sampling rate. Do not infer sensor latency or full-rate filter behaviour.',
            optics_policy='Only VIDIOC_G_CTRL / VIDIOC_QUERYCTRL; no camera controls set.',
            phase_note='Phases are operator cues. Actual movement onset/end must be reviewed from images.',
            modifications='Only new recording files. Existing server mode, controls, calibration and source unchanged.')
        write_json(root/'session.json', meta)
        write_json(root/'config.json', config)
        write_json(root/'intrinsics.json', before.get('intrinsics'))
        durations = (args.still, args.move, args.settle)
        total = sum(durations)
        start = time.monotonic()
        last_frame = before['stats']['frames']
        phase = None
        hashes = set()
        timings = []
        focus = collections.Counter()
        count = repeats = 0
        problem = None
        try:
            with (root/'frames.jsonl').open('x') as log:
                while True:
                    now = time.monotonic()
                    if now - start >= total:
                        break
                    current = phase_at(now-start, durations)
                    if current != phase:
                        announce({'still_A': '\aSTILL A: leave the block untouched.',
                                  'move': '\aMOVE: slide the block slowly along the table.',
                                  'still_B': '\aSTILL B: release the block; leave it untouched.'}[current], flush=True)
                        phase = current
                    if shutil.disk_usage(root).free < 100*1024*1024:
                        raise ValueError('Less than 100 MiB free; preserving the partial recording')
                    st0 = api.call('/status')
                    check_status(st0)
                    if st0['stats']['frames'] < last_frame:
                        raise ValueError('Server frame counter went backwards; server may have restarted')
                    if st0['stats']['frames'] == last_frame:
                        time.sleep(.01)
                        continue
                    last_frame = st0['stats']['frames']
                    name = f'frames/frame-{count+1:06d}.png'
                    image = root/name
                    t0 = time.monotonic()
                    api.call('/snapshot?' + urllib.parse.urlencode({'path': str(image)}), post=True)
                    t1 = time.monotonic()
                    raw = image.read_bytes()
                    if len(raw) < 24 or raw[:8] != PNG or struct.unpack('>II', raw[16:24]) != expected_size:
                        raise ValueError('Snapshot missing, not PNG, or wrong image dimensions')
                    st1 = api.call('/status')
                    check_status(st1)
                    if st1['stats']['frames'] < st0['stats']['frames']:
                        raise ValueError('Server restarted during snapshot')
                    observed = read_optics()
                    digest = hashlib.sha256(raw).hexdigest()
                    repeat = digest in hashes
                    repeats += int(repeat)
                    hashes.add(digest)
                    count += 1
                    row = dict(index=count, file=name, sha256=digest, requested_phase=phase_at(t0-start, durations),
                        snapshot_request_start_s=t0-start, snapshot_request_end_s=t1-start,
                        crosses_requested_phase=phase_at(t0-start, durations)!=phase_at(t1-start, durations),
                        frame_counter_before=st0['stats']['frames'], frame_counter_after=st1['stats']['frames'],
                        optics=observed, repeated_png_hash=repeat, status_before=st0, status_after=st1)
                    log.write(json.dumps(row, ensure_ascii=False)+'\n')
                    log.flush()
                    timings.append(t0-start)
                    focus[str(observed.get('focus_absolute'))] += 1
                    # No catch-up bursts after a slow HTTP/PNG operation.
                    wait = 1/args.fps-(time.monotonic()-now)
                    if wait > 0:
                        time.sleep(wait)
        except KeyboardInterrupt:
            problem = 'Interrupted by user'
        except Exception as e:
            problem = str(e)
        meta.update(status='partial' if problem else 'complete', frames=count, repeated_png_hashes=repeats,
            elapsed_s=time.monotonic()-start, focus_absolute_observed_counts=dict(focus),
            sampled_interval_mean_ms=1000*(timings[-1]-timings[0])/(len(timings)-1) if len(timings)>1 else None,
            final_optics=read_optics(), error=problem)
        write_json(root/'session.json', meta)
        announce(f'Saved {count} PNGs: {root}', flush=True)
        announce('Reported focus values: '+str(dict(focus)), flush=True)
        if problem:
            raise ValueError(problem+'; partial recording retained in '+str(root))
        return meta
    finally:
        if optics:
            optics.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='action', required=True)
    f = sub.add_parser('focus', help='read focus values/ranges repeatedly; writes no files or controls')
    f.add_argument('--seconds', type=float, default=10)
    f.add_argument('--url', default='http://127.0.0.1:5000')
    f.add_argument('--device')
    r = sub.add_parser('record', help='new full-resolution PNG sequence; server keeps sole ownership of camera')
    r.add_argument('--url', default='http://127.0.0.1:5000')
    r.add_argument('--device')
    r.add_argument('--output', type=Path, required=True)
    r.add_argument('--fps', type=float, default=5)
    r.add_argument('--still', type=float, default=10)
    r.add_argument('--move', type=float, default=10)
    r.add_argument('--settle', type=float, default=10)
    r.add_argument('--countdown', type=float, default=5)
    args = p.parse_args()
    if args.action == 'focus':
        if not math.isfinite(args.seconds) or not 0 < args.seconds <= 60:
            p.error('seconds must be in (0,60]')
        api = API(args.url)
        config = api.call('/config')
        optics = Optics(device_path(config, args.device))
        try:
            print(json.dumps(optics.read(ranges=True), indent=2), flush=True)
            start = time.monotonic()
            while time.monotonic()-start < args.seconds:
                print(f'{time.monotonic()-start:5.1f}s '+json.dumps(optics.read()), flush=True)
                time.sleep(.5)
        finally:
            optics.close()
    else:
        if any(not math.isfinite(v) or v <= 0 for v in (args.fps,args.still,args.move,args.settle)) or args.fps > 10 or not math.isfinite(args.countdown) or args.countdown < 0:
            p.error('positive durations, 0 < fps <=10 and countdown >=0 required')
        print('Keep the camera stationary. Put ONE flat block near the table centre, top and side tags visible.')
        print('Record 10s untouched, 10s slowly sliding ~20–30cm on table, 10s untouched. Follow terminal cues.')
        print('No camera controls or server mode will be changed. Full-resolution PNGs; allow roughly 0.4–1 GB free.')
        input('Press Enter when ready: ')
        print(f'Starting in {args.countdown:g}s...', flush=True)
        time.sleep(args.countdown)
        record(args)


if __name__ == '__main__':
    try:
        main()
    except (OSError,ValueError,KeyError) as e:
        sys.exit(str(e))
