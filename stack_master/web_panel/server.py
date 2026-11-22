#!/usr/bin/env python3
"""
web_panel/server.py — one-button control panel for the car (runs ON the car).

  python3 ~/JSND/src/racing_stack/stack_master/web_panel/server.py [--port 8080]
  then open  http://<car IP>:8080  from the laptop browser.

Buttons: mapping / raceline generator / race (each = one `ros2 launch`),
colcon build of stack_master, browser-side sector slicing (replaces the
sector_slicer / ot_sector_slicer matplotlib GUIs, which can't show over ssh),
"save map" (publishes /goal_pose, same as RViz 2D Goal Pose), stop, and
PNG download (car -> laptop) / upload (laptop -> car, old file backed up).

Only one launch runs at a time (mapping and race both bring up low_level,
running two would fight over the hardware). Standard library only.
"""
import argparse
import json
import os
import re
import shlex
import signal
import struct
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse, parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))
STACK_MASTER = os.path.dirname(HERE)
MAPS_DIR = os.path.join(STACK_MASTER, 'maps')
WS_DIR = os.path.abspath(os.path.join(STACK_MASTER, '..', '..', '..'))  # ~/JSND
ROS_SETUP = '/opt/ros/jazzy/setup.bash'
WS_SETUP = os.path.join(WS_DIR, 'install', 'setup.bash')

NAME_RE = re.compile(r'^[A-Za-z0-9_\-]{1,64}$')
FILE_RE = re.compile(r'^[A-Za-z0-9_\-.]{1,128}\.png$')
PNG_SIG = b'\x89PNG\r\n\x1a\n'
MAX_UPLOAD = 50 * 1024 * 1024


def png_size(data):
    """(width, height) from a PNG's IHDR, or None."""
    if len(data) < 24 or data[:8] != PNG_SIG or data[12:16] != b'IHDR':
        return None
    return struct.unpack('>II', data[16:24])


def png_size_file(path):
    try:
        with open(path, 'rb') as f:
            return png_size(f.read(24))
    except OSError:
        return None


# ----------------------------------------------------------------- jobs
JOBS = {
    'mapping': {
        'label': '매핑',
        'launch': 'mapping.launch.xml',
        'new_map_ok': True,
        'opts': {'mapping_speed': r'^\d+(\.\d+)?$'},
    },
    'generator': {
        'label': '레이스라인 생성',
        'launch': 'raceline_generator.launch.xml',
        'new_map_ok': False,
        'opts': {'reverse': r'^(true|false)$', 'enable_mintime': r'^(true|false)$'},
        # Headless: every plt.show() (planner debug plot, both sector-slicer GUIs)
        # returns at once, so the slicers write a default 1-sector yaml and the
        # sectors are then drawn in the browser instead.
        'env': {'MPLBACKEND': 'Agg'},
        'unset_env': ['DISPLAY'],
        # Both slicers log this once their yaml is written; then the run is
        # complete (map_server would otherwise keep the launch alive forever).
        'done_marker': ('Done Slicing', 2),
        # The planner died or gave up (e.g. raw/uncleaned png): the slicers
        # would wait for /global_waypoints forever.
        'fail_markers': [
            ('[global_planner_node-1]: process has died', '레이스라인 생성 노드가 죽었습니다 — 위 Traceback 확인'),
            ('No closed contours found', '트랙 모양(닫힌 고리)을 못 찾았습니다 — 먼저 "맵 정리"를 하세요'),
            ('Was unable to compute waypoints', '웨이포인트 계산 실패 — 맵 정리 옵션을 바꿔 보세요'),
        ],
        # The launch reads maps from install/: a map that was never built in
        # (finish_map.py normally does it) must be built first.
        'needs_install': True,
    },
    'clean': {
        'label': '맵 정리',
        # scripts/clean_map_png.py: raw cartographer png -> clean binary track.
        # Original kept once as <map>_raw.png; every run re-reads from it.
        'script': ['python3', os.path.join(STACK_MASTER, 'scripts', 'clean_map_png.py')],
        'new_map_ok': False,
        'opts': {'smooth': r'^\d{1,2}$', 'min_hole': r'^\d{1,3}(\.\d+)?$',
                 'free_thresh': r'^\d{1,3}$', 'close': r'^\d{1,2}$',
                 'dry_run': r'^(true|false)$'},
    },
    'build': {
        'label': '빌드 (stack_master)',
        'shell': 'colcon build --symlink-install --packages-select stack_master',
        'no_map': True,
        'opts': {},
    },
    'race': {
        'label': '레이스',
        'launch': 'race.launch.xml',
        'new_map_ok': False,
        'fixed': {'sim': 'false'},
        'opts': {'localization': r'^(pf|cartographer|kiss)$',
                 'gp_predictor': r'^(true|false)$'},
    },
}


class Runner:
    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None
        self.info = None          # dict describing the current/last job
        self.log = deque(maxlen=3000)
        self.seq = 0              # total lines ever appended (for incremental polling)

    def _append(self, line):
        with self.lock:
            self.log.append(line)
            self.seq += 1

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self, job, map_name, opts):
        spec = JOBS.get(job)
        if spec is None:
            raise ValueError('알 수 없는 작업: %s' % job)
        if spec.get('no_map'):
            map_name = map_name if NAME_RE.match(map_name or '') else ''
        elif not NAME_RE.match(map_name or ''):
            raise ValueError('맵 이름은 영문/숫자/_/- 만 가능합니다')
        elif not spec['new_map_ok'] and not os.path.isdir(os.path.join(MAPS_DIR, map_name)):
            raise ValueError('맵 폴더가 없습니다: maps/%s' % map_name)
        args = ['map:=%s' % map_name]
        flags = [map_name, '--preview']      # argv for 'script' jobs
        for k, v in spec.get('fixed', {}).items():
            args.append('%s:=%s' % (k, v))
        for k, v in (opts or {}).items():
            if v in (None, ''):
                continue
            pat = spec['opts'].get(k)
            if pat is None or not re.match(pat, str(v)):
                raise ValueError('잘못된 옵션: %s=%s' % (k, v))
            args.append('%s:=%s' % (k, v))
            if v == 'true':
                flags.append('--' + k.replace('_', '-'))
            elif v != 'false':
                flags += ['--' + k.replace('_', '-'), str(v)]
        with self.lock:
            if self.running():
                raise RuntimeError('이미 실행 중: %s — 먼저 정지하세요' % self.info['label'])
            if 'script' in spec:
                cmd = spec['script'] + flags
                script = 'exec ' + ' '.join(shlex.quote(c) for c in cmd)
            elif 'shell' in spec:
                cmd = shlex.split(spec['shell'])
                script = 'source %s && exec %s' % (shlex.quote(ROS_SETUP), spec['shell'])
            else:
                cmd = ['ros2', 'launch', 'stack_master', spec['launch']] + args
                script = 'source %s && source %s && exec %s' % (
                    shlex.quote(ROS_SETUP), shlex.quote(WS_SETUP),
                    ' '.join(shlex.quote(c) for c in cmd))
                if spec.get('needs_install') and not os.path.exists(
                        os.path.join(INSTALL_MAPS, map_name, map_name + '.yaml')):
                    script = ('source %s && echo "[패널] install/에 맵이 없어 먼저 빌드합니다…" && '
                              'colcon build --symlink-install --packages-select stack_master && %s') % (
                        shlex.quote(ROS_SETUP), script)
            env = dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='0')
            env.update(spec.get('env', {}))
            for k in spec.get('unset_env', []):
                env.pop(k, None)
            self.log.clear()
            self.proc = subprocess.Popen(
                ['bash', '-c', script], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL, start_new_session=True, env=env, cwd=WS_DIR)
            self.info = {'job': job, 'label': spec['label'], 'map': map_name,
                         'cmd': ' '.join(cmd), 'started': time.time(), 'rc': None,
                         'done': False}
            proc = self.proc
        self._append('$ ' + ' '.join(cmd))
        threading.Thread(target=self._pump,
                         args=(proc, spec.get('done_marker'), spec.get('fail_markers')),
                         daemon=True).start()

    def _pump(self, proc, done_marker=None, fail_markers=None):
        hits, failed = 0, False
        for raw in iter(proc.stdout.readline, b''):
            line = raw.decode('utf-8', 'replace').rstrip('\n')
            self._append(line)
            for marker, why in (fail_markers or []):
                if not failed and marker in line:
                    failed = True
                    with self.lock:
                        if self.proc is proc and self.info:
                            self.info['fail'] = why
                    self._append('[실패 감지] %s. 자동 정지합니다.' % why)
                    threading.Thread(target=self.stop, daemon=True).start()
            if done_marker and done_marker[0] in line:
                hits += 1
                if hits == done_marker[1]:
                    threading.Thread(target=self._finish, args=(proc,), daemon=True).start()
        rc = proc.wait()
        with self.lock:
            if self.proc is proc and self.info:
                self.info['rc'] = rc
        self._append('[종료됨] exit code %s' % rc)

    def _finish(self, proc):
        """Job reached its done marker: end the launch gracefully.

        SIGINT goes to the `ros2 launch` process only (not the whole group), so
        the colcon build the sector slicers spawn on exit is not killed."""
        time.sleep(3)
        with self.lock:
            if self.proc is proc and self.info:
                self.info['done'] = True
        if proc.poll() is None:
            self._append('[완료 감지] 생성 끝 — launch 종료 (슬라이서가 띄운 빌드는 계속 진행)')
            try:
                proc.send_signal(signal.SIGINT)
                proc.wait(20)
            except subprocess.TimeoutExpired:
                proc.terminate()
            except ProcessLookupError:
                pass

    def stop(self):
        with self.lock:
            proc = self.proc
        if proc is None or proc.poll() is not None:
            return False
        self._append('[정지 요청] SIGINT 전송…')
        pgid = os.getpgid(proc.pid)
        for sig, wait in ((signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                return True
            try:
                proc.wait(wait)
                return True
            except subprocess.TimeoutExpired:
                self._append('[정지] %s 후에도 살아있음, 다음 신호로…' % sig.name)
        return True

    def status(self, since):
        with self.lock:
            first = self.seq - len(self.log)   # seq number of log[0]
            start = max(since, first)
            lines = list(self.log)[start - first:] if since < self.seq else []
            info = dict(self.info) if self.info else None
            run = self.running()
            seq = self.seq
        if info:
            info['running'] = run
        return {'job': info, 'log': lines, 'seq': seq, 'reset': since < first}


RUNNER = Runner()


def save_map():
    """Publish /goal_pose once — what finish_map.py waits for (RViz 2D Goal Pose)."""
    if not (RUNNER.running() and RUNNER.info and RUNNER.info['job'] == 'mapping'):
        raise RuntimeError('매핑이 실행 중일 때만 저장할 수 있습니다')
    script = ('source %s && source %s && timeout 20 ros2 topic pub --once -w 1 /goal_pose '
              'geometry_msgs/msg/PoseStamped "{header: {frame_id: map}}"') % (
        shlex.quote(ROS_SETUP), shlex.quote(WS_SETUP))
    RUNNER._append('[맵 저장] /goal_pose 발행…')
    r = subprocess.run(['bash', '-c', script], capture_output=True, text=True, timeout=30)
    if r.returncode != 0:
        raise RuntimeError('/goal_pose 발행 실패: ' + (r.stderr or r.stdout).strip()[-300:])
    RUNNER._append('[맵 저장] 발행 완료 — finish_map 로그를 확인하세요')


# ----------------------------------------------------------------- maps
def list_maps():
    out = []
    if not os.path.isdir(MAPS_DIR):
        return out
    for name in os.listdir(MAPS_DIR):
        d = os.path.join(MAPS_DIR, name)
        if not os.path.isdir(d) or not NAME_RE.match(name):
            continue
        files = []
        for fn in sorted(os.listdir(d)):
            p = os.path.join(d, fn)
            if os.path.isfile(p) and FILE_RE.match(fn):
                st = os.stat(p)
                files.append({'name': fn, 'size': st.st_size, 'mtime': st.st_mtime,
                              'dims': png_size_file(p)})
        out.append({
            'name': name,
            'mtime': os.stat(d).st_mtime,
            'pngs': files,
            'has_yaml': os.path.isfile(os.path.join(d, name + '.yaml')),
            'has_raceline': os.path.isfile(os.path.join(d, 'global_waypoints.json')),
        })
    out.sort(key=lambda m: m['mtime'], reverse=True)
    return out


def map_file(map_name, fn):
    if not NAME_RE.match(map_name) or not FILE_RE.match(fn):
        raise ValueError('잘못된 경로')
    d = os.path.join(MAPS_DIR, map_name)
    if not os.path.isdir(d):
        raise FileNotFoundError('맵 폴더 없음')
    return d, os.path.join(d, fn)


def upload_png(map_name, fn, data, force):
    d, path = map_file(map_name, fn)
    dims = png_size(data)
    if dims is None:
        raise ValueError('PNG 파일이 아닙니다')
    old = png_size_file(path) if os.path.exists(path) else None
    if old and old != dims and not force:
        return 409, {'error': '이미지 크기가 다릅니다 (기존 %dx%d, 새 파일 %dx%d). '
                              '크기가 바뀌면 yaml 좌표가 어긋납니다.' % (old + dims),
                     'old': old, 'new': dims}
    backup = None
    if os.path.exists(path):
        bdir = os.path.join(d, 'backup')
        os.makedirs(bdir, exist_ok=True)
        stem = os.path.join(bdir, '%s.%s' % (fn[:-4], time.strftime('%Y%m%d_%H%M%S')))
        backup, n = stem + '.png', 1
        while os.path.exists(backup):
            n += 1
            backup = '%s_%d.png' % (stem, n)
        os.replace(path, backup)
    tmp = path + '.part'
    with open(tmp, 'wb') as f:
        f.write(data)
    os.replace(tmp, path)
    RUNNER._append('[PNG 업로드] maps/%s/%s (%dx%d)%s' % (
        map_name, fn, dims[0], dims[1],
        ', 백업: backup/' + os.path.basename(backup) if backup else ''))
    return 200, {'ok': True, 'dims': dims,
                 'backup': os.path.basename(backup) if backup else None}


# ----------------------------------------------------------------- sectors
INSTALL_MAPS = os.path.join(WS_DIR, 'install', 'stack_master', 'share', 'stack_master', 'maps')
SECTOR_FILES = {'speed': 'speed_scaling.yaml', 'ot': 'ot_sectors.yaml'}


def _read_yaml(path):
    import yaml
    try:
        with open(path) as f:
            return yaml.safe_load(f) or {}
    except (OSError, ValueError):
        return {}


def _sector_params(kind, d):
    """(params dict, sector key prefix) from a speed_scaling / ot_sectors yaml."""
    if kind == 'speed':
        return (d.get('speed_sector_tuner', {}).get('ros__parameters', {}) or {}), 'Sector'
    return (d.get('ot_sector_tuner', {}).get('ros__parameters', {}) or {}), 'Overtaking_sector'


def _points_from(params, prefix):
    n = params.get('n_sectors')
    if not isinstance(n, int) or n < 1:
        return None
    try:
        pts = [params[prefix + '0']['start']] + [params['%s%d' % (prefix, i)]['end'] for i in range(n)]
    except (KeyError, TypeError):
        return None
    return pts


def raceline(map_name):
    if not NAME_RE.match(map_name):
        raise ValueError('잘못된 맵 이름')
    d = os.path.join(MAPS_DIR, map_name)
    path = os.path.join(d, 'global_waypoints.json')
    if not os.path.isfile(path):
        raise FileNotFoundError('global_waypoints.json 없음 — 레이스라인을 먼저 생성하세요')
    with open(path) as f:
        g = json.load(f)
    w = g['global_traj_wpnts_iqp']['wpnts']
    out = {
        'wpnts': [[p['x_m'], p['y_m'], p['s_m'], p['vx_mps']] for p in w],
        'sp': [[p['x_m'], p['y_m']] for p in g.get('global_traj_wpnts_sp', {}).get('wpnts', [])],
        'bounds': [[m['pose']['position']['x'], m['pose']['position']['y']]
                   for m in g.get('trackbounds_markers', {}).get('markers', [])],
        'lap_time': (g.get('est_lap_time') or {}).get('data'),
        'mtime': os.stat(path).st_mtime,
    }
    for kind, fn in SECTOR_FILES.items():
        params, prefix = _sector_params(kind, _read_yaml(os.path.join(d, fn)))
        out[kind] = _points_from(params, prefix)
    return out


def save_sectors(map_name, kind, points):
    """Write speed_scaling.yaml / ot_sectors.yaml exactly as the slicers do."""
    import yaml
    if not NAME_RE.match(map_name) or kind not in SECTOR_FILES:
        raise ValueError('잘못된 요청')
    d = os.path.join(MAPS_DIR, map_name)
    wp = os.path.join(d, 'global_waypoints.json')
    if not os.path.isfile(wp):
        raise FileNotFoundError('global_waypoints.json 없음')
    with open(wp) as f:
        n_wp = len(json.load(f)['global_traj_wpnts_iqp']['wpnts'])
    try:
        pts = sorted(set(int(p) for p in points) | {0, n_wp})
    except (TypeError, ValueError):
        raise ValueError('섹터 지점은 정수 인덱스여야 합니다')
    if pts[0] < 0 or pts[-1] > n_wp:
        raise ValueError('인덱스 범위 밖 (0..%d)' % n_wp)

    path = os.path.join(d, SECTOR_FILES[kind])
    old, prefix = _sector_params(kind, _read_yaml(path))
    old_secs = {}
    for i in range(old.get('n_sectors') or 0):
        sec = old.get('%s%d' % (prefix, i))
        if isinstance(sec, dict):
            old_secs[(sec.get('start'), sec.get('end'))] = sec

    n = len(pts) - 1
    if kind == 'speed':
        params = {'save_params': False, 'phase_multiplier': old.get('phase_multiplier', 1.0),
                  'n_sectors': n}
    else:
        params = {'save_params': False, 'n_sectors': n,
                  'yeet_factor': old.get('yeet_factor', 1.25),
                  'spline_len': old.get('spline_len', 30),
                  'ot_sector_begin': old.get('ot_sector_begin', 0.5)}
    for i in range(n):
        start = pts[i] if i == 0 else pts[i] + 1
        end = pts[i + 1]
        prev = old_secs.get((start, end), {})   # keep tuned values if the sector is unchanged
        if kind == 'speed':
            params['Sector%d' % i] = {'start': start, 'end': end,
                                      'scaling': prev.get('scaling', 1.0),
                                      'only_FTG': prev.get('only_FTG', False),
                                      'no_FTG': prev.get('no_FTG', False)}
        else:
            params['Overtaking_sector%d' % i] = {'start': start, 'end': end,
                                                 'ot_flag': prev.get('ot_flag', False)}
    root = {'speed_sector_tuner' if kind == 'speed' else 'ot_sector_tuner':
            {'ros__parameters': params}}

    if os.path.exists(path):
        bdir = os.path.join(d, 'backup')
        os.makedirs(bdir, exist_ok=True)
        stem = os.path.join(bdir, '%s.%s' % (SECTOR_FILES[kind][:-5], time.strftime('%Y%m%d_%H%M%S')))
        bk, k = stem + '.yaml', 1
        while os.path.exists(bk):
            k += 1
            bk = '%s_%d.yaml' % (stem, k)
        os.replace(path, bk)
    tmp = path + '.part'
    with open(tmp, 'w') as f:
        yaml.dump(root, f, sort_keys=False)
    os.replace(tmp, path)
    linked = os.path.exists(os.path.join(INSTALL_MAPS, map_name, SECTOR_FILES[kind]))
    RUNNER._append('[섹터 저장] maps/%s/%s — %d개 섹터 %s' % (
        map_name, SECTOR_FILES[kind], n, pts))
    return {'ok': True, 'n_sectors': n, 'points': pts, 'needs_build': not linked}


# ----------------------------------------------------------------- yaml params
# Edits scalar values IN PLACE, line by line, so the files' comments (tuning
# history like "#0.7->1.0->1.2") and layout survive. Every save is re-parsed
# with PyYAML and each changed key is checked to read back as the new value.
CONFIG_DIR = os.path.join(STACK_MASTER, 'config')
YAML_BACKUP_DIR = os.path.join(HERE, 'backups')
KEY_LINE = re.compile(r'^(?P<ind>[ ]*)(?P<key>[A-Za-z0-9_/*][A-Za-z0-9_.\-/*]*)[ ]*:(?P<rest>.*)$')


def _split_comment(rest):
    """'  1.2 #note' -> ('1.2', ' #note'); honours quotes."""
    q = None
    for i, ch in enumerate(rest):
        if q:
            if ch == q:
                q = None
        elif ch in '\'"':
            q = ch
        elif ch == '#' and (i == 0 or rest[i - 1] in ' \t'):
            return rest[:i].rstrip(), rest[len(rest[:i].rstrip()):]
    return rest.rstrip(), ''


# Sector yamls whose node re-reads its params live (parameter-event callback):
# while a race runs on that map, a save is also pushed with `ros2 param set`.
LIVE_FILES = {'speed_scaling.yaml': 'speed_sector_tuner', 'ot_sectors.yaml': 'ot_sector_tuner'}
LIVE_SKIP = {'n_sectors', 'save_params'}   # read once at start / triggers the node's own save


def live_target(fid):
    """Node name to push changes to, if fid is a sector yaml of the map being raced."""
    parts = fid.split('/')
    if len(parts) != 3 or parts[0] != 'map' or parts[2] not in LIVE_FILES:
        return None
    info = RUNNER.info
    if not (RUNNER.running() and info and info['job'] == 'race' and info['map'] == parts[1]):
        return None
    return LIVE_FILES[parts[2]]


def live_apply(node, items):
    """Push [(name, yaml value)] to a running node in one SetParameters call."""
    if not items:
        return []
    script = 'source %s && source %s && exec python3 %s %s %s' % (
        shlex.quote(ROS_SETUP), shlex.quote(WS_SETUP), shlex.quote(os.path.join(HERE, 'live_param_set.py')),
        shlex.quote(node), shlex.quote(json.dumps(items)))
    try:
        r = subprocess.run(['bash', '-c', script], capture_output=True, text=True, timeout=30)
        line = [l for l in r.stdout.splitlines() if l.startswith('[')]
        out = json.loads(line[-1]) if line else [
            {'name': n, 'ok': False, 'msg': (r.stderr.strip().splitlines() or ['실행 실패'])[-1][-200:]}
            for n, _ in items]
    except subprocess.TimeoutExpired:
        out = [{'name': n, 'ok': False, 'msg': 'timeout'} for n, _ in items]
    for (n, v), o in zip(items, out):
        o['value'] = v
        RUNNER._append('[실시간 적용] /%s %s=%s -> %s' % (
            node, n, v, '성공' if o['ok'] else '실패: ' + o['msg']))
    return out


def yaml_files(map_name):
    out = []
    if map_name and NAME_RE.match(map_name) and os.path.isdir(os.path.join(MAPS_DIR, map_name)):
        for fn in sorted(os.listdir(os.path.join(MAPS_DIR, map_name))):
            if fn.endswith('.yaml') and FILE_RE.match(fn[:-5] + '.png'):
                out.append({'id': 'map/%s/%s' % (map_name, fn), 'group': '맵: ' + map_name, 'name': fn})
    for root, dirs, files in os.walk(CONFIG_DIR):
        dirs[:] = sorted(d for d in dirs if not d.startswith('.'))
        for fn in sorted(files):
            if fn.endswith('.yaml'):
                rel = os.path.relpath(os.path.join(root, fn), CONFIG_DIR)
                out.append({'id': 'config/' + rel, 'group': '설정 (config/)', 'name': rel})
    return out


def yaml_path(fid):
    """Resolve a file id from yaml_files() to a path (never outside the allowed dirs)."""
    parts = fid.split('/')
    if parts[0] == 'map' and len(parts) == 3 and NAME_RE.match(parts[1]) and \
            parts[2].endswith('.yaml') and FILE_RE.match(parts[2][:-5] + '.png'):
        return os.path.join(MAPS_DIR, parts[1], parts[2]), os.path.join(MAPS_DIR, parts[1], 'backup')
    if parts[0] == 'config' and fid.endswith('.yaml') and \
            all(re.match(r'^[A-Za-z0-9_\-.]+$', x) and x not in ('.', '..') for x in parts[1:]):
        rel = '/'.join(parts[1:])
        return os.path.join(CONFIG_DIR, rel), os.path.join(YAML_BACKUP_DIR, 'config', os.path.dirname(rel))
    raise ValueError('잘못된 파일')


def _kind(v):
    if isinstance(v, bool):
        return 'bool'
    if isinstance(v, int):
        return 'int'
    if isinstance(v, float):
        return 'float'
    if isinstance(v, str):
        return 'str'
    if isinstance(v, list):
        return 'list'
    return None


def yaml_params(text):
    import yaml
    params, stack, comment_buf = [], [], []
    for n, line in enumerate(text.split('\n')):
        st = line.strip()
        if st.startswith('#'):
            comment_buf.append(st.lstrip('#').strip())
            continue
        if not st:
            comment_buf = []
            continue
        m = KEY_LINE.match(line)
        if not m:
            comment_buf = []
            continue
        ind, key = len(m.group('ind')), m.group('key')
        while stack and stack[-1][0] >= ind:
            stack.pop()
        val, cm = _split_comment(m.group('rest'))
        val = val.strip()
        path = [k for _, k in stack] + [key]
        if not val:
            stack.append((ind, key))
            comment_buf = []
            continue
        kind = None
        if val[0] not in '|>&*!':
            try:
                kind = _kind(yaml.safe_load(val))
            except Exception:  # noqa  (e.g. a flow list continued on the next lines)
                kind = None
        if kind:
            params.append({'line': n, 'path': '.'.join(path), 'keys': path, 'value': val, 'kind': kind,
                           'comment': (cm.strip().lstrip('#').strip() or ' '.join(comment_buf))[:300]})
        comment_buf = []
    return params


def yaml_read(fid):
    path, _ = yaml_path(fid)
    with open(path) as f:
        text = f.read()
    return {'file': fid, 'mtime': os.stat(path).st_mtime, 'params': yaml_params(text),
            'live': live_target(fid)}


def _lookup(d, keys):
    for k in keys:
        if not isinstance(d, dict) or k not in d:
            raise KeyError('.'.join(keys))
        d = d[k]
    return d


def yaml_write(fid, mtime, changes):
    import yaml
    path, bdir = yaml_path(fid)
    if abs(os.stat(path).st_mtime - float(mtime)) > 1e-6:
        raise RuntimeError('파일이 그 사이에 바뀌었습니다 — 다시 불러온 뒤 수정하세요')
    with open(path) as f:
        text = f.read()
    lines = text.split('\n')
    by_line = {p['line']: p for p in yaml_params(text)}
    expect = {}
    for c in changes:
        p = by_line.get(int(c.get('line', -1)))
        if p is None or p['path'] != c.get('path'):
            raise ValueError('줄 정보가 맞지 않습니다: %s' % c.get('path'))
        new = str(c.get('value', '')).strip()
        if not new or '\n' in new:
            raise ValueError('%s: 빈 값/여러 줄은 안 됩니다' % p['path'])
        try:
            nv = yaml.safe_load(new)
        except Exception:  # noqa
            raise ValueError('%s: YAML 값으로 읽을 수 없습니다: %s' % (p['path'], new))
        nk = _kind(nv)
        # Keep the ROS parameter type: a double param must stay a double.
        if p['kind'] == 'float' and nk == 'int':
            new, nv, nk = new + '.0', float(nv), 'float'
        if p['kind'] in ('int', 'float') and nk not in ('int', 'float'):
            raise ValueError('%s: 숫자를 넣어야 합니다 (입력: %s)' % (p['path'], new))
        if p['kind'] == 'int' and nk == 'float':
            raise ValueError('%s: 정수만 됩니다 (입력: %s)' % (p['path'], new))
        if p['kind'] == 'bool' and nk != 'bool':
            raise ValueError('%s: true / false 만 됩니다' % p['path'])
        if p['kind'] == 'list' and nk != 'list':
            raise ValueError('%s: [a, b, ...] 형태의 리스트여야 합니다' % p['path'])
        m = KEY_LINE.match(lines[p['line']])
        _, cm = _split_comment(m.group('rest'))
        lines[p['line']] = '%s%s: %s%s' % (m.group('ind'), m.group('key'), new, cm)
        expect[p['path']] = (nv, p['value'], new, p['keys'])
    new_text = '\n'.join(lines)
    try:
        parsed = yaml.safe_load(new_text)
        for k, (nv, _, _, keys) in expect.items():
            if _lookup(parsed, keys) != nv:
                raise ValueError(k)
    except Exception as e:  # noqa
        raise RuntimeError('저장 후 검증 실패 (%s) — 파일은 바꾸지 않았습니다' % e)
    os.makedirs(bdir, exist_ok=True)
    stem = os.path.join(bdir, '%s.%s' % (os.path.basename(path)[:-5], time.strftime('%Y%m%d_%H%M%S')))
    bk, k = stem + '.yaml', 1
    while os.path.exists(bk):
        k += 1
        bk = '%s_%d.yaml' % (stem, k)
    with open(bk, 'w') as f:
        f.write(text)
    tmp = path + '.part'
    with open(tmp, 'w') as f:
        f.write(new_text)
    os.replace(tmp, path)
    for k, (_, old, new, _) in expect.items():
        RUNNER._append('[YAML 수정] %s  %s: %s -> %s' % (fid, k, old, new))
    live, skipped = None, []
    node = live_target(fid)
    if node:
        items = []
        for k, (_, _, new, keys) in expect.items():
            if len(keys) > 2 and keys[0] == node and keys[1] == 'ros__parameters' and keys[2] not in LIVE_SKIP:
                items.append(('.'.join(keys[2:]), new))
            else:
                skipped.append(k)
        live = {'node': node, 'results': live_apply(node, items), 'skipped': skipped}
    return {'ok': True, 'changed': len(expect), 'backup': os.path.relpath(bk, STACK_MASTER),
            'mtime': os.stat(path).st_mtime, 'live': live}


# ----------------------------------------------------------------- http
class Handler(BaseHTTPRequestHandler):
    server_version = 'CarPanel/1.0'

    def log_message(self, fmt, *a):
        pass

    def _json(self, code, obj):
        body = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        n = int(self.headers.get('Content-Length') or 0)
        if n > MAX_UPLOAD:
            raise ValueError('파일이 너무 큽니다')
        return self.rfile.read(n) if n else b''

    def _guard(self, fn):
        try:
            fn()
        except (ValueError, RuntimeError) as e:
            self._json(400, {'error': str(e)})
        except FileNotFoundError as e:
            self._json(404, {'error': str(e)})
        except Exception as e:  # noqa
            self._json(500, {'error': '%s: %s' % (type(e).__name__, e)})

    def do_GET(self):
        self._guard(self._get)

    def do_POST(self):
        self._guard(self._post)

    def do_PUT(self):
        self._guard(self._put)

    def _get(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        parts = [unquote(p) for p in u.path.split('/') if p]
        if u.path == '/':
            with open(os.path.join(HERE, 'index.html'), 'rb') as f:
                body = f.read()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)
        elif u.path == '/api/status':
            self._json(200, RUNNER.status(int(q.get('since', ['0'])[0])))
        elif u.path == '/api/maps':
            self._json(200, {'maps': list_maps()})
        elif u.path == '/api/yaml/list':
            self._json(200, {'files': yaml_files(q.get('map', [''])[0])})
        elif u.path == '/api/yaml':
            self._json(200, yaml_read(q.get('file', [''])[0]))
        elif len(parts) == 4 and parts[:2] == ['api', 'maps'] and parts[3] == 'raceline':
            self._json(200, raceline(parts[2]))
        elif len(parts) == 5 and parts[:2] == ['api', 'maps'] and parts[3] == 'file':
            _, path = map_file(parts[2], parts[4])
            with open(path, 'rb') as f:
                data = f.read()
            self.send_response(200)
            self.send_header('Content-Type', 'image/png')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            if q.get('download'):
                self.send_header('Content-Disposition', 'attachment; filename="%s"' % parts[4])
            self.end_headers()
            self.wfile.write(data)
        else:
            self._json(404, {'error': 'not found'})

    def _post(self):
        u = urlparse(self.path)
        parts = [unquote(p) for p in u.path.split('/') if p]
        req = json.loads(self._body() or b'{}')
        if u.path == '/api/run':
            RUNNER.start(req.get('job'), req.get('map', '').strip(), req.get('opts') or {})
            self._json(200, {'ok': True})
        elif u.path == '/api/stop':
            self._json(200, {'ok': True, 'stopped': RUNNER.stop()})
        elif u.path == '/api/save_map':
            save_map()
            self._json(200, {'ok': True})
        elif u.path == '/api/yaml':
            self._json(200, yaml_write(req.get('file', ''), req.get('mtime', 0), req.get('changes') or []))
        elif len(parts) == 4 and parts[:2] == ['api', 'maps'] and parts[3] == 'sectors':
            self._json(200, save_sectors(parts[2], req.get('kind'), req.get('points') or []))
        else:
            self._json(404, {'error': 'not found'})

    def _put(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        parts = [unquote(p) for p in u.path.split('/') if p]
        if len(parts) == 5 and parts[:2] == ['api', 'maps'] and parts[3] == 'file':
            code, obj = upload_png(parts[2], parts[4], self._body(), bool(q.get('force')))
            self._json(code, obj)
        else:
            self._json(404, {'error': 'not found'})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--host', default='0.0.0.0')
    a = ap.parse_args()
    srv = ThreadingHTTPServer((a.host, a.port), Handler)
    srv.daemon_threads = True
    print('Car panel: http://<차IP>:%d  (maps: %s)' % (a.port, MAPS_DIR), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        RUNNER.stop()


if __name__ == '__main__':
    main()
