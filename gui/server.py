#!/usr/bin/env python3
"""Local-only JSND operations console. No ROS drive-command publisher."""
import argparse
import fcntl
import hashlib
import hmac
import io
import json
import math
import os
from pathlib import Path
import re
import secrets
import shutil
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

ROOT = Path(__file__).resolve().parent.parent
RUN = ROOT / ".run"
MAP_SRC = ROOT / "stack_master/maps"
MAP_INST = ROOT / "install/stack_master/share/stack_master/maps"
MPC_SRC = ROOT / "stack_master/config/mpc.yaml"
MPC_INST = ROOT / "install/stack_master/share/stack_master/config/mpc.yaml"
NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}\Z")
NUMBER = re.compile(r"^(    )(mpc_[a-z_0-9]+):[ \t]*([-+0-9.eE]+)([ \t]*(?:#.*)?)$", re.M)
FIELDS = {
    "mpc_q_position": ("위치 오차 Q", 0, 1000),
    "mpc_q_heading": ("방향 오차 Q", 0, 1000),
    "mpc_q_speed": ("속도 / 진행 보상 Q", 0, 1000),
    "mpc_r_steer": ("조향 입력 R", 0, 1000),
    "mpc_r_rate": ("조향 변화율 R", 0, 1000),
    "mpc_r_accel": ("가속 입력 R", 0, 1000),
    "mpc_terminal_scale": ("종단 가중치", 0, 100),
    "mpc_horizon": ("예측 스텝 N", 5, 30),
    "mpc_preview_dt": ("예측 시간 간격 (s)", .01, .3),
    "mpc_max_speed_mps": ("MPC 속도 상한 (m/s)", .1, 7),
    "mpc_max_accel_mps2": ("가속 상한 (m/s²)", .1, 5),
    "mpc_max_decel_mps2": ("감속 상한 (m/s²)", .1, 2.5),
    "mpc_max_lateral_accel_mps2": ("횡가속 상한 (m/s²)", .1, 4.5),
    "mpc_lateral_plan_fraction": ("횡가속 계획 비율", .1, 1),
    "mpc_brake_lead_s": ("제동 선행 시간 (s)", 0, .5),
    "mpc_speed_response_tau_s": ("속도 응답 시정수 (s)", .05, 1),
}
CORE = ("mapping", "waypoint", "race", "sim")
LIVE = ("mapping", "race")
PATH_FILES = ("global_waypoints.json", "speed_scaling.yaml", "ot_sectors.yaml")
JOBS = {}
LOCK = threading.RLock()
TOKEN = secrets.token_urlsafe(32)

def map_name(name):
    if not isinstance(name, str) or not NAME.fullmatch(name) or name in (".", ".."):
        raise ValueError("맵 이름은 영문·숫자로 시작, 최대 64자 (._- 허용).")
    return name

def safe_file(path):
    # Symlink-install legitimately points into the repository, never outside.
    if not path.resolve().is_relative_to(ROOT.resolve()):
        raise ValueError("저장소 외부 경로는 사용할 수 없습니다.")
    return path

def map_path(base, name):
    return safe_file(base / map_name(name))

def exists(path):
    return path.is_file() and path.stat().st_size > 0

def map_info(name):
    src = map_path(MAP_SRC, name)
    inst = map_path(MAP_INST, name)
    files = [name+".png", name+".yaml", name+".pbstream", *PATH_FILES]
    return {"name": name, "files": {f: exists(src/f) or exists(inst/f) for f in files},
            "runtime_map": all(exists(inst/(name+e)) for e in (".png", ".yaml")),
            "runtime_path": all(exists(inst/f) for f in PATH_FILES),
            "source_map": all(exists(src/(name+e)) for e in (".png", ".yaml"))}

def all_maps():
    names = set()
    for base in (MAP_SRC, MAP_INST):
        if base.is_dir():
            for p in base.iterdir():
                if p.is_dir() and NAME.fullmatch(p.name):
                    names.add(p.name)
    return [map_info(n) for n in sorted(names)]

def active(job):
    return job in JOBS and JOBS[job]["proc"].poll() is None

def external_managed():
    """Block mixing GUI and manually started stacks, including stale GUI sessions."""
    result = []
    for f in RUN.glob("*.pid"):
        try:
            pid = int(f.read_text().strip())
            if pid <= 1:
                continue
            os.kill(pid, 0)
        except (OSError, ValueError):
            continue
        if not active(f.stem):
            result.append(f.stem)
    return result

def job_cmd(script, *args):
    return ["bash", str(ROOT/script), *args]

def ros_cmd(*args):
    # Use the same ROS and install overlay as the runtime scripts after a build.
    return ["bash", "-c", 'source "$1/scripts/common.sh"; source_ros; shift; exec "$@"',
            "jsnd-ros", str(ROOT), *args]

def launch_stack(name, *args):
    return ["bash", "-c", 'source "$1/scripts/common.sh"; source_ros; shift; run_stack "$@"',
            "jsnd-stack", str(ROOT), name, *args]

def start(name, cmd, map_id=None):
    if active(name):
        raise ValueError(f"{name} 이미 실행 중")
    RUN.mkdir(exist_ok=True)
    log = RUN / (f"gui-{name}.log")
    with log.open("w", encoding="utf-8") as f:
        f.write("$ " + " ".join(cmd) + "\n")
        f.flush()
        proc = subprocess.Popen(cmd, cwd=ROOT, stdin=subprocess.DEVNULL,
                                stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    JOBS[name] = {"proc":proc,"log":log,"map":map_id,"started":time.time()}
    return {"message":f"{name} 실행 요청 (PID {proc.pid})"}

def stop(name):
    if active(name):
        # Wrapper scripts handle SIGTERM and stop their own setsid ROS group.
        os.killpg(JOBS[name]["proc"].pid, signal.SIGTERM)

def tail(path, limit=24000):
    if not path.exists():
        return ""
    with path.open("rb") as f:
        f.seek(max(0, path.stat().st_size-limit))
        return f.read().decode("utf-8", errors="replace")

def idle():
    if any(active(k) for k in JOBS):
        raise ValueError("실행 중인 작업을 종료한 다음 변경하세요.")
    if external_managed():
        raise ValueError("다른 터미널에서 실행한 스택을 먼저 정차·종료하세요.")

def require_built():
    if not (ROOT/"install/setup.bash").is_file():
        raise ValueError("먼저 빌드를 실행하세요.")

def require_confirm(data):
    if data.get("confirm") is not True:
        raise ValueError("현장 확인이 필요합니다.")

def sync_map(name):
    src, inst = map_path(MAP_SRC,name), map_path(MAP_INST,name)
    if not inst.is_dir():
        return
    src.mkdir(parents=True,exist_ok=True)
    pending=[]
    for f in [name+".png", name+".yaml", name+".pbstream", name+"_raw.png", *PATH_FILES]:
        a,b=safe_file(inst/f),safe_file(src/f)
        if exists(a) and a.resolve()!=b.resolve():
            if exists(b) and a.read_bytes()!=b.read_bytes():
                raise ValueError(f"{name}/{f}: 소스와 install 내용이 다릅니다. 덮어쓰지 않았습니다.")
            if not exists(b):
                pending.append((a,b))
    for a,b in pending:
        shutil.copy2(a,b)

def atomic_text(path, content):
    path = safe_file(path).resolve()
    tmp = path.with_name(path.name+".gui-tmp")
    tmp.write_text(content, encoding="utf-8")
    os.replace(tmp,path)

def config():
    text = MPC_SRC.read_text(encoding="utf-8")
    found = {m.group(2):float(m.group(3)) for m in NUMBER.finditer(text)}
    return {"fields":[{"key":k,"label":label,"min":lo,"max":hi,"value":found[k]}
                      for k,(label,lo,hi) in FIELDS.items() if k in found],
            "revision":hashlib.sha256(text.encode()).hexdigest()}

def update_config(data):
    idle()
    original=MPC_SRC.read_text(encoding="utf-8")
    if data.get("revision")!=hashlib.sha256(original.encode()).hexdigest():
        raise ValueError("설정 파일이 변경되었습니다. 다시 불러오세요.")
    changes=data.get("values",{})
    if not isinstance(changes,dict) or not changes or not set(changes)<=set(FIELDS):
        raise ValueError("잘못된 설정 항목")
    for key,v in changes.items():
        lo,hi=FIELDS[key][1:]
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or not lo<=v<=hi:
            raise ValueError(f"{key}: 허용 범위 {lo}~{hi}")
        if key=="mpc_horizon" and int(v)!=v:
            raise ValueError("horizon은 정수입니다.")
        if len(re.findall(r"^    "+re.escape(key)+r":",original,re.M))!=1:
            raise ValueError(f"설정 항목을 안전하게 수정할 수 없습니다: {key}")
    def sub(m):
        k=m.group(2)
        if k not in changes:
            return m.group(0)
        val=str(int(changes[k])) if k=="mpc_horizon" else str(float(changes[k]))
        return m.group(1)+k+": "+val+m.group(4)
    updated=NUMBER.sub(sub,original)
    # Retain all comments and other original values.
    for key,v in changes.items():
        if not any(m.group(2)==key and float(m.group(3))==v for m in NUMBER.finditer(updated)):
            raise ValueError(f"수정 실패: {key}")
    atomic_text(MPC_SRC,updated)
    if MPC_INST.is_file() and MPC_INST.resolve()!=MPC_SRC.resolve():
        atomic_text(MPC_INST,updated)
    return {"message":"MPC 설정 저장 완료. 다음 스택 실행부터 적용됩니다."}

def map_image(name, clean=False, radius=1):
    # Map cleanup never turns occupied/unknown cells into free cells.
    # Keep all original obstacle pixels and only fill small free gaps.
    src,inst=map_path(MAP_SRC,name),map_path(MAP_INST,name)
    candidates=[src/(name+"_raw.png"),inst/(name+"_raw.png"),src/(name+".png"),inst/(name+".png")] if clean else [src/(name+".png"),inst/(name+".png")]
    p=next((safe_file(x) for x in candidates if exists(x)),None)
    if p is None:
        raise ValueError("저장된 PNG가 없습니다.")
    if not clean:
        return p.read_bytes()
    from PIL import Image
    import numpy as np
    from scipy.ndimage import binary_closing
    if not 1<=radius<=3:
        raise ValueError("정리 반경은 1~3 px")
    img=np.asarray(Image.open(p).convert("L")).copy()
    occupied=img<65
    closed=binary_closing(occupied,structure=np.ones((2*radius+1,2*radius+1),dtype=bool))
    img[closed & (img>=250)]=0
    out=io.BytesIO()
    Image.fromarray(img).save(out,format="PNG")
    return out.getvalue()

def apply_cleanup(data):
    idle()
    require_confirm(data)
    n=map_name(data.get("map"))
    s,i=map_path(MAP_SRC,n),map_path(MAP_INST,n)
    if any(exists(base/f) for base in (s,i) for f in PATH_FILES):
        raise ValueError("기존 레이싱라인이 있는 맵은 정리하지 않습니다. 새 맵에서 먼저 정리하세요.")
    sync_map(n)
    s.mkdir(parents=True,exist_ok=True)
    current=s/(n+".png")
    if not exists(current):
        raise ValueError("맵 PNG가 없습니다.")
    payload=map_image(n,True,int(data.get("radius",1)))
    raw=s/(n+"_raw.png")
    if not raw.exists():
        shutil.copy2(current,raw)
    for p in {current.resolve(),(i/(n+".png")).resolve()}:
        if p.parent.exists():
            safe_file(p)
            tmp=p.with_name(p.name+".gui-tmp")
            tmp.write_bytes(payload)
            os.replace(tmp,p)
    return {"message":"정리 적용 완료. 원본 PNG는 _raw.png로 1회 보존했습니다."}

def action(data):
    kind=data.get("action")
    if kind=="config":
        return update_config(data)
    if kind=="clean":
        return apply_cleanup(data)
    if kind=="build":
        idle()
        for m in all_maps():
            if m["runtime_map"]:
                sync_map(m["name"])
        return start("build",["colcon","build","--symlink-install","--parallel-workers","2"])
    if kind=="setup":
        idle()
        require_confirm(data)
        for m in all_maps():
            if m["runtime_map"]:
                sync_map(m["name"])
        return start("setup",job_cmd("setup.sh"))
    if kind=="sync":
        idle()
        sync_map(map_name(data.get("map")))
        return {"message":"소스 맵 보존 완료 (기존 파일 덮어쓰기 없음)."}
    if kind=="stop":
        require_confirm(data)
        # Do not kill the firmware or imply braking. Operator must confirm standstill.
        for k in list(JOBS):
            stop(k)
        return {"message":"관리 중인 프로세스에 종료 신호를 보냈습니다. 종료 상태를 확인하세요."}
    if kind=="stop_job":
        name=data.get("job")
        if name not in JOBS:
            raise ValueError("알 수 없는 작업")
        if name in (*LIVE,"joy"):
            require_confirm(data)
        stop(name)
        if name=="mapping":
            stop("joy")
        return {"message":f"{name} 종료 요청"}
    if kind in ("reset","estop","status"):
        require_built()
        if not any(active(k) for k in (*LIVE,"sim")):
            raise ValueError("GUI에서 실행 중인 주행/매핑 스택이 없습니다.")
        if kind=="reset":
            require_confirm(data)
            cmd=ros_cmd("timeout","12s","ros2","service","call","/simple_mux/reset_estop","std_srvs/srv/Trigger","{}")
        elif kind=="estop":
            cmd=ros_cmd("timeout","8s","ros2","topic","pub","--once","/simple_mux/estop","std_msgs/msg/Bool","{data: true}")
        else:
            cmd=ros_cmd("timeout","8s","ros2","topic","echo","--once","/simple_mux/active_host")
        return start(kind,cmd)
    require_built()
    if external_managed():
        raise ValueError("GUI 외부 관리 프로세스가 있습니다. 먼저 정차·종료하세요.")
    if any(active(k) for k in ("build","setup")):
        raise ValueError("빌드 또는 설치가 실행 중입니다.")
    if kind in ("rviz","record"):
        if not any(active(k) for k in CORE):
            raise ValueError("먼저 스택을 실행하세요.")
        return start(kind,job_cmd(kind+".sh"))
    n=map_name(data.get("map"))
    m=map_info(n)
    if kind=="save_map":
        require_confirm(data)
        if not active("mapping") or JOBS["mapping"]["map"]!=n:
            raise ValueError("현재 매핑과 같은 이름을 선택하세요.")
        if JOBS["mapping"].get("save_requested"):
            raise ValueError("이번 매핑의 저장 요청은 이미 전송되었습니다.")
        result=start("save_map",["timeout","30s",*job_cmd("save_map.sh",n)])
        JOBS["mapping"]["save_requested"]=True
        return result
    if kind not in CORE:
        raise ValueError("허용되지 않은 작업")
    if any(active(k) for k in (*CORE,"joy","save_map","reset","estop","status","rviz","record")):
        raise ValueError("기존 모드와 보조 작업을 모두 종료한 다음 실행하세요.")
    if kind=="mapping":
        require_confirm(data)
        if map_path(MAP_SRC,n).exists() or map_path(MAP_INST,n).exists():
            raise ValueError("이미 존재하는 맵 이름입니다. 새 이름을 사용하세요.")
        start("joy",launch_stack("joy","ros2","run","joy","joy_node","--ros-args","-p","autorepeat_rate:=20.0"),n)
        try:
            return start(kind,job_cmd("mapping.sh",n),n)
        except Exception:
            stop("joy")
            raise
    if not m["runtime_map"]:
        raise ValueError("install에 PNG/YAML가 없습니다. 맵 저장/보존 후 빌드하세요.")
    if kind=="waypoint":
        return start(kind,job_cmd("waypoint.sh",n),n)
    if not m["runtime_path"]:
        raise ValueError("웨이포인트 및 두 sector YAML을 먼저 생성하세요.")
    if kind=="race":
        require_confirm(data)
    if not MPC_INST.is_file() or MPC_SRC.read_bytes()!=MPC_INST.read_bytes():
        raise ValueError("소스와 설치 MPC 설정이 다릅니다. 먼저 빌드하세요.")
    return start(kind,job_cmd(kind+".sh",n),n)

def status(selected=None):
    return {"built":(ROOT/"install/setup.bash").is_file(),"ros":os.environ.get("ROS_DISTRO","미설정"),
            "domain":os.environ.get("ROS_DOMAIN_ID","미설정"),"maps":all_maps(),
            "external":external_managed(),
            "jobs":{k:{"running":active(k),"code":v["proc"].poll(),"map":v["map"],
                       "save_requested":v.get("save_requested",False)}
                    for k,v in JOBS.items()},
            "log":tail(JOBS[selected]["log"]) if selected in JOBS else "",
            "live":any(active(k) for k in LIVE)}

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass
    def allowed_host(self):
        return self.headers.get("Host") in {f"127.0.0.1:{self.server.server_port}",f"localhost:{self.server.server_port}"}
    def respond(self, code, content, mime="application/json; charset=utf-8"):
        if isinstance(content,dict):
            content=json.dumps(content,ensure_ascii=False).encode()
        elif isinstance(content,str):
            content=content.encode()
        self.send_response(code)
        self.send_header("Content-Type",mime)
        self.send_header("Content-Length",str(len(content)))
        self.send_header("Cache-Control","no-store")
        self.send_header("X-Content-Type-Options","nosniff")
        self.send_header("X-Frame-Options","DENY")
        self.send_header("Referrer-Policy","no-referrer")
        self.send_header("Content-Security-Policy","default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src 'self' blob:; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        try:self.wfile.write(content)
        except BrokenPipeError:pass
    def do_GET(self):
        if not self.allowed_host():
            return self.respond(403,{"error":"로컬 호스트에서만 접속 가능"})
        u=urlparse(self.path); q=parse_qs(u.query)
        try:
            with LOCK:
                if u.path=="/":
                    page=(ROOT/"gui/index.html").read_text().replace("__SESSION_TOKEN__",TOKEN)
                    return self.respond(200,page,"text/html; charset=utf-8")
                if u.path=="/api/state":
                    return self.respond(200,status(q.get("log",[""])[0]))
                if u.path=="/api/config":
                    return self.respond(200,config())
                if u.path=="/api/map":
                    return self.respond(200,map_image(q.get("name",[""])[0],q.get("clean",["0"])[0]=="1",int(q.get("radius",["1"])[0])),"image/png")
            return self.respond(404,{"error":"Not found"})
        except Exception as e:
            return self.respond(400,{"error":str(e)})
    def do_POST(self):
        if not self.allowed_host() or self.headers.get("Origin") not in {f"http://127.0.0.1:{self.server.server_port}",f"http://localhost:{self.server.server_port}"} or not hmac.compare_digest(self.headers.get("X-JSND-Token",""),TOKEN):
            return self.respond(403,{"error":"허용되지 않은 요청"})
        try:
            length=int(self.headers.get("Content-Length","0"))
            if not 0<length<=25000:
                raise ValueError("잘못된 요청 크기")
            data=json.loads(self.rfile.read(length))
            with LOCK:
                result=action(data)
            return self.respond(200,result)
        except Exception as e:
            return self.respond(400,{"error":str(e)})

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--port",type=int,default=8765)
    args=parser.parse_args()
    RUN.mkdir(exist_ok=True)
    with (RUN/"gui.lock").open("w") as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise SystemExit("GUI가 이미 실행 중입니다.")
        http=ThreadingHTTPServer(("127.0.0.1",args.port),Handler)
        print(f"JSND MPC Console: http://127.0.0.1:{args.port}",flush=True)
        print("브라우저를 닫아도 스택은 계속 실행됩니다. 종료 전 차량 정차 및 구동 차단.",flush=True)
        try:http.serve_forever()
        except KeyboardInterrupt:pass
        finally:
            http.server_close()
            if any(active(k) for k in LIVE):
                print("실차 스택은 종료하지 않았습니다. 조이스틱 A로 정차·구동 차단 후 ./stop.sh 실행.",flush=True)
            else:
                for k in list(JOBS):stop(k)

if __name__=="__main__":
    main()
