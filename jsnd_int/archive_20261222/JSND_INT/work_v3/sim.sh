#!/bin/bash
# sim.sh <controller_pkg_dir> <lap_sim args...>  (offline only, no ROS graph)
D=$(realpath "$1"); shift
source /opt/ros/jazzy/setup.bash; source ~/JSND_INT/install/setup.bash
export PYTHONPATH=$D:~/JSND_INT/pydeps:$PYTHONPATH OPENBLAS_NUM_THREADS=1
cd ~/JSND_INT/work_v3 && python3 lap_sim.py "$@" 2>&1 | grep '^{' | python3 -c "import json,sys
for l in sys.stdin: d=json.loads(l); d.pop('binding_layer_pct',None); d.pop('sim_time',None); print(d)"
