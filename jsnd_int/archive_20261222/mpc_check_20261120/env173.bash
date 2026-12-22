# Read-only observer environment for the running MPC bench (domain 173, loopback).
B=$HOME/JSND_MPC/mpc-build.WFANmz
source /opt/ros/jazzy/setup.bash
source $HOME/JSND/install/local_setup.bash
source $B/venv/bin/activate
source $B/install/local_setup.bash
export ROS_DOMAIN_ID=173 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
unset ROS_LOCALHOST_ONLY
export CYCLONEDDS_URI=file://$B/install/mpc_vehicle/share/mpc_vehicle/config/cyclonedds_vehicle_localhost.xml
