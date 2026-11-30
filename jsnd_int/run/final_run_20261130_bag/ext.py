import rosbag2_py, json, pickle, math, sys
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag=sys.argv[1]
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag,storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
types={t.name:t.type for t in r.get_all_topics_and_types()}
skip={'/scan','/tracking/obstacles','/controller/mpc_predicted_path','/state_machine/trailing_target'}
cls={k:get_message(v) for k,v in types.items()}
D={}
def st(h): return h.stamp.sec+h.stamp.nanosec*1e-9
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
while r.has_next():
    t,d,ts=r.read_next(); tb=ts*1e-9
    if t in skip:
        if t=='/scan':
            m=deserialize_message(d,cls[t]); D.setdefault(t,[]).append((tb,st(m.header)))
        continue
    m=deserialize_message(d,cls[t]); ty=types[t]
    if ty=='std_msgs/msg/String':
        v=m.data
        if t in('/controller/mpc_diagnostics','/state_machine/debug'):
            try: v=json.loads(v)
            except: pass
            if t=='/state_machine/debug':
                v={k:v.get(k) for k in('state','cur_s','cur_d','cur_vs','n_obs','local_first_s','local_n','start_gap_m','planner_diag')}
        D.setdefault(t,[]).append((tb,v))
    elif ty in('std_msgs/msg/Float32','std_msgs/msg/Float64'):
        D.setdefault(t,[]).append((tb,m.data))
    elif ty=='nav_msgs/msg/Odometry':
        p=m.pose.pose; tw=m.twist.twist
        D.setdefault(t,[]).append((tb,st(m.header),p.position.x,p.position.y,yaw(p.orientation),tw.linear.x,tw.linear.y,tw.angular.z))
    elif ty=='ackermann_msgs/msg/AckermannDriveStamped':
        a=m.drive; D.setdefault(t,[]).append((tb,st(m.header),a.speed,a.steering_angle,a.acceleration,a.steering_angle_velocity,a.jerk))
    elif ty=='vesc_msgs/msg/VescStateStamped':
        s=m.state; D.setdefault(t,[]).append((tb,s.speed,s.current_motor,s.current_input,s.duty_cycle,s.voltage_input))
    elif ty=='sensor_msgs/msg/Imu':
        D.setdefault(t,[]).append((tb,m.angular_velocity.z,m.linear_acceleration.x))
    elif ty=='f110_msgs/msg/WpntArray':
        w=m.wpnts
        if t=='/global_waypoints': D.setdefault(t,[]).append((tb,len(w)))
        else: D.setdefault(t,[]).append((tb,len(w),w[0].s_m if w else None,w[0].vx_mps if w else None,w[0].d_m if w else None, max((x.vx_mps for x in w),default=None)))
    elif ty=='f110_msgs/msg/LapData':
        D.setdefault(t,[]).append((tb,m.lap_count,m.lap_time))
    elif ty=='f110_msgs/msg/BehaviorStrategy':
        D.setdefault(t,[]).append((tb,len(m.local_wpnts)))
pickle.dump(D,open('d.pkl','wb'))
print({k:len(v) for k,v in D.items()})
