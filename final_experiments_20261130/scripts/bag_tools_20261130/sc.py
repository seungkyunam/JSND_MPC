import rosbag2_py,sys,math,bisect,pickle
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
D=pickle.load(open(sys.argv[2]+'/d.pkl','rb')); T0=D['/simple_mux/active_host'][0][0]
P=D['/pf/pose/odom']; PT=[x[0] for x in P]
want=[float(x) for x in sys.argv[3].split(',')]; targets=[(9.2,-0.2),(8.5,-0.2),(2.6,1.5)]
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/global_waypoints','/scan']))
GW=None; done=set()
while r.has_next():
    tp,d,t=r.read_next(); t=t*1e-9-T0
    if tp=='/global_waypoints' and GW is None:
        m=deserialize_message(d,get_message('f110_msgs/msg/WpntArray')); GW=[(w.s_m,w.x_m,w.y_m,w.psi_rad,w.d_left,w.d_right) for w in m.wpnts]; continue
    if tp!='/scan' or GW is None: continue
    for w in want:
        if w in done or t<w: continue
        done.add(w); m=deserialize_message(d,get_message('sensor_msgs/msg/LaserScan'))
        p=P[bisect.bisect_right(PT,t+T0)-1]; px,py,pyaw=p[2],p[3],p[4]
        for (s,dd) in targets:
            g=min(GW,key=lambda g:abs(g[0]-s)); ox=g[1]-dd*math.sin(g[3]+math.pi/2)*-1; oy=g[2]+dd*math.cos(g[3]+math.pi/2)*-1
            # normal = psi+pi/2 (left positive)
            nx,ny=-math.sin(g[3]),math.cos(g[3]); ox,oy=g[1]+dd*nx,g[2]+dd*ny
            # try both psi conventions
            res=[]
            for (qx,qy) in [(ox,oy),(g[1]+dd*math.cos(g[3]+math.pi),g[2]+dd*math.sin(g[3]+math.pi))]:
                dx,dy=qx-px,qy-py; rng=math.hypot(dx,dy); b=math.atan2(dy,dx)-pyaw; b=(b+math.pi)%(2*math.pi)-math.pi
                i=int(round((b-m.angle_min)/m.angle_increment))
                if 0<=i<len(m.ranges):
                    win=[m.ranges[j] for j in range(max(0,i-6),min(len(m.ranges),i+7))]
                    res.append('exp %.2f scan_min %.2f'%(rng,min(win)))
                else: res.append('out_of_fov')
            print('t=%.2f obs(s=%.1f,d=%+.1f) dl=%.2f dr=%.2f -> %s'%(w,s,dd,g[4],g[5],res))
