import rosbag2_py,sys,pickle,bisect,math
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
D=pickle.load(open(sys.argv[2]+'/d.pkl','rb')); T0=D['/simple_mux/active_host'][0][0]
F=D['/car_state/odom_frenet']; FT=[x[0] for x in F]; O=D['/car_state/odom']; OT=[x[0] for x in O]
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/tracking/obstacles']))
C=get_message('f110_msgs/msg/ObstacleArray'); last=None
while r.has_next():
    _,d,t=r.read_next(); t*=1e-9; m=deserialize_message(d,C)
    key=tuple(sorted((o.id,round(o.s_center,1),round(o.d_center,1)) for o in m.obstacles))
    if key!=last:
        f=F[max(bisect.bisect_right(FT,t)-1,0)]; o=O[max(bisect.bisect_right(OT,t)-1,0)]
        print('%6.2f car s=%5.2f d=%+.2f v=%.2f wz=%+.2f | %s'%(t-T0,f[2],f[3],o[5],o[7],key)); last=key
