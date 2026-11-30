import rosbag2_py,sys,collections
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/tracking/obstacles'])); C=get_message('f110_msgs/msg/ObstacleArray')
G=collections.defaultdict(list)
while r.has_next():
    _,d,t=r.read_next(); m=deserialize_message(d,C)
    for o in m.obstacles: G[o.id].append((o.s_center,o.d_center,o.size,o.d_var,o.s_var,o.is_visible))
for i,v in sorted(G.items(),key=lambda kv:-len(kv[1]))[:14]:
    sz=sorted(x[2] for x in v); n=len(v)
    print('id%3d n=%4d s=%.1f d=%+.2f size p10/50/90=%.2f/%.2f/%.2f  >0.45:%3.0f%% vis:%3.0f%% dvar=%.4f'%(i,n,v[n//2][0],v[n//2][1],sz[n//10],sz[n//2],sz[n*9//10],100*sum(x>0.45 for x in sz)/n,100*sum(x[5] for x in v)/n,sorted(x[3] for x in v)[n//2]))
