import rosbag2_py,sys,collections
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/tracking/obstacles']))
ty={t.name:t.type for t in r.get_all_topics_and_types()}; C=get_message(ty['/tracking/obstacles'])
c=collections.Counter(); first=None; ex={}
while r.has_next():
    _,d,t=r.read_next(); m=deserialize_message(d,C)
    for o in m.obstacles:
        k=(round(o.s_center*2)/2, round(o.d_center,1), o.is_static); c[k]+=1; ex.setdefault(k,(o.id,round(o.size,2),round(o.vs,2)))
for k,v in c.most_common(12): print(k,v,ex[k])
