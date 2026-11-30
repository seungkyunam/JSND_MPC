import rosbag2_py,sys,collections,yaml,math
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
M=sys.argv[2]; y=yaml.safe_load(open(M+'/11_30_1.yaml')); im=Image.open(M+'/'+y['image']).convert('L'); W,H=im.size; px=im.load()
res=y['resolution']; ox,oy=y['origin'][:2]
def wall_dist(x,yy):
    cx=int((x-ox)/res); cy=H-1-int((yy-oy)/res); best=9
    R=int(0.6/res)
    for i in range(-R,R+1):
        for j in range(-R,R+1):
            u,v=cx+i,cy+j
            if 0<=u<W and 0<=v<H and px[u,v]<100: best=min(best,math.hypot(i,j)*res)
    return best
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/tracking/obstacles'])); C=get_message('f110_msgs/msg/ObstacleArray')
acc=collections.defaultdict(list)
while r.has_next():
    _,d,t=r.read_next(); m=deserialize_message(d,C)
    for o in m.obstacles: acc[(round(o.s_center*2)/2,round(o.d_center,1))].append((o.x_m,o.y_m))
for k,v in sorted(acc.items(),key=lambda kv:-len(kv[1]))[:8]:
    x=sum(a for a,_ in v)/len(v); yy=sum(b for _,b in v)/len(v)
    print(k,len(v),'xy=(%.2f,%.2f) nearest_wall=%.2f m'%(x,yy,wall_dist(x,yy)))
