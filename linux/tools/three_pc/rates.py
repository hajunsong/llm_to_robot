import rclpy, time, sys
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
D=float(sys.argv[1]) if len(sys.argv)>1 else 10
rclpy.init(); n=Node('rate_probe'); c={}
def sub(t,T):
    c[t]=0
    def cb(m,t=t): c[t]+=1
    n.create_subscription(T,t,cb,qos_profile_sensor_data)
for t in ['/camera/camera/color/image_raw','/camera/camera/aligned_depth_to_color/image_raw','/fixed_camera/color/image_raw','/fixed_camera/aligned_depth_to_color/image_raw','/dsr01/mj/d435/overview/color']: sub(t,Image)
sub('/dsr01/mj/joint_states',JointState)
t0=time.time()
while time.time()-t0<2: rclpy.spin_once(n,timeout_sec=0.05)
for k in c: c[k]=0
t0=time.time()
while time.time()-t0<D: rclpy.spin_once(n,timeout_sec=0.05)
el=time.time()-t0
for k,v in c.items(): print("%-50s %.1f Hz"%(k,v/el))
