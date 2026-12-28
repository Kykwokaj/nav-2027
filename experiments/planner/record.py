import sys,numpy as np,rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
rclpy.init(); n=Node('rec'); R=[]
n.create_subscription(TwistStamped,'/cmd_vel',lambda m:R.append((m.twist.linear.x,m.twist.linear.y)),50)
try: rclpy.spin(n)
except BaseException: pass
a=np.array(R); np.save(sys.argv[1],a); d=np.hypot(*np.diff(a,axis=0).T); on=np.hypot(*a[1:].T)>.05
print('commands',len(a),'dcmd mm/s while driving p50 %.0f p95 %.0f'%tuple(1e3*np.percentile(d[on],[50,95])))
