import csv
import math
import time
from pathlib import Path
from datetime import datetime
import matplotlib.pyplot as plt

SOURCES = [
    ('Encoder', '/odom_enc', '#d35400'),
    ('Encoder + IMU', '/odom', '#008660'),
    ('Encoder + IMU + Visual Odometry', '/test/odom_fused', '#1555bc')
]

def relative(origin, pose):
    x0, y0, a = origin
    x, y, b = pose
    c, s = math.cos(a), math.sin(a)
    return (c*(x-x0)+s*(y-y0), -s*(x-x0)+c*(y-y0),
            math.degrees(math.atan2(math.sin(b-a), math.cos(b-a))))

def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.executors import ExternalShutdownException
    from nav_msgs.msg import Odometry
    rclpy.init()
    node = rclpy.create_node('plot_odometry')
    folder = Path.home()/'Autonomous-Wheelchair'/'results'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    f = (folder/'odometry.csv').open('w', newline='', buffering=1)
    out = csv.writer(f)
    out.writerow(['method','sec','nanosec','x_m','y_m','yaw_deg'])
    fig, ax = plt.subplots(figsize=(10,7),layout='constrained')
    ax.set(xlabel='X (m)',ylabel='Y (m)')
    ax.set_aspect('equal',adjustable='datalim')
    ax.grid(alpha=0.3)
    series = {}
    origins = {}
    seen = {}
    def receive(msg, name):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not all(map(math.isfinite,(p.x,p.y,q.x,q.y,q.z,q.w))): return
        if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > .05: return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        pose = p.x,p.y,yaw
        x,y,h = relative(origins.setdefault(name,pose),pose)
        seen[name] = time.monotonic()
        xs,ys,_,_ = series[name]
        xs.append(x)
        ys.append(y)
        t = msg.header.stamp
        out.writerow([name,t.sec,t.nanosec,x,y,h])
    for name,topic,color in SOURCES:
        line, = ax.plot([],[],color=color,label=name,lw=2)
        dot, = ax.plot([],[],'o',color=color)
        series[name] = [],[],line,dot
        node.create_subscription(Odometry,topic,lambda m,n=name: receive(m,n),qos_profile_sensor_data)
    ax.legend(loc='upper left')
    def draw():
        missing=[]
        for name,(xs,ys,line,dot) in series.items():
            if time.monotonic()-seen.get(name,-math.inf)>1: missing.append(name)
            if xs:
                line.set_data(xs,ys)
                dot.set_data(xs[-1:],ys[-1:])
        ax.set_title('Thiếu dữ liệu: '+', '.join(missing) if missing else 'So sánh quỹ đạo xe lăn',fontsize=11)
        ax.relim()
        ax.autoscale_view()
        fig.canvas.draw_idle()
    plt.show(block=False)
    print(folder)
    last=0
    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            rclpy.spin_once(node,timeout_sec=.01)
            if time.monotonic()-last>=.1:
                last=time.monotonic()
                draw()
                fig.canvas.flush_events()
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        f.close()
        draw()
        fig.savefig(folder/'trajectory.png',dpi=300,bbox_inches='tight')
        for name,(xs,ys,_,_) in series.items():
            print(name,len(xs),'samples')
        print(folder)
        plt.close(fig)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':
    main()
