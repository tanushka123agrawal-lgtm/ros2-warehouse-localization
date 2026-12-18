"""Post-launch integration check. Requires Jazzy sourced in the caller."""
import json, math, time
import rclpy
from rclpy.time import Time as RclTime
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

def key(msg):
    return msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec

def main():
    rclpy.init()
    n=rclpy.create_node('warehouse_smoke_check')
    samples={t:{} for t in ('ground_truth','wheel_odom','fused_odom')}
    imu=set()
    subs=[n.create_subscription(Odometry,t,lambda m,t=t: samples[t].update({key(m):m}),10)
          for t in samples]
    subs.append(n.create_subscription(Imu,'imu',lambda m: imu.add(key(m)),10))
    buffer=Buffer()
    listener=TransformListener(buffer,n)
    status=n.create_client(Trigger,'localization/status')
    deadline=time.monotonic()+29
    future=None
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(n,timeout_sec=.1)
            common=set.intersection(*(set(x) for x in samples.values()),imu)
            if len(common)>=300 and buffer.can_transform('odom','imu_link',RclTime()):
                if future is None and status.service_is_ready():
                    future=status.call_async(Trigger.Request())
                if future is not None and future.done():
                    response=future.result()
                    info=json.loads(response.message)
                    assert response.success and info['paired_samples']>=300 and info['heading_accepted']>0
                    tf=buffer.lookup_transform('odom','imu_link',RclTime())
                    assert abs(tf.transform.translation.z-.12)<1e-6
                    def rmse(name):
                        err=[]
                        for k in common:
                            a=samples['ground_truth'][k].pose.pose.position
                            b=samples[name][k].pose.pose.position
                            err.append((a.x-b.x)**2+(a.y-b.y)**2)
                        return math.sqrt(sum(err)/len(err))
                    wheel,fused=rmse('wheel_odom'),rmse('fused_odom')
                    assert fused<wheel, (fused,wheel)
                    print(f'PASS: {len(common)} aligned samples; wheel {wheel:.3f} m vs fused {fused:.3f} m RMSE; service and TF verified.')
                    return
        raise RuntimeError('Timed out waiting for the ROS topics, status service, and TF chain.')
    finally:
        n.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':
    main()
