"""ROS 2 adapters around the tested, middleware-independent simulation core."""
import json
from math import sin, cos, atan2, isfinite
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from message_filters import Subscriber, TimeSynchronizer
from .core import Simulator, EKF, DT, V_VAR, W_VAR, GYRO_VAR, HEADING_VAR

ODOM='odom'
BASE='base_link'
IMU='imu_link'

def yaw_to_quat(q,yaw):
    q.z=sin(float(yaw)/2)
    q.w=cos(float(yaw)/2)

def odometry(stamp,state,v=0.,w=0.,cov=None,kind=BASE):
    msg=Odometry()
    msg.header.stamp=stamp
    msg.header.frame_id=ODOM
    msg.child_frame_id=kind
    msg.pose.pose.position.x=float(state[0])
    msg.pose.pose.position.y=float(state[1])
    yaw_to_quat(msg.pose.pose.orientation,state[2])
    msg.twist.twist.linear.x=float(v)
    msg.twist.twist.angular.z=float(w)
    if cov is not None:
        pose_cov=[0.]*36
        for axis in (2,3,4):
            pose_cov[axis*7]=1e6
        for i,row in enumerate((0,1,5)):
            for j,col in enumerate((0,1,5)):
                pose_cov[row*6+col]=float(cov[i,j])
        msg.pose.covariance=pose_cov
    return msg

def stamp_ns(stamp):
    return stamp.sec*1_000_000_000 + stamp.nanosec

class WarehouseSimulator(Node):
    def __init__(self):
        super().__init__('warehouse_simulator')
        self.declare_parameter('seed',7)
        self.declare_parameter('profile','biased')
        self.declare_parameter('auto_drive',True)
        self.sim=Simulator(self.get_parameter('seed').value,self.get_parameter('profile').value)
        self.auto=self.get_parameter('auto_drive').value
        self.p_true=self.create_publisher(Odometry,'ground_truth',10)
        self.p_wheel=self.create_publisher(Odometry,'wheel_odom',10)
        self.p_imu=self.create_publisher(Imu,'imu',10)
        self.create_subscription(Twist,'cmd_vel',self.receive_cmd,10)
        self.last_cmd=None
        self.last_cmd_time=0
        self.anchor=None
        self.timer=self.create_timer(DT,self.tick)

    def receive_cmd(self,msg):
        v,w=msg.linear.x,msg.angular.z
        if isfinite(v) and isfinite(w):
            self.last_cmd=(max(-0.6,min(v,0.6)),max(-1.0,min(w,1.0)))
            self.last_cmd_time=self.get_clock().now().nanoseconds

    def tick(self):
        now=self.get_clock().now().nanoseconds
        if self.anchor is None:
            if self.p_wheel.get_subscription_count()==0 or self.p_imu.get_subscription_count()==0:
                return
            self.anchor=now-round(DT*1e9)
        if self.auto and self.sim.k>=800:
            self.timer.cancel()  # preserve ROS graph for inspection after one lap
            self.get_logger().info('40-second synthetic route finished; restart launch to replay.')
            return
        c=None if self.auto else (0.,0.)
        if not self.auto and self.last_cmd is not None and now-self.last_cmd_time<=500_000_000:
            c=self.last_cmd
        s=self.sim.advance(c)
        sec,nano=divmod(self.anchor+round(s.t*1e9),1_000_000_000)
        stamp=Time(sec=sec,nanosec=nano)
        wheel=odometry(stamp,s.wheel,s.v,s.w,kind='wheel_estimate')
        wheel.twist.covariance[0]=V_VAR
        wheel.twist.covariance[35]=W_VAR
        imu=Imu()
        imu.header.stamp=stamp
        imu.header.frame_id=IMU
        imu.angular_velocity.z=s.gyro
        imu.angular_velocity_covariance[0]=1e6
        imu.angular_velocity_covariance[4]=1e6
        imu.angular_velocity_covariance[8]=GYRO_VAR
        imu.linear_acceleration_covariance[0]=-1.
        if s.heading is None:
            imu.orientation_covariance[0]=-1.
        else:
            yaw_to_quat(imu.orientation,s.heading)
            imu.orientation_covariance[0]=1e6
            imu.orientation_covariance[4]=1e6
            imu.orientation_covariance[8]=HEADING_VAR
        self.p_true.publish(odometry(stamp,s.truth,kind='truth_base'))
        self.p_wheel.publish(wheel)
        self.p_imu.publish(imu)

class Localizer(Node):
    def __init__(self):
        super().__init__('warehouse_localizer')
        self.model=EKF()
        self.last=None
        self.rows=0
        self.gaps=0
        self.p=self.create_publisher(Odometry,'fused_odom',10)
        self.tf=TransformBroadcaster(self)
        self.static_tf=StaticTransformBroadcaster(self)
        fixed=TransformStamped()
        fixed.header.stamp=self.get_clock().now().to_msg()
        fixed.header.frame_id=BASE
        fixed.child_frame_id=IMU
        fixed.transform.translation.z=0.12
        fixed.transform.rotation.w=1.
        self.static_tf.sendTransform(fixed)
        self.wheel=Subscriber(self,Odometry,'wheel_odom')
        self.imu=Subscriber(self,Imu,'imu')
        self.sync=TimeSynchronizer([self.wheel,self.imu],30)
        self.sync.registerCallback(self.sensors)
        self.create_service(Trigger,'localization/status',self.status)

    def sensors(self,wheel,imu):
        ns=stamp_ns(wheel.header.stamp)
        dt=DT if self.last is None else (ns-self.last)/1e9
        if dt<=0:
            return
        self.last=ns
        if dt>1.5*DT:
            self.gaps+=1
            # A missing interval cannot be reconstructed from one rate sample.
            # Coast only this sample and expose the discontinuity in status.
            dt=DT
        v,w,gyro=wheel.twist.twist.linear.x,wheel.twist.twist.angular.z,imu.angular_velocity.z
        q=imu.orientation
        heading=None if imu.orientation_covariance[0]<0 else 2*atan2(q.z,q.w)
        try:
            x=self.model.update(v,w,gyro,heading,dt)
        except ValueError as err:
            self.get_logger().warning(str(err))
            return
        stamp=wheel.header.stamp
        self.p.publish(odometry(stamp,x,v,gyro,self.model.p))
        tf=TransformStamped()
        tf.header.stamp=stamp
        tf.header.frame_id=ODOM
        tf.child_frame_id=BASE
        tf.transform.translation.x=float(x[0])
        tf.transform.translation.y=float(x[1])
        yaw_to_quat(tf.transform.rotation,x[2])
        self.tf.sendTransform(tf)
        self.rows+=1

    def status(self,_request,response):
        response.success=self.rows>0
        response.message=json.dumps({'paired_samples':self.rows,'time_gaps':self.gaps,
            'heading_accepted':self.model.accepted,'heading_rejected':self.model.rejected,
            'frame_chain':['odom','base_link','imu_link']})
        return response

def _run(cls,args):
    rclpy.init(args=args)
    node=None
    try:
        node=cls()
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

def sim_main(args=None):
    _run(WarehouseSimulator,args)

def fusion_main(args=None):
    _run(Localizer,args)
