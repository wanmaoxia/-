import sys,time,select,math,os
from collections import deque
import numpy as np
import rospy,message_filters as mf
from mavros_msgs.msg import State,ExtendedState,PositionTarget
from sensor_msgs.msg import Imu,LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from detect import rotation,detect

R,H,LAPS,V,ACC,LEAD=1.5,.8,20,1.8,2.0,.4
clock=time.monotonic
topics={
 'FCU':('/mavros/state',State,2),
 'LAND':('/mavros/extended_state',ExtendedState,2),
 'IMU':('/mavros/imu/data',Imu,.35),
 'LIO':('/Odometry',Odometry,.35),
 'VISION':('/mavros/vision_pose/pose',PoseStamped,.35),
 'ODOM':('/mavros/local_position/odom',Odometry,.2)}
data={}
centers=deque(maxlen=10)
LOG=os.path.join(os.path.dirname(os.path.abspath(__file__)),'panel.log')

def log(*args):
    line='[%s] %s'%(time.strftime('%H:%M:%S'),' '.join(str(x) for x in args))
    print(line)
    try:
        with open(LOG,'a') as f: f.write(line+'\n')
    except OSError: pass

def receive(m,k):
    data[k]=(clock(),m)

def radar(scan,od):
    if scan.header.frame_id.lstrip('/')!='body' or od.header.frame_id!='map': return
    pose=od.pose.pose
    try:
        c=detect(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,
                 scan.range_max,rotation(pose.orientation),.6)
        if c is not None:
            center=c+[pose.position.x,pose.position.y]
            if np.isfinite(center).all(): centers.append((scan.header.stamp.to_sec(),center))
    except (ValueError,np.linalg.LinAlgError): return

def inspect(now):
    d=data.copy()
    t=rospy.Time.now().to_sec()
    bad=[k for k,(_,_,limit) in topics.items() if k not in d or
         now-d[k][0]>limit or not -.1<=t-d[k][1].header.stamp.to_sec()<=limit]
    s=d.get('FCU',(0,None))[1]
    if s and not s.connected: bad.append('LINK')
    p=None
    if 'ODOM' not in bad:
        od=d['ODOM'][1]
        a=od.pose.pose.position
        p=np.array([a.x,a.y,a.z])
        if od.header.frame_id!='map' or not np.isfinite(p).all():
            p=None; bad.append('POSE')
    c=None
    samples=list(centers)
    if len(samples)==10 and -.1<=t-samples[-1][0]<.35 and t-samples[0][0]<2:
        arr=np.array([x for _,x in samples])
        mid=np.median(arr,axis=0)
        if np.max(np.linalg.norm(arr-mid,axis=1))<.12: c=mid
    return bad,s,d.get('LAND',(0,None))[1],p,c

def send(pub,p,vel=None,acc=None):
    msg=PositionTarget()
    msg.header.stamp=rospy.Time.now()
    msg.coordinate_frame=PositionTarget.FRAME_LOCAL_NED
    mask=1024+2048
    if vel is None: mask+=8+16+32
    if acc is None: mask+=64+128+256
    msg.type_mask=mask
    msg.position.x,msg.position.y,msg.position.z=p
    if vel is not None:
        msg.velocity.x,msg.velocity.y,msg.velocity.z=vel
    if acc is not None:
        msg.acceleration_or_force.x,msg.acceleration_or_force.y,msg.acceleration_or_force.z=acc
    pub.publish(msg)

def delta(a,b):
    return math.atan2(math.sin(a-b),math.cos(a-b))

def main(flight):
    rospy.init_node('orbit_real_panel',anonymous=True)
    if rospy.get_param('/use_sim_time',False) or any(n.startswith('/gazebo/') for n,k in rospy.get_published_topics('/')):
        sys.exit('Simulation detected')
    subs=[rospy.Subscriber(n,cls,receive,callback_args=k,queue_size=1) for k,(n,cls,_) in topics.items()]
    sync=mf.ApproximateTimeSynchronizer([mf.Subscriber('/scan',LaserScan),
         mf.Subscriber('/mavros/local_position/odom',Odometry)],20,.05)
    sync.registerCallback(radar)
    entered=False
    pub=None
    stage='GROUND'
    center=None
    progress=0.
    last=clock()
    display=0
    arm_try=0.
    log('='*20,'START',time.strftime('%Y-%m-%d %H:%M:%S'),'flight=%s'%flight)
    log('FLIGHT / RC authorization required' if flight else 'CHECK ONLY')
    while not rospy.is_shutdown():
        now=clock()
        dt=now-last
        last=now
        bad,s,land,p,c=inspect(now)
        key=sys.stdin.readline().strip() if select.select([sys.stdin],[],[],0)[0] else ''
        hint=''
        if stage=='GROUND':
            ground=(not bad and not s.armed and land.landed_state==1
                    and s.mode=='POSCTL' and dt<.15)
            if not ground:
                hint='Need disarmed POSCTL, ground'
            else:
                if c is not None:
                    if center is None or np.linalg.norm(c-center)>.05:
                        center=c.copy(); log('Radar center locked:',np.round(center,3))
                if flight:
                    hint='READY 1 + Enter / RC authorization then automatic ascent'
                    if key=='1':
                        if any(n.startswith('/mavros/setpoint') and not n.startswith(('/mavros/setpoint_raw/target_','/mavros/setpoint_trajectory/')) for n,k in rospy.get_published_topics('/')):
                            log('Other publisher'); return
                        pub=rospy.Publisher('/mavros/setpoint_raw/local',PositionTarget,queue_size=1)
                        target=p.copy(); origin=p.copy()
                        start=clock(); stage='STREAM'; hint=''
                        log('STREAM started, radar center:',None if center is None else np.round(center,3))
                        time.sleep(.025)
                        continue
        if stage!='GROUND':
            ff=(None,None)
            if p is None or 'FCU' in bad or 'LINK' in bad:
                log('State lost / RC takeover'); return
            if stage=='LAND' and s.mode=='AUTO.LAND':
                log('PX4 AUTO.LAND confirmed. Monitor touchdown and disarm.'); return
            if stage!='STREAM' and s.mode!='OFFBOARD':
                log('Mode change / controller ended'); return
            if stage in ('STREAM','ASCEND','HOVER') and c is not None:
                if center is None or np.linalg.norm(c-center)>.05:
                    center=c.copy(); log('Radar center locked:',np.round(center,3))
            xy=p[:2]-center if center is not None else None
            angle=math.atan2(xy[1],xy[0]) if xy is not None else 0.
            reason=','.join(bad)
            if key=='0': reason='operator'
            elif dt>.15: reason='loop delay'
            if stage=='STREAM':
                if s.mode=='OFFBOARD': entered=True
                elif s.mode!='POSCTL' or entered:
                    log('Mode change / cancelled'); return
                if now-start>15 or not land or land.landed_state!=1:
                    reason='ground timeout'
                if reason:
                    log('Cancelled, take over:',reason); return
                if now-start>=2: hint='RC OFFBOARD starts ascent'
                if s.mode=='OFFBOARD':
                    stage='ASCEND'; lift=now; settled=None; hint=''
                    log('OFFBOARD detected -> ASCEND, arming')
                    arm_try=now; request_arm()
            if stage in ('ASCEND','HOVER') and not s.armed and now-arm_try>2:
                arm_try=now; request_arm()
            if stage=='ASCEND' and not reason:
                target[2]=origin[2]+min(H,.18*(now-lift))
                if now-lift>12: reason='ascent timeout'
                elif land.landed_state==2 and now-lift>=H/.18 and abs(p[2]-origin[2]-H)<.08:
                    if settled is None: settled=now
                    elif now-settled>=1:
                        if center is None:
                            stage='HOVER'; hint='NO PILLAR CENTER: hover, 0=HOLD / RC takeover'
                            log('ASCEND done but no radar center -> HOVER')
                        else:
                            stage='ORBIT'; prev=phase=angle; speed=0.; moving=now; mark=0.
                            log('ORBIT start, center:',np.round(center,3))
                else: settled=None
            if stage in ('ORBIT','SETTLE') and not reason:
                if land.landed_state!=2 or abs(p[2]-origin[2]-H)>.18: reason='altitude'
            if stage=='ORBIT' and not reason:
                step=delta(angle,prev)
                if now-moving>6: reason='stalled'
                else:
                    progress+=step; prev=angle
                    if progress-mark>.1: moving=now; mark=progress
                    speed=min(V,speed+ACC*dt)
                    dphase=min(speed*dt/R,max(0,LEAD-delta(phase,angle)))
                    phase+=dphase
                    target=np.array([center[0]+R*math.cos(phase),center[1]+R*math.sin(phase),origin[2]+H])
                    ve=min(speed,dphase/dt*R) if dt>0 else 0.
                    ff=(
                        np.array([-ve*math.sin(phase),ve*math.cos(phase),0.]),
                        np.array([-ve*ve/R*math.cos(phase),-ve*ve/R*math.sin(phase),0.]))
                    if progress>=LAPS*math.tau:
                        stage='SETTLE'; stopped=now; settled=None
                        target=origin.copy(); target[2]+=H
                        ff=(None,None)
                        log('ORBIT done -> SETTLE')
            if stage=='SETTLE' and not reason:
                if now-stopped>8: reason='landing position not stable'
                elif settled is None: settled=now
                elif now-settled>2:
                    stage='LAND'; request=now
                    request_land()
            if stage=='LAND' and now-request>3: reason='LAND not confirmed'
            if stage=='HOVER' and not reason:
                target=np.array([origin[0],origin[1],origin[2]+H])
                if center is not None:
                    xy=p[:2]-center
                    angle=math.atan2(xy[1],xy[0])
                    stage='ORBIT'; prev=phase=angle; speed=0.; moving=now; mark=0.
                    log('ORBIT start from HOVER, center:',np.round(center,3))
                else:
                    hint='NO PILLAR CENTER: hover, 0=HOLD / RC takeover'
            if reason and stage!='HOLD':
                log('HOLD / take over:',reason)
                stage='HOLD'; target=p.copy()
            send(pub,target,ff[0],ff[1])
        if now>=display:
            display=now+.5
            tag='WAIT '+','.join(bad) if bad else 'streams present'
            radar_state='LOCK' if center is not None else ('HAS_C' if c is not None else 'NONE')
            log(stage,s.mode if s else '-','armed=%d'%(s.armed if s else 0),
                'land=%s'%(land.landed_state if land else '-'),tag,
                'radar='+radar_state,'laps=%.3f'%(progress/math.tau),
                'p=%s'%(np.round(p,2).tolist() if p is not None else None),hint)
        time.sleep(.025)

def request_land():
    from threading import Thread
    from mavros_msgs.srv import SetMode
    def call():
        try:
            response=rospy.ServiceProxy('/mavros/set_mode',SetMode)(0,'AUTO.LAND')
            if not response.mode_sent: log('Landing rejected / take over')
        except Exception as exc: log('Landing request failed',exc)
    Thread(target=call,daemon=True).start()

def request_arm():
    from threading import Thread
    from mavros_msgs.srv import CommandBool
    def call():
        try:
            response=rospy.ServiceProxy('/mavros/cmd/arming',CommandBool)(True)
            log('Arming requested:',response.success,response.result)
        except Exception as exc: log('Arming request failed',exc)
    Thread(target=call,daemon=True).start()

if __name__=='__main__':
    import sys
    main(sys.argv[1]=='flight')
