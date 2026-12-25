"""Optional bench instrumentation. No control publishers or parameter overrides."""
import json
import math
from pathlib import Path
from time import monotonic, sleep
import cv2

PROMPTS = {
    'vision': [(0,'1.50 m 正中静止'), (7,'向画面右侧移约 30 cm，停住'),
               (14,'向画面左侧移到中心左边约 30 cm，停住'),
               (21,'移回正中，退到 2.00 m 停住'),(30,'移出万用表，保持空场')],
    'vins': [(0,'保持目标可见，缓慢左右移动万用表')],
    'plan': [(0,'固定机体，目标在正前方约 3 m'),(12,'用 5 秒向画面右侧平移目标约 70 cm，停住'),
             (24,'用 5 秒移至中心左侧约 70 cm，停住'),(36,'缓慢回正中，停住')],
    'loss': [(0,'正中约 3 m，保持目标可见'),(10,'自动屏蔽检测框约 0.45 秒，请保持不动'),
             (17,'准备在第 20 秒遮住万用表'),(20,'现在完全遮住万用表，保持 7 秒'),(27,'移开遮挡，目标重新可见')],
    'soak': [(0,'正前方约 3 m，保持可见，缓慢左右移动，持续五分钟')],
}
DURATIONS = dict(vision=37,vins=30,plan=48,loss=34,soak=303)


def attach(streams, case):
    from geometry_msgs.msg import PointStamped, PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String, Int64MultiArray, Int64, Bool
    from rclpy.qos import qos_profile_sensor_data
    from ros_meter import stream_baseline
    f=Recorder(case,streams.node)
    streams.field=f
    if case=='vision':
        streams.confirm_projector_off()
    else:
        print('请按课程方法初始化 VINS，等待定位输出，正式计时前固定机体。',flush=True)
        end=monotonic()+70
        while True:
            counts,last=streams.snapshot()
            if counts['pose']>=5 and monotonic()-last['pose']<1:
                break
            if monotonic()>end:
                raise RuntimeError('No fresh /camera_pose within 70 s')
            sleep(.2)
        if case=='vins':
            stream_baseline(streams,lambda:None)
    if case in ('plan','loss','soak'):
        topics={'state':String,'target_world':PointStamped,'filtered_world':PointStamped,
                'heading':PoseStamped,'reference':PoseStamped,'decision':Int64MultiArray,
                'cancel':Int64,'goal_valid':Bool,'/goal_pose':PoseStamped,
                '/ego/odometry':Odometry,'/ego/depth_cloud_world':PointCloud2}
        for key,typ in topics.items():
            topic=key if key.startswith('/') else '/tracking/'+key
            streams.node.create_subscription(typ,topic,lambda msg,k=key:f.event(k,msg),
                qos_profile_sensor_data if key.startswith('/ego/') else 10)
    print('即将开始，'+PROMPTS[case][0][1],flush=True)
    sleep(4)


class Recorder:
    def __init__(self,case,node):
        self.case=case
        self.node=node
        self.start=None
        self.prompts=iter(PROMPTS[case])
        self.prompt=next(self.prompts,None)
        self.events=[]
        self.images={}
        self.blank=False

    def event(self,k,m):
        if self.start is None:
            return
        t=monotonic()-self.start
        if k=='/ego/depth_cloud_world':
            value=[m.header.frame_id,m.width*m.height]
        elif hasattr(m,'data'):
            value=list(m.data) if k=='decision' else m.data
        elif hasattr(m,'point'):
            value=[m.point.x,m.point.y,m.point.z]
        else:
            pose=m.pose.pose if k=='/ego/odometry' else m.pose
            p,q=pose.position,pose.orientation
            value=[p.x,p.y,p.z,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
        self.events.append([round(t,5),k,value])

    def filter_boxes(self,boxes,now):
        self.blank=self.case=='loss' and self.start is not None and 10<=now-self.start<10.45
        return [] if self.blank else boxes

    def record(self,t,stamp,color,boxes,tracks,result,state):
        age=(self.node.get_clock().now().nanoseconds-stamp)/1e6
        while self.prompt and t>=self.prompt[0]:
            print(f'>>> {t:.1f}s  {self.prompt[1]}',flush=True)
            self.prompt=next(self.prompts,None)
        ids={d.track_id for d in tracks.previous}
        hit=result.target is not None and result.locked_id in ids and state!='STALE'
        if self.case=='vision':
            for sec in (5,12,19,28,35):
                if t>=sec and sec not in self.images:
                    self.images[sec]=(color,boxes,stamp)
        return [round(t,5),len(ids),int(hit),int(self.blank),round(age,3)]

    def finish(self,rates,counts):
        from ros_meter import image_array
        Path('streams.json').write_text(json.dumps(dict(hz=rates,counts=counts)))
        with open('events.jsonl','w') as out:
            for row in self.events:
                print(json.dumps(row,separators=(',',':')),file=out)
        for sec,(color,boxes,stamp) in self.images.items():
            if not cv2.imwrite(f'frame{sec}.png',image_array(color)):
                raise IOError('Could not write sample')
            Path(f'frame{sec}.json').write_text(json.dumps(dict(stamp=stamp,boxes=boxes)))
        Path('complete').write_text(self.case)
