"""Laptop receiver and offline checks for Host_2 ground tests."""
import base64
from collections import Counter
import csv
import gzip
import json
import math
from pathlib import Path
import re
import sys
import numpy as np


def receive(folder,stream):
    with (folder/'terminal.log').open('x') as out:
        for raw in stream:
            if raw.startswith(b'@FIELD '):
                _,name,data=raw.split()
                if not re.fullmatch(rb'ground\.csv|ground\.json|joint\.csv|streams\.json|events\.jsonl|complete|frame\d+\.(png|json)',name):
                    raise ValueError('Unexpected file')
                with (folder/name.decode()).open('xb') as f:
                    f.write(gzip.decompress(base64.b64decode(data,validate=True)))
                continue
            line=raw.decode(errors='replace')
            out.write(line)
            out.flush()
            if '>>> ' in line or not re.search(r'\[(ego_planner|traj_server|vins-|world_cloud-|body_tf-|camera-)',line):
                print(line,end='')


def report(case,folder):
    if (folder/'complete').read_text()!=case:
        raise ValueError('No matching completed run')
    with (folder/'joint.csv').open() as f:
        rows=list(csv.DictReader(f))
    events=[json.loads(s) for s in (folder/'events.jsonl').read_text().splitlines()]
    stats=json.loads((folder/'streams.json').read_text())
    print('实测流频率 Hz',stats['hz'],'配对统计',stats['counts'])
    errors=[]
    def check(ok,label):
        print('  OK' if ok else 'FAIL',label)
        if not ok:
            errors.append(label)
    def col(k,dtype=float):
        return np.array([r[k] for r in rows],dtype=dtype)
    stamps=col('rgb_ns',np.int64)
    t=col('elapsed_s')
    check(len(t)>1 and np.all(np.diff(stamps)>0) and np.all(np.diff(t)>0)
          and np.max(np.abs(col('dt_ms')))<=15,'采集时间递增，RGB-D 配对偏差 ≤15 ms')
    hit=col('hit',int)==1
    ok=(col('state',str)=='OK') & hit
    multi=col('live_ids',int)>1
    ids=set(col('locked_id',str)[hit])
    print('状态',dict(Counter(col('state',str))))
    print(f'处理 {len(t)/t[-1]:.2f} Hz，有效 ID {sum(hit)/t[-1]:.2f} Hz，有效测距 {sum(ok)/t[-1]:.2f} Hz')
    for k in ('npu_ms','arrival_to_result_ms','capture_to_publish_ms'):
        print(f'{k} P50/P95',np.round(np.percentile(col(k),[50,95]),2))
    print('采集间隔最大值 ms',round(np.max(np.diff(stamps))/1e6,2))
    check(not multi.any() and len(ids)==1,f'同帧多 ID {sum(multi)} 帧，有效锁定 ID {sorted(ids)}')
    check(all(stats['hz'][k]>0 for k in ('rgb','depth','imu','left','right','info')),'RGB-D、IMU、双目、内参均有数据')
    if case!='vision':
        check(stats['hz']['pose']>0,'VINS /camera_pose 有输出')
    if case=='vision':
        for a,b,z,side in [(3,7,1.5,0),(10,14,1.5,1),(17,21,1.5,-1),(26,30,2.,0)]:
            mask=(t>=a)&(t<b)&ok
            samples=rows_for(rows,mask)
            if not samples:
                check(False,f'{a}–{b}s 无有效测距')
                continue
            depth,right=[np.median([float(r[k]) for r in samples]) for k in ('z_m','right_m')]
            check(len(samples)>=10*(b-a) and abs(depth-z)<=.15 and
                  (abs(right)<=.15 if not side else .15<=side*right<=.50),
                  f'{a}–{b}s 有效 {len(samples)/(b-a):.1f} Hz，Z={depth:.3f} m，右向={right:.3f} m')
        empty=(t>=33)&(t<37)
        check(sum(empty)>=40 and not np.any(col('live_ids',int)[empty]),'空场末 4 秒无实时 ID')
    if case=='vins':
        check(sum(hit)/t[-1]>=20 and sum(ok)/t[-1]>=10,'平均有效 ID ≥20 Hz，测距 ≥10 Hz')
    if case in ('plan','loss','soak'):
        def samples(key,a=0,b=math.inf):
            return [(s,v) for s,k,v in events if k==key and a<=s<b]
        def values(key,a=0,b=math.inf):
            return [v for s,v in samples(key,a,b)]
        states=values('state')
        print('跟随状态',dict(Counter(states)))
        fail={'BAD_ODOM','BAD_CLOUD','BAD_CLOUD_FRAME','BAD_CAMERA','BAD_TF',
              'CAMERA_TIMEOUT','TF_TIMEOUT','POSE_TIMEOUT','PLANNER_REJECTED',
              'PLAN_TIMEOUT','INVALID_COMMAND','COMMAND_STALE'}
        if case!='loss':
            fail.update(['RESET_REQUIRED','HOLD'])
        check('TRACK' in states and not fail.intersection(states),'出现 TRACK，无非预期锁定或规划故障')
        cloud=[s for s,(frame,n) in samples('/ego/depth_cloud_world') if frame=='vins_world' and n>0]
        names=['/ego/odometry','target_world','filtered_world','heading','/goal_pose','reference']
        counts={k:len(values(k)) for k in names}
        print('消息数',counts,'非空世界点云',len(cloud))
        check(len(cloud)>5 and all(counts.values()) and any(v[1]>0 for v in values('decision')),
              '有世界点云、里程计、转换、滤波、航向、EGO 接受回执及轨迹参考')
        if case=='plan':
            goals=np.asarray(values('/goal_pose'))
            windows=[(5,11),(19,23),(31,35),(43,47)]
            def centers(key):
                return [np.median(v,axis=0) if (v:=values(key,a,b)) else None for a,b in windows]
            points=centers('filtered_world')
            poses=centers('/ego/odometry')
            heads=centers('heading')
            if any(x is None for x in points+poses+heads):
                check(False,'四个停留阶段均有世界目标、位姿和航向')
            else:
                p,o,h=map(np.array,(points,poses,heads))
                d=p[:,:2]-o[:,:2]
                angles=np.arctan2(d[:,1],d[:,0])
                err=np.degrees(abs(np.angle(np.exp(1j*(angles-h[:,3])))))
                swing=np.angle(np.exp(1j*(angles-angles[0])))
                drift=np.max(np.linalg.norm(o[:,:2]-o[0,:2],axis=1))
                check(drift<=.20 and np.linalg.norm(p[-1,:2]-p[0,:2])<.30,
                      f'机体水平漂移 {drift:.2f} m，目标回中误差 {np.linalg.norm(p[-1,:2]-p[0,:2]):.2f} m')
                check(swing[1]<-.08 and swing[2]>.08 and max(err)<10,
                      f'目标方位变化 {np.round(np.degrees(swing),1)}°，航向参考误差 {np.round(err,1)}°')
            check(len(goals)>=2 and np.max(np.linalg.norm(goals[:,:2]-goals[0,:2],axis=1))>=.25
                  and bool(values('reference',15,36)),'跟随点变化 ≥0.25 m，移动阶段有轨迹参考')
        if case=='loss':
            short=values('state',10,11.5)
            check(sum(col('injected',int))>=3 and 'PREDICT' in short and 'TRACK' in values('state',11,14)
                  and bool(values('reference',12,19)), '短时屏蔽后恢复跟踪和参考输出')
            locked=any(x in ('HOLD','RESET_REQUIRED') for x in values('state',20,26))
            check(bool(values('reference',17,20)) and bool(values('cancel',20,26)) and locked
                  and not hit[t>=23].any() and not values('reference',23)
                  and bool(values('goal_valid',30)) and not any(values('goal_valid',23))
                  and bool(values('state',32)) and all(v in ('HOLD','RESET_REQUIRED') for v in values('state',27)),
                  '实物遮挡触发撤销并锁定，目标重现后没有自动恢复旧轨迹')
        if case=='soak':
            # 303 s acquisition leaves a margin around the 300 full one-second windows.
            sec=(stamps-stamps[0])//10**9
            bins=np.arange(1,301)
            freq=np.bincount(sec[hit & (sec>=0) & (sec<=300)],minlength=301)[bins]
            depth=np.bincount(sec[ok & (sec>=0) & (sec<=300)],minlength=301)[bins]
            np.savetxt(folder/'seconds.csv',np.c_[bins,freq,depth],fmt='%d',delimiter=',',
                       header='second,id_hz,depth_hz',comments='')
            check(sec[-1]>=301 and t[-1]>=302 and freq.min()>=20,
                  f'300 秒 ID 最低 {freq.min()} Hz，均值 {freq.mean():.2f} Hz，低于 20 Hz 共 {sum(freq<20)} 秒')
            print(f'测距最低 {depth.min()} Hz，均值 {depth.mean():.2f} Hz')
            for k in ('target_world','/ego/odometry','reference','cloud'):
                times=cloud if k=='cloud' else [s for s,v in samples(k)]
                gap=max(np.diff([3]+[s for s in times if 3<=s<=301]+[301]))
                check(gap<=2.,f'{k} 最长中断 {gap:.2f} s')
    if errors:
        print('FAIL',case,len(errors),'项未通过')
        return False
    print('PASS',case if case!='vision' else 'vision 距离与 ID 子项')
    return True


def rows_for(rows,mask):
    return [r for r,m in zip(rows,mask) if m]


if __name__=='__main__':
    action,destination=sys.argv[1:]
    if action=='receive':
        receive(Path(destination),sys.stdin.buffer)
    elif not report(action,Path(destination)):
        sys.exit(1)
