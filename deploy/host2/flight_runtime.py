"""Two independent ROS processes: validated external vision and one pilot handover."""
from collections import deque
from pathlib import Path
import json
import math
import os
import sys
import signal
import time

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Int64
from ground_link import EV, VISION, TOPICS, VehicleOdometry, valid_ev, sensor
from px4_link import Px4Link, PilotHandoff, PositionOutput, ModeSwitch

BODY = '/vins/body_odometry'
ACK = '/tracking/ev_forwarded_us'
PERIOD = .04


def save(path, data):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(dict(data, monotonic=time.monotonic()), allow_nan=False))
    tmp.replace(path)


def now(node):
    return node.get_clock().now().nanoseconds / 1e9


class Relay:
    """Once started, flight mode, RC or planner failure must not switch off localization."""
    def __init__(self, px, tracking):
        self.px, self.tracking = px, tracking
        self.status = self.output = self.reset = None
        self.previous = self.count = 0
        self.message = 'WAIT_DISARMED'
        px.create_subscription(TOPICS['status'][1], '/fmu/out/'+TOPICS['status'][0],
                               self.on_status, sensor)
        self.ack = tracking.create_publisher(Int64, ACK, 5)
        tracking.create_subscription(VehicleOdometry, VISION, self.forward, sensor)

    def on_status(self, m):
        self.status = m

    def forward(self, m):
        t = now(self.px)
        if self.reset is not None and self.reset != m.reset_counter:
            raise RuntimeError('VINS_RESET: do not rebase a live flight')
        if not valid_ev(m, t, self.previous):
            self.message = 'INVALID_EV'
            return
        if self.tracking.count_publishers(VISION) != 1 or self.px.count_publishers(EV) != int(self.output is not None):
            self.message = 'EV_CONFLICT'
            return
        if not self.count:
            s = self.status
            if (not s or not -.05 <= t-s.timestamp/1e6 <= .8 or
                    s.arming_state != s.ARMING_STATE_DISARMED or s.nav_state == s.NAVIGATION_STATE_OFFBOARD
                    or self.px.count_publishers('/fmu/out/'+TOPICS['status'][0]) != 1):
                self.message = 'WAIT_DISARMED'
                return
            if self.output is None:
                self.output = self.px.create_publisher(VehicleOdometry, EV, 5)
        if self.output.get_subscription_count() != 1:
            self.message = 'EV_ENDPOINT'
            return
        self.output.publish(m)
        self.ack.publish(Int64(data=int(m.timestamp_sample)))
        self.previous, self.reset = m.timestamp_sample/1e6, m.reset_counter
        self.count += 1
        self.message = 'FORWARDING'

    def step(self):
        # Latch a source disappearance instead of accepting a restarted VINS origin.
        if self.count and self.tracking.count_publishers(VISION) != 1:
            raise RuntimeError('Lost or duplicate VINS source')

    def report(self):
        age = now(self.px)-self.previous if self.count else None
        return dict(state='EV_TIMEOUT' if self.count and age > .30 else self.message,
                    sent=self.count, age=age)


class Control:
    """Operator-initiated mode changes only. An exit consumes the whole session."""
    def __init__(self, px, tracking, mode):
        self.px, self.tracking, self.mode = px, tracking, mode
        self.link = Px4Link(px, tracking, hold_only=mode=='hold', body_topic=BODY)
        self.g = self.link.guard
        self.telemetry = {}
        self.ev = deque(maxlen=240)
        self.pilot = self.writer = self.switch = None
        self.returning = False
        self.ground_seen = False
        self.vehicle = None
        self.reason = 'WAIT_PREFLIGHT'
        self.ready_since = None
        self.last_tick = None
        self.rates = 0.
        self.required = ('rc','battery','ekf','flags')
        tracking.create_subscription(Int64, ACK, self.on_ev, sensor)
        for k in self.required:
            topic, typ, _ = TOPICS[k]
            px.create_subscription(typ, '/fmu/out/'+topic, lambda m,k=k:self.receive(k,m), sensor)

    def on_ev(self, m):
        stamp = m.data/1e6
        if self.ev and stamp <= self.ev[-1]:
            self.g.retire('EV_CLOCK')
        self.ev.append(stamp)

    def receive(self, k, m):
        old = self.telemetry.get(k)
        if old and m.timestamp < old.timestamp:
            self.g.retire('CLOCK_'+k)
        self.telemetry[k] = m
        if self.pilot and not self.healthy(k, m):
            self.g.retire('FAULT_'+k)

    @staticmethod
    def healthy(k, m):
        if k == 'rc':
            return m.valid and m.data_source == m.SOURCE_RC
        if k == 'battery':
            return m.connected and not (m.warning or m.faults) and 0. < m.remaining <= 1.
        if k == 'ekf':
            return m.cs_ev_pos and not m.cs_ev_yaw_fault
        return not (m.manual_control_signal_lost or m.local_position_invalid or m.local_velocity_invalid
                    or m.battery_warning or m.battery_unhealthy or m.geofence_breached
                    or m.attitude_invalid or m.angular_velocity_invalid)

    def health(self, t):
        g = self.g
        s = self.link.status_msg
        if not s or not g.fresh('mode',t,.8) or s.failsafe or s.failure_detector_status or s.failsafe_and_user_took_over:
            return 'PX4_STATUS'
        if not (s.system_id and s.component_id) or (self.vehicle and self.vehicle!=(s.system_id,s.component_id)):
            return 'PX4_ID'
        if not all(g.fresh(k,t,d) for k,d in [('local',.2),('resets',.2),('airborne',1.4),('pilot',.8),('odom',.25)]):
            return 'STALE_POSE_OR_TELEMETRY'
        for key in self.required:
            m = self.telemetry.get(key)
            if not m or not -.05 <= t-m.timestamp/1e6 <= TOPICS[key][2] or not self.healthy(key,m):
                return 'CHECK_'+key
        if any(self.px.count_publishers('/fmu/out/'+topic)!=1 for topic,_,_ in TOPICS.values()):
            return 'PX4_SOURCE'
        if (self.px.count_publishers(EV)!=1 or self.tracking.count_publishers(ACK)!=1
                or self.tracking.count_publishers(BODY)!=1
                or self.px.count_publishers(ModeSwitch.COMMAND) > int(self.switch is not None)):
            return 'ENDPOINT_CONFLICT'
        if not self.ev or not -.03 <= t-self.ev[-1] <= .25:
            return 'EV_TIMEOUT'
        if not self.pilot or self.link.preparing:
            pos = self.link.local_msg
            if not math.hypot(pos.vx,pos.vy,pos.vz) <= .30:
                return 'WAIT_STATIONARY'
            if self.telemetry['battery'].remaining < .35:
                return 'LOW_BATTERY'
            if self.rates < 30:
                return 'EV_RATE'
        elif self.rates < 30:
            g.pin('LOW_EV_RATE')
        if not self.writer:
            if any(self.px.count_publishers('/fmu/in/'+k) for k in ('trajectory_setpoint','offboard_control_mode')):
                return 'OTHER_CONTROLLER'
        return ''

    def unique_tracker(self):
        return all(self.tracking.count_publishers('/tracking/'+topic)==1
                    for topic in ('state','goal_valid','reference','cancel'))

    def tracking_ok(self, t):
        g = self.g
        return (self.unique_tracker()
                and g.fresh('state',t,.2) and g.inputs['state'][1]=='TRACK'
                and g.fresh('valid',t,.2) and g.inputs['valid'][1] and g.fresh('ref',t,.15))

    def step(self):
        t, mono = self.link.now(), time.monotonic()
        g = self.g
        if g.phase == 'EXIT':
            return
        if self.pilot and self.last_tick and not 0 < mono-self.last_tick <= .2:
            g.retire('SCHEDULER_GAP')
            return
        self.last_tick = mono
        while self.ev and self.ev[0] < t-2.2:
            self.ev.popleft()
        self.rates = ((len(self.ev)-1)/(self.ev[-1]-self.ev[0])
                      if self.ev and self.ev[-1]-self.ev[0]>=2 else 0.)
        failure = self.health(t)
        s = self.link.status_msg
        if self.pilot and not self.returning:
            try:
                operator = float(Path('operator').read_text())
            except (OSError,ValueError):
                operator = self.created
            if not -.05 <= mono-operator <= 1.:
                self.returning = True
                g.pin('SSH_TIMEOUT')
        if Path('manual').exists():
            self.returning = True
        if self.returning or Path('cancel').exists():
            if not self.pilot or (self.link.preparing and not self.switch.target):
                g.retire('CANCELLED')
                return
            if self.link.preparing:
                # An in-flight mode request may already have reached PX4.
                self.returning = True
            g.pin('OPERATOR_HOLD')
        if not self.pilot:
            if not failure and s.arming_state == s.ARMING_STATE_DISARMED:
                if s.nav_state==s.NAVIGATION_STATE_POSCTL and s.pre_flight_checks_pass and self.link.land_msg.landed and not self.link.land_msg.freefall:
                    self.ground_seen = True
                    self.vehicle = (s.system_id,s.component_id)
            if not failure and not self.ground_seen:
                failure = 'WAIT_DISARMED_POSITION'
            if not failure and (s.arming_state != s.ARMING_STATE_ARMED or not g.inputs['airborne'][1]
                                or s.nav_state!=s.NAVIGATION_STATE_POSCTL):
                failure = 'WAIT_AIRBORNE_POSITION'
            if not failure and self.mode=='follow' and not self.tracking_ok(t):
                failure = 'WAIT_TRACK'
            self.ready_since = None if failure else (self.ready_since or mono)
            self.reason = failure or ('READY' if mono-self.ready_since >= 1 else 'STABILIZING')
            path = Path('auto')
            if not path.exists():
                return
            issued = float(path.read_text())
            if self.reason!='READY' or not 0<=mono-issued<=1 or issued<self.ready_since:
                g.retire('REQUEST_REJECTED')
                return
            self.writer = PositionOutput(self.link)
            self.switch = ModeSwitch(self.link)
            self.pilot = PilotHandoff(self.writer)
            self.pilot.request()
            self.created = mono
            return
        if failure:
            g.retire(failure)
            return
        if self.mode=='follow' and not self.tracking_ok(t):
            if self.link.preparing:
                g.retire('TRACK_NOT_READY')
                return
            if not self.unique_tracker():
                g.pin('TRACKING_ENDPOINT')
        sw = self.switch
        if self.link.preparing:
            if not sw.target and self.link.saw_offboard:
                g.retire('EARLY_OFFBOARD')
                return
            if not self.writer.exclusive() or not sw.available():
                if self.pilot.heartbeats or mono-self.created>1.5:
                    g.retire('DDS_ENDPOINTS')
                return
            if not self.pilot.heartbeats:
                self.pilot.last = self.pilot.start = t
            if sw.target and not sw.confirmed():
                if sw.result not in (None,0) or time.monotonic()-sw.issued > 2.:
                    g.retire('OFFBOARD_DENIED_OR_TIMEOUT')
                    return
        elif self.returning and sw.target=='offboard':
            # Hold until actual Position feedback. A rejected exit is not a takeover.
            if self.reason!='POSITION_REQUEST_FAILED' and not sw.request('position'):
                self.reason = 'POSITION_REQUEST_FAILED'
        self.pilot.update()
        if (self.link.preparing and g.phase!='EXIT' and not sw.target
                and self.pilot.heartbeats>=10 and t-self.pilot.start>=1.2):
            if not sw.request('offboard'):
                g.retire('OFFBOARD_UNAVAILABLE')

    def report(self):
        g = self.g
        phase = g.phase
        if phase=='IDLE':
            phase = ('PREPARING' if self.pilot else self.reason)
            if self.switch and self.switch.target:
                phase = 'WAIT_OFFBOARD'
        s = self.link.status_msg
        fresh = s and -.05 <= self.link.now()-s.timestamp/1e6 <= .8
        nav = s.nav_state if fresh else None
        if self.returning and phase=='HOLD':
            sw = self.switch
            failed = (self.reason=='POSITION_REQUEST_FAILED' or sw.result not in (None,0)
                      or (sw.target=='position' and time.monotonic()-sw.issued>2.))
            phase = 'TAKEOVER_REQUIRED' if failed else 'WAIT_POSITION'
        return dict(state=phase, reason=g.reason, mode=self.mode, ground_seen=self.ground_seen,
                    nav=nav, requested=self.switch.target if self.switch else None,
                    ack=self.switch.result if self.switch else None,
                    heartbeats=self.pilot.heartbeats if self.pilot else 0,
                    ev_hz=round(self.rates,2), count=self.writer.count if self.writer else 0,
                    follow=g.inputs.get('state',(0,None))[1])


def run(role):
    contexts, nodes, executors = [], [], []
    try:
        for domain, local in [(32,'0'),(93,'1')]:
            os.environ['ROS_LOCALHOST_ONLY']=local
            ctx = Context()
            ctx.init(args=[],domain_id=domain,initialize_logging=not contexts)
            contexts.append(ctx)
            node = rclpy.create_node('meter_'+role+'_'+str(domain),context=ctx,
                                     start_parameter_services=False,enable_rosout=False)
            nodes.append(node)
            ex = SingleThreadedExecutor(context=ctx)
            ex.add_node(node)
            executors.append(ex)
        app = Relay(*nodes) if role=='relay' else Control(*nodes,role)
        next_tick = next_report = 0.
        last = None
        while True:
            for ex in executors:
                ex.spin_once(timeout_sec=.0008)
            mono = time.monotonic()
            if mono>=next_tick:
                next_tick = mono+PERIOD
                app.step()
                report = app.report()
                key = report['state'], report.get('reason')
                if key!=last or mono>=next_report:
                    try:
                        save(Path(role+'.json'),report)
                    except OSError:
                        # Status files expire independently. Never interrupt EV for a full disk.
                        if key!=last:
                            print('Status file unavailable',file=sys.stderr)
                    if key!=last:
                        print(role,report,flush=True)
                    last = key
                    next_report = mono+.5
    finally:
        for ex in executors:
            ex.shutdown()
        for node in nodes:
            node.destroy_node()
        for ctx in reversed(contexts):
            ctx.try_shutdown()


if __name__=='__main__':
    if len(sys.argv)!=2 or sys.argv[1] not in ('relay','hold','follow'):
        raise SystemExit('expected relay, hold or follow')
    signal.pthread_sigmask(signal.SIG_UNBLOCK, {signal.SIGTERM, signal.SIGINT})
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    run(sys.argv[1])
