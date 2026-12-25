"""Run in a private ROS domain using test_joint.sh."""
from pathlib import Path
from threading import Thread, Event
from types import SimpleNamespace
import os
import subprocess
import tempfile
import unittest
import time
from unittest.mock import patch
import numpy as np
import rclpy

from ros_meter import Streams, TOPICS, image_array, measure, stream_baseline, Image, qos_profile_sensor_data
from start_joint import camera_command, local_config, stop_owned
import yaml
from stop_course import course_node


def msg(ms, kind=Image):
    m = kind()
    m.header.stamp.sec,rem = divmod(ms,1000)
    m.header.stamp.nanosec = rem*1000000
    return m


class Joint(unittest.TestCase):
    def test_camera_launch(self):
        settings = yaml.safe_load(Path(__file__).with_name('d435i_joint.yaml').read_text())
        command = camera_command(settings)
        for key in ('enable_color', 'enable_depth', 'enable_gyro', 'enable_accel',
                    'align_depth.enable', 'initial_reset'):
            self.assertIn(key + ':=true', command)
        self.assertIn('unite_imu_method:=2', command)
        self.assertNotIn('depth_module.emitter_enabled:=0', command)

    def test_pair(self):
        s = Streams()
        s.receive('rgb',msg(0))
        self.assertEqual(s.arrivals['rgb'], 1)
        self.assertEqual(s.count['rgb'], 0)
        s.receive('rgb',msg(1000))
        s.receive('depth',msg(1020))
        self.assertIsNone(s.latest)
        s.receive('rgb',msg(1021))
        self.assertEqual(s.count['pairs'],1)
        s.receive('rgb',msg(1021))
        s.receive('depth',msg(1020))
        self.assertEqual(s.count['pairs'],1)
        s.receive('rgb',msg(1050))
        s.receive('depth',msg(1050))
        self.assertEqual(s.count['replaced'],1)
        self.assertEqual(s.latest[0][0],1050000000)

    def test_layout(self):
        m = SimpleNamespace(width=640,height=480,step=1924,encoding='rgb8',
                            data=bytes([1,2,3])+bytes(1924*480-3))
        self.assertEqual(image_array(m)[0,0].tolist(),[3,2,1])
        m.step=1280
        m.is_bigendian=True
        m.encoding='16UC1'
        m.data=bytes([7,208])*640*480
        self.assertEqual(image_array(m,True)[30,120],2000)

    def test_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            (root/'left.yaml').write_text('left')
            (root/'right.yaml').write_text('right')
            src=root/'in.yaml'
            src.write_text('output_path: "/original/"\ncam0_calib: "left.yaml"\ncam1_calib: "right.yaml"\n')
            new=local_config(src,root/'copy')
            self.assertIn('original',src.read_text())
            self.assertNotIn('original',new.read_text())
            self.assertEqual((new.parent/'cam0_calib.yaml').read_text(),'left')
            self.assertFalse(course_node('vins_node',['/another/vins_node','test'],root))
            self.assertTrue(course_node('vins_node',['vins_node',str(root/'vins_ws_clean/realsense_stereo_imu_config.yaml')],root))

    def test_cleanup(self):
        p=subprocess.Popen(['sleep','30'],start_new_session=True)
        stop_owned(p)
        self.assertIsNotNone(p.poll())

    def test_emitter(self):
        import rclpy.executors
        with Streams() as s:
            node=rclpy.create_node('camera',namespace='/camera')
            node.declare_parameter('depth_module.emitter_enabled', 1)
            executor=rclpy.executors.SingleThreadedExecutor()
            executor.add_node(node)
            worker=Thread(target=executor.spin)
            worker.start()
            try:
                with patch('builtins.print') as output:
                    s.diagnose({'depth_module.emitter_enabled': 0, 'unknown': True})
                    output.assert_any_call('depth_module.emitter_enabled', 1, 'requested:', 0)
                s.confirm_projector_off()
                self.assertEqual(node.get_parameter('depth_module.emitter_enabled').value,0)
            finally:
                executor.shutdown()
                worker.join(timeout=2)
                node.destroy_node()

    def test_ros(self):
        with tempfile.TemporaryDirectory() as directory, Streams() as s:
            pub=rclpy.create_node('joint_fake_camera')
            pubs={k:pub.create_publisher(t,topic,qos_profile_sensor_data) for k,(t,topic) in TOPICS.items()}
            msgs={k:t() for k,(t,_) in TOPICS.items()}
            for k in ('rgb','depth'):
                m=msgs[k]
                m.width,m.height=640,480
                m.encoding='rgb8' if k=='rgb' else '16UC1'
                m.step=640*(3 if k=='rgb' else 2)
                m.data=(bytes(3) if k=='rgb' else bytes([208,7]))*(640*480)
            info=msgs['info']
            info.width,info.height=640,480
            info.k=[520.,0.,320.,0.,520.,240.,0.,0.,1.]
            end=Event()
            def publish():
                i=1
                while not end.wait(.04):
                    for k,m in msgs.items():
                        m.header.stamp=msg(i*40).header.stamp
                        pubs[k].publish(m)
                    i+=1
            t=Thread(target=publish)
            t.start()
            original=os.getcwd()
            try:
                os.chdir(directory)
                s.wait_ready(6,lambda:None)
                stream_baseline(s, lambda:None, seconds=.3)
                with patch('ros_meter.decode',return_value=[(.92,(260,180,120,120))]):
                    measure(s, SimpleNamespace(inference=lambda **kw:[]), lambda:None, seconds=.9, warmup=3)
                    self.assertIn('OK,2.0',Path('joint.csv').read_text())
                end.set()
                t.join()
                time.sleep(1.1)
                with self.assertRaises(RuntimeError):
                    s.wait_ready(.1,lambda:None)
            finally:
                os.chdir(original)
                end.set()
                t.join()
                pub.destroy_node()


if __name__=='__main__':
    unittest.main()
