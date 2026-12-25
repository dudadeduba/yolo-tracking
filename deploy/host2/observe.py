"""Attach to a running course RGB-D + VINS stack. No process or driver changes."""
import os
from ros_meter import Streams, run_test

if __name__=='__main__':
    os.environ['METER_BYTETRACK']='1'
    with Streams() as streams:
        streams.wait_ready(60,lambda:None)
        if os.getenv('FIELD_CASE'):
            from field_record import attach
            attach(streams,os.environ['FIELD_CASE'])
        run_test(streams,lambda:None)
