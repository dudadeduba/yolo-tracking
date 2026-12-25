"""MeterTracks output to time-stamped optical observations for follow_node."""
from geometry_msgs.msg import PointStamped


def camera_point(header, estimate, k, stale=False):
    msg=PointStamped()
    msg.header=header
    if stale or estimate.reason=='AMBIGUOUS_RESET':
        msg.point.z=-1.
    elif estimate.reason not in ('WAITING','LOCK_LOST','OK'):
        msg.point.z=-2.  # invalid depth or warmup: inhibit search goals
    elif estimate.reason=='OK':
        x,y,u,v=estimate.target.box
        z=estimate.depth.raw_m
        msg.point.x=float(((x+u)/2-k[2])*z/k[0])
        msg.point.y=float(((y+v)/2-k[5])*z/k[4])
        msg.point.z=float(z)
    return msg
