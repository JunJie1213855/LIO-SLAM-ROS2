#!/usr/bin/env python3
"""Exercise an unrelated LIO using standard topics, interpolation and frame conversion."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import numpy as np
import rclpy
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import PointCloud2, PointField
from rpgo.msg import KeyFrame
from online_loop_smoke import scene_points


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--backend',required=True)
    parser.add_argument('--coordinates',choices=['body','odom','sensor'],default='odom')
    parser.add_argument('--algorithm',default='gicp')
    parser.add_argument('--device',default='cpu')
    args=parser.parse_args()
    os.environ.setdefault('ROS_DOMAIN_ID','174')
    os.environ.setdefault('ROS_LOCALHOST_ONLY','1')
    log=tempfile.NamedTemporaryFile(prefix='rpgo_generic_',suffix='.log',delete=False)
    command=[args.backend,'--ros-args','-p','input_mode:=topics','-p','cloud_topic:=/external/cloud',
      '-p','odom_topic:=/external/odom','-p',f'cloud_coordinates:={args.coordinates}',
      '-p','map_frame_id:=external_map','-p','odom_frame_id:=external_odom','-p','body_frame_id:=external_body',
      '-p','sensor_frame_id:=external_lidar','-p','body_from_sensor:=[0.4,-0.2,0.1,0.0,0.0,10.0]',
      '-p','keyframe_distance_m:=0.1','-p','keyframe_cloud_voxel_size:=0.0',
      '-p','loop_min_time_separation_s:=0.0','-p','loop_min_interval:=1',
      '-p','registration_submap_max_keyframes:=2','-p','map_publish_stride:=1',
      '-p','graph_loop_translation_sigma:=0.02','-p',f'registration_algorithm:={args.algorithm}',
      '-p',f'registration_device:={args.device}']
    process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
    rclpy.init()
    node=rclpy.create_node('external_lio_input_test')
    paths,frames=[],[]
    node.create_subscription(NavPath,'/lio_slam/path',paths.append,100)
    node.create_subscription(KeyFrame,'/lio_slam/keyframe',frames.append,100)
    odom_pub=node.create_publisher(Odometry,'/external/odom',100)
    cloud_pub=node.create_publisher(PointCloud2,'/external/cloud',10)
    def spin_until(predicate,timeout=15):
        deadline=time.monotonic()+timeout
        while not predicate() and time.monotonic()<deadline:
            assert process.poll() is None,'Backend exited: '+Path(log.name).read_text()
            rclpy.spin_once(node,timeout_sec=.05)
        assert predicate(),'Timed out: '+Path(log.name).read_text()
    def stamp(header,ns):
        header.stamp.sec=ns//1000000000
        header.stamp.nanosec=ns%1000000000
    points=scene_points(None)[::5].copy()
    mean=points[:,:3].mean(axis=0,dtype=np.float64)
    c,s=np.cos(np.deg2rad(10)),np.sin(np.deg2rad(10))
    rotation=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    try:
        spin_until(lambda:odom_pub.get_subscription_count() and cloud_pub.get_subscription_count())
        for index in range(5):
            ns=500000000000+index*2000000000
            # Bracket, but never publish odometry exactly at the cloud timestamp.
            def publish_odom(offset,position):
                m=Odometry();stamp(m.header,ns+offset)
                m.header.frame_id='external_odom';m.child_frame_id='external_body'
                m.pose.pose.orientation.w=1.;m.pose.pose.position.x=position
                odom_pub.publish(m)
            publish_odom(-10000000,.25*index-.1)
            m=PointCloud2();stamp(m.header,ns)
            m.header.frame_id={'body':'external_body','odom':'external_odom','sensor':'external_lidar'}[args.coordinates]
            data=points.copy()
            if args.coordinates=='odom':data[:,0]+=.25*index
            elif args.coordinates=='sensor':data[:,:3]=(data[:,:3]-np.array([.4,-.2,.1]))@rotation
            m.height=1;m.width=len(data);m.point_step=16;m.row_step=16*len(data);m.is_dense=True
            m.fields=[PointField(name=name,offset=4*i,datatype=7,count=1) for i,name in enumerate(('x','y','z','intensity'))]
            m.data=np.ascontiguousarray(data,dtype='<f4').tobytes();cloud_pub.publish(m)
            publish_odom(10000000,.25*index+.1)
            spin_until(lambda:len(frames)>=index+1)
        spin_until(lambda:paths and len(paths[-1].poses)==5 and abs(paths[-1].poses[-1].pose.position.x)<.5,30)
        for i,frame in enumerate(frames):
            assert frame.cloud.header.frame_id=='external_body'
            assert frame.header.frame_id=='external_odom'
            assert frame.header.stamp.sec*1000000000+frame.header.stamp.nanosec==500000000000+i*2000000000
            assert abs(frame.odom_pose.position.x-.25*i)<1e-8,'Interpolation used the wrong time'
            xyz=np.frombuffer(bytes(frame.cloud.data),dtype='<f4').reshape(-1,frame.cloud.point_step//4)[:,:3]
            assert np.linalg.norm(xyz.mean(axis=0,dtype=np.float64)-mean)<2e-5,'Incorrect body cloud conversion'
        assert paths[-1].header.frame_id=='external_map'
        print(f'PASS generic LIO {args.coordinates}, {args.algorithm}/{args.device}: standard topics, bracketing interpolation, 5 keyframes, corrected drift')
    finally:
        node.destroy_node();rclpy.shutdown()
        if process.poll() is None:process.send_signal(signal.SIGINT)
        try:process.wait(timeout=30)
        except subprocess.TimeoutExpired:process.kill();process.wait()
        log.close()
        print('Backend log:',log.name)

if __name__=='__main__':main()
