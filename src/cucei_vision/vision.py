#!/usr/bin/env python3
import json
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray
from color import detect, NAMES

class Vision(Node):
    def __init__(self):
        super().__init__('percepcion')
        self.method = self.declare_parameter('metodo','ia').value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf,self)
        self.bridge = CvBridge()
        self.k = None
        self.create_subscription(CameraInfo,'/camara/info',self.info,qos_profile_sensor_data)
        self.create_subscription(Image,'/camara/imagen',self.frame,qos_profile_sensor_data)
        self.pub = self.create_publisher(String,'/piezas',10)
        self.draw = self.create_publisher(MarkerArray,'/poses',10)
    def info(self,msg):
        self.k = np.asarray(msg.k).reshape(3,3)
    def frame(self,img):
        if self.k is None or self.k[0,0] <= 0:
            return
        try:
            t = self.tf.lookup_transform('base_link','camara_optica',Time.from_msg(img.header.stamp)).transform
        except TransformException:
            return
        q = t.rotation
        rot = Rotation.from_quat([q.x,q.y,q.z,q.w])
        origin = np.array([t.translation.x,t.translation.y,t.translation.z])
        data = []
        markers = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        markers.markers.append(clear)
        for label,u,v in detect(self.bridge.imgmsg_to_cv2(img,'rgb8'),self.method):
            ray = rot.apply(np.linalg.solve(self.k,[u,v,1]))
            if ray[2] >= -1e-6:
                continue
            x,y,z = origin + ray*((.32-origin[2])/ray[2])
            if not (.512 < x < .674 and -.275 < y < .275):
                continue
            data.append([label,x,y,z])
            mark = Marker()
            mark.header.frame_id='base_link'
            mark.header.stamp=img.header.stamp
            mark.id=len(data); mark.type=Marker.SPHERE
            mark.pose.orientation.w=1.
            mark.pose.position.x=x; mark.pose.position.y=y; mark.pose.position.z=z
            mark.scale.x=mark.scale.y=mark.scale.z=.022
            setattr(mark.color,('r','g','b')[NAMES.index(label)],1.)
            mark.color.a=1.
            markers.markers.append(mark)
        self.draw.publish(markers)
        self.pub.publish(String(data=json.dumps(data)))
if __name__=='__main__':
    rclpy.init()
    rclpy.spin(Vision())
