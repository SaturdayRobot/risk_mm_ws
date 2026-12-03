import os,json,time
from pathlib import Path
import rclpy
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
import cv2
assert os.environ['ROS_DOMAIN_ID']=='200'
root=Path('/home/ubuntu/risk_mm_ws/reports/large_factory_20261130_01/gazebo_views/attempt_2')
root.mkdir(parents=True,exist_ok=False)
rclpy.init();node=rclpy.create_node('industrial_evidence_capture');bridge=CvBridge();captured={};subs=[]
def receive(msg,name):
 if name in captured:return
 img=bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8');path=root/(name+'.png')
 if not cv2.imwrite(str(path),img):raise RuntimeError('cannot save image')
 captured[name]={'file':str(path),'width':msg.width,'height':msg.height,'stamp_s':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9}
for name in ['overview','service_view']:
 subs.append(node.create_subscription(Image,'/inspection/'+name+'/image_raw',lambda m,n=name:receive(m,n),qos_profile_sensor_data))
begin=time.monotonic()
while len(captured)<2 and time.monotonic()-begin<60:rclpy.spin_once(node,timeout_sec=.1)
report={'status':'passed' if len(captured)==2 else 'incomplete','images':captured,'available_topics':node.get_topic_names_and_types()}
(root/'gazebo_images.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({'status':report['status'],'images':captured}))
node.destroy_node();rclpy.shutdown()
