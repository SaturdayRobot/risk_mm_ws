"""Observed-rate validation against the frozen URDF, not a continuous bound."""
import hashlib
import math
import xml.etree.ElementTree as ET


class SampledArmVelocity:
    def __init__(self, folder):
        path=folder/'inputs/rangermini_description/urdf/rangermini_xarm6.urdf'
        joints={j.attrib['name']:j for j in ET.fromstring(path.read_text()).findall('joint')}
        self.names=[f'xarm6_joint{i}' for i in range(1,7)]
        self.limits=[float(joints[name].find('limit').attrib['velocity']) for name in self.names]
        assert all(math.isfinite(v) and v>0 for v in self.limits)
        self.report={'scope':'received raw JointState samples during execution; no continuous bound',
            'urdf_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'limits_rad_s':self.limits,
            'peak_abs_rad_s':[0.]*6,'observed_samples':0,'first_violation':None,'passed':True}

    def observe(self, message):
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        self.report['observed_samples']+=1
        for c,name in enumerate(self.names):
            indices=[i for i,n in enumerate(message.name) if n==name]
            if len(indices)!=1 or indices[0]>=len(message.velocity):
                self.reject({'joint':name,'stamp_ros_s':stamp,'reason':'missing or duplicate measured velocity'})
                continue
            value=message.velocity[indices[0]]
            if not math.isfinite(value):
                self.reject({'joint':name,'stamp_ros_s':stamp,'reason':'nonfinite measured velocity'})
                continue
            self.report['peak_abs_rad_s'][c]=max(self.report['peak_abs_rad_s'][c],abs(value))
            if abs(value)>self.limits[c]:
                self.reject({'joint':name,'stamp_ros_s':stamp,'velocity_rad_s':value,
                             'limit_rad_s':self.limits[c],'reason':'measured URDF velocity limit exceeded'})

    def reject(self, violation):
        self.report['passed']=False
        if self.report['first_violation'] is None:self.report['first_violation']=violation

    def check(self):
        if not self.report['passed']:
            raise RuntimeError('sampled arm velocity guard: '+str(self.report['first_violation']))
