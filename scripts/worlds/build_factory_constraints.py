#!/usr/bin/env python3
"""Derive constrained inspection work areas from the retained tobacco workshop."""
import copy
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from upgrade_factory import part, collision_boxes
from build_large_factory import model, overhead

ROOT=Path(__file__).resolve().parents[2]
NAME='s9_factory_constraints_v1'

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def generate():
    source=ROOT/'src/mm_bringup/worlds/s8_factory_hall_v1.world'
    parent=json.loads(source.with_suffix('.json').read_text())
    tree=ET.parse(source);world=tree.getroot().find('world');world.set('name',NAME)
    changes=[]
    # Actual service furniture, attached to the lower coupled equipment area.
    # The rear pocket stays open; no wall maze is introduced into the hall.
    bay=model(world,'constraint_lower_service_furniture')
    for name,x0,x1 in [('left_service_cabinet',-4.5,-2.05),('right_service_cabinet',-.95,1.5)]:
        part(bay,name,((x0+x1)/2,-10.75,.65),(x1-x0,1.5,1.30),'steel')
    part(bay,'left_valve_plate',(-2.06,-10.85,1.08),(.04,.20,.20),'orange')
    part(bay,'under_tray_gauge_plate',(-2.65,-11.49,1.08),(.20,.04,.20),'orange')
    # Retain a functional suspended service tray at the original location;
    # broaden its swept crossing and lower its underside by a declared amount.
    tray=world.find("model[@name='tobacco_low_service_branch']")
    for tag in ['visual','collision']:
        body=tray.find(f"link/{tag}[@name='ind_suspended_body_{tag}']")
        if body is None:raise ValueError('retained lower tray body missing')
        body.find('pose').text='0 0 1.46 0 0 0'
        body.find('geometry/box/size').text='2.6 0.9 0.24'
    changes.append({'id':'lower_service','passage_width_m':1.10,'tray_bottom_m':1.34,
        'purpose':'valve and gauge inspection before and under the suspended tray; open rear service pocket'})
    lower=world.find("model[@name='tobacco_bottom_unit_A']/link")
    part(lower,'rear_service_panel',(1.7,1.61,1.55),(.24,.04,.24),'orange')
    # A grounded instrument cabinet and its pipe support occupy the north side
    # of the retained lateral duct. The chassis corridor remains 1.25 m wide.
    duct=world.find("model[@name='tobacco_horizontal_duct']")
    for tag in ['visual','collision']:
        body=duct.find(f"link/{tag}[@name='ind_lateral_duct_{tag}']")
        if body is None:raise ValueError('retained duct body missing')
        body.find('pose').text='0 0 1.525 0 0 0'
    rack=model(world,'constraint_duct_service_skid')
    part(rack,'instrument_cabinet',(14.1,-3.875,.675),(5.8,.55,1.35),'steel')
    part(rack,'lower_pipe_guard',(15.85,-5.55,.40),(2.5,.30,.80),'steel')
    part(rack,'duct_gauge_plate',(14.65,-4.13,1.10),(.20,.04,.20),'orange')
    # Paint face is 1 mm proud of the cabinet to avoid coplanar raster flicker;
    # collision geometry and nominal observation surface remain unchanged.
    rack.find("visual[@name='ind_duct_gauge_plate_visual']/pose").text='14.65 -4.131 1.1 0 0 0'
    part(rack,'upper_instrument_riser',(16.35,-3.9,1.48),(.18,.18,.50),'steel')
    part(rack,'upper_instrument_plate',(16.35,-4.13,1.55),(.20,.04,.20),'orange')
    changes.append({'id':'duct_dogleg','passage_width_m':1.25,'duct_bottom_m':1.40,
        'purpose':'approach a low gauge under the duct, then restore the higher observation line'})
    # A service skid opposite the ZS-8-2 rear panel forms an actual work aisle.
    upper=model(world,'constraint_upper_service_skid')
    part(upper,'service_skid',(-7.4,3.60,.55),(3.2,.70,1.10),'steel')
    part(upper,'low_gauge_plate',(-8.9,3.97,1.08),(.20,.04,.20),'orange')
    overhead(world,'constraint_upper_cable_crossing',(-8.9,4.65),'x',1.8,1.34,'service-bay cable crossing')
    zs=world.find("model[@name='tobacco_ZS_8_2']/link")
    part(zs,'inspection_panel',(0.,-1.41,1.60),(.24,.18,.24),'orange')
    changes.append({'id':'upper_service','passage_width_m':1.35,'crossing_bottom_m':1.34,
        'purpose':'low skid gauge followed by a higher device panel; observation constraints change along the work aisle'})
    destination=source.with_name(NAME+'.world');ET.indent(tree,space='  ')
    tree.write(destination,encoding='unicode',xml_declaration=True)
    meta=copy.deepcopy(parent);meta.update(version='tobacco_constraint_workshop_v1',world_sha256=sha(destination),
        parent_world_sha256=sha(source),generator='scripts/worlds/build_factory_constraints.py',generator_sha256=sha(Path(__file__)),
        collision_boxes=[b for b in collision_boxes(world) if b['model']!='floor'],
        constraint_work_areas=changes,
        constraint_design_status='engineering scene; preflight and path feasibility must be reported separately',
        engineering_assumptions=parent['engineering_assumptions']+'; service cabinets, gauges and support clearances are declared engineering work-area additions, not surveyed equipment details')
    meta['bottlenecks']=[dict(x,bottom_m=1.34) if x['id']=='tobacco_low_service_branch' else x for x in meta['bottlenecks']]
    observations=[
      {'id':'lower_valve','base_control':[-1.5,-10.85,-math.pi/2],
       'target':[-2.04,-10.85,1.08],'normal':[1.,0.,0.],'standoff_m':.45,'patch_half_size_m':.05},
      {'id':'under_tray_gauge','base_control':[-2.65,-12.65,math.pi],
       'target':[-2.65,-11.51,1.08],'normal':[0.,-1.,0.],'standoff_m':.60,'patch_half_size_m':.05},
      {'id':'lower_rear_panel','base_control':[-5.9,-11.4,math.pi],
       'target':[-6.3,-12.37,1.55],'normal':[0.,1.,0.],'standoff_m':.70,'patch_half_size_m':.05},
      {'id':'duct_low_gauge','base_control':[14.3,-4.8,0.],
       'target':[14.65,-4.15,1.10],'normal':[0.,-1.,0.],'standoff_m':.65,'patch_half_size_m':.05},
      {'id':'duct_upper_instrument','base_control':[16.,-4.8,0.],
       'target':[16.35,-4.15,1.55],'normal':[0.,-1.,0.],'standoff_m':.65,'patch_half_size_m':.05},
      {'id':'upper_low_gauge','base_control':[-9.25,4.55,0.],
       'target':[-8.9,3.99,1.08],'normal':[0.,1.,0.],'standoff_m':.56,'patch_half_size_m':.05},
      {'id':'upper_device_panel','base_control':[-7.35,4.65,0.],
       'target':[-7.,5.30,1.60],'normal':[0.,-1.,0.],'standoff_m':.65,'patch_half_size_m':.05}]
    for observation in observations:
        observation.update(base_region_half_width_m=[.15,.15],heading_tolerance_rad=.10,
            standoff_tolerance_m=.06,incidence_max_rad=.20)
    observations[0].update(base_region_half_width_m=[0.,.12],heading_tolerance_rad=0.)
    observations[1].update(base_region_half_width_m=[.08,.15],heading_tolerance_rad=.05)
    meta['inspection_observations']=observations
    meta['constraint_patrol_status']='observation targets not yet compiled'
    meta['patrol_waypoints_control']=[]
    robot=yaml.safe_load((ROOT/'src/mm_bringup/config/robot.yaml').read_text())
    spec={'world_file':str(destination),'world_metadata_file':str(destination.with_suffix('.json')),
      'robot_urdf_file':str(ROOT/'src/description/rangermini_description/urdf/rangermini_xarm6.urdf'),
      'robot_srdf_file':str(ROOT/'src/rangermini_moveit_config/config/rangermini_xarm6.srdf'),
      'seed_arm':robot['display_arm'],'observations':observations}
    path=ROOT/'src/mm_bringup/config/observations_factory_constraints.yaml'
    path.write_text(yaml.safe_dump(spec,sort_keys=False,allow_unicode=True))
    patrol=ROOT/'src/mm_bringup/config/patrol_factory_constraints.yaml'
    if patrol.exists():
        compiled=yaml.safe_load(patrol.read_text())
        if compiled['world_sha256']==meta['world_sha256'] and compiled.get('observation_spec_sha256')==sha(path):
            meta.update(patrol_waypoints_control=compiled['goals'],patrol_origin_control=compiled['nominal_origin_control'],
                constraint_patrol_status='task states checked; trajectories and execution checked separately',patrol_file_sha256=sha(patrol))
    destination.with_suffix('.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'world':str(destination),'sha256':sha(destination),'models':len(world.findall('model')),
        'equipment_collision_boxes':len(meta['collision_boxes']),'observation_tasks':len(observations)}))

if __name__=='__main__':generate()
