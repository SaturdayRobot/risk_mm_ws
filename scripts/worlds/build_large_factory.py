#!/usr/bin/env python3
"""Build the user's tobacco utility-workshop arrangement with explicit 3D obstacles."""
import copy
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from upgrade_factory import part,collision_boxes
ROOT=Path(__file__).resolve().parents[2]
NAME='s8_factory_hall_v1'

def model(world,name,xy=(0,0),yaw=0):
    m=ET.SubElement(world,'model',name=name);ET.SubElement(m,'static').text='true'
    ET.SubElement(m,'pose').text=f'{xy[0]} {xy[1]} 0 0 0 {yaw}'
    return ET.SubElement(m,'link',name='structure')

def stripe(link,name,a,b,color='yellow',width=.055):
    x,y=a;u,v=b;part(link,name,((x+u)/2,(y+v)/2,.008),(math.hypot(u-x,v-y),width,.004),color,False,rpy=(0,0,math.atan2(v-y,u-x)))

def unit(world,code,xy,width,depth=2.8):
    link=model(world,'tobacco_'+code.replace('-','_'),xy)
    part(link,'plinth',(0,0,.12),(width,depth,.24),'steel')
    part(link,'enclosure',(0,0,.88),(width-.12,depth-.12,1.52),'blue')
    part(link,'upper_lid',(0,0,1.67),(width-.08,depth-.08,.10),'steel')
    for x in [-width*.25,width*.25]:
        part(link,f'access_door_{x}',(x,-depth/2-.008,.83),(width*.40,.025,1.12),'white',False)
        for i in range(6):part(link,f'vent_{x}_{i}',(x,-depth/2-.025,.47+i*.065),(width*.30,.01,.022),'dark',False)
    part(link,'operator_panel',(width*.32,-depth/2-.09,1.15),(.34,.18,.40),'dark')
    for x,color in [(-.08,'green'),(.08,'orange')]:part(link,f'status_{x}',(width*.32+x,-depth/2-.184,1.2),(.045,.012,.045),color,False)
    return link

def overhead(world,name,xy,axis,span,bottom,kind):
    link=model(world,name,xy)
    sx,sy=(.45,span) if axis=='x' else (span,.45)
    part(link,'suspended_body',(0,0,bottom+.12),(sx,sy,.24),'steel')
    for sign in [-1,1]:
        x,y=(0,sign*(span/2+.12)) if axis=='x' else (sign*(span/2+.12),0)
        # Suspended hangers descend from the hall structure, leaving floor clear.
        part(link,f'hanger_{sign}',(x,y,(bottom+2.9)/2),(.08,.08,2.9-bottom),'steel')
    return {'id':name,'center':list(xy),'travel_axis':axis,'span_m':span,'bottom_m':bottom,'kind':kind}

def generate():
    source=ROOT/'src/mm_bringup/worlds/s6_factory_inspection_v1.world';tree=ET.parse(source);world=tree.getroot().find('world');world.set('name',NAME)
    templates={m.get('name'):copy.deepcopy(m) for m in world.findall('model')}
    for m in list(world.findall('model')):
        if m.get('name')!='floor':world.remove(m)
    for size in world.findall("model[@name='floor']//plane/size"):size.text='64 44'
    floor_collision=world.find("model[@name='floor']/link/collision")
    floor_geometry=floor_collision.find('geometry')
    floor_geometry.remove(floor_geometry.find('plane'))
    ET.SubElement(ET.SubElement(floor_geometry,'box'),'size').text='64 44 1'
    ET.SubElement(floor_collision,'pose').text='0 0 -0.5 0 0 0'
    structure=model(world,'tobacco_hall')
    part(structure,'north_wall',(0,19.8,1.4),(60,.20,2.8),'white')
    for x in [-29.8,29.8]:part(structure,f'side_wall_{x}',(x,0,1.4),(.20,40,2.8),'white')
    # Two actual wall openings correspond to the supplied entry and exit.
    for x0,x1 in [(-30,-28),(-24,24),(28,30)]:part(structure,f'south_wall_{x0}',((x0+x1)/2,-19.8,1.4),(x1-x0,.20,2.8),'white')
    for x in [-28.8,28.8]:
        for y in [-18.5,-7,7,18.5]:part(structure,f'column_{x}_{y}',(x,y,1.4),(.28,.28,2.8),'steel')
    rows=[
      (13.6,[('ZS-1',-25,3.6),('ZS-7',-20,1.6),('ZS-6',-16.8,1.6),('ZS-8',-11.7,4.0),('ZS-4',-3.7,3.2),('ZS-5',2.0,3.2),('ZS-2',8.4,2.5),('FY-1-1',15.0,4.2),('FY-2-1',23,4.2)]),
      (6.8,[('ZS-1-2',-25,2.8),('ZS-7-2',-19,2.8),('ZS-6-2',-13,2.8),('ZS-8-2',-7,3.8),('ZS-4-2',-1,3.8),('ZS-5-2',5,3.8),('ZS-2-2',11,2.8),('FY-1-2',17,3.8),('FY-2-2',23,3.8)]),
      (0.0,[('ZS-11-1',-25,2.8),('ZS-10-1',-19,4.2),('aux-separator',-13,2.8),('HJ-2-1',-7,4.2),('HJ-1-1',1,5.6),('ZS-3-1',11,5.0),('ZS-9-1',22,4.6)]),
      (-6.8,[('ZS-11-2',-25,2.8),('ZS-10-2',-19,3.4),('ZC-1-2',-13,3.4),('HJ-2-2',-7,4.2),('HJ-1-2',1,5.6),('ZS-3-2',12,5.2),('fan',23,2.8)])]
    equipment=[]
    for row,(y,items) in enumerate(rows):
        for code,x,width in items:
            link=unit(world,code,(x,y),width)
            equipment.append({'name':'tobacco_'+code.replace('-','_'),'code':code,'row':row+1,'origin':[x,y,0],'kind':'schematic equipment housing; exact device internals unspecified'})
            # Service fittings attached to real equipment create arm-height
            # side clearance variation, without adding arbitrary maze walls.
            if code in ['HJ-1-1','ZS-8-2','ZS-3-2','FY-1-1']:
                part(link,'side_service_tray',(width/2+.38,.25,1.14),(.76,.72,.20),'steel')
                part(link,'side_nozzle',(width/2+.18,-.35,.92),(.36,.18,.18),'blue')
    unit(world,'ZC-1-1',(-22,-14),4.0,2.1)
    equipment.append({'name':'tobacco_ZC_1_1','code':'ZC-1-1','row':5,'origin':[-22,-14,0],'kind':'bottom auxiliary unit'})
    # The two joined lower units reproduce the supplied U/H-shaped occupancy.
    for code,x in [('bottom-unit-A',-8),('bottom-unit-B',5)]:
        link=unit(world,code,(x,-14),7.0,3.2)
        part(link,'drive_motor',(-1.7,.25,1.90),(1.4,1.15,.45),'dark')
        equipment.append({'name':'tobacco_'+code.replace('-','_'),'code':code,'row':5,'origin':[x,-14,0],'kind':'coupled lower unit as drawn; no exact machine-type attribution'})
    joined=model(world,'tobacco_bottom_connection')
    part(joined,'cross_link',(-1.5,-14,.60),(6.3,1.15,1.20),'steel')
    services=model(world,'tobacco_services')
    part(services,'fire_valve_header',(0,18.9,2.6),(56,.42,.40),'blue')
    for x in [-25,-13,-1,11,23]:
        part(services,f'fire_valve_{x}',(x,18.9,2.55),(.55,.66,.50),'orange')
        part(services,f'overhead_pipe_{x}',(x,2.6,2.66),(.18,31.8,.18),'blue')
    for y in [-15,-6,3,12]:
        part(services,f'exhaust_riser_{y}',(28.9,y,1.3),(.28,.38,2.6),'steel')
    bottlenecks=[overhead(world,'tobacco_cross_beam_aisle3',(-5,-3.4),'x',3.4,2.05,'main-aisle overhead beam'),
      overhead(world,'tobacco_cable_tray_aisle5',(9,10.2),'x',3.2,1.90,'suspended utility tray'),
      overhead(world,'tobacco_low_service_branch',(-1.5,-11.9),'y',2.6,1.42,'local coupled-unit maintenance approach')]
    # A side duct is a horizontal projection above the base. Its height and
    # width matter to arm clearance even where a 2D chassis route is clear.
    duct=model(world,'tobacco_horizontal_duct')
    part(duct,'equipment_mount',(14.3,-6.7,.9),(.22,.26,1.8),'steel')
    part(duct,'lateral_duct',(14.3,-5.0,1.20),(.72,3.4,.25),'blue')
    markings=model(world,'tobacco_aisle_markings')
    aisles=[-17.8,-10.3,-3.4,3.4,10.2,17.3]
    for i,y in enumerate(aisles):
        for d in [-1.45,1.45]:stripe(markings,f'aisle_{i+1}_{d}',(-27,y+d),(27,y+d))
        for x in range(-25,26,4):stripe(markings,f'center_{i}_{x}',(x-.5,y),(x+.5,y),'white',.04)
    # Longitudinal linking aisles and asymmetric entry/exit approaches are
    # part of the actual supplied layout, not an enforced planning graph.
    for x in [-27.5,27.5]:stripe(markings,f'cross_{x}',(x,-18.3),(x,17.8))
    camera=copy.deepcopy(templates['overview_camera']);camera.find('pose').text='35 -46 65 0 0.844 2.221'
    camera.find('.//camera/clip/far').text='200.0';world.append(camera)
    close=copy.deepcopy(templates['service_view_camera']);close.find('pose').text='-10 -7 7 0 0.8 -0.55';world.append(close)
    gui=world.find('gui/camera')
    if gui is not None:gui.find('pose').text='35 -46 65 0 0.844 2.221'
    ET.indent(tree,space='  ');destination=source.with_name(NAME+'.world');tree.write(destination,encoding='unicode',xml_declaration=True)
    digest=hashlib.sha256(destination.read_bytes()).hexdigest()
    # Follow the user's equipment-weaving example. Mid-gap goals fix travel
    # direction; the planner chooses each continuous curve in the full scene.
    route=[('bottom_entry_inspect',[12,-17.8,math.pi]),('bottom_link_inspect',[-2,-17.8,math.pi]),
      ('bottom_aux_inspect',[-18,-17.8,math.pi]),('row4_west_approach',[-27,-11,math.pi/2])]
    def weave(row,y,xs,north_first):
        for i,x in enumerate(xs):
            north=north_first if i%2==0 else not north_first
            route.append((f'row{row}_gap_{i+1}',[x,y,math.pi/2 if north else -math.pi/2]))
    weave(4,-6.8,[-22.1,-16,-10.2,-3.35,6.6,18],True)
    route.extend([('row4_east_transfer',[27,-10.3,math.pi/2]),('row3_east_approach',[27,-3.4,math.pi])])
    weave(3,0,[16.6,6.6,-3.35,-10.35,-15.65,-22.35],True)
    route.extend([('row3_west_transfer',[-27,-3.4,math.pi/2]),('row2_west_approach',[-27,3.4,0])])
    weave(2,6.8,[-22,-16,-10,2,14],True)
    route.extend([('row2_east_transfer',[27,10.2,math.pi/2]),('row1_east_approach',[27,17.3,math.pi])])
    weave(1,13.6,[19,11.4,5.4,-.85,-7.3,-14.5,-22],False)
    route.extend([('west_return_upper',[-27,10.2,-math.pi/2]),('west_return_middle',[-27,-2,-math.pi/2]),
      ('west_return_lower',[-27,-10.3,-math.pi/2]),('exit_turn',[-27,-17.8,0]),
      ('return_bottom_west',[-12,-17.8,0]),('return_bottom_middle',[2,-17.8,0]),
      ('return_bottom_east',[16,-17.8,0]),('entry_return_approach',[24,-17.8,0])])
    robot=yaml.safe_load((ROOT/'src/mm_bringup/config/robot.yaml').read_text());display=robot['display_arm']
    poses=[[-.15,-.70,-1.30,-.10,-1.10,-.70],[.10,-.75,-1.40,.05,-.95,-.50],[-.20,-.80,-1.50,.10,-.90,-.40]]
    goals=[]
    for i,(name,base) in enumerate(route):
        goals.append({'id':name,'label':f'{i+1:02d} '+name,'description':'动力车间移动巡检，采图不触发停车。','base':base,'arm':display if i%5==0 else poses[i%3]})
    tasks=[{'id':'long_aisle','start':[26,-3.4,math.pi],'goal':[-26,-3.4,math.pi],'purpose':'52m aisle with equipment protrusions and overhead structures'},
      {'id':'row_change','start':[-20,10.2,math.pi],'goal':[-20,3.4,0],'purpose':'equipment-row bypass with heading reversal'},
      {'id':'lateral_duct','start':[18,-3.4,math.pi],'goal':[10,-3.4,math.pi],'purpose':'arm-height lateral service duct'},
      {'id':'low_service','start':[-1.5,-10.3,-math.pi/2],'goal':[-1.5,-12.7,-math.pi/2],'purpose':'joined lower-unit service access and low suspended tray'}]
    meta={'version':'tobacco_utility_hall_v1_user_layout','world_sha256':digest,'parent_world_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
      'map_bounds':[-31,31,-21,21,0,3],'dimensions_m':[60,40],
      'engineering_assumptions':'relative arrangement reconstructed from user-supplied tobacco utility-workshop layout and occupancy schematic; no source dimensions supplied; 60x40m is an explicit engineering scale, not a measured site claim',
      'layout_source':'user-provided tobacco-industry utility workshop schematic in conversation 2026-11-30; equipment codes retained; exact equipment internals unspecified',
      'equipment':equipment,'reused_equipment':[],'bottlenecks':bottlenecks,'aisle_centers_y':aisles,
      'zones':[{'name':f'row_{i+1}_equipment','bounds':[-27,26,y-1.2,y+1.2]} for i,(y,_) in enumerate(rows)]+[{'name':'coupled_lower_units','bounds':[-12,9,-16,-12]}],
      'evaluation_tasks':tasks,'patrol_origin_control':[26,-17.8,math.pi],
      'patrol_waypoints_control':[{'id':n,'base':b} for n,b in route],
      'support_surface':{'type':'horizontal_slab','size_m':[64,44,1],'top_z_m':0.,'evidence':'reports/gazebo_headless_20261130_122423'},
      'collision_boxes':[b for b in collision_boxes(world) if b['model']!='floor'],'external_mesh_dependencies':[],
      'generator':'scripts/worlds/build_large_factory.py','generator_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    destination.with_suffix('.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False)+'\n')
    config={'schema_version':1,'world':NAME,'world_sha256':digest,'position_frame':'world','heading_frame':'base_control','angle_unit':'rad','through_speed_m_s':.35,'optimizer_budget_ms':30000.,'forward_only':True,'min_turning_radius_m':.4,'goals':goals}
    (ROOT/'src/mm_bringup/config/patrol_factory_hall.yaml').write_text(yaml.safe_dump(config,sort_keys=False,allow_unicode=True))
    print(json.dumps({'world':str(destination),'sha256':digest,'models':len(world.findall('model')),'collision_boxes':len(meta['collision_boxes']),'patrol_points':len(goals),'aisles':len(aisles)}))
if __name__=='__main__':generate()
