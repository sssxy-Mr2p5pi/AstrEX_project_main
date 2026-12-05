#!/usr/bin/env python3
"""Render generated URDF geometry with matplotlib only, never Isaac/SimulationApp.

Run with an existing Python that provides numpy and matplotlib. This is static
geometry evidence, not an importer, physics result or substitute for user Gate 1.
"""
from pathlib import Path
import math
import os
import struct
import sys
import json
import xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
ROOT=Path(__file__).resolve().parents[4]
if ROOT != Path('/home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac') or not Path.cwd().resolve().is_relative_to(ROOT):
    raise RuntimeError('Run in approved isolated checkout')
sys.path.insert(0,str(ROOT/'dev/jetmax/work/tests'))
from test_model_geometry import tree_fk,frame,floats,mul
MODEL=ROOT/'dev/jetmax/work/models/jetmax_composite'
XML=ET.parse(MODEL/'robot.urdf').getroot()
PROFILE=json.loads((ROOT/'dev/jetmax/work/config/robot_profile.json').read_text())

def geometry(node):
    geom=node.find('geometry')
    mesh=geom.find('mesh')
    if mesh is not None:
        raw=(MODEL/mesh.attrib['filename']).read_bytes()
        count=struct.unpack('<I',raw[80:84])[0]
        dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
        return np.frombuffer(raw[84:],dtype=dtype,count=count)['vertices'].astype(float)*np.array(floats(mesh.attrib.get('scale','1 1 1')))
    box=geom.find('box')
    if box is not None:
        h=np.array(floats(box.attrib['size']))/2
        v=np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)])*h
        quads=[(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)]
        return np.array([[v[q[0]],v[q[1]],v[q[2]]] for q in quads]+[[v[q[0]],v[q[2]],v[q[3]]] for q in quads])
    cyl=geom.find('cylinder')
    if cyl is not None:
        r=float(cyl.attrib['radius']); h=float(cyl.attrib['length'])/2
        out=[]
        for i in range(24):
            a=i*math.tau/24;b=(i+1)*math.tau/24
            v=[(r*math.cos(t),r*math.sin(t),z) for z in (-h,h) for t in (a,b)]
            out.extend([[v[0],v[1],v[2]],[v[1],v[3],v[2]],[(0,0,-h),v[1],v[0]],[(0,0,h),v[2],v[3]]])
        return np.array(out)
    raise ValueError('Unknown geometry')

def draw(ax,positions,only_gripper=False,only_arm=False):
    fk=tree_fk(XML,positions)
    for body in XML.findall('link'):
        name=body.attrib['name']
        if only_arm and (name in ('base_link','arm_mount') or name.startswith('wheel_')):
            continue
        if only_gripper and not name.startswith('gripper_'):
            continue
        for node in body.findall('visual'):
            o=node.find('origin')
            T=np.array(mul(fk[name],frame(floats(o.attrib['xyz']),floats(o.attrib['rpy']))))
            v=geometry(node)
            v=v@T[:3,:3].T+T[:3,3]
            color=floats(node.find('material/color').attrib['rgba'])
            normals=np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0]); lengths=np.linalg.norm(normals,axis=1)
            normals/=np.where(lengths>0,lengths,1)[:,None]
            light=np.array([-.3,-.4,.9]);light/=np.linalg.norm(light)
            shade=.52+.48*np.abs(normals@light)
            face=np.ones((len(v),4));face[:,:3]=np.array(color[:3])*shade[:,None]
            collection=Poly3DCollection(v,facecolors=face,edgecolors='none',linewidths=0,rasterized=True)
            ax.add_collection3d(collection)
    ax.set_xlabel('X (m)');ax.set_ylabel('Y (m)');ax.set_zlabel('Z (m)')
    ax.set_proj_type('ortho')

fig=plt.figure(figsize=(14,8),layout='constrained')
ax=fig.add_subplot(221,projection='3d');draw(ax,PROFILE['initial_joint_positions'])
ax.set(xlim=(-.16,.22),ylim=(-.16,.16),zlim=(0,.43),title='Green large v2: initial 50 mm opening')
ax.set_box_aspect((.38,.32,.43));ax.view_init(25,-55)
ax=fig.add_subplot(222,projection='3d');draw(ax,PROFILE['initial_joint_positions'],only_arm=True)
ax.set(xlim=(-.07,.21),ylim=(-.07,.07),zlim=(.20,.41),title='Restored source rods and rotary joints')
ax.set_box_aspect((.28,.14,.21));ax.view_init(10,90);ax.set_axis_off()
for index,q,title in [(223,0.,'Inferred closed hexagonal jaw outline'),(224,PROFILE['initial_joint_positions']['gripper_drive'],'Initial 50 mm contact reference opening')]:
 ax=fig.add_subplot(index,projection='3d');draw(ax,{'gripper_drive':q},True)
 ax.set(xlim=(.125,.20),ylim=(-.065,.065),zlim=(.27,.37),title=title)
 ax.set_box_aspect((.075,.13,.10));ax.view_init(0,0);ax.set_axis_off()
fig.suptitle('Static dimensional proxy — original source arm meshes + inferred green gripper; no physics',fontsize=14)
out=ROOT/'dev/jetmax/evidence/s2/green-large-v2-static-preview.png'
fig.savefig(out,dpi=160);plt.close(fig);print(out,flush=True)
# This standalone plot has no live handles; avoid inherited environment exit hooks.
os._exit(0)
