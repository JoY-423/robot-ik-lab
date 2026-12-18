"""Build RoboLab Studio's modular meshes. Run with Blender 5.3 in background mode.

    blender -b --factory-startup -t 3 -P tools/build-studio-parts.py

Units below are mm. Positive Z is the shaft axis, positive X the span of a link.
The runtime places parts on the FK frames; no pose or user scene is baked here.
"""
import base64
import json
import math
import struct
from collections import defaultdict
from pathlib import Path

import bpy
from mathutils import Euler, Matrix, Vector

if not bpy.app.background:
    raise RuntimeError("Run in a new background Blender process only")
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = 'METRIC'
scene.unit_settings.scale_length = .001

pi, tau = math.pi, math.tau
sin, cos = math.sin, math.cos
I = Matrix.Identity(4)
# Material numbers are shared with the AXIAL film.
PEARL, ALLOY, CHROME, TITANIUM, BLACK, SEAL, VOID, RED, LED, ARC, INK, CARBON, COPPER = range(1, 14)
parts = {}
part = None

def start(name):
    global part
    part = parts[name] = []

def frame(p=(0, 0, 0), rx=0, ry=0, rz=0):
    return Matrix.Translation(p) @ Euler((rx, ry, rz)).to_matrix().to_4x4()

def object_for(data, material, transform, bevel=0):
    obj = bpy.data.objects.new(data.name, data)
    scene.collection.objects.link(obj)
    obj.matrix_world = transform
    if bevel:
        b = obj.modifiers.new('Break edges', 'BEVEL')
        b.width, b.segments, b.harden_normals = bevel, 2, True
        m = obj.modifiers.new('Weighted faces', 'WEIGHTED_NORMAL')
        m.keep_sharp = True
    part.append((obj, material))
    return obj

def mesh(vertices, faces, material, transform=I, bevel=0):
    geo = bpy.data.meshes.new("Casting")
    geo.from_pydata(vertices, [], faces)
    geo.update()
    return object_for(geo, material, transform, bevel)

def box(p, size, material, bevel=.4, m=I):
    a, b, c = (n / 2 for n in size)
    vs = [(-a,-b,-c),(a,-b,-c),(a,b,-c),(-a,b,-c),
          (-a,-b,c),(a,-b,c),(a,b,c),(-a,b,c)]
    faces = [(3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
    mesh(vs, faces, material, m @ frame(p), bevel)

def lathe(profile, material, m=I, n=32, close=False):
    vs = [(r*cos(tau*i/n), r*sin(tau*i/n), z) for r,z in profile for i in range(n)]
    fs, smooth = [], []
    for k in range(len(profile) if close else len(profile)-1):
        a, b = k*n, (k+1)*n % len(vs)
        for i in range(n):
            j = (i+1) % n
            fs.append((a+i,a+j,b+j,b+i))
            smooth.append(n > 8 and profile[k][1] != profile[(k+1)%len(profile)][1])
    if not close:
        fs += [tuple(reversed(range(n))), tuple(range(len(vs)-n,len(vs)))]
    obj = mesh(vs, fs, material, m)
    for f,s in zip(obj.data.polygons,smooth):
        f.use_smooth = s

def drum(r, bottom, top, mat, m=I, n=32, bevel=0):
    d = min((top-bottom)*.42, bevel)
    lathe([(r-d,bottom),(r,bottom+d),(r,top-d),(r-d,top)] if d else [(r,bottom),(r,top)], mat, m, n)

def ring(r, inner, bottom, top, mat, m=I, n=32):
    lathe([(r,bottom),(r,top),(inner,top),(inner,bottom)], mat, m, n, True)

def studs(r, z, size, count, m=I, phase=0):
    for i in range(count):
        a = tau*i/count+phase
        at = m @ frame((r*cos(a),r*sin(a),z),rz=a)
        drum(size*1.15,-.1,.12,BLACK,at,n=10)
        drum(size,.12,.38,CHROME,at,n=10)
        drum(size*.57,.38,.42,VOID,at,n=6)

def badge(p, radius, m, angle=0):
    ring(radius, radius*.54, 0, .14, RED, m @ frame(p,rz=angle), n=6)

def text(word, p, size, m=I, mat=BLACK):
    geo = bpy.data.curves.new('Identification', 'FONT')
    geo.body, geo.size, geo.align_x, geo.align_y = word, size, 'CENTER', 'CENTER'
    geo.resolution_u = 3
    object_for(geo,mat,m @ frame(p))

def cable(points, radius, color=SEAL):
    data = bpy.data.curves.new('Loom', 'CURVE')
    data.dimensions = '3D'
    data.bevel_resolution, data.bevel_depth, data.resolution_u = 1, radius, 4
    spline = data.splines.new('BEZIER')
    spline.bezier_points.add(len(points)-1)
    for p, xyz in zip(spline.bezier_points, points):
        p.co = xyz
        p.handle_left_type = p.handle_right_type = 'AUTO'
    object_for(data, color, I)

def casting(sections, power=.62, mat=PEARL, m=I, n=24):
    def corner(x):
        return math.copysign(abs(x)**power,x)
    vs, fs = [], []
    for x, w, h, *offset in sections:
        z = offset[0] if offset else 0
        vs.extend((x, w*corner(cos(tau*i/n)), z+h*corner(sin(tau*i/n))) for i in range(n))
    for a in range(0, len(vs)-n, n):
        for i in range(n):
            j=(i+1)%n
            fs.append((a+i,a+j,a+n+j,a+n+i))
    fs += [tuple(reversed(range(n))), tuple(range(len(vs)-n,len(vs)))]
    obj=mesh(vs,fs,mat,m)
    for f in obj.data.polygons[:-2]:
        f.use_smooth=True

# A through-bored turntable, mounting flange and two types of vertical column.
start("foot")
lathe([(39,0),(41,.7),(42,2),(42,4.3),(41.2,5.1),(33,5.1),
       (31.7,6),(30.5,12.4),(30.5,13.1)], TITANIUM, n=48)
ring(42.2,41.8,2.5,3.1,CHROME,n=48)
studs(36,5.1,1.8,10,phase=pi/10)
for r,a,b,color in [(31,12,13.8,ALLOY),(32,13.8,15.3,BLACK),(33,15.3,17.3,RED),(32,17.3,18,CHROME)]:
    drum(r,a,b,color,n=48,bevel=.2)

start("tower")
lathe([(31,0),(32,1.4),(32,8),(31,11),(26,23),(24,31),(22,46),
       (21,58),(21.8,71),(23,84),(23,94),(21,97),(15,100)],PEARL,n=44)
for r,a,b,col in [(32.2,2,3,BLACK),(32.2,3,4.5,ALLOY),(32.2,4.5,5.3,BLACK),(22.6,77,79,TITANIUM)]:
    ring(r,r-1.6,a,b,col,n=44)
f=frame((0,-28.8,17.2),rx=pi/2-.37)
box((0,0,0),(17,8,2),BLACK,.7,f)
box((-3,0,1.06),(7,1.5,.18),ALLOY,0,f)
box((4,0,1.06),(2,1.5,.2),LED,0,f)
for x in [-6,6]:
    drum(.57,0,.8,CHROME,f@frame((x,-2.3,.64)),n=8)

start("scaraTower")
lathe([(29,0),(31,2),(30,8),(24,15),(22,19),(22,81),(24,84),(25,93),(23,100)],PEARL,n=40)
for a,b,r,color in [(4,5.8,31,BLACK),(14,16,25.5,RED),(79,81,23,BLACK),(81,84,24.3,CHROME)]:
    ring(r,r-3,a,b,color,n=40)
face=frame((0,-21,47.5),rx=pi/2,ry=-pi/2)
box((0,0,0),(47,12,3.6),BLACK,1,face)
text('RoboLab',(4,0,1.83),8,face,INK)
badge((-16,0,1.82),4,face)

# Two-sided reducer. The face is fixed to the actual shaft, including its roll angle.
start("bearing")
lathe([(16,-17),(18.4,-16.2),(19.8,-14),(20,-12),(20,12),
       (19.8,14),(18.4,16.2),(16,17)], PEARL,n=40)
for a in (0,pi):
    m=frame(rx=a)
    for r,z,h,col in [(19.7,12.5,.6,TITANIUM),(19.2,14.6,1.0,CHROME),(18.3,15.6,1.2,BLACK),
                      (17.7,16.8,1.4,ALLOY),(15.4,18.2,.8,SEAL),(14.7,19,.65,TITANIUM),
                      (12.4,19.65,.52,BLACK),(9.4,20.2,.55,SEAL),(5.8,20.75,.38,TITANIUM)]:
        drum(r,z,z+h,col,m,n=40,bevel=.14)
    ring(13.6,12.2,19.55,20.23,RED,m,n=40)
    ring(10.2,9.7,20,20.4,CHROME,m,n=40)
    ring(4.1,2.3,21,21.44,INK,m,n=6)
    drum(2.32,21,21.22,VOID,m,n=6)
    studs(16.4,18.19,.82,8,m,pi/8)
    for i in range(12):
        box((0,14.3,19.72),(.34,.78,.18),INK,0,m@frame(rz=i*pi/6))
    box((0,11,20.36),(1.0,2.7,.32),RED,0,m)

# Castings are different sections, not a cylindrical bar recoloured for every robot.
front = frame(rx=pi/2)
start("cast")
casting([(0,12,14),(2,15,18),(9,17,19),(19,16,17.8),(34,12.6,14.8,1.1),
         (58,11.6,13,1.7),(73,11.6,12,1.3),(88,13,13),(96,13,14),(100,11,11)])
face = frame((49,-13.25,.9),rx=pi/2,rz=.052)
box((0,0,0),(54,18,2.8),BLACK,1.1,face)
box((0,0,.7),(53,17,2.8),PEARL,1.1,face)
badge((-17,0,2.15),4.6,face)
text("RoboLab",(4.8,0,2.16),8.1,face)
for x in [-23,23]:
    for y in [-6.1,6.1]:
        drum(.67,0,.36,TITANIUM,face @ frame((x,y,2.12)),n=8)
cable([(12,9,-9),(18,12,-14),(30,10,-15),(71,9,-13),(85,10,-12),(94,8,-8)],1.6)
for x,z in [(29,-14.4),(71,-12.5)]:
    box((x,10,z+2.5),(4,6,9),TITANIUM,.9)
box((72,0,13.7),(16,4,1.4),BLACK,.6)
box((72,0,14.45),(11,1.1,.18),RED,0)

start("fork")
casting([(0,11,14),(3,16,18),(15,15,18),(33,12,14),(52,11,12),
         (73,10,10),(84,12,11),(96,12,14),(100,10,12)],.50)
for y in [-1,1]:
    f=frame((51,y*11.25,0),rx=-y*pi/2,rz=y*.067)
    box((0,0,0),(49,10,2),TITANIUM,.95,f)
    box((0,0,.65),(47,8.4,1.5),BLACK,.68,f)
    for x in [-19,-16.5,-14]:
        box((x,0,1.5),(1,5,.28),RED if x==-19 else ALLOY,0,f)
    box((8,0,1.5),(17,1.25,.28),ALLOY,0,f)
cable([(17,9,7),(20,10,14),(38,9,13),(64,9,10),(83,10,11),(87,9,7)],1.2)
for x,z in [(23,14),(75,11)]:
    box((x,9,z-2),(3.2,4,7),BLACK,.7)
for i in range(4):
    box((30+i*3.7,0,14-i*.45),(1.4,11,.9),TITANIUM,.38)

start("paddle")
casting([(0,16,10),(4,20,13),(18,20,13),(48,17,11.5),(83,15,9.5),(95,15,9.5),(100,12,8)],.52)
m=frame((50,0,11.85),ry=.048)
box((0,0,0),(64,24,2),BLACK,.94,m)
box((0,0,.68),(63,23,1.8),PEARL,.8,m)
badge((-20,0,1.68),5.2,m)
text('RoboLab',(5,0,1.69),9.8,m)
for x in [-28,28]:
    for y in [-8.5,8.5]:
        drum(.77,1.54,1.79,TITANIUM,m@frame((x,y,0)),n=8)
for side in (-1,1):
    m=frame((46,side*17.53,0),rz=-side*.077)
    box((0,0,0),(49,1.6,5),BLACK,.55,m)
    box((0,side*.78,0),(34,.46,1.2),RED,0,m)
cable([(12,7,10),(22,14,23),(39,17,27),(70,15,24),(90,9,9)],1.6)

along=frame(ry=pi/2)
start("cobot")
lathe([(14,0),(16,4),(16,10),(15.5,13),(13,20),(11,25),
       (10.5,72),(11.9,78),(14,86),(14,93),(11,100)], PEARL,along)
for x,r,width,mat in [(21,13.2,2.4,BLACK),(23,12.6,1.6,RED),(24.6,12.5,1.2,ALLOY),
                      (72,11.9,1.5,CHROME),(73.5,12.3,2.6,BLACK),(76,12.8,1.5,RED)]:
    ring(r,r-2,x,x+width,mat,along)
f=frame((48,-10.5,0),rx=pi/2)
box((0,0,0),(40,10,1.8),PEARL,.75,f)
text("RoboLab",(3.7,0,1),7.2,f)
badge((-13,0,.95),3.8,f)

start("forearm")
lathe([(14,0),(16,6),(15.7,11),(12,19),(10.4,27),(10.4,70),(13.7,85),
       (14,93),(13,100)], PEARL,along)
for x,r,h,c in [(17,13.7,2.7,BLACK),(19.7,13,1.5,RED),(24,12,1,ALLOY),(74,12.4,3,ALLOY),
                (77,13,2,RED),(79,13.4,3,BLACK)]:
    ring(r,r-2,x,x+h,c,along)
for k in range(3):
    m=frame(rx=tau*k/3)
    box((50,-10.2,0),(31,1.5,4.7),TITANIUM,.7,m)
    box((42,-11,0),(7,.46,2.2),BLACK,0,m)

start("coupler")
lathe([(13.5,0),(15,4),(15,17),(12.5,30),(11,63),(12.2,76),(12.5,90),(10,100)],PEARL,along)
for x,r,h,mat in [(26,14,7,BLACK),(33,13,2.5,RED),(36,12.6,3,ALLOY),
                  (69,12.4,4,ALLOY),(73,12.7,3,BLACK)]:
    ring(r,r-2.8,x,x+h,mat,along)
for i in range(3):
    box((52,11.8,0),(16,1.15,2),TITANIUM,0,frame(rx=i*tau/3))

# Linear hardware is split into fixed guides and a moving saddle.
start("guide")
for x in [-6.8,6.8]:
    drum(2.35,0,100,CHROME,frame((x,0,0)),n=18)
drum(2.8,0,100,TITANIUM,n=18)
for i in range(18):
    ring(3.1,2.5,i*5.5+1,i*5.5+1.9,ALLOY,n=12)
for z in [0,100]:
    box((0,0,z),(23,13,4.8),BLACK,.9)
    box((0,0,z),(23.8,13.3,1.4),RED,.42)

start("slider")
box((0,0,0),(27,22,24),PEARL,2.6)
box((0,-10.9,0),(19,1.8,14),TITANIUM,.6)
box((0,-11.8,0),(14,.45,4),BLACK,0)
box((-3,-12.15,0),(6,.32,1.5),RED,0)
for z in [-11.5,11.5]:
    box((0,0,z),(27.7,22.5,2.4),TITANIUM,.6)
for x in [-7,7]:
    for z in [-12.9,12.9]:
        drum(4,z-1.1,z+1.1,SEAL,frame((x,0,0)),n=14)

start("linear")
drum(8.6,0,100,ALLOY)
for k in range(6):
    box((8.48,0,50),(.62,1.9,99),TITANIUM,0,frame(rz=k*pi/3))
for z,r,h,col in [(79,9.6,3,BLACK),(82,10,4,RED),(86,10.2,9,CHROME),(95,10,5,TITANIUM)]:
    drum(r,z,z+h,col,bevel=.4)

start("seal")
for z,r,h,col in [(-14,14,5,ALLOY),(-9,15,3,SEAL),(-6,16,10,PEARL),(4,16,2.5,RED),
                  (6.5,15,3,BLACK),(9.5,13,2,CHROME),(11.5,11,1.8,SEAL)]:
    drum(r,z,z+h,col,bevel=.55)

# Tools use positive X from the flange towards the actual TCP at (40, 0, 0).
def collet():
    for x,r,h,col in [(0,11,2.3,TITANIUM),(2.3,11.6,2,CHROME),(4.3,11.8,2,RED),(6.3,10.4,2.7,BLACK)]:
        drum(r,x,x+h,col,along,bevel=.28)
    studs(10.4,6.3,.64,6,along)

start("gripper")
collet()
box((13.8,0,0),(10,19,26),PEARL,1.4)
box((18.5,0,0),(3,17,25),BLACK,.7)
box((13.4,-9.6,0),(6,.8,13),TITANIUM,.3)
box((14,-10.03,2),(1,.23,5),LED,0)
start("finger")
box((21.6,0,8.8),(4.6,13,7),CHROME,.62)
box((30,0,9.7),(17,8,5),BLACK,.85)
box((36.8,0,8.5),(6.4,8.4,5),TITANIUM,.62)
box((36.8,0,5.7),(6.4,8.4,1.3),SEAL,.28)
for x in [26,31]:
    drum(1.22,4,4.45,ALLOY,frame((x,0,9.7),rx=pi/2),n=6)

start("laser")
collet()
lathe([(8,9),(8.7,10),(8.7,20),(7.2,25),(6.2,27)],PEARL,along)
for x,r,h,c in [(19.8,8.75,2.1,RED),(22,8.5,3,TITANIUM),(25,8.1,3,BLACK),(28,7,2.5,CHROME)]:
    drum(r,x,x+h,c,along,bevel=.3)
lathe([(6,30),(6.3,31),(4.2,34),(2.1,38),(1.2,39.2)],COPPER,along)
drum(1.22,39.2,40,ARC,along,n=14)
for i in range(8):
    box((14,8.73,0),(6,.34,.94),BLACK,0,frame(rx=i*pi/4))

start("suction")
collet()
drum(5.6,8.8,27,CHROME,along)
for a,r,h,c in [(10,8.3,3,PEARL),(14,7.8,3,TITANIUM),(17,7.5,1.5,RED),(23,7,4,COPPER)]:
    drum(r,a,a+h,c,along,6 if c==COPPER else 24,.4)
lathe([(5,27),(8.2,28),(9.6,29),(6.7,31),(10.1,32),(10.2,33),(7.6,35),
       (12.2,38),(12.3,40),(11,40),(5.5,36),(3,27)],SEAL,along,32,True)
ring(12.4,11.1,38.3,39.25,RED,along)

start("nest")
lathe([(26,0),(28,1.8),(28,6),(26,7),(22,7),(20,9),(20,21),(23,23),(23,25)],TITANIUM,n=36)
ring(28.25,27.5,3.3,4.5,RED,n=36)
ring(23,20,23.5,25.4,PEARL,n=36)
studs(24.7,7,1.15,6)
start("stand")
lathe([(29,0),(30,2),(30,6),(29,8),(22,8),(19,13),(19,86),(21,90),(24,94),(24,100)],PEARL,n=36)
ring(30.2,28.6,2.3,5.2,BLACK,n=36)
ring(19.42,18.8,15,20,TITANIUM,n=36)
ring(19.42,18.8,80,82,BLACK,n=36)
studs(25.7,8,1.4,8)
for angle in range(6):
    f=frame(rz=tau*angle/6)
    box((18.74,0,50),(1,5,45),ALLOY,.42,f)
start("blank")
lathe([(8,0),(9,1),(9,10),(8,11),(3.4,11),(3,10),(3,1),(3.4,0)],COPPER,n=24,close=True)
ring(9.14,8.7,2,3,CHROME,n=24)
ring(7.9,7.3,11,11.18,INK,n=24)

# Recessed station fascia, mounted under the front edge of a T-slot plate.
start("fascia")
f=frame(rx=pi/2)
box((0,0,-14),(310,52,28),BLACK,3,f)
box((0,0,0),(306,49,3),TITANIUM,1.4,f)
box((-89,0,2),(94,27,2.2),BLACK,1.1,f)
text("RoboLab",(-81,0,3.17),15,f,INK)
badge((-122,0,3.2),7.3,f)
for x in range(-26,54,5):
    box((x,0,1.55),(2.3,23,1.2),VOID,.5,f)
for x,c in [(68,LED),(85,COPPER)]:
    m=f@frame((x,0,1.5))
    drum(6,0,2.4,ALLOY,m,bevel=.55)
    drum(4.6,2.4,4.8,c,m,n=16,bevel=.8)
fstop=f@frame((117,0,1))
for r,a,b,c in [(17,0,4,COPPER),(10,4,11,BLACK),(14,10,18,RED),(11,18,18.2,RED)]:
    drum(r,a,b,c,fstop,bevel=1.25)
ring(9.8,9,18.1,18.3,INK,fstop)
for x in [-145,145]:
    for y in [-16,16]:
        m=f@frame((x,y,1.5))
        drum(2.3,0,.8,CHROME,m,n=12)
        drum(1.2,.8,.93,VOID,m,n=6)

# Plates with real central apertures and lightening holes.
def outline_plate(outline, holes, bottom, top, mat, bevel=.7):
    data=bpy.data.curves.new('Machined plate','CURVE')
    data.dimensions='2D'
    data.fill_mode='BOTH'
    data.extrude=(top-bottom)/2-bevel
    data.bevel_depth=bevel
    data.bevel_resolution=1
    for pts in [outline,*holes]:
        poly=data.splines.new('POLY')
        poly.points.add(len(pts)-1)
        for v,(x,y) in zip(poly.points,pts):
            v.co=(x,y,0,1)
        poly.use_cyclic_u=True
    object_for(data,mat,frame((0,0,(bottom+top)/2)))

def circle(r,x=0,y=0,n=40):
    return [(x+r*cos(-i*tau/n),y+r*sin(-i*tau/n)) for i in range(n)]

def radial_outline(r,angle,offset=0):
    return [(r*cos(a),r*sin(a)) for k in range(3) for a in
            (offset+tau*k/3-angle,offset+tau*k/3+angle)]

start("canopy")
outer=radial_outline(118,.208)
holes=[circle(28)] + [circle(13,70*cos(a),70*sin(a),20) for a in [0,tau/3,2*tau/3]]
outline_plate(outer, holes, 2, 23, PEARL,1.35)
outline_plate(outer, holes, -2, 2, BLACK)
outline_plate(outer, holes, 21, 23.8, ALLOY)
ring(53,27,23,28,BLACK,n=48)
ring(47,27,28,31,RED,n=48)
ring(45,27,31,36,PEARL,n=48)
ring(36,27,36,37.6,TITANIUM,n=48)
studs(41,36,1.75,9)
for k in range(3):
    m=frame(rz=k*tau/3)
    box((103,0,9),(31,69,33),PEARL,3,m)
    for y in [-1,1]:
        for j in range(4):
            box((97+j*4.1,y*13,25.9),(1.9,15,.82),BLACK,.2,m)
        box((101,y*34.7,13),(19,1.1,4.5),TITANIUM,.4,m)
    cap=frame((0,0,0),rz=(k+.5)*tau/3)@frame((79.1,0,12),rx=pi/2,rz=pi/2)
    box((0,0,0),(57,14,3),BLACK,1,cap)
    text("RoboLab",(5,0,1.54),10,cap,INK)
    badge((-19,0,1.58),4.9,cap)

start("spider")
plate=radial_outline(42,.33)
outline_plate(plate,[circle(11)],-9,4,PEARL)
outline_plate(plate,[circle(11)],4,7,TITANIUM)
drum(16,-13,7.6,BLACK,bevel=.65)
drum(16.6,-14,-11.3,RED)
studs(18.7,7,1.25,6)

start("tie")
drum(3.1,0,100,CARBON,n=16)
for k in [0,1]:
    m=frame((0,0,100*k),rx=k*pi)
    for z,r,h,mat in [(0,5.2,4.6,ALLOY),(4.6,4.7,1.6,BLACK),(6.2,4.2,.94,RED),(7.14,3.7,1.4,CHROME)]:
        drum(r,z,z+h,mat,m,n=16)

start("ball")
lathe([(7*sin(pi*i/12),-7*cos(pi*i/12)) for i in range(13)],CHROME,n=16)

start("barrel")
lathe([(10.2,0),(11.5,4),(11.5,13),(10,15),(10,76),(11.1,79),(11.1,94),(10,98)],PEARL,n=24)
for a,r,h,c in [(2,11.8,1.9,TITANIUM),(6,11.7,3,BLACK),(13,11.7,2.1,RED),(76,11,2,CHROME),
                (81,11.4,4,RED),(85,11.4,8,BLACK),(93,11,5,CHROME),(98,9.5,2,SEAL)]:
    drum(r,a,a+h,c,n=24,bevel=.52)
for k in range(3):
    m=frame(rz=tau*k/3)
    box((0,-10.04,44),(5,.81,35),TITANIUM,.3,m)
    box((0,-10.45,32),(2.5,.31,6),RED,0,m)
    box((0,-10.45,47),(2.5,.31,19),BLACK,0,m)

start("piston")
drum(5.7,0,100,CHROME,n=20)
for a,r,h,c in [(89,6.5,1.4,BLACK),(90.4,6.5,1.4,RED),(92,7,3,TITANIUM),(95,8,5,ALLOY)]:
    drum(r,a,a+h,c,n=20,bevel=.32)

start("clevis")
drum(14,-8,-5,BLACK,n=20,bevel=.62)
drum(12,-5,-3,CHROME,n=20,bevel=.5)
for side in [-1,1]:
    box((0,side*8.6,-1.2),(13,4.6,12.6),TITANIUM,1.3)
    drum(4.2,10,12,ALLOY,frame(rx=side*pi/2),n=18,bevel=.35)
    drum(2.3,12,12.28,BLACK,frame(rx=side*pi/2),n=6)
drum(6.4,-7,7,CHROME,frame(rx=pi/2),n=16)

for top in [False,True]:
    start("movingDeck" if top else "lowerDeck")
    r=107 if top else 168
    shift=-pi/3 if top else 0
    outline=radial_outline(r,pi/15,shift)
    holes=[circle(.195*r)] + [circle(r*.066,.58*r*cos(a),.58*r*sin(a),20)
                               for a in (shift,shift+tau/3,shift+2*tau/3)]
    bottom=7 if top else -27
    outline_plate(outline,holes,bottom,bottom+4.3,TITANIUM,.86)
    outline_plate(outline,holes,bottom+4.3,bottom+6,RED,.35)
    outline_plate(outline,holes,bottom+6,bottom+17.5,PEARL,1.1)
    outline_plate(outline,holes,bottom+17.5,bottom+20,ALLOY,.64)
    z=bottom+20
    ring(r*.416,r*.196,z,z+2,BLACK,n=48)
    ring(r*.36,r*.337,z+2,z+2.35,RED,n=48)
    ring(r*.31,r*.197,z+2,z+3.8,TITANIUM,n=48)
    ring(r*.247,r*.195,z+3.8,z+4.5,CHROME,n=48)
    studs(r*.385,z+2,1.45 if top else 2.1,12)
    for k in range(3):
        a=shift+k*tau/3
        for side in [-1,1]:
            m=frame(rz=a+side*.185)
            drum(4.2,z,z+.6,BLACK,m@frame((r-11,0,0)),n=16)
            drum(2.8,z+.6,z+1.25,CHROME,m@frame((r-11,0,0)),n=6)
            if not top:
                drum(12,-36,-27,SEAL,m@frame((r-16,0,0)),n=24,bevel=1.6)
        m=frame(rz=a)@frame((.79*r,0,z+.05),rz=pi/2)
        badge((-12,0,0),3.5,m)
        text('RoboLab',(4.5,0,.08),5.8,m)

start("liftDeck")
outline_plate(list(reversed(circle(98))),[circle(31)],0,10,PEARL)
ring(98,90,9.4,11.6,BLACK,n=40)
ring(97,94,11.6,12.1,RED,n=40)
ring(44,31,10,13.4,TITANIUM,n=40)
studs(38,13.4,1.7,12)
studs(85,10,1.7,16)

# Same interleaved coordinates and octet normals as the AXIAL film. Faces are
# batched by finish, with no shared vertices across finish boundaries.
def pack(objects, graph):
    triangles=defaultdict(list)
    for obj,mat in objects:
        evaluated=obj.evaluated_get(graph)
        geo=evaluated.to_mesh()
        world=evaluated.matrix_world
        transform=world.inverted().transposed().to_3x3()
        geo.calc_loop_triangles()
        coords=[tuple(round(v*100) for v in world@p.co) for p in geo.vertices]
        normals=[tuple(round(v*127) for v in (transform@p.vector).normalized()) for p in geo.corner_normals]
        for tri in geo.loop_triangles:
            if len({coords[i] for i in tri.vertices})==3:
                triangles[mat].extend(coords[i]+normals[j] for i,j in zip(tri.vertices,tri.loops))
        evaluated.to_mesh_clear()
    vertices,indices,groups=[],[],[]
    for mat,verts in sorted(triangles.items()):
        lut={}
        start=len(vertices)
        indices.extend(lut.setdefault(v,start+len(lut)) for v in verts)
        vertices.extend(lut)
        groups.append([mat,len(verts)])
    assert indices and max(indices)<65536
    def encode(b):
        return base64.b64encode(b).decode('ascii')
    return dict(groups=groups,vertices=encode(b''.join(struct.pack('<hhhbbb',*v) for v in vertices)),
                indices=encode(struct.pack('<%dH'%len(indices),*indices)))

bpy.context.view_layer.update()
graph=bpy.context.evaluated_depsgraph_get()
out={name:pack(objects,graph) for name,objects in parts.items()}
asset = '// Generated by tools/build-studio-parts.py. Local mm × 100 (i16 LE), normals (snorm8), triangles (u16 LE).\n'
asset += 'const StudioParts = {\n' + ',\n'.join('  '+k+':'+json.dumps(v,separators=(',',':')) for k,v in out.items()) + '\n};\n'
path=Path(__file__).resolve().parents[1]/'assets'/'studio-parts.js'
path.write_text(asset,encoding='utf-8',newline='\n')
print(len(parts),'components,',len(asset),'bytes')
