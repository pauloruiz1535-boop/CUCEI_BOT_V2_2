from random import Random
from xml.etree import ElementTree as ET
from pathlib import Path
from tempfile import NamedTemporaryFile
import xacro
COLORS={'rojo':'0.78 0.10 0.07 1','verde':'0.08 0.72 0.13 1','azul':'0.07 0.17 0.82 1'}

def make_world(source,n,seed):
    if not 3<=n<=6: raise ValueError('cantidad debe estar entre 3 y 6')
    root=ET.fromstring(xacro.process_file(str(source)).toxml())
    world=root.find('world')
    rng=Random(seed)
    sites=[(x,y) for x in (.555,.622) for y in (-.08,-.147,-.214)]
    rng.shuffle(sites)
    labels=(list(COLORS)*2)[:n]; rng.shuffle(labels)
    for i,((x,y),label) in enumerate(zip(sites,labels)):
        color=COLORS[label]; x+=rng.uniform(-.005,.005); y+=rng.uniform(-.005,.005)
        geom='<geometry><cylinder><radius>0.019</radius><length>0.04</length></cylinder></geometry>'
        world.append(ET.fromstring(f'''<model name="pieza_{i}"><pose>{x} {y} .301 0 0 0</pose><link name="cuerpo">
          <inertial><mass>.04</mass><inertia><ixx>.00000894</ixx><iyy>.00000894</iyy><izz>.00000722</izz></inertia></inertial>
          <visual name="v">{geom}<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>
          <collision name="c">{geom}</collision></link></model>'''))
    # Las marcas son tonos neutros para que la cámara solo segmente las piezas.
    for j,label in enumerate(COLORS):
        for k,x in enumerate((.555,.622)):
            world.append(ET.fromstring(f'''<model name="destino_{label}_{k}"><static>true</static>
            <pose>{x} {.08+j*.067} .2802 0 0 0</pose><link name="marca"><visual name="v">
            <geometry><box><size>.053 .053 .0003</size></box></geometry>
            <material><ambient>.25 .25 .25 1</ambient><diffuse>.25 .25 .25 1</diffuse></material>
            </visual></link></model>'''))
    with NamedTemporaryFile(suffix='.sdf',delete=False) as f:
        f.write(ET.tostring(root)); return f.name
