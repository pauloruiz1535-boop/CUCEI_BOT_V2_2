#!/usr/bin/env python3
"""Evalúa imágenes de DETECTAR contra las posiciones iniciales del SDF del mismo ensayo."""
import argparse, sys, json, time
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from scipy.optimize import linear_sum_assignment
import rosbag2_py as bag
from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import deserialize_message
from cv_bridge import CvBridge
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/cucei_vision'))
from color import detect, NAMES

def evaluate(folder):
    world=ET.parse(folder/'escena_inicial.sdf')
    truth=[]
    for m in world.findall('.//world/model'):
        if m.get('name').startswith('pieza_'):
            x,y=map(float,m.findtext('pose').split()[:2])
            rgb=list(map(float,m.findtext('.//material/diffuse').split()[:3]))
            truth.append((NAMES[int(np.argmax(rgb))],x,y))
    reader=bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(folder/'bag'),storage_id='sqlite3'),bag.ConverterOptions('',''))
    types={v.name:v.type for v in reader.get_all_topics_and_types()}
    phase=''; k=None; rows=[]; bridge=CvBridge()
    while reader.has_next():
        name,data,_=reader.read_next()
        if name not in ('/estado','/camara/info','/camara/imagen'):continue
        msg=deserialize_message(data,get_message(types[name]))
        if name=='/estado':
            if msg.data=='APROXIMAR':break
            phase=msg.data
        elif name=='/camara/info': k=msg.k
        elif phase=='DETECTAR' and k is not None:
            img=bridge.imgmsg_to_cv2(msg,'rgb8')
            for method in ('clasico','ia'):
                start=time.perf_counter_ns(); preds=detect(img,method)
                ms=(time.perf_counter_ns()-start)/1e6
                coords=[(c,.585-(v-k[5])*.73/k[4],-(u-k[2])*.73/k[0]) for c,u,v in preds]
                coords=[p for p in coords if .512<p[1]<.674 and -.275<p[2]<0]
                correct=matched=0; errors=[]
                if coords:
                    cost=np.array([[np.hypot(x-a,y-b) for _,a,b in coords] for _,x,y in truth])
                    ix,jx=linear_sum_assignment(cost)
                    for i,j in zip(ix,jx):
                        if cost[i,j]<.028:
                            matched+=1;correct+=int(coords[j][0]==truth[i][0]);errors.append(float(cost[i,j]))
                rows.append(dict(metodo=method,objetos=len(truth),predicciones=len(coords),localizadas=matched,correctas=correct,ms=ms,errores_m=errors))
    if not rows:raise RuntimeError('El bag carece de imágenes calibradas entre DETECTAR y APROXIMAR')
    (folder/'comparacion_gazebo.json').write_text(json.dumps(rows,indent=2))
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('directorio',type=Path)
    evaluate(ap.parse_args().directorio)
