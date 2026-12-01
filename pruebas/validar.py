"""Regenera los ensayos fuera de ROS con imágenes independientes del entrenamiento."""
import sys
import json
from pathlib import Path
from math import dist
from time import perf_counter_ns
import numpy as np
from scipy.optimize import linear_sum_assignment
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'src/cucei_task'),str(root/'src/cucei_vision')]
from plan import HOME, HIGH, PICK, fk, ik, route, slot, CLASSES
from color import detect, PIGMENTS

def trajectories():
    rng=np.random.default_rng(27); errors=[]; legs=0
    for i in range(120):
        xy=(rng.choice([.555,.622])+rng.uniform(-.005,.005),rng.choice([-.08,-.147,-.214])+rng.uniform(-.005,.005))
        dst=slot(CLASSES[i%3],i%2)
        poses=[(*xy,HIGH),(*xy,PICK),(*xy,HIGH),(*dst,HIGH),(*dst,PICK),(*dst,HIGH)]
        prev=HOME
        for j,p in enumerate(poses):
            q=ik(*p); route(prev,q,2<=j<=4); errors.append(dist(p,fk(q))); prev=q; legs+=1
        route(prev,HOME); legs+=1
    return dict(ciclos=120,tramos=legs,max_error_m=max(errors))

def images():
    rng=np.random.default_rng(1049); stats={}
    yy,xx=np.indices((160,240))
    for mode in ['normal','dominante','penumbra','solape']:
        counts={m:[0,0,0,0.] for m in ('clasico','ia')}
        for i in range(30):
            image=np.full((160,240,3),85,dtype=np.float64)
            centers=[]
            for k,x in enumerate((48,118,190)):
                if mode=='solape' and k==1:x=58
                u=x+rng.integers(-3,4); v=80+rng.integers(-3,4)
                centers.append((u,v))
                color=PIGMENTS[k]*rng.uniform(.8,1.2,3)
                if mode=='dominante':color*=np.array([.72,2.25,.72])
                if mode=='penumbra':color*=rng.uniform(.12,.28)
                mask=(xx-u)**2+(yy-v)**2<=14**2
                image[mask]=color+rng.normal(0,3,(mask.sum(),3))
            frame=np.uint8(image.clip(0,255))
            for m,a in counts.items():
                t=perf_counter_ns(); pred=detect(frame,m); a[3]+=(perf_counter_ns()-t)/1e6
                a[2]+=len(pred)
                if not pred:continue
                cost=[[dist(center,p[1:]) for p in pred] for center in centers]
                ix,jx=linear_sum_assignment(cost)
                for k,j in zip(ix,jx):
                    if cost[k][j]<=12:
                        a[1]+=1; a[0]+=pred[j][0]==CLASSES[k]
        stats[mode]={m:dict(correctas=int(a[0]),localizadas=a[1],predicciones=a[2],objetos=90,ms_imagen=round(a[3]/30,3)) for m,a in counts.items()}
    return stats
if __name__=='__main__':
    result=dict(cinematica=trajectories(),vision=images())
    print(json.dumps(result,indent=2))
