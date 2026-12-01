"""Regresión sin ROS: desviación tras liberar, continuidad y verificación visual."""
import json, random, sys
from pathlib import Path
from math import dist
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/cucei_task'))
from plan import (HOME,HIGH,PICK,CLASSES,WRIST_TOL,ik,fk,slot,route,
                  plan_cycle,check_deposit)

def test():
    retreats=0; cycles=0; scenes=0; max_error=0.
    for label in CLASSES:
        for index in (0,1):
            xy=slot(label,index); release=ik(*xy,PICK); lift=ik(*xy,HIGH)
            for roll in (-.025,-.02,-.001,-.00002,.00002,.001,.02,.025):
                measured=(*release[:3],roll)
                path=route(measured,lift,False)
                assert path[-1][0]==lift
                assert abs(path[0][0][3])<=abs(roll)
                assert dist(fk(measured),fk(release))<=.16*abs(roll)+1e-10
                retreats+=1
            for roll in (-.026,.026):
                try: route((*release[:3],roll),lift)
                except ValueError as e: assert 'muñeca fuera' in str(e)
                else: raise AssertionError('desviación excesiva aceptada')
    for n in (3,6):
        for seed in range(30):
            rng=random.Random(seed); sites=[(x,y) for x in (.555,.622) for y in (-.08,-.147,-.214)]
            rng.shuffle(sites); labels=(list(CLASSES)*2)[:n]; rng.shuffle(labels)
            objects=[[label,x+rng.uniform(-.005,.005),y+rng.uniform(-.005,.005),.32] for (x,y),label in zip(sites,labels)]
            q=HOME; count=dict.fromkeys(CLASSES,0); placed=[]
            while objects:
                (cost,targets,dst),i=min(((plan_cycle(q,o,count[o[0]]),i) for i,o in enumerate(objects)),key=lambda item:item[0][0])
                obj=objects.pop(i); label,x,y,_=obj
                for j,g in enumerate(targets):
                    if j==5: q=(*q[:3],rng.choice((-.025,-.02,.02,.025)))
                    route(q,g,2<=j<=4); q=g
                deposited=[label,*dst,.32]
                assert not check_deposit(objects+placed,label,(x,y),dst,len(objects))[0]
                placed.append(deposited)
                ok,error,_=check_deposit(objects+placed,label,(x,y),dst,len(objects))
                assert ok; max_error=max(error,max_error)
                count[label]+=1; cycles+=1
            assert len(placed)==n; scenes+=1
    return dict(retiros_con_perturbacion=retreats,escenas_logicas=scenes,ciclos_logicos=cycles,
                error_destino_sintetico_m=max_error,nota='Pruebas de planificación y observaciones sintéticas; no son corridas Gazebo.')
if __name__=='__main__': print(json.dumps(test(),indent=2,ensure_ascii=False))
