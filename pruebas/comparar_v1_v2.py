"""Comparación fuera de Gazebo: mismo conjunto de posiciones, no tiempos medidos."""
import sys,json,random,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/cucei_task'))
import plan as v2
import plan_v1 as v1

def compare(n=30):
    old=[]; new=[]; legs=0
    for seed in range(n):
        rng=random.Random(seed); sites=[(x,y) for x in (.555,.622) for y in (-.08,-.147,-.214)]
        labels=list(v2.CLASSES)*2; rng.shuffle(sites); rng.shuffle(labels)
        objects=[[label,x+rng.uniform(-.005,.005),y+rng.uniform(-.005,.005),.32] for (x,y),label in zip(sites,labels)]
        count={k:0 for k in labels}; elapsed=0.; q=v1.HOME
        for label,x,y,_ in sorted(objects,key=lambda p:p[2]):
            target=v1.slot(label,count[label]); count[label]+=1
            for j,xyz in enumerate([(x,y,v1.HIGH),(x,y,v1.PICK),(x,y,v1.HIGH),(*target,v1.HIGH),(*target,v1.PICK),(*target,v1.HIGH)]):
                goal=v1.ik(*xyz); elapsed+=v1.route(q,goal,2<=j<=4)[-1][1]; q=goal
            elapsed+=v1.route(q,v1.HOME)[-1][1]; q=v1.HOME
        old.append(elapsed)
        count={k:0 for k in labels}; elapsed=0.; q=v2.HOME
        while objects:
            candidates=[(v2.plan_cycle(q,o,count[o[0]]),i) for i,o in enumerate(objects)]
            (cost,targets,_),i=min(candidates,key=lambda c:c[0][0]); obj=objects.pop(i); count[obj[0]]+=1
            for j,goal in enumerate(targets):
                path=v2.route(q,goal,2<=j<=4); T=path[-1][1]
                for k,(a,b) in enumerate(zip(q,goal)):
                    assert 1.5*abs(a-b)/T<=.85*v2.VEL[k]+1e-9
                    assert 6*abs(a-b)/T**2<=.85*v2.ACC[k]+1e-9
                q=goal; legs+=1
            elapsed+=cost
        new.append(elapsed)
    a=sum(old)/n;b=sum(new)/n
    return dict(escenas=n,piezas=n*6,tramos_v2=legs,segundos_plan_v1=a,segundos_plan_v2=b,reduccion_pct=100*(a-b)/a,nota='Solo duración de trayectorias planificadas; excluye visión, acople, arranque y dinámica real.')
if __name__=='__main__': print(json.dumps(compare(),indent=2,ensure_ascii=False))
