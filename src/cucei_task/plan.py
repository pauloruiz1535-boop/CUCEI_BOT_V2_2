"""Cinemática y perfiles de movimiento del CUCEI-BOT V2 (SI)."""
from math import sin, cos, atan2, hypot, acos, dist, ceil, sqrt, isfinite

JOINTS = ['joint_'+str(i) for i in range(1,5)]
LIMIT = (3.14,1.4,1.5,2.4)
VEL = (1.2,1.2,1.5,2.0)
ACC = (3.0,3.0,3.5,4.0)  # límite de planificación, no medición física
HOME = (-1.16,.45,.95,0.)
PARKS = (HOME, (1.16,.45,.95,0.))  # poses laterales fuera de la vista de la mesa
HIGH = .475
PICK = .333
WRIST_TOL = .025  # misma tolerancia final de joint_4 que control.yaml
CLASSES = ('rojo','verde','azul')

def slot(label,index):
    if index not in (0,1): raise ValueError('zona de salida sin espacio')
    return (.555+.067*index,.08+.067*CLASSES.index(label))

def fk(q):
    yaw,a,b,roll=q
    if not all(isfinite(v) for v in q): raise ValueError('posición articular no finita')
    # La muñeca gira alrededor de X local; el TCP está a 0.16 m del eje.
    r=.31*sin(a)+(.25+.16*cos(roll))*sin(a+b)
    lateral=-.16*sin(roll)
    return (r*cos(yaw)-lateral*sin(yaw), r*sin(yaw)+lateral*cos(yaw),
            .4+.31*cos(a)+(.25+.16*cos(roll))*cos(a+b))

def solutions(x,y,z):
    if not all(isfinite(v) for v in (x,y,z)): raise ValueError('posición no finita')
    r=hypot(x,y); h=z-.4
    c=(r*r+h*h-.31**2-.41**2)/(2*.31*.41)
    if abs(c)>1+1e-9: raise ValueError('punto fuera del alcance')
    b0=acos(max(-1.,min(1.,c)))
    result=[]
    for b in (b0,-b0):
        a=atan2(r,h)-atan2(.41*sin(b),.31+.41*cos(b))
        q=(atan2(y,x),a,b,0.)
        if all(abs(v)<=lim for v,lim in zip(q,LIMIT)): result.append(q)
    if not result: raise ValueError('límite articular')
    return result

def ik(x,y,z): return solutions(x,y,z)[0]

def duration(start,goal,speed=0.85):
    if not .1<=speed<=1: raise ValueError('factor velocidad fuera de rango')
    delta=[abs(a-b) for a,b in zip(start,goal)]
    # s=3t²-2t³: máximo de s'=1.5, máximo de |s''|=6.
    return max(.35,max(1.5*d/(speed*v) for d,v in zip(delta,VEL)),
               max(sqrt(6*d/(speed*a)) for d,a in zip(delta,ACC)))

def validate(q,carrying):
    if any(not isfinite(v) or abs(v)>lim+1e-6 for v,lim in zip(q,LIMIT)):
        raise ValueError('límite en ruta')
    if abs(q[3])>WRIST_TOL+1e-9: raise ValueError(f'muñeca fuera de tolerancia: {q[3]:.6f} rad')
    yaw,a,b,roll=q; r=0.; z=.4; lateral=0.
    for length,angle,radius,tilt in ((.31,a,.054,0.),(.25,a+b,.046,0.),(.13,a+b,.039,roll),(.03,a+b,.012,roll)):
        dr=length*cos(tilt)*sin(angle); dz=length*cos(tilt)*cos(angle); dl=-length*sin(tilt)
        for k in range(1,13):
            rr=r+dr*k/12; zz=z+dz*k/12; ll=lateral+dl*k/12
            x,y=rr*cos(yaw)-ll*sin(yaw),rr*sin(yaw)+ll*cos(yaw)
            if .50-radius<x<.68+radius and abs(y)<.285+radius and zz-radius<.279:
                raise ValueError('intersección prevista con la mesa')
        r+=dr; z+=dz; lateral+=dl
    if carrying and fk(q)[2]<PICK-.001: raise ValueError('carga demasiado baja')

def route(start,goal,carrying=False,speed=.85):
    steps=max(2,ceil(max(abs(a-b) for a,b in zip(start,goal))/.02))
    T=duration(start,goal,speed); result=[]
    for i in range(steps+1):
        t=i/steps; s=t*t*(3-2*t)
        q=tuple(a+(b-a)*s for a,b in zip(start,goal))
        validate(q,carrying)
        if i: result.append((q,T*t))
    return result

def velocity(start,goal,sec,T):
    t=sec/T
    return [(b-a)*6*t*(1-t)/T for a,b in zip(start,goal)]

def best_route(start,xyz,carrying=False,speed=.85):
    choices=[]
    for q in solutions(*xyz):
        try:
            path=route(start,q,carrying,speed)
            choices.append((path[-1][1],q))
        except ValueError: pass
    if not choices: raise ValueError('ninguna rama con trayectoria válida')
    return min(choices)[1]

def plan_cycle(start,obj,index,speed=.85):
    label,x,y,_=obj; dst=slot(label,index)
    poses=[(x,y,HIGH),(x,y,PICK),(x,y,HIGH),(*dst,HIGH),(*dst,PICK),(*dst,HIGH)]
    q=start; total=0.; targets=[]
    for j,p in enumerate(poses):
        target=best_route(q,p,2<=j<=4,speed)
        total+=duration(q,target,speed); targets.append(target); q=target
    parks=[]
    for park in PARKS:
        try: parks.append((route(q,park,False,speed)[-1][1],park))
        except ValueError: pass
    if not parks: raise ValueError('sin pose de inspección alcanzable')
    dt,park=min(parks); targets.append(park)
    return total+dt,targets,dst


def check_deposit(observed,label,origin,target,expected):
    """Verifica destino y origen sin confundir una pieza vecina con la nueva."""
    remaining=[p for p in observed if p[2]<0]
    err=min((dist(p[1:3],target) for p in observed if p[0]==label and p[2]>0),default=float('inf'))
    origin_clear=not any(dist(p[1:3],origin)<.025 for p in remaining)
    valid=err<=.028 and len(remaining)==expected and origin_clear
    return valid,err,f'error XY={err:.4f} m; entrada={len(remaining)}/{expected}; origen libre={origin_clear}'
