"""Cinemática del CUCEI-BOT. Los ángulos positivos inclinan los eslabones hacia +X."""
from math import sin, cos, atan2, hypot, acos, pi, dist, ceil

JOINTS = ['joint_'+str(i) for i in range(1,5)]
LIMIT = (3.14,1.4,1.5,2.4)
VEL = (1.2,1.2,1.5,2.0)
HOME = (-1.16,.45,.95,0.)
HIGH = .475
PICK = .333
CLASSES = ('rojo','verde','azul')

def slot(label,index):
    if index not in (0,1):
        raise ValueError('zona de salida sin espacio')
    return (.555+.067*index,.08+.067*CLASSES.index(label))

def fk(q):
    yaw,a,b,roll=q
    if abs(roll)>1e-5:
        raise ValueError('la solución de tarea conserva la muñeca neutra')
    r=.31*sin(a)+.41*sin(a+b)
    return r*cos(yaw),r*sin(yaw),.4+.31*cos(a)+.41*cos(a+b)

def ik(x,y,z):
    r=hypot(x,y); h=z-.4
    c=(r*r+h*h-.31**2-.41**2)/(2*.31*.41)
    if abs(c)>1: raise ValueError('punto fuera del alcance')
    b=acos(c)
    a=atan2(r,h)-atan2(.41*sin(b),.31+.41*cos(b))
    q=(atan2(y,x),a,b,0.)
    if any(abs(v)>lim for v,lim in zip(q,LIMIT)): raise ValueError('límite articular')
    return q

def route(start,goal,carrying=False):
    # Interpolación articular densa. Valida cada cápsula contra la mesa.
    steps=max(2,ceil(max(abs(a-b) for a,b in zip(start,goal))/.025))
    duration=max(.65, max(2.2*abs(a-b)/v for a,b,v in zip(start,goal,VEL)))
    result=[]
    for i in range(1,steps+1):
        t=i/steps
        s=t*t*(3-2*t)
        q=tuple(a+(b-a)*s for a,b in zip(start,goal))
        if any(abs(v)>lim+.001 for v,lim in zip(q,LIMIT)): raise ValueError('límite en ruta')
        yaw,a,b,_=q
        r=0.; z=.4
        for length,angle,radius in ((.31,a,.054),(.25,a+b,.046),(.13,a+b,.039),(.03,a+b,.012)):
            for k in range(1,13):
                rr=r+length*sin(angle)*k/12
                zz=z+length*cos(angle)*k/12
                x,y=rr*cos(yaw),rr*sin(yaw)
                if .50-radius<x<.68+radius and abs(y)<.285+radius and zz-radius<.279:
                    raise ValueError('intersección prevista con la mesa')
            r+=length*sin(angle); z+=length*cos(angle)
        if carrying and fk(q)[2] < PICK-.001: raise ValueError('carga demasiado baja')
        result.append((q,duration*t))
    return result
