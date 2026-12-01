#!/usr/bin/env python3
import json
import os
import time
import uuid
from math import dist, isfinite
from collections import deque
from statistics import median
from action_msgs.msg import GoalStatus
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from plan import JOINTS, HOME, PARKS, CLASSES, WRIST_TOL, route, velocity, plan_cycle, check_deposit

class Fault(Exception):
    pass

class Rejected(Fault):
    pass

class Task(Node):
    def __init__(self):
        super().__init__('gestor')
        self.total=self.declare_parameter('cantidad',3).value
        if not 3<=self.total<=6: raise ValueError('cantidad debe estar entre 3 y 6')
        self.folder=Path(self.declare_parameter('salida','evidencia').value)
        self.folder.mkdir(exist_ok=True,parents=True)
        self.states=self.create_publisher(String,'/estado',10)
        self.draw=self.create_publisher(Marker,'/estado_visual',10)
        self.order=self.create_publisher(String,'/acople/orden',10)
        self.create_subscription(String,'/acople/estado',self.ack,10)
        self.seq=0; self.seen=[]; self.frames=deque(maxlen=8); self.angles=None; self.joint_stamp=0.; self.joint_seq=0; self.reply=''
        self.speed=float(self.declare_parameter('velocidad',.85).value)
        if not .1<=self.speed<=1: raise ValueError('velocidad debe estar entre .1 y 1')
        self.phase='ARRANQUE'; self.uncertain=False; self.planned=0.; self.wall_start=time.monotonic()
        self.create_subscription(String,'/piezas',self.vision,10)
        self.create_subscription(JointState,'/joint_states',self.joints,10)
        self.action=ActionClient(self,FollowJointTrajectory,'/brazo/follow_joint_trajectory')
        self.gripper=ActionClient(self,FollowJointTrajectory,'/garra/follow_joint_trajectory')
        self.controllers=self.create_client(ListControllers,'/controller_manager/list_controllers')
        self.records=[]; self.faults=[]; self.count={k:0 for k in CLASSES}
        self.holding=False; self.fingers=None
    def ack(self,m): self.reply=m.data
    def vision(self,m):
        try:
            rows=json.loads(m.data)
            if not isinstance(rows,list): return
            clean=[list(p) for p in rows if isinstance(p,list) and len(p)==4 and p[0] in CLASSES and all(isinstance(v,(float,int)) and isfinite(v) for v in p[1:])]
        except (ValueError,TypeError): return
        self.seq+=1; self.seen=clean; self.frames.append((self.seq,clean))
    def joints(self,m):
        values=dict(zip(m.name,m.position))
        if all(j in values and isfinite(values[j]) for j in ('garra_izquierda','garra_derecha')):
            self.fingers=tuple(values[j] for j in ('garra_izquierda','garra_derecha'))
        if all(j in values and isfinite(values[j]) for j in JOINTS):
            self.angles=tuple(values[j] for j in JOINTS); self.joint_stamp=time.monotonic(); self.joint_seq+=1
    def wait(self,predicate,timeout,reason):
        end=time.monotonic()+timeout
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.075)
            if predicate(): return
        raise Fault(reason)
    def state(self,name):
        self.phase=name
        self.states.publish(String(data=name)); self.get_logger().info(name)
        m=Marker(); m.header.frame_id='base_link'; m.ns='ciclo'; m.type=Marker.TEXT_VIEW_FACING
        m.pose.orientation.w=1.; m.pose.position.z=.95; m.scale.z=.065
        m.color.r=m.color.g=m.color.b=m.color.a=1.; m.text=name
        self.draw.publish(m)
    def settled_angles(self,settle=0.,timeout=8.):
        # Esperar muestras nuevas, no reutilizar una lectura anterior al acople.
        last=self.joint_seq; stable_since=None; previous=None; samples=0
        def ready():
            nonlocal last,stable_since,previous,samples
            now=time.monotonic()
            if self.joint_seq==last: return False
            last=self.joint_seq
            q=self.angles
            if q is None or now-self.joint_stamp>.5 or abs(q[3])>WRIST_TOL:
                stable_since=None; previous=None; samples=0; return False
            if previous is None or max(abs(a-b) for a,b in zip(q,previous))>.002:
                stable_since=now; samples=1
            else:
                samples+=1
            previous=q
            return samples>=2 and now-stable_since>=settle
        self.wait(ready,timeout,'muñeca o brazo sin estabilizar; revisar /joint_states')
        return self.angles
    def move(self,q):
        start=self.settled_angles()
        # No omitir la corrección de muñeca aunque los otros ejes estén cerca.
        if max(abs(a-b) for a,b in zip(start,q))<.005 and abs(start[3]-q[3])<.001: return
        path=route(start,q,self.holding,self.speed); T=path[-1][1]
        self.planned+=T
        goal=FollowJointTrajectory.Goal(); goal.trajectory.joint_names=JOINTS
        goal.trajectory.points.append(JointTrajectoryPoint(positions=list(start),velocities=[0.]*4,time_from_start=Duration()))
        for pos,sec in path:
            ns=round(sec*1e9)
            point=JointTrajectoryPoint(positions=list(pos),velocities=velocity(start,q,sec,T),time_from_start=Duration(sec=ns//10**9,nanosec=ns%10**9))
            goal.trajectory.points.append(point)
        f=self.action.send_goal_async(goal)
        self.uncertain=True
        self.wait(f.done,8,'acción sin respuesta')
        handle=f.result()
        if not handle.accepted:
            self.uncertain=False; raise Fault('trayectoria rechazada')
        result=handle.get_result_async()
        try: self.wait(result.done,30,'trayectoria agotó tiempo')
        except Fault:
            cancel=handle.cancel_goal_async(); self.wait(cancel.done,4,'sin confirmación de cancelación')
            raise
        response=result.result()
        if response.status!=GoalStatus.STATUS_SUCCEEDED or response.result.error_code!=0:
            raise Fault(response.result.error_string or 'acción no exitosa')
        self.uncertain=False
    def move_gripper(self,verb):
        self.uncertain=True
        pos=0.012 if verb=='abrir' else 0.0
        goal=FollowJointTrajectory.Goal()
        goal.trajectory.joint_names=['garra_izquierda','garra_derecha']
        goal.trajectory.points=[JointTrajectoryPoint(positions=[pos,pos],time_from_start=Duration(sec=1,nanosec=200000000))]
        future=self.gripper.send_goal_async(goal)
        self.wait(future.done,8,'garra sin respuesta')
        handle=future.result()
        if not handle.accepted:
            self.uncertain=False
            raise Rejected('movimiento de garra rechazado (controlador todavía no activo)')
        result=handle.get_result_async()
        try: self.wait(result.done,10,'garra agotó tiempo')
        except Fault:
            cancel=handle.cancel_goal_async(); self.wait(cancel.done,4,'sin confirmación de cancelación de garra')
            raise
        response=result.result()
        if response.status!=GoalStatus.STATUS_SUCCEEDED or response.result.error_code!=0:
            raise Fault(f'garra {verb}: estado={response.status}, código={response.result.error_code}, '
                        f'{response.result.error_string}; objetivo={pos:.3f}, dedos={self.fingers}')
        self.uncertain=False
        self.get_logger().info(f'Garra {verb}: objetivo={pos:.3f}, dedos={self.fingers}')
    def grip(self,verb):
        # Mantener el orden de la V2.1 comprobada por Claudio.
        self.move_gripper(verb)
        self.acople(verb)
        if verb=='abrir':
            self.settled_angles(settle=.3)
            self.get_logger().info(f'Liberación estable: joint_4={self.angles[3]:.6f} rad')
    def acople(self,verb):
        msg=String(data=uuid.uuid4().hex+' '+verb)
        self.uncertain=True
        for _ in range(8):
            self.order.publish(msg)
            try: self.wait(lambda:self.reply.startswith(msg.data+' '),1,'sin acuse del acople')
            except Fault: continue
            self.uncertain=False
            if not self.reply.endswith(' ok'):
                if verb=='verificar': self.uncertain=True
                raise Fault(f'acople {verb}: {self.reply}')
            if verb in ('cerrar','abrir'): self.holding=(verb=='cerrar')
            self.get_logger().info(f'Acople {verb}: confirmado')
            return
        raise Fault('acople sin comunicación')
    def observe(self):
        old=self.seq
        self.wait(lambda:self.seq>=old+3,8,'sin tres imágenes frescas')
        frames=[rows for seq,rows in self.frames if seq>old][-3:]
        if len(frames)<3: raise Fault('observaciones insuficientes')
        stable=[]
        for p in frames[-1]:
            matches=[p]
            for frame in frames[:-1]:
                near=[r for r in frame if r[0]==p[0] and dist(r[1:3],p[1:3])<.018]
                if near: matches.append(min(near,key=lambda r:dist(r[1:3],p[1:3])))
            if len(matches)==3:
                stable.append([p[0],*[median(r[i] for r in matches) for i in (1,2,3)]])
        return stable
    def scan_poses(self):
        # Preferir la posición de inspección actual; si hay oclusión,
        # cambiar de lado sin tocar las piezas ya depositadas.
        yield None
        for park in PARKS:
            if self.angles is not None and max(abs(a-b) for a,b in zip(self.angles,park))<.04:
                continue
            try: route(self.angles,park,False,self.speed)
            except ValueError: continue
            yield park
    def inspect(self,accept,description):
        detail='sin observaciones'
        for park in self.scan_poses():
            if park is not None:
                self.get_logger().warn(f'{description}: cambiando pose de inspección')
                self.move(park)
            consecutive=0
            for attempt in range(10):
                try: observed=self.observe()
                except Fault as exc:
                    detail=str(exc); consecutive=0
                    self.get_logger().warn(f'{description}: {detail}')
                    break  # no repetir 10 veces una cámara sin imágenes
                valid,value,detail=accept(observed)
                consecutive=consecutive+1 if valid else 0
                if consecutive>=2:
                    self.get_logger().info(f'{description}: {detail}')
                    return value
                if attempt in (0,4,9):
                    self.get_logger().info(f'{description}: intento {attempt+1}/10; {detail}')
        raise Fault(f'{description} no confirmada: {detail}')
    def cycle(self):
        if len(self.records)==self.total: return False
        self.state('DETECTAR')
        expected=self.total-len(self.records)
        def check_input(observed):
            objects=[p for p in observed if p[2]<0]
            return len(objects)==expected,objects,f'entrada={len(objects)}/{expected}'
        objects=self.inspect(check_input,'Detección de entrada')
        options=[]
        start_angles=self.settled_angles()
        for obj in objects:
            try:
                cost,targets,target=plan_cycle(start_angles,obj,self.count[obj[0]],self.speed)
                options.append((cost,obj,targets,target))
            except ValueError: continue
        if not options: raise Fault('sin candidato con ruta completa válida')
        cost,(label,x,y,_),q,target=min(options,key=lambda p:p[0])
        start=self.get_clock().now().nanoseconds; wall=time.monotonic()
        planned_start=self.planned
        self.state('APROXIMAR'); self.move(q[0])
        self.state('TOMAR'); self.move(q[1]); self.grip('cerrar')
        self.state('TRANSPORTAR'); self.move(q[2]); self.acople('verificar'); self.move(q[3]); self.acople('verificar')
        self.state('SOLTAR'); self.move(q[4]); self.grip('abrir'); self.move(q[5])
        self.state('VERIFICAR'); self.move(q[6])
        # No repetir el ciclo de agarre si la pieza ya fue liberada.
        # Reobservar desde posiciones alternativas hasta confirmar el depósito.
        def check(observed):
            return check_deposit(observed,label,(x,y),target,len(objects)-1)
        err=self.inspect(check,'Depósito')
        self.records.append(dict(clase=label,origen=[x,y],destino=target,error_m=err,
                                 tiempo_s=(self.get_clock().now().nanoseconds-start)*1e-9,
                                 tiempo_pared_s=time.monotonic()-wall,tiempo_planificado_s=self.planned-planned_start))
        self.count[label]+=1
        return True
    def wait_controllers(self):
        required={'joint_state_broadcaster','brazo','garra'}
        if not self.controllers.wait_for_service(timeout_sec=90):
            raise Fault('servicio list_controllers no disponible')
        deadline=time.monotonic()+90; active=set()
        while rclpy.ok() and time.monotonic()<deadline:
            f=self.controllers.call_async(ListControllers.Request())
            self.wait(f.done,5,'list_controllers sin respuesta')
            active={c.name for c in f.result().controller if c.state=='active'}
            if required<=active: return
            time.sleep(.5)
        raise Fault(f'controladores no activos: {required-active}')
    def run(self):
        retries=0; success=False
        try:
            self.wait_controllers()
            if not self.action.wait_for_server(timeout_sec=90): raise Fault('controlador no disponible')
            if not self.gripper.wait_for_server(timeout_sec=90): raise Fault('controlador de garra no disponible')
            # El servidor puede anunciarse antes de que el controlador esté activo.
            for attempt in range(30):
                try:
                    self.move_gripper('abrir'); break
                except Rejected as exc:
                    if attempt==29: raise
                    self.get_logger().warn(f'{exc}; intento {attempt+1}/30')
                    time.sleep(1.0)
            self.state('HOME'); self.move(HOME)
            while True:
                try:
                    if not self.cycle(): success=True; break
                    retries=0
                except (Fault,ValueError) as exc:
                    self.faults.append([self.phase,str(exc)])
                    self.get_logger().error(f'Fallo en {self.phase}: {exc}')
                    self.state('RECUPERACIÓN')
                    # En transporte, una caída o una liberación a ciegas dañaría la corrida.
                    if self.holding or self.uncertain or retries>=2 or self.faults[-1][0] in ('VERIFICAR','SOLTAR'): break
                    self.grip('abrir'); self.move(HOME); retries+=1
        except (Fault,ValueError) as exc:
            self.faults.append(['arranque/recuperación',str(exc)])
            self.get_logger().error(f'Fallo en arranque/recuperación: {exc}')
        self.state('FIN' if success else 'FALLO')
        data=dict(completa=success,esperadas=self.total,confirmadas=len(self.records),
                  tasa=len(self.records)/self.total,objetos=self.records,fallas=self.faults,
                  tiempo_planificado_s=self.planned,tiempo_pared_s=time.monotonic()-self.wall_start,
                  acople_simulado=True,velocidad=self.speed)
        tmp=self.folder/'resultado.tmp'
        tmp.write_text(json.dumps(data,indent=2,ensure_ascii=False)); os.replace(tmp,self.folder/'resultado.json')
        self.get_logger().info(json.dumps(data,ensure_ascii=False))
        return success
if __name__=='__main__':
    rclpy.init(); node=Task()
    try: success=node.run()
    finally: node.destroy_node(); rclpy.shutdown()
    raise SystemExit(0 if success else 2)
