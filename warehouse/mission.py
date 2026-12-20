"""V2 team state machine. Only uses the task, roads, vehicle states and observations."""
import logging
import math
import re
from dataclasses import dataclass, field
from metacar_multiagent import ScenarioCommandError
from .geometry import Box, Path, dot, unit, xy
from .roads import Network, Plan, midpoint
from .safety import Driver, fixed_objects, parked, perceive, polar

log = logging.getLogger('warehouse')


@dataclass
class Job:
    phase: str
    target: complex | None = None
    plan: Plan | None = None
    arm: object = None
    signal: str = ''
    berth: str = ''
    driver: Driver = field(default_factory=Driver)
    retry: float = 0.
    fallback: str = ''
    last_plan: float = -10.
    original: Plan | None = None
    waiting: str = ''
    released: bool = False
    permit: bool = False
    speed_limit: float = 5.5

    def switch(self, phase, target=None):
        self.phase,self.target,self.plan,self.retry = phase,target,None,0.
        self.last_plan = -10.
        self.waiting = ''


def kind(obj):
    return obj.object_type.lower().replace('-','_')


def is_checkpoint(obj):
    return any(w in kind(obj) for w in ('waypoint','checkpoint','mandatory','must_pass','via_point','pass_point'))


def backtrack(job, pos, car_length, follow):
    """Retreat over an already traversed spur to the preceding decision point."""
    old = job.plan
    if not old or old.reverse or old.progress<12:
        return False
    s = old.progress
    heading = old.path.heading(s)
    t = s
    while t>2 and s-t<70 and dot(old.path.heading(t),heading)>.46:
        t -= 1.
    t = max(0.,t-19.-car_length/2)
    path = Path([pos]+old.path.cut(t,s)[::-1])
    lights = [(s-x,rid) for x,rid in old.lights if t<x<s]
    job.switch('退回路口')
    job.plan = Plan(path,lights,old.borders,reverse=True)
    job.fallback = follow
    return True


class Fleet:
    def __init__(self, scene, task, states):
        self.net = Network(scene)
        self.task = task
        self.info = {v.vehicle_id:v for v in scene.vehicles}
        if not self.info:
            self.info = {v.vehicle_id:v for v in task.vehicles}
        if len(states)!=4 or set(self.info)!={v.vehicle_id for v in states}:
            raise ValueError('厂仓 V2 需要四辆任务车，静态数据和状态列表不一致。')
        if any(not (1<v.length_m<25 and .5<v.width_m<5) for v in self.info.values()):
            raise ValueError('SDK 车身尺寸无效，已停止。')
        self.static = fixed_objects(scene)
        self.net.costs(self.static)
        self.tracks = {}
        self.objects = {}
        self.stations = {}
        self.jobs = {}
        self.complete = set()
        self.last_interaction = {}
        self.scanned = False
        self.owner = ''
        self.ring_id = ''
        self.lamps = {}
        self.tick = 0
        self.yaw_offset = {}
        self.last_yaw = {}
        self.sign = {}
        self.map_block = set()
        self.trucks = [k for k,v in self.info.items()
                       if any(w in v.role.lower() for w in ('transport','truck','cargo','delivery','运输'))]
        if len(self.trucks)!=2:
            self.trucks = sorted(self.info,key=lambda k:self.info[k].length_m)[-2:]
            if min(self.info[k].length_m for k in self.trucks)<=max(
                    x.length_m for k,x in self.info.items() if k not in self.trucks)+.3:
                raise ValueError('无法识别两辆运输车，拒绝申请环岛。')
        for st in states:
            pos = complex(st.pose.pos_x, st.pose.pos_y)
            _,key,s = self.net.nearest(pos)
            forward = self.net.lanes[key].path.heading(s)
            ref = polar(st.pose.ori_z)
            self.yaw_offset[st.vehicle_id] = min([1,-1,1j,-1j],key=lambda a:abs(ref*a-forward))
            self.sign[st.vehicle_id] = 1
            self.stations[st.vehicle_id] = pos
        trucks = sorted(self.trucks,key=lambda k:self.stations[k].real)
        scouts = sorted(set(self.info)-set(trucks),key=lambda k:self.stations[k].real)
        self.center_car = scouts[1]
        c = self.net.center
        # Only exploration destinations. Never submit a key based on this prior.
        x0,x1 = self.net.min_x,self.net.max_x
        self.search = {
            scouts[0]:complex(x0+.25*(c.real-x0),c.imag-5.2),
            scouts[1]:complex(c.real+1.75,c.imag-69),
            trucks[1]:complex(x1-.25*(x1-c.real),c.imag-5.2),
        }
        for k in self.info:
            self.jobs[k] = Job('调查',self.search[k]) if k in self.search else Job('候车')
        self.o_guess = complex(c.real,self.net.min_y+21.)
        self.confirmed = 0
        log.info('运输车 %s，信号车 %s。道路 %s，车道 %s，固定布景 %s',trucks,scouts,len(scene.roads),len(self.net.lanes),len(self.static))

    def pose(self, s):
        k = s.vehicle_id
        v = complex(s.pose.vel_x,s.pose.vel_y)
        h = polar(s.pose.ori_z*self.sign[k])*self.yaw_offset[k]
        if abs(v)>.55 and abs(s.speed_mps)>.45:
            actual = unit(v)*(1 if s.speed_mps>0 else -1)
            # Distinguish clockwise and anticlockwise yaw using observed motion after a bend.
            alt = polar(-s.pose.ori_z*self.sign[k])
            q = min([1,-1,1j,-1j],key=lambda a:abs(alt*a-actual))
            if abs(h-actual)>.40 and abs(alt*q-actual)<.13:
                self.yaw_offset[k],self.sign[k],h = q,-self.sign[k],alt*q
            if abs(h-actual)>.38:
                h = actual
        dims = self.info[k]
        return Box(complex(s.pose.pos_x,s.pose.pos_y),h,dims.length_m,dims.width_m,'team/'+k,v)

    def update(self, observations, state, cars, now):
        self.lamps = {x.road_id:x for ob in observations.values() for x in ob.traffic_signals}
        self.net.lit.update(self.lamps)
        self.confirmed = max(self.confirmed,state.verified_signal_count)
        for obj in list(self.task.shared_task_objects)+[x for ob in observations.values() for x in ob.shared_task_objects]+list(state.shared_task_objects)+[x for ob in observations.values() for x in ob.visible_objects]:
            t = kind(obj)
            if 'intersection' in t or 'junction' in t or 'roundabout' in t:
                self.ring_id = obj.object_id
            if obj.position is not None:
                self.objects[obj.object_id] = obj
            if 'signal' in t and obj.state.lower() in ('verified','confirmed','completed','resolved'):
                self.complete.add(obj.object_id)
            if t=='roadblock' and obj.state.lower() in ('resolved','scanned','blocked','completed'):
                if self.confirmed>=3:
                    self.scanned = True
                self.net.blocked.update(getattr(obj,'road_ids',[]))
                self.net.blocked.update(getattr(obj,'lane_ids',[]))
        if self.net.blocked != self.map_block:
            self.map_block = set(self.net.blocked)
            for j in self.jobs.values():
                if j.plan and j.phase != "扫描" and any(k in self.map_block or self.net.lanes[k].rid in self.map_block for k in j.plan.lanes):
                    j.plan = None
                    j.last_plan = -10
        if not self.ring_id:
            self.ring_id = next((o.objective_id for o in self.task.objectives if
                                 any(w in o.objective_type.lower() for w in ('intersection','junction','roundabout'))),'')
        self.owner = state.intersection_owner or ''
        for k,ob in observations.items():
            for o in ob.obstacles:
                if o.type.value==26:
                    value = re.search(r'SpeedLimit\|(\d+(?:\.\d+)?)',o.extra_info or '')
                    if value and float(value[1])>0:
                        self.jobs[k].speed_limit = min(5.5,float(value[1])/3.6*.94)
        self.tracks = {k:(b,t) for k,(b,t) in self.tracks.items() if now-t<.65}
        for k,b in perceive(observations,cars).items():
            self.tracks[k] = (b,now)
        local = [b.at(now-t) for b,t in self.tracks.values()]
        if self.tick%50==1 and local:
            self.net.costs(self.static+local)
        signals = {oid:xy(o.position) for oid,o in self.objects.items() if kind(o) in ('signal','task_signal','signal_point')}
        for oid,pos in signals.items():
            k = min(self.search,key=lambda name:abs(self.search[name]-pos))
            j = self.jobs[k]
            if j.phase=='调查' and (not j.signal or j.signal==oid):
                j.signal = oid
                if abs(j.target-pos)>.3:
                    if j.plan and abs(j.plan.path.p[-1]-pos)>1.9:
                        j.plan = None
                        j.last_plan = -10.
                    j.target = pos
                m = re.search(r'(?:^|[_ -])([ABC])$',oid.upper())
                if m and 'ABC'.index(m[1])<self.confirmed:
                    self.complete.add(oid)
        return self.static+local

    def interact(self,api,k,oid,action,now,payload=None):
        if not oid or (self.task.allowed_actions and action not in self.task.allowed_actions):
            return False
        key = (k,oid,action)
        if now-self.last_interaction.get(key,-10)<.55:
            return False
        self.last_interaction[key] = now
        try:
            result = api.interact(k,oid,action,payload)
        except ScenarioCommandError as exc:
            log.warning('%s %s %s 未获准 %s',k,action,oid,exc)
            return False
        log.info('%s %s %s granted=%s state=%s',k,action,oid,result.granted,result.object_state)
        return result.granted or result.object_state.lower() in {
            'submit_key':('verified','confirmed','completed'),
            'deliver':('completed','delivered'),
            'scan':('resolved','scanned'),
            'release':('released','completed'),
        }.get(action,())

    def update_tasks(self,api,state,observations,cars,states,now):
        for k,ob in observations.items():
            for o in ob.visible_objects:
                if o.state.lower()=='key_visible' and o.hint and o.object_id not in self.complete:
                    if self.interact(api,k,o.object_id,'submit_key',now,o.hint):
                        self.complete.add(o.object_id)
                        j = self.jobs[k]
                        if j.phase=='调查':
                            j.signal = o.object_id
        roadblock = next((o for o in self.objects.values() if kind(o)=='roadblock' and o.state.lower()=='ready'),None)
        if self.confirmed>=3 and roadblock and not self.scanned:
            for k,b in cars.items():
                if abs(b.p-xy(roadblock.position))<=9.85:
                    if self.interact(api,k,roadblock.object_id,'scan',now):
                        self.scanned = True
                        break
        destinations = {oid:xy(o.position) for oid,o in self.objects.items() if kind(o)=='berth'}
        for k,j in self.jobs.items():
            car = cars[k]
            if j.phase=='调查' and (self.confirmed>=3 or j.signal in self.complete):
                if k==self.center_car:
                    if not backtrack(j,car.p,car.length,'扫描'):
                        j.switch('扫描')
                elif k in self.trucks:
                    j.switch('候车')
                else:
                    j.switch('待命')
            if j.phase=='退回路口' and j.plan and j.plan.path.end-j.plan.progress<.5 and abs(states[k].speed_mps)<.14:
                j.switch(j.fallback)
            if j.phase=='扫描' and self.scanned:
                if not backtrack(j,car.p,car.length,'必经点'):
                    j.switch('必经点')
            if j.phase=='扫描' and roadblock:
                j.target = xy(roadblock.position)
            if j.phase=='必经点':
                j.target = next((xy(o.position) for o in self.objects.values() if is_checkpoint(o)),self.o_guess)
            if j.phase=='候车' and j.plan and j.arm:
                stop = midpoint(j.arm.stop_line)
                d = dot(stop-car.p,self.net.lanes[j.arm.inbound_lane_id].path.h[-1])-car.length/2
                if d<-.05:
                    j.switch('停止检查入口')
                elif d<2 and abs(states[k].speed_mps)<.14 and self.scanned and self.owner in ('',k):
                    oid = self.ring_id or 'Intersection'
                    if state.intersection_owner==k or self.interact(api,k,oid,'request_entry',now):
                        self.owner = k
                        j.switch('过环')
                        j.permit = True
                        j.plan = self.net.circle(car.p,j.arm,car.length)
            if j.phase=='过环':
                exit_path = self.net.lanes[j.arm.exit_lane_id].path
                along = dot(car.p-exit_path.p[0],exit_path.h[-1])-car.span(exit_path.h[-1])
                if along>.45 and self.interact(api,k,self.ring_id or 'Intersection','release',now):
                    j.released,j.permit = True,False
                    self.owner = ''
                    j.switch('交付')
            if j.phase=='交付' and j.released:
                if not j.berth:
                    choices = [oid for oid in destinations if oid not in [v.berth for v in self.jobs.values()]]
                    if choices:
                        # The leading truck takes the longer remaining trip.
                        j.berth = max(choices,key=lambda oid:abs(destinations[oid]-car.p))
                        j.target = destinations[j.berth]
                if j.target is not None and abs(j.target-car.p)<2.78 and abs(states[k].speed_mps)<.14:
                    if self.interact(api,k,j.berth,'deliver',now):
                        j.switch('已交付')

    def plan(self,k,car,j,now):
        if j.plan or now-j.last_plan<1.2:
            return
        j.last_plan = now
        if j.phase=='候车':
            choices = []
            for a in self.net.arms:
                target = self.net.gate(a,car.length)
                path = self.net.route(car.p,car.h,target,entrance=a,reach=4.)
                if path:
                    # Prefer exits reaching the parking side without crossing the closed middle spur.
                    exit_pos = self.net.lanes[a.exit_lane_id].path.p[-1]
                    cost = path.path.end+abs(exit_pos-complex(self.net.min_x,self.net.min_y))
                    if abs(exit_pos.real-self.net.center.real)<5 and exit_pos.imag<self.net.center.imag:
                        cost+=350
                    choices.append((cost,a,path,target))
            if choices:
                _,j.arm,j.plan,j.target = min(choices,key=lambda t:t[0])
        elif j.target is not None:
            scan = j.phase=='扫描'
            j.plan = self.net.route(car.p,car.h,j.target,dock=j.phase=='交付',reach=9.4 if scan else 2.85)
            if scan and j.plan:
                p = j.plan.path
                t = p.end
                while t>.25 and abs(p.at(t-.25)-j.target)<8.2:
                    t-=.25
                j.plan.path = Path(p.cut(0,t))
            if j.phase=='交付' and not j.plan:
                j.plan = self.net.route(car.p,car.h,j.target)
        if j.plan:
            log.info('%s %s 路线 %.1fm %s',k,j.phase,j.plan.path.end,getattr(j.arm,'arm',''))
        elif j.target is not None or j.phase=='候车':
            j.waiting = '无可用路线'
            log.warning('%s %s 无可用路线，停车重算 %s',k,j.phase,j.target)

    def step(self,api,states,obs,state,now,dt):
        self.tick+=1
        if set(states)!=set(self.info) or set(obs)!=set(self.info):
            raise ValueError('四车状态或观测缺失。')
        for k,s in states.items():
            if k!=obs[k].vehicle_id or not all(map(math.isfinite, (s.speed_mps,s.pose.pos_x,s.pose.pos_y,s.pose.ori_z,s.pose.vel_x,s.pose.vel_y))):
                raise ValueError('车辆状态非有限数或观测错位。')
        cars = {k:self.pose(s) for k,s in states.items()}
        items = self.update(obs,state,cars,now)
        self.update_tasks(api,state,obs,cars,states,now)
        controls = {}
        for k,j in self.jobs.items():
            car = cars[k]
            self.plan(k,car,j,now)
            if (not j.plan or states[k].state in ('Completed','Failed') or
                (j.phase=='过环' and (not j.permit or self.owner!=k))):
                controls[k] = parked()
                continue
            obstacles = items+[b for name,b in cars.items() if k!=name]
            speed = min(j.speed_limit,self.info[k].maximum_speed_mps,3.2 if j.phase=='过环' else 5.5)
            if j.phase=='交付' and abs(car.p-j.target)<22:
                speed = min(speed,1.85)
            controls[k] = j.driver.drive(car,states[k],j.plan,obstacles,self.lamps,self.net.lit,speed,now,dt)
            if j.driver.blocked_for>4 and j.phase not in ('过环','退回路口'):
                self.net.costs(items)
                j.plan = None
                j.driver.blocked_for = 0.
        return controls
