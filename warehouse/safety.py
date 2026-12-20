"""Near-field planning and independent last-command braking guard for the simulator."""
import math
import cmath
from dataclasses import dataclass
from metacar_multiagent import GearMode, VehicleControl
from .geometry import Box, clip, dot, unit, gap, contact, vmax, xy


def polar(angle):
    return cmath.rect(1,math.radians(angle))


def physical(kind):
    t = kind.lower()
    return not any(tag in t for tag in ('beacon','waypoint','checkpoint','berth','signal','intersection',
                                         'parking_slot','target','trigger','speed_limit','mandatory'))


def fixed_objects(scene):
    return [Box(xy(o.position),polar(o.orientation_degrees.z),max(.25,o.length_m),
                max(.25,o.width_m),o.id) for o in scene.static_objects
            if physical(o.category) and physical(o.id)]


def perceive(observations, fleet):
    """The SDK duplicates visible numeric objects in obstacles. Preserve their semantic type."""
    seen = {}
    for ob in observations.values():
        ids = set()
        for x in ob.visible_objects:
            if x.numeric_id>0 and x.position is not None:
                ids.add(x.numeric_id)
            kind = x.object_type.lower()
            if x.position is None or x.object_id in fleet or not physical(kind):
                continue
            if kind=='roadblock' and x.state.lower() in ('resolved','inactive','hidden'):
                continue
            p = xy(x.position)
            if min((abs(v.p-p) for v in fleet.values()),default=100)<.5:
                continue
            h = 1+0j
            if x.orientation:
                h = cmath.rect(1,x.orientation.z) if x.orientation_unit.startswith('rad') else polar(x.orientation.z)
            v = xy(x.velocity) if x.velocity else 0j
            if not x.orientation and abs(v)>.1:
                h = unit(v)
            is_car = any(w in kind for w in ('car','vehicle','truck','van'))
            seen[x.object_id] = Box(p,h,x.length_m or (5 if is_car else 1),
                                    x.width_m or (2 if is_car else 1),x.object_id,v)
        for o in ob.obstacles:
            if o.id in ids or o.type.value in (12,13,15,26,30):
                continue
            p = complex(o.pos_x,o.pos_y)
            if min((abs(v.p-p) for v in fleet.values()),default=100)<.5:
                continue
            name = 'obs:'+str(o.id)
            seen[name] = Box(p,polar(o.ori_z),o.length or 1.,o.width or 1.,name,complex(o.vel_x,o.vel_y))
    return seen


def parked():
    return VehicleControl(brake=1,gear=GearMode.PARKING)


def ramp(x):
    t = clip(x,0.,1.)
    return t*t*(3-2*t)


@dataclass
class Shift:
    start: float
    full: float
    leave: float
    end: float
    offset: float

    def at(self,s):
        return self.offset*ramp((s-self.start)/max(.1,self.full-self.start))*ramp(
            (self.end-s)/max(.1,self.end-self.leave))


def projected(plan, shift, station):
    base = plan.path.at(station)
    if shift:
        base += 1j*plan.path.heading(station)*shift.at(station)
    return base


def nearby(b, p, radius):
    return abs(b.p-p)<radius+(b.length+b.width)/2


def clear_shift(plan, car, items, old):
    """Smooth lateral bypass only if the complete footprint clears objects and solid edges."""
    s = plan.progress
    if old and old.end>s:
        return old
    if not items or plan.reverse:
        return None
    static = [b for b in items if abs(b.v)<.08 and b.name and not b.name.startswith('team/')]
    if not static:
        return None
    obstacles = []
    for b in static:
        d,t = plan.path.project(b.p,s,s+26)
        h = plan.path.heading(t)
        if t>s+car.length/2+.6 and d<car.width/2+b.span(h*1j)+.25:
            obstacles.append((t,b))
    if not obstacles:
        return None
    t,b = min(obstacles,key=lambda z:z[0])
    h = plan.path.heading(t)
    run = (car.length/2+b.span(h)+.8)
    full = t-run
    leave = t+run
    if full<s+3:
        return None
    side = dot(b.p-plan.path.at(t),h*1j)
    sign = -1 if side>=0 else 1
    edges = [q for q in plan.borders if nearby(q,car.p,42)]
    for width in (.18,.34,.5,.7,1.0,1.4,1.9,2.4,3.,3.5):
        for offset in (sign*width,-sign*width):
            if abs(offset-side)<car.width*.5+b.span(1j*h)+.16:
                continue
            if width>max(.05, (full-s)*.24):
                continue
            distance = max(8.,width*5.5)
            shift = Shift(max(s,full-distance),full,leave,leave+distance,offset)
            if shift.end>plan.path.end+.2:
                continue
            if width>.55 and not edges:
                continue
            x = shift.start
            while x<=shift.end:
                p = projected(plan,shift,x)
                f = unit(projected(plan,shift,x+.45)-projected(plan,shift,x-.45))
                trial = Box(p,f,car.length,car.width)
                if any(nearby(o,p,car.length*.6+.7) and gap(trial,o)<.145 for o in static+edges):
                    break
                x += .35
            else:
                return shift
    return None


def predict(car, plan, shift, obstacles, speed):
    """Continuous time intersection per subsegment. Bound rotation with an inflated box."""
    along = plan.progress
    h = -car.h if plan.reverse else car.h
    length = min(23., plan.path.end-along)
    delta = car.p - projected(plan,shift,along)
    risk, cause, tight = math.inf,'',False
    prev, u = car.p,h
    ds = .52
    distance = 0.
    while distance<length-.001 and distance<risk:
        step = min(ds,length-distance)
        at = along+distance+step
        r = ramp((distance+step)/max(4.,car.length*.9))
        p = projected(plan,shift,at)+(1-r)*delta
        target = unit(projected(plan,shift,at+.6)-projected(plan,shift,at-.6))
        f = unit(h*(1-r)+target*r)
        mid = unit(u+f)
        rot = abs(f-u)*math.hypot(car.width,car.length)/4
        dt = step/speed
        swept = Box(prev,mid,car.length,car.width,car.name,(p-prev)/dt)
        t = distance/speed
        for o in obstacles:
            b = o.at(t) if abs(o.v)>.015 else o
            if not nearby(b,prev,car.length*.6+2+dt*abs(b.v)):
                continue
            moving = abs(o.v)>.15
            margin = (.40 if moving else .13)+rot
            if distance<9 and gap(swept,b)<.75:
                tight = True
            if t>4.5 and moving:
                continue
            hit = contact(swept,b,dt,margin)
            if hit!=math.inf and distance+hit*speed<risk:
                # An object already behind us and separating must not trap a departing car.
                if dot(b.p-prev,mid)<-car.length/2 and dot(b.v-swept.v,mid)<0:
                    continue
                risk, cause = distance+hit*speed, b.name
        prev,u,distance = p,f,distance+step
    return risk,cause,tight


class Driver:
    def __init__(self):
        self.shift = None
        self.plan = None
        self.reason = ''
        self.cap = 0.
        self.blocked_for = 0.
        self.brake_until = 0.
        self.integral = 0.

    def drive(self, car, state, plan, items, lamps, controlled, limit, now, dt):
        if self.plan is not plan:
            self.shift,self.plan = None,plan
            self.integral = self.blocked_for = 0.
        self.reason = ''
        err = plan.locate(car.p)
        s = plan.progress
        left = plan.path.end-s
        v = abs(state.speed_mps)
        if err>4.5 or not plan.path.h or left<.22:
            self.reason = '偏离路线' if err>4.5 else '到点'
            self.cap = 0.
            return parked() if v<.16 else VehicleControl(brake=.65,gear=state.control.gear)
        obstacles = [o for o in items if nearby(o,car.p,31)]
        self.shift = clear_shift(plan,car,obstacles,self.shift)
        h = -car.h if plan.reverse else car.h
        def look(d):
            return projected(plan,self.shift,s+d)
        wheelbase = clip(car.length*.58,2.55,5.6)
        lookahead = clip(wheelbase*.87+.44*v,3.,6.9)
        rear = car.p-h*(wheelbase*.5)
        goal = look(lookahead)
        local = (goal-rear)*h.conjugate()
        curvature = 2*local.imag/max(1,abs(local)**2)
        steering = clip(-math.atan(wheelbase*curvature)/.58,-1,1)
        if plan.reverse:
            steering = -steering
        cap = min(limit,2.2 if plan.reverse else 5.6,vmax(left-.14,.28,1.7))
        if self.shift:
            cap = min(cap,2.45)
        for d in (0.,2.,4.,6.,9.,12.):
            if left<d+2.1:
                break
            bend = abs(unit(look(d+2)-look(d))-unit(look(d+4)-look(d+2)))/2
            if bend>.012:
                cap = min(cap,math.sqrt(1.7/bend+max(0,d-1)*3))
        if abs(steering)>.66:
            cap = min(cap,2.2)
        halt = math.inf
        for stop,rid in plan.lights:
            line = stop-s-car.length*.5
            if line<-.12 or line>35 or (rid not in lamps and rid not in controlled):
                continue
            lamp = lamps.get(rid)
            if lamp and lamp.color=='green' and lamp.seconds_until_change>line/max(v,2.5)+.7:
                continue
            halt = min(halt,line-.78)
            self.reason = '等灯 '+rid
        speed = max(1.25,v,cap*.85)
        risk,cause,tight = predict(car,plan,self.shift,obstacles,speed)
        if tight:
            cap = min(cap,2.35)
        if risk<math.inf:
            reserve = 1.45 if cause.startswith('team/') else .86
            halt = min(halt,risk-reserve)
            self.reason = '避让 '+cause
        # Recheck current momentum independently from the intended path, even on a short plan.
        actual = Box(car.p,car.h,car.length,car.width,car.name,car.v)
        emergency = False
        for other in obstacles:
            if not nearby(other,car.p,car.length/2+9):
                continue
            rel = other.v-car.v
            if dot(other.p-car.p,rel)>=0 and gap(actual,other)>0:
                continue
            t = contact(actual,other,.48,.065)
            if t<math.inf and (v>.17 or abs(other.v)>.1 or gap(actual,other)<=0):
                self.reason,emergency = '紧急避让 '+other.name,True
                break
        delay = .32+min(.5,dt)
        cap = min(cap,vmax(halt,delay,2.15))
        if halt < v*delay+v*v/7.6 and v>.35:
            emergency = True
        if emergency:
            self.brake_until = now+.25
        if now<self.brake_until:
            cap = 0.
        self.blocked_for = self.blocked_for+dt if risk<4 and v<.24 else 0.
        self.cap = cap
        gear = GearMode.REVERSE if plan.reverse else GearMode.DRIVE
        if state.control.gear!=gear and v>.12:
            return VehicleControl(brake=.63,gear=state.control.gear)
        if cap<.06 or now<self.brake_until:
            self.integral = 0.
            return VehicleControl(brake=1. if emergency or v<.18 else .56,
                                  gear=gear,steering=steering,hazard_lights_on=emergency)
        dv = cap-v
        self.integral = clip(self.integral+dv*dt,-.2,.4) if dv>-.15 else 0.
        throttle = clip(.24*dv+.045+.12*self.integral,0.,.48)
        brake = clip(-.255*dv,0.,.72) if dv<-.1 else 0.
        return VehicleControl(gear=gear,steering=steering,brake=brake,
                              throttle=0. if brake else min(throttle,state.control.throttle+max(.045,dt*.85)))
