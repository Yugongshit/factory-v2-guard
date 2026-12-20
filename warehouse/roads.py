"""Directed lane routing on the current SceneStaticData only."""
from dataclasses import dataclass, field
from heapq import heappush, heappop
from math import inf
from .geometry import Box, Path, clip, dot, smooth, unit, xy


@dataclass
class Plan:
    path: Path
    lights: list = field(default_factory=list)  # (front crossing station, road_id)
    borders: list = field(default_factory=list)
    lanes: tuple = ()
    reverse: bool = False
    progress: float = 0.

    def locate(self, p):
        dist, self.progress = self.path.project(p,max(0,self.progress-2),self.progress+14)
        return dist


@dataclass
class Lane:
    rid: str
    key: str
    path: Path
    edges: list
    stop: complex | None
    width: float


def midpoint(line):
    return (xy(line[0])+xy(line[-1]))/2


class Network:
    def __init__(self, scene):
        self.lanes = {}
        self.by_road = {}
        self.links = {}
        self.blocked = set()
        self.penalty = {}
        self.arms = list(scene.junction_arms)
        self.lit = {a.road_id for a in scene.traffic_signal_approaches}
        self.inbound = {a.inbound_road_id for a in self.arms}
        self.exits = {a.exit_road_id for a in self.arms}
        for road in scene.roads:
            if road.driving_type.value != 1:
                continue
            for lane in road.lanes:
                if len(lane.path_points)<2:
                    continue
                path = Path([xy(p) for p in lane.path_points])
                if not path.h:
                    continue
                edges = []
                for side in (lane.left_border,lane.right_border):
                    if side.type.value not in (1,3):
                        continue
                    line = [xy(v) for v in side.path_points]
                    edges.extend(Box((a+b)/2,unit(b-a),abs(b-a),.015,'line')
                                 for a,b in zip(line,line[1:]) if abs(b-a)>.02)
                stop = midpoint(road.stop_line) if road.stop_line else None
                self.lanes[lane.id] = Lane(road.id,lane.id,path,edges,stop,lane.width)
                self.by_road.setdefault(road.id,[]).append(lane.id)
        for r in scene.roads:
            for a in self.by_road.get(r.id,[]):
                self.links[a] = []
                src = self.lanes[a].path
                for rid in r.successor_ids:
                    for b in self.by_road.get(rid,[]):
                        dst = self.lanes[b].path
                        d = abs(src.p[-1]-dst.p[0])
                        if d < 4.1 and dot(src.h[-1],dst.h[0])>.45:
                            self.links[a].append((b, d*4.0))
        if not self.arms:
            raise ValueError('缺少 junction_arms，请更新厂仓 V2 客户端和场景包。')
        self.center = sum(midpoint(a.stop_line) for a in self.arms)/len(self.arms)
        self.radius = min(abs(midpoint(a.stop_line)-self.center) for a in self.arms)
        self.core = {k for k,l in self.lanes.items() if l.rid not in self.inbound|self.exits
                     and abs(l.path.at(l.path.end*.5)-self.center) < self.radius}
        if not self.lanes or self.radius<5:
            raise ValueError('路网或环岛入口几何无效。')
        self.min_x = min(l.path.p[0].real for l in self.lanes.values())
        self.max_x = max(l.path.p[0].real for l in self.lanes.values())
        self.min_y = min(l.path.p[0].imag for l in self.lanes.values())

    def nearest(self, p, heading=None, allowed=None):
        best = (inf,None,0.)
        for key in (self.lanes if allowed is None else allowed):
            l = self.lanes[key]
            path = l.path
            if abs(p-path.p[0]) > path.end+best[0]:
                continue
            d,s = path.project(p)
            if heading is not None:
                d += 8*(1-dot(path.heading(s),heading))
            if d<best[0]:
                best = (d,key,s)
        return best

    def costs(self, obs):
        """Penalize a lane blocked by a static footprint, including newly seen parked cars."""
        self.penalty.clear()
        for b in obs:
            if abs(b.v)>.12 or b.length>45:
                continue
            for k,l in self.lanes.items():
                if abs(l.path.p[0]-b.p) > l.path.end+b.length+b.width+2:
                    continue
                dist,s = l.path.project(b.p)
                if dist < 1.22 + b.span(1j*l.path.heading(s)) and 0<s<l.path.end:
                    self.penalty[k] = 140 if b.width>1.3 else 36

    def route(self, p, h, target, *, entrance=None, dock=False, reach=2.4, start_key=None):
        """Trim first/last lanes at the current pose and goal. Ring traversal is separate."""
        if start_key is None:
            err,start,at = self.nearest(p,h)
        else:
            err,start,at = self.nearest(p,h,[start_key])
        if start is None or err>8 or start in self.core:
            return None
        goals = {}
        for k,l in self.lanes.items():
            if k in self.core or k in self.blocked or l.rid in self.blocked:
                continue
            if entrance and k != entrance.inbound_lane_id:
                continue
            if not entrance and l.rid in self.inbound:
                continue
            path = l.path
            if abs(path.p[0]-target)>path.end+25:
                continue
            d,s = path.project(target)
            if dock:
                # Access stubs terminate before the parking slots.
                v = target-path.p[-1]
                if self.links[k] or abs(v)>24 or dot(v,path.h[-1]) < -1:
                    continue
                d,s = abs(v),path.end
            elif d>reach:
                continue
            goals[k] = (s,d)
        if not goals:
            return None
        q = [(-at,start)]
        prev = {start:None}
        cost = {start:-at}
        best = (inf,None,0.)
        while q:
            c,k = heappop(q)
            if c!=cost[k] or c>best[0]:
                continue
            path = self.lanes[k].path
            if k in goals:
                s,d = goals[k]
                if k!=start or s>=at-.4:
                    rank = c+s+5*d+2*d*d
                    if rank < best[0]:
                        best = rank,k,s
            for nxt,loss in self.links[k]:
                lane = self.lanes[nxt]
                if nxt in self.blocked or lane.rid in self.blocked or nxt in self.core:
                    continue
                if lane.rid in self.inbound and (not entrance or nxt!=entrance.inbound_lane_id):
                    continue
                nc = c+path.end+loss+self.penalty.get(nxt,0)
                if nc < cost.get(nxt,inf):
                    cost[nxt],prev[nxt] = nc,k
                    heappush(q,(nc,nxt))
        _,end,s = best
        if end is None:
            return None
        keys = []
        while end is not None:
            keys.append(end)
            end = prev[end]
        keys.reverse()
        pts,lights,edges = [p],[],[]
        for i,k in enumerate(keys):
            l = self.lanes[k]
            path = l.path
            a = at if i==0 else 0
            b = s if i==len(keys)-1 else path.end
            piece = path.cut(a,max(a,b))
            if abs(pts[-1]-piece[0])>.35:
                # Blend a parallel lane transition over several metres.
                last = Path(pts)
                if last.end>4:
                    pts = last.cut(0,max(1,last.end-6))
                piece = path.cut(min(b,a+min(6,(b-a)*.55)),b)
            pts.extend(piece)
            if l.stop is not None and l.rid not in self.inbound:
                lights.append((l.stop,l.rid))
            edges.extend(l.edges)
        if dock:
            pts.append(target)
        elif not entrance and abs(pts[-1]-target)>2.1 and reach<=3:
            return None
        path = smooth(pts,2.2)
        signals = sorted((path.project(q)[1],rid) for q,rid in lights)
        return Plan(path,signals,edges,tuple(keys))

    def gate(self, arm, length):
        return midpoint(arm.stop_line)-self.lanes[arm.inbound_lane_id].path.h[-1]*(length/2+1.05)

    def circle(self, p, arm, length):
        """Fit a tangent path through two quadrants, then align with the opposite exit."""
        center = self.center
        lane = self.lanes[arm.exit_lane_id].path
        e = unit(center-midpoint(arm.stop_line))
        # Determine the available radius from this map's curved lane samples.
        radii = [abs(l.path.at(l.path.end*.5)-center) for k,l in self.lanes.items() if k in self.core]
        r = clip((min(radii)+max(radii))/2 if radii else .75*self.radius,.60*self.radius,.82*self.radius)
        side = -1j*e
        # The outbound lane on the opposite arm is parallel to the inbound lane.
        f = lane.p[-1]+lane.h[-1]*max(2.,length/2-2.)
        mid = center+side*r
        def bez(a,b,c,d):
            return [a*(1-t)**3+3*b*t*(1-t)**2+3*c*t*t*(1-t)+d*t**3
                    for t in (i/60 for i in range(61))]
        # Two S bends: transition onto the ring with continuous tangent.
        def half(a,d,sign):
            v = e*sign
            corner = center-v*(r*.79)+side*(r*.62)
            tangent = unit(v*.58+side*.81)
            return bez(a,a+v*7.2,corner-tangent*4,corner)+bez(
                corner,corner+tangent*5,d-v*(.52*r),d)
        return Plan(smooth(half(p,mid,1)+half(f,mid,-1)[::-1],2.5))
