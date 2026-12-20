"""Planar geometry. Position and unit heading are complex numbers, metres and radians."""
from dataclasses import dataclass
from math import sqrt, inf
from bisect import bisect_right


def xy(v):
    return complex(v.x, v.y)


def dot(x, y):
    return x.real*y.real + x.imag*y.imag


def unit(x):
    return x/abs(x) if abs(x) > 1e-9 else 1+0j


def clip(x, lo, hi):
    return max(lo, min(hi, x))


@dataclass(frozen=True, slots=True)
class Box:
    p: complex
    h: complex
    length: float
    width: float
    name: str = ''
    v: complex = 0j

    def at(self, t):
        return Box(self.p+self.v*t, self.h, self.length, self.width, self.name, self.v)

    def span(self, axis):
        return .5*(abs(dot(self.h,axis))*self.length + abs(dot(self.h*1j,axis))*self.width)


def gap(a, b):
    """Separating-axis clearance. Non-positive iff oriented rectangles touch."""
    d = b.p - a.p
    return max(abs(dot(d,u)) - a.span(u) - b.span(u) for u in (a.h, a.h*1j, b.h, b.h*1j))


def contact(a, b, dt, margin=0.0):
    """First overlap along two linear sweeps, including between sensor ticks."""
    lo, hi = 0., dt
    d, v = b.p-a.p, b.v-a.v
    for ax in (a.h, a.h*1j, b.h, b.h*1j):
        r = a.span(ax)+b.span(ax)+margin
        x, s = dot(d,ax), dot(v,ax)
        if abs(s) < 1e-8:
            if abs(x) > r:
                return inf
        else:
            t1, t2 = (-r-x)/s, (r-x)/s
            lo, hi = max(lo,min(t1,t2)), min(hi,max(t1,t2))
            if lo > hi:
                return inf
    return lo


def vmax(distance, delay=.42, brake=2.2):
    """Speed that can stop with a reaction delay and bounded deceleration."""
    return max(0.,sqrt((delay*brake)**2+2*brake*max(0,distance))-delay*brake)


class Path:
    def __init__(self, pts):
        self.p = [pts[0]]
        self.s = [0.]
        for p in pts[1:]:
            ds = abs(p-self.p[-1])
            if ds > .015:
                self.s.append(self.s[-1]+ds)
                self.p.append(p)
        self.end = self.s[-1]
        self.h = [unit(b-a) for a,b in zip(self.p, self.p[1:])]

    def at(self, s):
        if not self.h:
            return self.p[0]
        i = clip(bisect_right(self.s,s)-1,0,len(self.h)-1)
        return self.p[i]+self.h[i]*(clip(s,0,self.end)-self.s[i])

    def heading(self, s, r=.9):
        return unit(self.at(s+r)-self.at(s-r))

    def project(self, point, lo=0, hi=inf):
        best = (inf, 0.)
        if not self.h:
            return abs(point-self.p[0]), 0.
        for i in range(max(0,bisect_right(self.s,lo)-1), min(len(self.h),bisect_right(self.s,hi))):
            d = point - self.p[i]
            l = clip(dot(d,self.h[i]),0,self.s[i+1]-self.s[i])
            best = min(best,(abs(d-self.h[i]*l),self.s[i]+l))
        return best

    def cut(self, start, end):
        return [self.at(start)]+[p for p,s in zip(self.p,self.s) if start<s<end]+[self.at(end)]


def smooth(points, radius=1.6):
    """Symmetric arc length filter, including on sparse two-point lane data."""
    raw = Path(points)
    if raw.end < .8:
        return raw
    n = int(raw.end/.45)+1
    ans = []
    for i in range(n+1):
        d = i*raw.end/n
        step = min(radius,d,raw.end-d)/3
        ans.append(sum(raw.at(d+step*k) for k in range(-3,4))/7)
    return Path(ans)
