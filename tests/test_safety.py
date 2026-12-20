import math
import unittest
from types import SimpleNamespace as NS
from warehouse.geometry import Box, Path, contact, gap, vmax
from warehouse.roads import Plan
from warehouse.safety import Driver, VehicleControl, clear_shift, perceive, predict, polar, projected


class Protection(unittest.TestCase):
    def setUp(self):
        self.ego=Box(0j,1,4.8,1.9,'ego',5)
        self.road=Plan(Path([0j,70+0j]))

    def drive(self,items,car=None,lamps=None,lit=None,plan=None):
        car=car or self.ego
        state=NS(speed_mps=abs(car.v),control=VehicleControl(throttle=.2))
        return Driver().drive(car,state,plan or self.road,items,lamps or {},lit or set(),5.5,5,.07)

    def test_two_frames_crossing(self):
        crossing=Box(1-10j,1j,.65,.6,'bike',200j)
        self.assertLess(contact(self.ego,crossing,.1),.06)
        self.assertEqual(self.drive([crossing]).brake,1)

    def test_corner(self):
        pole=Box(2.2j,1,.24,.2)
        self.assertGreater(gap(self.ego,pole),.9)
        self.assertLess(gap(Box(0,polar(60),4.8,1.9),pole),0)

    def test_tail_swing(self):
        body=Box(0,polar(25),8,2.5)
        self.assertLess(gap(body,Box(-3-2.3j,1,.4,.4)),0)

    def test_open_road(self):
        self.assertGreater(self.drive([]).throttle,0)
        self.assertGreater(self.drive([Box(6+4j,1,5,2,'parked')]).throttle,0)

    def test_blocked(self):
        wall=Box(7.,1,1,9,'wall')
        self.assertEqual(self.drive([wall]).throttle,0)
        self.assertGreater(self.drive([wall]).brake,0)

    def test_peer(self):
        self.assertGreater(self.drive([Box(9,1,8,2.5,'team/t1',0)]).brake,0)

    def test_reverse(self):
        self.road.reverse=True
        car=Box(0j,-1,5,2,'ego',3)
        self.assertTrue(predict(car,self.road,None,[Box(7,1,1,1,'p')],3)[0]<5)

    def test_side_step(self):
        pylon=Box(18+1.22j,1,.9,1.,'pylon')
        self.road.borders=[Box(22-1.8j,1,44,.02,'line'),Box(22+1.8j,1,44,.02,'line')]
        bypass=clear_shift(self.road,self.ego,[pylon],None)
        self.assertIsNotNone(bypass)
        self.assertLess(projected(self.road,bypass,18).imag,-.32)
        self.assertEqual(predict(self.ego,self.road,None,[pylon],3)[1],'pylon')
        self.assertEqual(predict(self.ego,self.road,bypass,[pylon],3)[1],'')

    def test_gate_too_narrow(self):
        self.road.borders=[Box(20-1.45j,1,40,.01,'line'),Box(20+1.45j,1,40,.01,'line')]
        self.assertIsNone(clear_shift(self.road,self.ego,[Box(18,1,1,1,'block')],None))

    def test_lights(self):
        self.road.lights=[(8,'lane')]
        for light in ('red','yellow','green',None):
            lamps={'lane':NS(color=light,seconds_until_change=.4)} if light else {}
            self.assertGreater(self.drive([],lamps=lamps,lit={'lane'}).brake,0)
        self.assertGreater(self.drive([],lamps={'lane':NS(color='green',seconds_until_change=11)}).throttle,0)

    def test_double_count_and_parked_vehicle(self):
        pos=NS(x=10,y=0)
        ob=NS(visible_objects=[NS(object_id='x',position=pos,orientation=None,velocity=None,object_type='parked_vehicle',
                                 length_m=5,width_m=2,numeric_id=2),
                               NS(object_id='s',position=pos,numeric_id=3,object_type='signal')],
              obstacles=[NS(id=2),NS(id=3)])
        self.assertEqual(list(perceive({'car':ob},{})),['x'])

    def test_braking_margin(self):
        for d in range(0,25):
            v=vmax(d,.6,2.2)
            self.assertAlmostEqual(v*.6+v*v/4.4,d)

    def test_stopped_behind_obstacle(self):
        d=Driver()
        x,v,dt=0.,5.5,.08
        last=VehicleControl()
        obstacle=Box(14,1,2,6,'wall')
        for i in range(90):
            car=Box(x,1,4.8,1.9,'ego',v)
            state=NS(speed_mps=v,control=last)
            ctrl=d.drive(car,state,self.road,[obstacle],{},{},5.5,i*dt,dt)
            x+=v*dt
            v=max(0,v+(last.throttle*4-last.brake*6-.1)*dt)
            last=ctrl
            self.assertGreater(gap(car,obstacle),0)
        self.assertLess(v,.15)
        self.assertGreater(x,5)
        self.assertGreater(self.drive([],car=Box(x,1,4.8,1.9),plan=self.road).throttle,0)
