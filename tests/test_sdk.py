"""A tiny fake Player exchanging JSON on loopback through the real MetaCar SDK."""
import json
import socket
import threading
import time
import unittest
from main import connect,run

IDS = ['s1','t1','t2','s2']
TASK = dict(scenario_id='v2',scenario_name='factory test',api_version='test',problem_type='test',
            instance_seed=1,coordinate_system='metacar_world',control_mode='test',observation_model='test')
V = lambda x,y: dict(x=x,y=y,z=0)
Z = V(0,0)
ORDER = [-25,-10,10,25]
INFO = [dict(vehicle_id=k,display_name=k,role='transport' if k[0]=='t' else 'signal',
             length_m=6 if k[0]=='t' else 4.8,width_m=2,height_m=2,maximum_speed_mps=10) for k in IDS]
CONTROL = dict(throttle=0,steering=0,brake=0,gear=1,left_blinker=False,right_blinker=False,
               double_flash=False,front_light=False)
STATES = [dict(vehicle_id=k,state='Assigned',position=V(x,70),orientation=V(0,0)|{'z':-90},
               velocity=Z,speed_mps=0,vehicle_control=CONTROL) for k,x in zip(IDS,ORDER)]


def road(key,x,y0,y1):
    border = dict(borderType=6,pathPoint=[])
    return dict(id=key,beginPos=V(x,y0),endPos=V(x,y1),drivingType=1,trafficSign=0,stopLine=[],
                predecessor=[],successor=[],laneData=[dict(id=key+'L',width=3.5,leftLane='',rightLane='',
                LeftBorder=border,RightBorder=border,pathPoint=[dict(x=x,y=y0),dict(x=x,y=y1)])])


def serve(sock,active,commands):
    with sock, sock.makefile('r',encoding='utf8') as reader:
        def send(obj):
            sock.sendall((json.dumps(obj)+'\n').encode())
        if active:
            send({'protocol':'metacar-multiagent/1','task':TASK})
        roads=[road(k,x,90,-15) for k,x in zip(IDS,ORDER)]+[road('a',0,28,20),road('b',0,-20,-28)]
        arms=[dict(arm=d,inbound_road_id='a',inbound_lane_id='aL',stop_line=[V(-1,y),V(1,y)],
                   opposite_arm=o,exit_road_id='b',exit_lane_id='bL') for d,o,y in [('N','S',20),('S','N',-20)]]
        scene=dict(coordinate_system='metacar_world',roads=roads,vehicles=INFO,static_objects=[],junction_arms=arms)
        ticks=0
        task_objects=[dict(object_id='Signal_A',object_type='signal',position=V(-25,-5)),
                      dict(object_id='Signal_B',object_type='signal',position=V(10,-5))]
        for line in reader:
            req=json.loads(line)
            commands.append(req)
            cmd=req['command']
            if cmd=='get_task_state':
                ticks+=1
            response = {
                'get_task':dict(task=TASK),
                'get_vehicles':dict(vehicle_ids=IDS),
                'get_scene_static_data':dict(scene_static_data=scene),
                'get_all_vehicle_states':dict(vehicle_states=STATES),
                'get_observation':dict(observation=dict(vehicle_id=req.get('vehicle_id'),position=Z)),
                'get_task_state':dict(task_state=dict(phase='Complete' if ticks>1 else 'SignalChain',shared_task_objects=task_objects)),
                'get_events':dict(events=[]),
                'set_vehicle_controls':dict(vehicle_ids=IDS),
            }
            send({'ok':True,**response[cmd]})


class Protocol(unittest.TestCase):
    def loop(self,active):
        commands=[]
        with socket.socket() as sock:
            sock.bind(('127.0.0.1',0))
            port=sock.getsockname()[1]
            if active:
                sock.close()
            else:
                sock.listen()
                sock.settimeout(4)
            def player():
                if active:
                    for _ in range(50):
                        try:
                            s=socket.create_connection(('127.0.0.1',port),.8)
                            break
                        except OSError:
                            time.sleep(.02)
                    else:
                        raise TimeoutError()
                else:
                    s,_=sock.accept()
                s.settimeout(6)
                serve(s,active,commands)
            t=threading.Thread(target=player,daemon=True)
            t.start()
            api,task=connect('listen' if active else 'connect',port,wait=5)
            with api:
                self.assertEqual(run(api,task),'Complete')
            t.join(3)
            self.assertFalse(t.is_alive())
        packets=[c['vehicle_controls'] for c in commands if c['command']=='set_vehicle_controls']
        self.assertEqual(len(packets),3)
        self.assertTrue(any(x['vehicle_control']['throttle']>0 for x in packets[1]))
        for batch in packets:
            self.assertEqual({r['vehicle_id'] for r in batch},set(IDS))
        self.assertTrue(all(x['vehicle_control']['brake']==1 for x in packets[-1]))
        self.assertEqual(len([c for c in commands if c['command']=='get_observation']),4)

    def test_webpage_first(self):
        self.loop(False)

    def test_listener(self):
        self.loop(True)

    def test_wrong_scene_never_drives(self):
        with self.assertRaises(ValueError):
            run(None,type('Task',(),{'scenario_id':'v3'})())
