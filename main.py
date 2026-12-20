"""Windows console entry for the local MetaCar V2 simulator only."""
import argparse
import csv
from datetime import datetime
import logging
from pathlib import Path
import socket
import sys
import time
import unittest

from metacar_multiagent import ScenarioTaskAPI, ScenarioConnectionError, ScenarioAPIError
from warehouse.mission import Fleet
from warehouse.safety import parked

log = logging.getLogger('warehouse')
ROOT = Path(__file__).resolve().parent
END = {'complete','completed','failed','timedout','timeout','finished'}


def connect(mode, port=9100, wait=180):
    """A listen-mode scene and a legacy server cannot bind the same port together."""
    deadline = time.monotonic()+wait
    if mode=='listen':
        api = ScenarioTaskAPI(port=port,listen=True,listen_timeout=wait,timeout=5)
        api.start_listening()
        log.info('正在监听 127.0.0.1:%s，请从网页启动支持主动连接的厂仓 V2 新局。',port)
        try:
            api.connect()
            return api,api.announced_task
        except BaseException:
            api.close()
            raise
    log.info('正在连接本机已开启的厂仓 V2（127.0.0.1:%s），加载期间自动重试。',port)
    next_tip = time.monotonic()+6
    while True:
        api = ScenarioTaskAPI(port=port,timeout=4)
        try:
            api.connect()
            return api,api.get_task()
        except ScenarioConnectionError:
            api.close()
            if time.monotonic()>=deadline:
                raise ScenarioConnectionError('连接超时。请检查场景是否已加载。主动连接版请用备用入口。')
            if time.monotonic()>next_tip:
                log.info('仍在等待。若客户端提示等待算法监听，请按 Ctrl+C，按说明使用备用入口。')
                next_tip += 20
            time.sleep(.35)
        except BaseException:
            api.close()
            raise


def run(api,task,trace=None):
    if task.scenario_id.lower()!='v2':
        raise ValueError('场景不是厂仓 v2，未发送控制。当前为 '+task.scenario_id)
    ids = api.get_vehicle_ids()
    if len(set(ids))!=4 or len(ids)!=4:
        raise ValueError('任务车辆不是四辆，未发送控制。')
    log.info('已连接 %s，车辆 %s',task.scenario_name,' / '.join(ids))
    try:
        api.stop_vehicles(ids)
        scene = api.get_scene_static_data()
        boot_states = api.get_vehicle_states()
        if {s.vehicle_id for s in boot_states}!=set(ids):
            raise ValueError('场景返回的车号不一致。')
        fleet = Fleet(scene,task,boot_states)
        if trace:
            trace.writerow(['time','vehicle','phase','x','y','yaw_deg','speed','cap','throttle','brake','steer','reason'])
        start = prev = time.monotonic()
        report = record = start
        seq = 0
        while True:
            now = time.monotonic()
            state = api.get_task_state()
            if state.phase.lower() in END:
                log.info('平台返回终局 %s。请以网页结算为准。',state.phase)
                return state.phase
            observations = {k:api.get_observation(k) for k in ids}
            states = {s.vehicle_id:s for s in api.get_vehicle_states()}
            if now>=report:
                try:
                    for event in api.get_events(after_sequence=seq):
                        seq = max(seq,event.sequence)
                        log.info('平台事件 %.2fs %s %s %s',event.elapsed_seconds,event.event_type,event.vehicle_id,event.object_id)
                except ScenarioAPIError as error:
                    if isinstance(error,ScenarioConnectionError):
                        raise
                    log.debug('未取得事件 %s',error)
            controls = fleet.step(api,states,observations,state,now,max(.05,now-prev))
            elapsed = time.monotonic()-now
            if elapsed>.48:
                log.warning('单轮耗时 %.2fs，丢弃过时指令，本轮停车。',elapsed)
                controls = {k:parked() for k in ids}
            accepted = api.set_vehicle_controls(controls)
            if set(accepted)!=set(ids):
                raise ValueError('服务器没有确认全部四车控制。')
            if now>=report:
                summary = ' | '.join(f'{k} {j.phase} {states[k].speed_mps:.1f}m/s {j.waiting or j.driver.reason}' for k,j in fleet.jobs.items())
                log.info('%.1fs  信号 %d/3  %s',now-start,state.verified_signal_count,summary)
                report = now+2
            if trace and now>=record:
                for k,c in controls.items():
                    s,j = states[k],fleet.jobs[k]
                    trace.writerow([round(now-start,3),k,j.phase,s.pose.pos_x,s.pose.pos_y,s.pose.ori_z,
                                    s.speed_mps,j.driver.cap,c.throttle,c.brake,c.steering,j.waiting or j.driver.reason])
                record = now+.15
            prev = now
            time.sleep(max(0.,.065-(time.monotonic()-now)))
    finally:
        # Do not reconnect a broken SDK stream during shutdown.
        if api.peer_address is not None:
            try:
                api.stop_vehicles(ids)
            except (ScenarioAPIError,OSError):
                log.warning('停车回执未收到，请在客户端检查。')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--listen',action='store_true',help='新版场景主动连接算法')
    parser.add_argument('--self-test',action='store_true',help='本机模拟接口自检')
    args = parser.parse_args()
    if args.self_test:
        tests = unittest.defaultTestLoader.discover(str(ROOT/'tests'))
        result = unittest.TextTestRunner(verbosity=2).run(tests)
        if not result.wasSuccessful() or result.testsRun==0:
            return 1
        print('SELFTEST OK - SDK and loopback, no competition session')
        return 0
    folder = ROOT/'logs'
    folder.mkdir(exist_ok=True)
    path = folder/datetime.now().strftime('%Y%m%d_%H%M%S')
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(message)s',datefmt='%H:%M:%S',
                        handlers=[logging.StreamHandler(sys.stdout),logging.FileHandler(path.with_suffix('.log'),encoding='utf8')])
    log.info('厂仓 V2 仿真控制器 | Ctrl+C 停止 | 日志 %s',folder)
    with socket.socket() as lock:
        try:
            lock.bind(('127.0.0.1',49180))
        except OSError:
            log.error('控制器已运行或本机端口 49180 被占用，请检查原窗口。')
            return 2
        try:
            api,task = connect('listen' if args.listen else 'connect')
            try:
                with path.with_suffix('.csv').open('w',encoding='utf-8-sig',newline='',buffering=1) as out:
                    run(api,task,csv.writer(out))
            finally:
                api.close()
        except KeyboardInterrupt:
            log.info('已取消，退出时已尝试停车。')
        except Exception:
            log.exception('接入或运行中断。请保留 logs 文件夹，以便定位。')
            return 1
    return 0


if __name__=='__main__':
    raise SystemExit(main())
