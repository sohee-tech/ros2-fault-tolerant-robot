"""Final demo scenario against the real system (Gazebo + fault system + Nav2 + Safe Resume Gate + web monitor + push).

  normal driving -> LiDAR fault -> safe stop (motion blocked even with injected Nav2 commands) -> administrator
  alert (web page + background push with the monitoring page closed) -> fault cleared -> Safe Resume verification
  (no restart before APPROVED) -> mission resumes -> Nav2 process crash, automatic recovery (existing feature)
  -> delivery mission COMPLETE.

Push path tested: real headless Firefox subscribes on http://127.0.0.1 (localhost is a secure context), the server
encrypts and signs (webpush.py) and sends through Mozilla's real push service, the service worker shows it.
Not tested here (cannot be automated in a headless browser): tapping the notification, a real phone, a fully
closed browser (desktop browsers receive push only while the browser process runs; Android Chrome also when closed).

Run with ./run_final_demo_test.sh. Writes results/final_demo_summary.json, screenshots in results/final_demo/.
"""
import json
import math
import os
import shutil
import signal
import ssl
import subprocess
import sys
import time
import urllib.request
from datetime import datetime

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from selenium import webdriver
from selenium.webdriver.firefox.options import Options
from selenium.webdriver.firefox.service import Service
from std_msgs.msg import String

from fault_bringup.nav2_demo import RESULTS, ROBOT_RADIUS
from fault_web import web_monitor_test as wmt
from fault_web.web_monitor_test import WebMonitorTest, WsClients

PORT, HTTPS_PORT = 8080, 8443
OUT = os.path.join(RESULTS, 'final_demo')
PUSH_DIR = os.path.join(OUT, 'push')          # test-only keys and subscriptions, never the user's .webpush
GET_NOTES = ('const cb=arguments[0];navigator.serviceWorker.getRegistration("/").then(r=>r?r.getNotifications():[])'
             '.then(ns=>cb(ns.map(n=>({title:n.title,body:n.body,tag:n.tag,data:n.data}))))'
             '.catch(e=>cb({error:String(e)}))')


class FinalDemoTest(WebMonitorTest):
    def __init__(self):
        super().__init__()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.gate = []            # (t, state)
        self.create_subscription(String, 'safe_resume/state', lambda m: self.gate.append((self.now(), m.data)), latched)
        self.amcl = None
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', lambda m: setattr(self, 'amcl', m), latched)
        self.pub_nav = self.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.push_browser = None
        self.summary = {}

    # --- infrastructure ---
    def start_server(self):
        wmt.STATE_FILE = os.path.join(OUT, 'test_state.json')
        self.server = subprocess.Popen(
            [sys.executable, '-m', 'fault_web.server', '--port', str(PORT), '--https-port', str(HTTPS_PORT),
             '--push-dir', PUSH_DIR, '--state-file', wmt.STATE_FILE],
            stdout=open(os.path.join(OUT, 'server.log'), 'a'), stderr=subprocess.STDOUT)

    def new_push_browser(self):
        os.environ['TMPDIR'] = os.path.expanduser('~/snap/firefox/common/tmp')
        os.makedirs(os.environ['TMPDIR'], exist_ok=True)
        o = Options()
        o.add_argument('-headless')
        o.binary_location = '/snap/firefox/current/usr/lib/firefox/firefox'
        o.set_preference('permissions.default.desktop-notification', 1)     # = the user tapped "허용"
        o.set_preference('dom.push.enabled', True)
        o.set_preference('dom.push.connection.enabled', True)               # automation profiles turn push off
        o.set_preference('dom.push.serverURL', 'wss://push.services.mozilla.com/')
        return webdriver.Firefox(options=o, service=Service('/snap/bin/geckodriver'))

    def push_config(self):
        return json.load(urllib.request.urlopen(f'http://127.0.0.1:{PORT}/api/push/config', timeout=2))

    def notifications(self):
        """Opens a same-origin page only to read what the service worker displayed."""
        b = self.push_browser
        b.get(f'http://127.0.0.1:{PORT}/qr')
        self.spin_for(1.0)
        notes = b.execute_async_script(GET_NOTES)
        b.get('about:blank')
        return notes if isinstance(notes, list) else []

    def gate_state(self):
        return self.gate[-1][1] if self.gate else None

    def inject_nav(self, seconds, stop_if=lambda: False):
        """Publish 0.2 m/s on Nav2's output topic: the permit, not the absence of commands, must stop the robot."""
        end = time.time() + seconds
        n = 0
        while time.time() < end and not stop_if():
            msg = Twist()
            msg.linear.x = 0.2
            self.pub_nav.publish(msg)
            n += 1
            self.wait_until(lambda: False, 0.05)
        return n

    def blocked(self, label, seconds, stop_if=lambda: False):
        t_a = self.now()
        n = self.inject_nav(seconds, stop_if)
        t_b = self.now()
        self.spin_for(0.3)
        out = self.window(self.out, t_a, t_b + 0.3)
        _, moved = self.speed(t_a, t_b + 0.3)
        self.check(f'{label}: injected 0.2 m/s Nav2 commands blocked (/cmd_vel 0, ground truth)',
                   bool(out) and max(map(abs, out)) == 0.0 and moved < 0.01,
                   f'({n} commands, max /cmd_vel {max(map(abs, out), default=0):.3f}, moved {moved * 1000:.1f} mm)')
        return moved

    # --- scenario ---
    def setup_monitor(self):
        self.phase('Setup: web monitor, HTTPS, push subscription')
        ok = self.wait_until(lambda: self.status.get('mode') == 'NAV2' and self.state() == 'NORMAL'
                             and self.cli['mission/start'].service_is_ready(), 90.0)
        if not self.check('sim ready', ok):
            return False
        for _ in range(40):
            try:
                cfg = self.push_config()
                break
            except OSError:
                self.spin_for(0.5)
        else:
            return self.check('web server started', False)
        self.check('push enabled, VAPID key and HTTPS address published', cfg['enabled'] and cfg['public_key']
                   and cfg['https_urls'], f'({cfg["https_urls"]})')
        ctx = ssl.create_default_context(cafile=os.path.join(PUSH_DIR, 'tls', 'ca.crt'))
        page = urllib.request.urlopen(cfg['https_urls'][0], context=ctx, timeout=3).read().decode()
        self.check('HTTPS page on the LAN address verifies against the local CA', 'AMR MONITOR' in page)
        self.lan = cfg['https_urls'][0].replace('https://', 'http://').replace(f':{HTTPS_PORT}', f':{PORT}')
        self.ws = WsClients(f'ws://127.0.0.1:{PORT}/ws', 2)
        self.ws.start()
        phone = self.new_browser()          # monitoring page that stays open (phone viewport)
        phone.get(self.lan)
        self.browsers = [phone]
        self.push_browser = self.new_push_browser()
        b = self.push_browser
        b.get(f'http://127.0.0.1:{PORT}/')
        ok = self.wait_until(lambda: '알림 꺼짐' in self.dom(b, 'push-state') or '켜짐' in self.dom(b, 'push-state'), 15)
        b.execute_script('window.__push.on()')
        ok = self.wait_until(lambda: '켜짐' in self.dom(b, 'push-state') or '실패' in self.dom(b, 'push-state'), 30)
        self.check('browser subscribed through the page button', ok and '켜짐' in self.dom(b, 'push-state'),
                   f'({self.dom(b, "push-state")})')
        subs = self.push_config()['subscriptions']
        self.check('server stored the subscription (Mozilla push service)', len(subs) == 1
                   and subs[0]['service'] == 'updates.push.services.mozilla.com', f'({subs})')
        b.execute_script('window.__push.test()')
        self.wait_until(lambda: '테스트 알림을 보냈' in self.dom(b, 'push-state') or '실패' in self.dom(b, 'push-state'), 20)
        self.spin_for(2.0)
        notes = self.notifications()
        ok = self.check('test notification delivered end to end', any('테스트 알림' in n['title'] for n in notes),
                        f'({[n["title"] for n in notes]})')
        if not ok:      # diagnostic only, the check above stays FAIL: late delivery or lost?
            t0 = time.time()
            while time.time() - t0 < 30 and not any('테스트 알림' in n['title'] for n in notes):
                notes = self.notifications()
            print(f'  diagnostic: test notification {"arrived" if notes else "NOT arrived"} '
                  f'{time.time() - t0 + 3:.1f} s after the push service accepted it; history '
                  f'{self.push_config()["history"]}', flush=True)
        return all(r[1] for r in self.results)

    def normal(self):
        self.phase('1. Normal driving')
        self.svc('mission/start')
        ok = self.ws_until(lambda v: v['system_state'] == 'NORMAL' and v['safe_resume']['state'] == 'APPROVED'
                           and v['mission']['state'] == 'RUNNING', 60.0)
        self.check('1: NORMAL, Safe Resume APPROVED, mission RUNNING', ok, f'({self.ws.view().get("mission", {}).get("text")})')
        self.driving()
        self.check('1: robot driving (ground truth)', self.moving(0.05))
        self.check('1: mobile page shows normal operation', self.all_browsers(
            lambda b: '정상 운행' in self.dom(b, 'b-title') and self.dom(b, 'conn') == 'CONNECTED', 5.0))
        mc = self.ws.view().get('motion_clearance', {})
        self.check('1: rear / rotation clearance displayed (read-only)', mc.get('level') in ('ok', 'warning'), f'({mc})')
        self.shot('1_normal')

    def lidar_fault(self):
        self.phase('2. LiDAR fault -> safe stop -> administrator alert')
        before = len(self.push_config()['history'])
        self.push_browser.get('about:blank')               # monitoring page closed in the subscribed browser
        t_inj = self.svc('lidar_fault/enable')
        ok = self.wait_until(lambda: self.state() == 'CRITICAL', 6.0)
        t_crit = time.time()
        self.check('2: system CRITICAL', ok, f'({self.now() - t_inj:.2f} s after injection)')
        self.spin_for(1.0)                                  # braking from driving speed
        self.stopped('2')
        self.blocked('2 during fault', 3.0)
        ok = self.all_browsers(lambda b: '긴급 장애' in self.dom(b, 'b-title'), 3.0)
        self.check('2: emergency banner on the open mobile page', ok, f'({self.dom(self.browsers[0], "b-title")})')
        v = self.ws.view()
        self.check('2: cause shown', v['fault']['type'] == 'LiDAR 데이터 수신 중단', f'({v["fault"]["type"]})')
        self.shot('2_critical')
        def fault_pushes():
            return [h for h in self.push_config()['history'][:len(self.push_config()['history']) - before]
                    if h['key'].endswith(':fault')]
        ok = self.wait_until(lambda: any(h['delivered'] for h in fault_pushes()), 15.0)
        sent = fault_pushes()
        latency = sent[0]['time'] - t_crit if sent else None
        self.check('2: push accepted by the push service', ok and sent and sent[0]['delivered'] == 1,
                   f'({sent[:1]}, {latency:.2f} s after CRITICAL seen)' if sent else '(none)')
        self.spin_for(10.0)                                 # fault persists: no repeated notification
        faults = [h for h in self.push_config()['history'] if h['key'].endswith(':fault')]
        self.check('2: one notification for one fault (12 s+ of CRITICAL)', len(faults) == 1, f'({len(faults)})')
        notes = self.notifications()
        crit = [n for n in notes if '긴급 장애' in n['title']]
        n = crit[0] if crit else {}
        self.check('2: notification displayed by the service worker while the page was closed', bool(crit),
                   f'({[x["title"] for x in notes]})')
        body = n.get('body', '')
        self.check('2: notification has robot, cause, location, response',
                   '[AMR-01]' in n.get('title', '') and 'LiDAR 데이터 수신 중단' in body and '위치:' in body
                   and '안전 정지' in body, f'({n.get("title")} / {body!r})')
        self.check('2: notification opens the monitoring page on click (data.url)',
                   (n.get('data') or {}).get('url') == '/', f'({n.get("data")})')
        self.summary['push'] = {'accepted_after_critical_s': round(latency, 2) if latency is not None else None,
                                'title': n.get('title'), 'body': body, 'tag': n.get('tag')}
        self.blocked('2 still faulted', 2.0)
        return n.get('tag')

    def recover(self, tag):
        self.phase('3. Fault cleared -> Safe Resume verification -> mission resumes')
        t_off = self.svc('lidar_fault/disable')
        self.wait_until(lambda: self.gate_state() == 'VERIFYING', 20.0)
        t_ver = self.now()
        self.check('3: Safe Resume VERIFYING after the fault cleared', self.gate_state() == 'VERIFYING',
                   f'({self.gate_state()}, {t_ver - t_off:.2f} s)')
        self.blocked('3 while VERIFYING', 2.0, stop_if=lambda: self.gate_state() != 'VERIFYING')
        ok = self.wait_until(lambda: self.gate_state() == 'APPROVED', 30.0)
        t_app = self.now()
        self.check('3: APPROVED after stable_time (>= 3 s VERIFYING)', ok and t_app - t_ver >= 2.9,
                   f'({t_app - t_ver:.2f} s)')
        out = self.window(self.out, t_off, t_app)
        _, moved = self.speed(t_off, t_app)
        self.check('3: no restart before APPROVED (/cmd_vel 0, ground truth)',
                   bool(out) and max(map(abs, out)) == 0.0 and moved < 0.01,
                   f'(max /cmd_vel {max(map(abs, out), default=0):.3f}, moved {moved * 1000:.1f} mm)')
        self.check('3: robot moving again after approval', self.wait_until(lambda: self.moving(0.05), 25.0),
                   f'({self.now() - t_app:.1f} s after APPROVED)')
        ok = self.ws_until(lambda v: v['resolved']['show'], 30.0)
        self.check('3: web shows recovered, mission RUNNING', ok and self.ws.view()['mission']['state'] == 'RUNNING',
                   f'({self.ws.view()["banner"]["title"]}, {self.ws.view()["mission"]["text"]})')
        self.shot('3_recovered')
        self.spin_for(4.0)
        notes = [n for n in self.notifications() if n['tag'] == tag]
        self.check('3: phone notification replaced by "정상 복구" (same tag, not stacked)',
                   len(notes) == 1 and '정상 복구' in notes[0]['title'], f'({[n["title"] for n in notes]})')
        self.summary['safe_resume'] = {'verifying_after_clear_s': round(t_ver - t_off, 2),
                                       'approved_after_verifying_s': round(t_app - t_ver, 2), 'moved_mm': round(moved * 1000, 1)}

    def auto_recovery(self):
        self.phase('4. Existing automatic recovery: Nav2 controller crash')
        self.driving()
        self.svc('nav2_fault/controller_crash')
        ok = self.ws_until(lambda v: v['recovery']['active'], 10.0)
        self.check('4: Nav2 automatic recovery started', ok, f'({self.ws.view()["recovery"]["text"]})')
        ok = self.ws_until(lambda v: v['resolved']['show'] and v['mission']['state'] in ('RUNNING', 'COMPLETE'), 60.0)
        self.check('4: recovered automatically, mission continues', ok, f'({self.ws.view()["banner"]["title"]})')
        self.check('4: robot moving again', self.wait_until(lambda: self.moving(0.05), 25.0))

    def complete(self):
        self.phase('5. Delivery mission to completion')
        t_start = self.poses[0][0] if self.poses else 0.0
        ok = self.wait_until(lambda: self.status.get('state') in ('COMPLETE', 'FAILED'), 400.0)
        done = ok and self.status.get('state') == 'COMPLETE'
        self.check('5: mission COMPLETE (delivery zone reached)', done,
                   f'({self.status.get("state")}, reached {self.reached()}/{self.status.get("total")})')
        _, gx, gy, _ = self.poses[-1]
        err = math.dist((gx, gy), self.status.get('goal', [0, 0])[:2])
        self.check('5: goal position error < 0.25 m (ground truth)', err < 0.25, f'({err:.3f} m)')
        loc = None
        if self.amcl:
            p = self.amcl.pose.pose.position
            loc = math.dist((p.x, p.y), (gx, gy))
            print(f'  diagnostic: AMCL vs ground truth at the goal {loc:.3f} m, goal checker tolerance 0.15 m '
                  f'(goal error <= 0.15 + AMCL error)', flush=True)
        pts = np.array([(x, y) for t, x, y, _ in self.poses if t >= t_start][::3])
        clear = np.array([np.min(np.hypot(*(self.obstacles - q).T)) for q in pts]) - 0.025
        self.check('5: no collision (map clearance > robot radius)', clear.min() > ROBOT_RADIUS,
                   f'(min clearance {clear.min():.3f} m)')
        ok = self.all_browsers(lambda b: '임무 완료' in self.dom(b, 'b-title') or '배송' in self.dom(b, 'mission'), 10.0)
        self.check('5: mobile page shows the completed delivery', ok, f'({self.dom(self.browsers[0], "mission")})')
        self.shot('5_complete')
        self.summary['mission'] = {'complete': done, 'reached': self.reached(), 'goal_error_m': round(err, 3),
                                   'amcl_error_at_goal_m': round(loc, 3) if loc is not None else None,
                                   'min_clearance_m': round(float(clear.min()), 3)}

    def run(self):
        if os.path.exists(OUT):
            shutil.rmtree(OUT)
        os.makedirs(OUT)
        wmt.SHOTS = OUT
        self.start_server()
        if not self.setup_monitor():
            return False
        self.normal()
        tag = self.lidar_fault()
        self.recover(tag)
        self.auto_recovery()
        self.complete()
        hist = self.push_config()['history']
        self.summary['notifications'] = [h['key'] for h in reversed(hist)]
        self.phase('Final demo test complete')
        return all(r[1] for r in self.results)

    def finish(self, passed):
        for b in self.browsers + ([self.push_browser] if self.push_browser else []):
            try:
                b.quit()
            except Exception:
                pass
        t = time.time()
        self.stop_server(signal.SIGINT)                     # Ctrl+C of the web server
        self.check('web server stops cleanly on SIGINT', self.server.returncode == 0,
                   f'(rc {self.server.returncode}, {time.time() - t:.2f} s)')
        doc = {'generated': datetime.now().isoformat(timespec='seconds'), 'test_passed': passed and self.results[-1][1],
               'checks_passed': sum(r[1] for r in self.results), 'checks_total': len(self.results),
               'failed_checks': [r[0] for r in self.results if not r[1]], 'results': self.summary,
               'not_automated': ['tapping the notification on a phone', 'real phone delivery (Android / iOS)',
                                 'fully closed desktop browser']}
        with open(os.path.join(RESULTS, 'final_demo_summary.json'), 'w') as fp:
            json.dump(doc, fp, indent=2, ensure_ascii=False)
        return doc['test_passed']


def main():
    rclpy.init()
    node = FinalDemoTest()
    passed = False
    try:
        passed = node.run()
    finally:
        passed = node.finish(passed)
        node.destroy_node()
        rclpy.try_shutdown()
    print(f'\n==== FINAL DEMO TEST: {"PASSED" if passed else "FAILED"} '
          f'({sum(r[1] for r in node.results)}/{len(node.results)} checks) ====')
    sys.exit(0 if passed else 1)


if __name__ == '__main__':
    main()
