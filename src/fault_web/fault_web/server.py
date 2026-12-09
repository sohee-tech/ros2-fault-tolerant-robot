"""Read-only web monitor: FastAPI + WebSocket, separate process from the robot system.

Pages:  /  mobile dashboard   /qr  PC page with the QR code
API:    GET /api/state, /api/network, /api/beacon, /qr.png, WebSocket /ws. No endpoint changes anything on the robot.
Push:   GET /api/push/config, /ca.crt, /sw.js, /manifest.webmanifest; POST /api/push/{subscribe,unsubscribe,test}
        change only the list of phones that receive notifications (see push_notifier.py), never the robot.
HTTPS:  the same app is also served on --https-port with a local CA (tls.py), because phones allow service
        workers and push only on https.
Run:    ./run_web_monitor.sh [--port 8080] [--https-port 8443] [--public-host ADDR]
"""
import argparse
import asyncio
import contextlib
import io
import json
import os
import signal
import socket
import time
from contextlib import asynccontextmanager

import uvicorn
import yaml
from ament_index_python.packages import get_package_share_directory
from fastapi import FastAPI, Request, Response, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from PIL import Image, ImageDraw

from fault_web import network, ros_bridge, tls, webpush
from fault_web.alert_engine import AlertEngine
from fault_web.push_notifier import PushNotifier, topic_of
from fault_web.visits import Visits

TICK = 0.2          # s between status evaluations
HEARTBEAT = 1.0     # s between pushes when nothing changed
SEND_TIMEOUT = 5.0  # a client that does not take data for this long is dropped
NO_CACHE = {'Cache-Control': 'no-store'}
MAX_BODY = 4096     # bytes accepted by the push endpoints
TEST_PUSH_INTERVAL = 5.0


def icon_png(size):
    """App / notification icon drawn at start (no binary file in the repository)."""
    img = Image.new('RGB', (size, size), '#d62b2b')
    d = ImageDraw.Draw(img)
    m = size // 6
    d.rounded_rectangle((m, m * 2, size - m, size - m * 2 + m // 2), radius=size // 10, fill='#ffffff')
    r = size // 10
    for cx in (size // 3, size * 2 // 3):
        d.ellipse((cx - r, size - m * 2, cx + r, size - m * 2 + 2 * r), fill='#16191d')
    d.rectangle((size // 2 - size // 40, m // 2, size // 2 + size // 40, m * 2), fill='#ffffff')
    buf = io.BytesIO()
    img.save(buf, format='PNG')
    return buf.getvalue()


def https_urls(net, port):
    return [f'https://{h["ip"]}:{port}/' for h in net['hosts'] if tls.servable(h['ip'])] if port else []


class Hub:
    """Each client has a one-slot queue holding only the newest state, so a slow phone cannot delay anything."""

    def __init__(self):
        self.clients = set()

    def add(self):
        q = asyncio.Queue(maxsize=1)
        self.clients.add(q)
        return q

    def remove(self, q):
        self.clients.discard(q)

    def publish(self, text):
        for q in self.clients:
            if q.full():
                q.get_nowait()
            q.put_nowait(text)


def fingerprint(view):
    """Everything whose change must reach the phones at once (excludes ages and clocks)."""
    return json.dumps([view['banner'], view['system_state'], view['subsystems'], view['response'], view['recovery'],
                       view['safe_resume']['state'], [r['check'] for r in view['safe_resume']['reasons']],
                       view['mission']['state'], view['mission']['text'], view['action'], view['resolved'],
                       view['position']['valid'], view['position']['zone'],
                       view['alerts'][0]['id'] if view['alerts'] else 0], ensure_ascii=False)


def create_app(args, local_tls=None):
    """local_tls: tls.LocalTLS (CA ready) when HTTPS is served; its certificate follows the LAN address."""
    share = get_package_share_directory('fault_web')
    static = os.path.join(share, 'static')
    with open(os.path.join(share, 'config', 'warehouse_zones.yaml'), encoding='utf-8') as fp:
        zones = yaml.safe_load(fp)['zones']
    engine = AlertEngine(zones=zones, robot_id=args.robot_id)
    state_file = os.path.expanduser(args.state_file)
    if os.path.exists(state_file):
        try:
            with open(state_file, encoding='utf-8') as fp:
                engine.load(json.load(fp))
        except (OSError, ValueError) as e:
            print(f'[web_monitor] history not loaded: {e}', flush=True)
    hub = Hub()
    visits = Visits()
    stage_text = {'page': '페이지 요청 도착', 'js': '페이지 실행됨', 'ws': '실시간 연결 성공', 'error': '브라우저 오류'}

    def visit(client, stage, agent='', error=None):
        """Device diagnostics; own addresses do not count, so testing on the PC cannot look like a phone success."""
        ip = client.host if client else None
        if ip is None or (ip in shared['net']['own_ips'] and not args.count_local_visits):
            return
        if visits.record(ip, stage, agent, error) and stage in stage_text:
            print(f'[web_monitor] 기기 {ip}: {stage_text[stage]}' + (f' ({error})' if error else ''), flush=True)

    shared = {'view': None, 'text': '{}', 'seq': 0, 'net': network.describe(args.port, args.public_host)}

    # --- phone push notifications ---
    push_dir = os.path.expanduser(args.push_dir)
    vapid = webpush.Vapid.load_or_create(os.path.join(push_dir, 'vapid_private.pem')) if args.push else None
    notifier = PushNotifier(os.path.join(push_dir, 'subscriptions.json'))
    notifier.start_after(engine.alerts)
    icons = {192: icon_png(192), 512: icon_png(512)}
    sending = set()
    last_test = {}

    def deliver(payload, targets, key):
        """Blocking: runs in a worker thread so a slow push service never delays the status loop."""
        delivered, failed = 0, 0
        for sub in targets:
            try:
                status = webpush.send(vapid, sub, payload, args.push_subject, topic=topic_of(payload['tag']))
            except (OSError, ValueError) as e:
                status = 0
                print(f'[web_monitor] push {key} -> {sub["endpoint"].split("/")[2]}: {e}', flush=True)
            notifier.result(sub['endpoint'], status)
            if 200 <= status < 300:
                delivered += 1
            else:
                failed += 1
        notifier.log(key, payload['title'], delivered, failed)
        print(f'[web_monitor] 휴대폰 알림 {key}: {payload["title"]} -> 전달 {delivered} / 실패 {failed}', flush=True)
        return delivered, failed

    def push(payload, key, targets=None):
        targets = notifier.targets() if targets is None else targets
        if vapid is None or not targets:
            return None
        task = asyncio.ensure_future(asyncio.to_thread(deliver, payload, targets, key))
        sending.add(task)
        task.add_done_callback(sending.discard)
        return task

    def save(data):
        os.makedirs(os.path.dirname(state_file), exist_ok=True)
        tmp = state_file + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as fp:
            json.dump(data, fp, ensure_ascii=False)
        os.replace(tmp, state_file)

    def announce(net):
        if net['ok']:
            print(f'\n[web_monitor] 휴대폰 접속 주소: {net["url"]}\n{network.qr_ascii(net["url"])}', flush=True)
        else:
            print('[web_monitor] 사용 가능한 네트워크 주소가 없습니다. Wi-Fi 또는 핫스팟에 연결하세요.', flush=True)

    async def loop(node):
        last_fp, last_push, last_net = None, 0.0, 0.0
        while True:
            now = time.time()
            view = engine.update(node.snapshot(), now)
            if now - last_net >= 3.0:
                last_net = now
                net = await asyncio.to_thread(network.describe, args.port, args.public_host)
                if net['urls'] != shared['net']['urls']:
                    shared['net'] = net
                    announce(net)
                if local_tls is not None and getattr(app.state, 'https_server', None) is not None:
                    ips = [h['ip'] for h in net['hosts']]
                    if await asyncio.to_thread(local_tls.issue, ips):     # new LAN address: new certificate
                        app.state.https_server.config.ssl.load_cert_chain(local_tls.cert_path, local_tls.key_path)
                        print(f'[web_monitor] HTTPS 인증서 갱신: {", ".join(local_tls.ips)}', flush=True)
            shared['view'] = view
            for key, payload in notifier.select(engine.alerts, now):
                push(payload, key)
            fp = fingerprint(view)
            if fp != last_fp or now - last_push >= HEARTBEAT:
                last_fp, last_push = fp, now
                shared['seq'] += 1
                view = dict(view, type='state', seq=shared['seq'], viewers=len(hub.clients), url=shared['net']['url'])
                shared['text'] = json.dumps(view, ensure_ascii=False)
                hub.publish(shared['text'])
            if engine.dirty:
                engine.dirty = False
                try:
                    await asyncio.to_thread(save, engine.dump())
                except OSError as e:
                    print(f'[web_monitor] history not saved: {e}', flush=True)
            await asyncio.sleep(TICK)

    @asynccontextmanager
    async def lifespan(_app):
        node, stop = ros_bridge.start()
        announce(shared['net'])
        task = asyncio.create_task(loop(node))
        try:
            yield
        finally:
            task.cancel()
            if sending:     # let a notification that is already on its way finish (bounded by the send timeout)
                await asyncio.wait(set(sending), timeout=3.0)
            stop()

    app = FastAPI(title='AMR monitor', docs_url=None, redoc_url=None, openapi_url=None, lifespan=lifespan)

    @app.get('/')
    async def index(request: Request):
        visit(request.client, 'page', request.headers.get('user-agent', ''))
        return FileResponse(os.path.join(static, 'index.html'), headers=NO_CACHE)

    @app.get('/qr')
    async def qr_page():
        return FileResponse(os.path.join(static, 'qr.html'), headers=NO_CACHE)

    @app.get('/sw.js')
    async def service_worker():
        return FileResponse(os.path.join(static, 'sw.js'), media_type='text/javascript', headers=NO_CACHE)

    @app.get('/manifest.webmanifest')
    async def manifest():
        return JSONResponse({'name': f'{args.robot_id} 모니터', 'short_name': args.robot_id, 'start_url': '/',
                             'scope': '/', 'display': 'standalone', 'background_color': '#f1f3f5',
                             'theme_color': '#16191d', 'icons': [
                                 {'src': f'/icon-{n}.png', 'sizes': f'{n}x{n}', 'type': 'image/png'} for n in icons]},
                            media_type='application/manifest+json', headers=NO_CACHE)

    @app.get('/icon-{size}.png')
    async def icon(size: int):
        if size not in icons:
            return Response(status_code=404)
        return Response(icons[size], media_type='image/png', headers={'Cache-Control': 'max-age=86400'})

    @app.get('/ca.crt')
    async def ca_cert():
        if local_tls is None:
            return JSONResponse({'error': 'https disabled'}, status_code=404, headers=NO_CACHE)
        return Response(local_tls.ca_der(), media_type='application/x-x509-ca-cert', headers={
            **NO_CACHE, 'Content-Disposition': 'attachment; filename="amr-monitor-ca.crt"'})

    @app.get('/api/push/config')
    async def push_config():
        return JSONResponse({'enabled': vapid is not None, 'public_key': vapid.public_b64 if vapid else None,
                             'https_urls': https_urls(shared['net'], args.https_port if local_tls else 0),
                             'ca_fingerprint': local_tls.fingerprint() if local_tls else None,
                             **notifier.view()}, headers=NO_CACHE)

    async def body_json(request):
        raw = await request.body()
        if len(raw) > MAX_BODY:
            raise ValueError('request too large')
        try:
            return json.loads(raw or b'{}')
        except ValueError:
            raise ValueError('invalid JSON') from None

    @app.post('/api/push/subscribe')
    async def push_subscribe(request: Request):
        if vapid is None:
            return JSONResponse({'error': 'push disabled'}, status_code=404, headers=NO_CACHE)
        try:
            data = await body_json(request)
            sub = webpush.validate_subscription(data.get('subscription'))
        except ValueError as e:
            return JSONResponse({'error': str(e)}, status_code=400, headers=NO_CACHE)
        label = str(data.get('label') or request.headers.get('user-agent', ''))
        if not await asyncio.to_thread(notifier.add, sub, label):
            return JSONResponse({'error': 'too many subscriptions'}, status_code=409, headers=NO_CACHE)
        ip = request.client.host if request.client else '?'
        print(f'[web_monitor] 휴대폰 알림 구독 등록 ({ip}, {sub["endpoint"].split("/")[2]})', flush=True)
        return JSONResponse({'ok': True, 'count': len(notifier.targets())}, headers=NO_CACHE)

    @app.post('/api/push/unsubscribe')
    async def push_unsubscribe(request: Request):
        try:
            data = await body_json(request)
        except ValueError as e:
            return JSONResponse({'error': str(e)}, status_code=400, headers=NO_CACHE)
        found = await asyncio.to_thread(notifier.remove, str(data.get('endpoint', '')))
        return JSONResponse({'ok': found}, headers=NO_CACHE)

    @app.post('/api/push/test')
    async def push_test(request: Request):
        """Sends one test notification to the caller's own subscription only (checks the whole chain)."""
        try:
            endpoint = str((await body_json(request)).get('endpoint', ''))
        except ValueError as e:
            return JSONResponse({'error': str(e)}, status_code=400, headers=NO_CACHE)
        targets = notifier.targets(endpoint)
        if vapid is None or not targets:
            return JSONResponse({'error': 'not subscribed'}, status_code=404, headers=NO_CACHE)
        now = time.time()
        if now - last_test.get(endpoint, 0.0) < TEST_PUSH_INTERVAL:
            return JSONResponse({'error': 'wait a few seconds'}, status_code=429, headers=NO_CACHE)
        last_test[endpoint] = now
        v = shared['view'] or {}
        payload = {'title': f'\U0001F514 [{args.robot_id}] 테스트 알림', 'tag': f'{args.robot_id}-test', 'url': '/',
                   'body': f'백그라운드 알림이 정상 동작합니다.\n현재 시스템 {v.get("system_state", "UNKNOWN")} · '
                           f'{time.strftime("%H:%M:%S")}', 'kind': 'test', 'id': None, 'incident': None,
                   'robot_id': args.robot_id, 'ts': now, 'renotify': True, 'require_interaction': False}
        delivered, failed = await push(payload, 'test', targets)
        if not delivered:
            err = (notifier.targets(endpoint) or [{}])[0].get('last_error') or 'subscription expired'
            return JSONResponse({'ok': False, 'error': err}, status_code=502, headers=NO_CACHE)
        return JSONResponse({'ok': True}, headers=NO_CACHE)

    @app.get('/api/state')
    async def state():
        return Response(shared['text'], media_type='application/json', headers=NO_CACHE)

    @app.get('/api/network')
    async def net():
        return JSONResponse({**shared['net'], 'visits': visits.view()}, headers=NO_CACHE)

    @app.get('/api/beacon')
    async def beacon(request: Request, stage: str = 'js', msg: str = ''):
        if stage in ('js', 'error'):    # diagnostics only, stored in memory
            visit(request.client, stage, request.headers.get('user-agent', ''), msg[:200] if stage == 'error' else None)
        return Response(status_code=204, headers=NO_CACHE)

    @app.get('/qr.png')
    async def qr_png(i: int = 0):
        urls = shared['net']['urls']
        if not 0 <= i < len(urls):      # only addresses of this machine, never a caller-supplied URL
            return JSONResponse({'error': 'no reachable address'}, status_code=404, headers=NO_CACHE)
        return Response(network.qr_png(urls[i]), media_type='image/png', headers=NO_CACHE)

    @app.websocket('/ws')
    async def ws(socket: WebSocket):
        await socket.accept()
        visit(socket.client, 'ws')
        q = hub.add()

        async def drain():        # read-only: anything a client sends is ignored
            while True:
                await socket.receive()

        reader = asyncio.create_task(drain())
        try:
            await socket.send_text(shared['text'])      # newest state immediately after (re)connecting
            while not reader.done():
                try:
                    text = await asyncio.wait_for(q.get(), HEARTBEAT * 2)
                except asyncio.TimeoutError:
                    continue
                await asyncio.wait_for(socket.send_text(text), SEND_TIMEOUT)
        except (WebSocketDisconnect, asyncio.TimeoutError, RuntimeError):
            pass
        finally:
            visit(socket.client, 'ws_closed')
            hub.remove(q)
            reader.cancel()

    return app


class Server(uvicorn.Server):
    """Signals are handled once in serve_all() for both servers (uvicorn would install one handler per server)."""

    @contextlib.contextmanager
    def capture_signals(self):
        yield


async def serve_all(servers):
    loop = asyncio.get_running_loop()

    def stop():
        for srv in servers:
            if srv.should_exit:         # second Ctrl+C: do not wait for open connections
                srv.force_exit = True
            srv.should_exit = True
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        loop.add_signal_handler(sig, stop)
    tasks = [asyncio.create_task(srv.serve()) for srv in servers]
    done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
    for srv in servers:                 # one server ended (e.g. port in use): stop the other one too, gracefully
        srv.should_exit = True          # (stop() here would force_exit and cancel open WebSockets)
    await asyncio.gather(*tasks, return_exceptions=True)
    for t in done:
        if t.exception() is not None:
            raise t.exception()
    if any(not srv.started for srv in servers):
        raise SystemExit(1)


def port_free(bind, port):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sk:
        sk.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sk.bind((bind, port))
            return True
        except OSError:
            return False


def main():
    ap = argparse.ArgumentParser(description='AMR read-only web monitor')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--https-port', type=int, default=8443, help='0 disables HTTPS (and phone push)')
    ap.add_argument('--bind', default='0.0.0.0')
    ap.add_argument('--public-host', default=None, help='address for the QR code (default: detected)')
    ap.add_argument('--robot-id', default='AMR-01')
    ap.add_argument('--state-file', default='~/capstone_fault_ws/logs/web_monitor_state.json')
    ap.add_argument('--push-dir', default='~/capstone_fault_ws/.webpush',
                    help='VAPID key, phone subscriptions and local CA (git-ignored, private)')
    ap.add_argument('--no-push', dest='push', action='store_false', help='disable phone push notifications')
    ap.add_argument('--push-subject', default='https://github.com/sohee-tech/ros2-fault-tolerant-robot',
                    help='VAPID contact sent to the push service')
    ap.add_argument('--count-local-visits', action='store_true', help='test only: count this machine as a device')
    args = ap.parse_args()

    local_tls = None
    if args.https_port and not port_free(args.bind, args.https_port):
        print(f'[web_monitor] HTTPS 포트 {args.https_port} 사용 중: HTTPS와 휴대폰 백그라운드 알림 없이 실행합니다 '
              '(--https-port 로 다른 포트 지정).', flush=True)
        args.https_port = 0
    if args.https_port:
        local_tls = tls.LocalTLS(os.path.join(os.path.expanduser(args.push_dir), 'tls'))
        local_tls.ensure_ca()
        hosts = [args.public_host] if args.public_host else network.candidates()
        local_tls.issue(hosts)
    app = create_app(args, local_tls)
    servers = [Server(uvicorn.Config(app, host=args.bind, port=args.port, log_level='warning'))]
    if local_tls is not None:
        cfg = uvicorn.Config(app, host=args.bind, port=args.https_port, log_level='warning', lifespan='off',
                             ssl_certfile=local_tls.cert_path, ssl_keyfile=local_tls.key_path)
        cfg.load()
        app.state.https_server = Server(cfg)
        servers.append(app.state.https_server)
        print(f'[web_monitor] HTTPS (휴대폰 백그라운드 알림용): 포트 {args.https_port}, '
              f'인증서 주소 {", ".join(local_tls.ips)}, CA 지문 {local_tls.fingerprint()[:23]}…', flush=True)
    asyncio.run(serve_all(servers))


if __name__ == '__main__':
    main()
