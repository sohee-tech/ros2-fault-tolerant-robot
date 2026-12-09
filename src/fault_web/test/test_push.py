"""Phone push: protocol (RFC 8291/8292), notification policy, local TLS. No ROS, no network."""
import json
import ssl

import pytest
from cryptography import x509
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.utils import encode_dss_signature

from fault_web import tls, webpush
from fault_web.alert_engine import AlertEngine
from fault_web.push_notifier import MAX_SUBSCRIPTIONS, PushNotifier, notification, topic_of

UA_PUBLIC = 'BCVxsr7N_eNgVRqvHtD0zTZsEc6-VV-JvLexhqUzORcxaOzi6-AYWXvTBHm4bjyPjs7Vd8pZGH6SRpkNtoIAiw4'
AUTH = 'BTBZMqHH6r4Tts7J_aSIgg'
SUB = {'endpoint': 'https://updates.push.services.mozilla.com/wpush/v2/abc', 'keys': {'p256dh': UA_PUBLIC, 'auth': AUTH}}


# --- protocol ---
def test_rfc8291_appendix_a_vector():
    as_private = ec.derive_private_key(int.from_bytes(webpush.b64u_decode(
        'yfWPiYE-n46HLnH0KqZOF1fJJU3MYrct3AELtAQ-oRw'), 'big'), ec.SECP256R1())
    body = webpush.encrypt(b'When I grow up, I want to be a watermelon', webpush.b64u_decode(UA_PUBLIC),
                           webpush.b64u_decode(AUTH), as_private, webpush.b64u_decode('DGv6ra1nlYgDCS1FRnbzlw'))
    assert webpush.b64u_encode(body) == (
        'DGv6ra1nlYgDCS1FRnbzlwAAEABBBP4z9KsN6nGRTbVYI_c7VJSPQTBtkgcy27mlmlMoZIIgDll6e3vCYLocInmYWAmS6TlzAC8wEqKK6'
        'PBru3jl7A_yl95bQpu6cVPTpK4Mqgkf1CXztLVBSt2Ks3oZwbuwXPXLWyouBWLVWGNWQexSgSxsj_Qulcy4a-fN')


def test_payload_size_limit():
    with pytest.raises(ValueError):
        webpush.encrypt(b'x' * 4000, webpush.b64u_decode(UA_PUBLIC), webpush.b64u_decode(AUTH))


def test_vapid_jwt_is_signed_by_the_public_key(tmp_path):
    v = webpush.Vapid.load_or_create(str(tmp_path / 'k.pem'))
    assert webpush.Vapid.load_or_create(str(tmp_path / 'k.pem')).public_b64 == v.public_b64   # persisted
    assert oct((tmp_path / 'k.pem').stat().st_mode & 0o777) == '0o600'
    header = v.header(SUB['endpoint'] + '?x=1', 'https://example.org', now=1000)
    token, key = header[len('vapid t='):].split(', k=')
    assert key == v.public_b64
    head, body, sig = token.split('.')
    claims = json.loads(webpush.b64u_decode(body))
    assert claims == {'aud': 'https://updates.push.services.mozilla.com', 'exp': 1000 + 12 * 3600,
                      'sub': 'https://example.org'}
    raw = webpush.b64u_decode(sig)
    pub = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), webpush.b64u_decode(key))
    pub.verify(encode_dss_signature(int.from_bytes(raw[:32], 'big'), int.from_bytes(raw[32:], 'big')),
               f'{head}.{body}'.encode(), ec.ECDSA(hashes.SHA256()))     # raises if invalid


@pytest.mark.parametrize('endpoint', [
    'http://updates.push.services.mozilla.com/x',          # not https
    'https://evil.example.com/x',                          # not a push service (SSRF)
    'https://fcm.googleapis.com.evil.com/x',
    'https://fcm.googleapis.com:8443/x',
    'https://user@fcm.googleapis.com/x',
    'https://10.0.0.1/x',
])
def test_subscription_endpoint_rejected(endpoint):
    with pytest.raises(ValueError):
        webpush.validate_subscription({**SUB, 'endpoint': endpoint})


def test_subscription_accepted_and_keys_checked():
    for e in ('https://fcm.googleapis.com/fcm/send/x', 'https://web.push.apple.com/x'):
        assert webpush.validate_subscription({**SUB, 'endpoint': e})['endpoint'] == e
    with pytest.raises(ValueError):
        webpush.validate_subscription({**SUB, 'keys': {'p256dh': UA_PUBLIC[:-4], 'auth': AUTH}})
    with pytest.raises(ValueError):
        webpush.validate_subscription({**SUB, 'keys': {'p256dh': UA_PUBLIC}})
    with pytest.raises(ValueError):
        webpush.validate_subscription('x')


# --- policy, driven by the real AlertEngine ---
def raw(state='NORMAL', lidar='NORMAL', gate='APPROVED', mission='RUNNING', scan_age=0.1):
    return {'health': {'state': state, 'lidar_state': lidar, 'odom_state': 'NORMAL', 'control_state': 'NORMAL',
                       'nav_state': 'NORMAL', 'nav2_state': 'NORMAL'}, 'health_age': 0.05, 'scan_age': scan_age,
            'safety_age': 0.1 if state == 'CRITICAL' else None, 'gate_status': {'state': gate, 'checks': {}},
            'gate_status_age': 0.1, 'recovery_state': 'IDLE', 'nav2_age': 0.1,
            'mission': {'state': mission, 'index': 2, 'total': 4, 'name': 'B'}, 'mission_age': 0.1,
            'pose': {'x': 1.0, 'y': 2.0, 'cov_xx': 0.01, 'cov_yy': 0.01, 'frame': 'map', 't': 0.0}}


class Run:
    def __init__(self, notifier=None):
        self.engine = AlertEngine()
        self.notifier = notifier or PushNotifier()
        self.t = 100.0
        self.pushed = []

    def step(self, seconds=1.0, **kw):
        end = self.t + seconds
        while self.t < end:
            s = raw(**kw)
            s['pose']['t'] = self.t
            self.engine.update(s, self.t)
            self.pushed += self.notifier.select(self.engine.alerts, self.t)
            self.t += 0.2
        return self

    def fault(self, seconds=5.0):
        return self.step(seconds, state='CRITICAL', lidar='CRITICAL', gate='WAITING', mission='PAUSED', scan_age=3.0)

    def kinds(self):
        return [p['kind'] for _, p in self.pushed]


def test_critical_pushed_once_with_cause_robot_and_link():
    r = Run().step(2).fault(20)
    assert r.kinds() == ['critical']
    p = r.pushed[0][1]
    assert '[AMR-01]' in p['title'] and '긴급 장애' in p['title']
    assert 'LiDAR 데이터 수신 중단' in p['body'] and '안전 정지' in p['body'] and '위치:' in p['body']
    assert p['url'] == '/' and p['tag'] == 'AMR-01-incident-1' and p['require_interaction']


def test_resolved_replaces_the_same_notification():
    r = Run().step(2).fault().step(8, gate='VERIFYING', mission='PAUSED').step(5)
    assert r.kinds() == ['critical', 'resolved']
    assert r.pushed[0][1]['tag'] == r.pushed[1][1]['tag']
    assert not r.pushed[1][1]['renotify'] and '복구' in r.pushed[1][1]['title']


def test_flapping_fault_is_not_repeated_but_recurrence_after_resolution_is():
    r = Run().step(2)
    for _ in range(3):                                    # fault drops for a moment, not resolved
        r.fault(2).step(0.6, gate='WAITING', mission='PAUSED')
    assert r.kinds() == ['critical']
    r.step(8, gate='VERIFYING', mission='PAUSED').step(2)  # resolved
    r.fault(3)                                            # same cause again within the reopen window
    assert r.kinds() == ['critical', 'resolved', 'recurred']
    assert len({p['tag'] for _, p in r.pushed}) == 1


def test_new_incident_after_window_is_a_new_notification():
    r = Run().step(2).fault().step(8, gate='VERIFYING', mission='PAUSED').step(20).fault()
    assert r.kinds() == ['critical', 'resolved', 'critical']
    assert r.pushed[0][1]['tag'] != r.pushed[2][1]['tag']


def test_non_critical_is_not_pushed_and_no_resolved_without_a_fault_push():
    r = Run().step(2).step(5, state='DEGRADED', mission='RUNNING').step(5)
    assert r.pushed == []


def test_existing_alerts_are_not_pushed_after_restart(tmp_path):
    first = Run().step(2).fault(3)
    later = PushNotifier()
    later.start_after(first.engine.alerts)
    assert later.select(first.engine.alerts, 200.0) == []


def test_subscription_store(tmp_path):
    path = str(tmp_path / 'subs.json')
    n = PushNotifier(path)
    assert n.add(SUB, 'phone')
    assert n.add(SUB, 'phone again') and len(n.targets()) == 1          # same endpoint replaces
    assert oct((tmp_path / 'subs.json').stat().st_mode & 0o777) == '0o600'
    assert PushNotifier(path).has(SUB['endpoint'])                       # survives restart
    n.result(SUB['endpoint'], 201)
    assert n.targets()[0]['last_ok']
    n.result(SUB['endpoint'], 410)                                       # browser dropped it
    assert not n.has(SUB['endpoint']) and not PushNotifier(path).has(SUB['endpoint'])
    for i in range(MAX_SUBSCRIPTIONS):
        assert n.add({**SUB, 'endpoint': f'{SUB["endpoint"]}{i}'})
    assert not n.add({**SUB, 'endpoint': SUB['endpoint'] + 'x'})


def test_notification_payload_fits_and_topic_is_valid():
    p = notification({'id': 1, 'kind': 'critical', 'incident': 7, 'robot_id': 'AMR-01', 'title': 'x' * 300,
                      'text': 'y' * 3000, 'fault_type': 'z' * 3000, 'position': 'p', 'time': '12:00:00'})
    assert len(json.dumps(p, ensure_ascii=False).encode()) < 3000
    t = topic_of(p['tag'])
    assert len(t) <= 32 and t.replace('-', '').replace('_', '').isalnum()


# --- local TLS ---
def test_local_ca_issues_a_certificate_a_client_accepts(tmp_path):
    t = tls.LocalTLS(str(tmp_path / 'tls'))
    t.ensure_ca()
    assert t.issue(['192.168.0.10', '8.8.8.8'])
    assert not t.issue(['192.168.0.10'])                      # same addresses: not re-issued
    assert t.ips == ('127.0.0.1', '192.168.0.10')             # public address never certified
    assert oct((tmp_path / 'tls' / 'ca.key').stat().st_mode & 0o777) == '0o600'
    cert = x509.load_pem_x509_certificate(open(t.cert_path, 'rb').read())
    days = (cert.not_valid_after - cert.not_valid_before).days  # naive UTC on every cryptography version
    assert days <= 398
    nc = t.ca_cert.extensions.get_extension_for_class(x509.NameConstraints)
    assert nc.critical
    ctx = ssl.create_default_context(cafile=t.ca_cert_path)   # the server chain loads and matches its key
    ctx.load_cert_chain(t.cert_path, t.key_path)
    assert t.issue(['10.1.2.3'])                               # address changed: new certificate
    again = tls.LocalTLS(str(tmp_path / 'tls'))
    again.ensure_ca()
    assert again.fingerprint() == t.fingerprint()              # the CA the phone trusts stays the same


def test_servable_only_private_ipv4():
    assert tls.servable('192.168.43.5') and tls.servable('10.20.30.40') and tls.servable('172.20.1.1')
    assert not tls.servable('8.8.8.8') and not tls.servable('fe80::1') and not tls.servable('x')
