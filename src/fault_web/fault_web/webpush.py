"""Web Push protocol without extra packages: VAPID (RFC 8292) + aes128gcm payload encryption (RFC 8291).

Only `cryptography` (system python3-cryptography) and the standard library are used. No ROS, no web framework.
The browser's push service (FCM for Chrome, Mozilla autopush, Apple) relays the message, so both this PC and
the phone need internet access; the phone does not need to reach this PC to receive a notification.
"""
import base64
import json
import os
import struct
import time
import urllib.error
import urllib.parse
import urllib.request

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.utils import decode_dss_signature
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

RECORD_SIZE = 4096
# Push services the server may POST to. A subscription is supplied by a browser on the LAN, so without this
# list anyone on the network could make the server send requests to arbitrary hosts.
PUSH_HOSTS = ('fcm.googleapis.com', 'updates.push.services.mozilla.com', '.push.apple.com', '.notify.windows.com')


def b64u_encode(data):
    return base64.urlsafe_b64encode(data).rstrip(b'=').decode('ascii')


def b64u_decode(text):
    text = text.strip()
    return base64.urlsafe_b64decode(text + '=' * (-len(text) % 4))


def _hkdf(salt, info, length, key):
    return HKDF(algorithm=hashes.SHA256(), length=length, salt=salt, info=info).derive(key)


def public_bytes(key):
    return key.public_key().public_bytes(serialization.Encoding.X962, serialization.PublicFormat.UncompressedPoint)


def encrypt(payload, ua_public, auth_secret, as_private=None, salt=None, record_size=RECORD_SIZE):
    """RFC 8291 body (single record). ua_public / auth_secret: raw bytes from the browser subscription."""
    if len(payload) + 17 + 86 > record_size:
        raise ValueError('payload too large for one record')
    as_private = as_private or ec.generate_private_key(ec.SECP256R1())
    salt = salt or os.urandom(16)
    as_public = public_bytes(as_private)
    shared = as_private.exchange(ec.ECDH(), ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), ua_public))
    ikm = _hkdf(auth_secret, b'WebPush: info\x00' + ua_public + as_public, 32, shared)
    cek = _hkdf(salt, b'Content-Encoding: aes128gcm\x00', 16, ikm)
    nonce = _hkdf(salt, b'Content-Encoding: nonce\x00', 12, ikm)
    body = AESGCM(cek).encrypt(nonce, payload + b'\x02', None)     # 0x02: last (and only) record
    return salt + struct.pack('!IB', record_size, len(as_public)) + as_public + body


class Vapid:
    """Application server key pair (P-256). The public key goes to the browser as applicationServerKey."""

    def __init__(self, private_key):
        self.key = private_key
        self.public_b64 = b64u_encode(public_bytes(private_key))

    @classmethod
    def load_or_create(cls, path):
        if os.path.exists(path):
            with open(path, 'rb') as fp:
                return cls(serialization.load_pem_private_key(fp.read(), password=None))
        key = ec.generate_private_key(ec.SECP256R1())
        os.makedirs(os.path.dirname(path), exist_ok=True)
        pem = key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                serialization.NoEncryption())
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, 'wb') as fp:
            fp.write(pem)
        return cls(key)

    def header(self, endpoint, subject, now=None, lifetime=12 * 3600):
        """Authorization header value for one push service origin (RFC 8292, ES256 JWT)."""
        u = urllib.parse.urlsplit(endpoint)
        claims = {'aud': f'{u.scheme}://{u.netloc}', 'exp': int((now or time.time()) + lifetime), 'sub': subject}
        head = b64u_encode(json.dumps({'typ': 'JWT', 'alg': 'ES256'}, separators=(',', ':')).encode())
        body = b64u_encode(json.dumps(claims, separators=(',', ':')).encode())
        r, s = decode_dss_signature(self.key.sign(f'{head}.{body}'.encode(), ec.ECDSA(hashes.SHA256())))
        sig = b64u_encode(r.to_bytes(32, 'big') + s.to_bytes(32, 'big'))
        return f'vapid t={head}.{body}.{sig}, k={self.public_b64}'


def validate_subscription(sub):
    """Browser PushSubscription JSON -> normalized dict, or raises ValueError."""
    if not isinstance(sub, dict):
        raise ValueError('subscription must be an object')
    endpoint = sub.get('endpoint')
    keys = sub.get('keys') or {}
    if not isinstance(endpoint, str) or len(endpoint) > 1024:
        raise ValueError('invalid endpoint')
    u = urllib.parse.urlsplit(endpoint)
    host = (u.hostname or '').lower()
    if u.scheme != 'https' or u.port not in (None, 443) or u.username or u.password or not any(
            host == h or (h.startswith('.') and host.endswith(h)) for h in PUSH_HOSTS):
        raise ValueError('endpoint is not a known push service')
    try:
        p256dh, auth = b64u_decode(keys['p256dh']), b64u_decode(keys['auth'])
        ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), p256dh)
    except (KeyError, TypeError, ValueError) as e:
        raise ValueError(f'invalid keys: {e}') from None
    if len(p256dh) != 65 or len(auth) != 16:
        raise ValueError('invalid key length')
    return {'endpoint': endpoint, 'keys': {'p256dh': keys['p256dh'], 'auth': keys['auth']}}


def send(vapid, sub, payload, subject, ttl=3600, urgency='high', topic=None, timeout=10.0):
    """POST one encrypted message. Returns the HTTP status (201 = accepted); 404/410 = subscription gone."""
    data = json.dumps(payload, ensure_ascii=False).encode('utf-8')
    body = encrypt(data, b64u_decode(sub['keys']['p256dh']), b64u_decode(sub['keys']['auth']))
    headers = {'Authorization': vapid.header(sub['endpoint'], subject), 'Content-Encoding': 'aes128gcm',
               'Content-Type': 'application/octet-stream', 'TTL': str(int(ttl)), 'Urgency': urgency}
    if topic:
        headers['Topic'] = topic        # an undelivered message with the same topic is replaced, not stacked
    req = urllib.request.Request(sub['endpoint'], data=body, headers=headers, method='POST')
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.status
    except urllib.error.HTTPError as e:
        return e.code
