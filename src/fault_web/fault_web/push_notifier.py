"""Which administrator alerts become phone push notifications, and to whom. No ROS, no web, no network I/O.

Input is the alert list of AlertEngine (already deduplicated per incident). On top of that, a push is sent at most
once per incident and group while it is open, so the phone gets one notification per fault episode, not one per
alert (a resolved incident that reopens is notified again):
  fault     'critical' (CRITICAL state) or 'recurred' (same cause again within the reopen window)
  action    'recovery_failed' / 'action' (escalation: an administrator must act)
  resolved  the incident closed (sent only if that incident produced a push, so it replaces that notification)
  link      the robot status feed stopped (cooldown), mission_failed (cooldown)
Every notification of one incident uses the same tag, so the phone replaces it instead of stacking.
Alerts that existed before this server started are never pushed (no burst after a restart).
"""
import json
import os
import re
import threading
import time

GROUPS = {'critical': 'fault', 'recurred': 'fault', 'recovery_failed': 'action', 'action': 'action',
          'resolved': 'resolved', 'link_lost': 'link', 'mission_failed': 'mission'}
COOLDOWN = {'link': 120.0, 'mission': 120.0}
MAX_SUBSCRIPTIONS = 20
MAX_SENT_KEYS = 200


def notification(alert, url='/'):
    """Payload read by the service worker (static/sw.js). Keep it small: the push body limit is ~4 KB."""
    rid = alert.get('robot_id') or 'AMR'
    kind = alert.get('kind')
    inc = alert.get('incident')
    lines = []
    if kind in ('critical', 'recurred', 'recovery_failed', 'action'):
        lines.append(f'원인: {alert.get("fault_type") or "원인 확인 중"}')
        if kind in ('recovery_failed', 'action'):
            lines.append(f'조치: {alert.get("text")}')
        lines.append(f'위치: {alert.get("position") or "확인 불가"}')
        lines.append('대응: ' + ('안전 정지' if alert.get('safe_stop') else alert.get('text', '').split(' / ')[-1]))
    else:
        lines.append(alert.get('text') or '')
        if alert.get('position') and kind != 'link_lost':
            lines.append(f'위치: {alert["position"]}')
    lines.append(f'{alert.get("time")} · 시스템 {alert.get("system", "UNKNOWN")}')
    title = re.sub(r'^\W+\s*', '', alert.get('title') or '')     # leading emoji; the icon is added below
    icon = '✅' if kind == 'resolved' else '\U0001F6A8'
    tag = f'{rid}-incident-{inc}' if inc else f'{rid}-{GROUPS.get(kind, kind)}'
    return {'title': f'{icon} [{rid}] {title}', 'body': '\n'.join(lines)[:600], 'tag': tag, 'url': url,
            'id': alert.get('id'), 'incident': inc, 'kind': kind, 'robot_id': rid, 'ts': alert.get('ts'),
            'renotify': kind != 'resolved', 'require_interaction': kind != 'resolved'}


def topic_of(tag):
    """Push 'Topic' header (<= 32 URL-safe chars): a newer undelivered message for the same incident replaces it."""
    return re.sub(r'[^A-Za-z0-9_-]', '', tag)[-32:] or 'amr'


class PushNotifier:
    def __init__(self, path=None, url='/'):
        self.path = path
        self.url = url
        self.lock = threading.Lock()
        self.subs = {}            # endpoint -> {'endpoint', 'keys', 'added', 'label', 'last_ok', 'last_error'}
        self.sent = []            # dedupe keys already pushed (bounded)
        self.last_group_time = {}
        self.last_alert = None    # newest alert id already looked at
        self.history = []         # (time, key, title, delivered, failed) for diagnostics
        if path and os.path.exists(path):
            try:
                with open(path, encoding='utf-8') as fp:
                    data = json.load(fp)
                self.subs = {s['endpoint']: s for s in data.get('subscriptions', [])}
                self.sent = data.get('sent', [])
            except (OSError, ValueError, KeyError, TypeError):
                self.subs, self.sent = {}, []

    # --- subscriptions ---
    def save(self):
        if not self.path:
            return
        with self.lock:
            data = {'subscriptions': list(self.subs.values()), 'sent': self.sent[-MAX_SENT_KEYS:]}
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + '.tmp'
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, 'w', encoding='utf-8') as fp:
            json.dump(data, fp, ensure_ascii=False)
        os.replace(tmp, self.path)

    def add(self, sub, label='', now=None):
        """sub: validated subscription. Returns False when the list is full (oldest is not evicted silently)."""
        with self.lock:
            if sub['endpoint'] not in self.subs and len(self.subs) >= MAX_SUBSCRIPTIONS:
                return False
            old = self.subs.get(sub['endpoint'], {})
            self.subs[sub['endpoint']] = {**sub, 'added': old.get('added', now or time.time()), 'label': label[:80],
                                          'last_ok': old.get('last_ok'), 'last_error': None}
        self.save()
        return True

    def remove(self, endpoint):
        with self.lock:
            found = self.subs.pop(endpoint, None) is not None
        if found:
            self.save()
        return found

    def has(self, endpoint):
        with self.lock:
            return endpoint in self.subs

    def targets(self, endpoint=None):
        with self.lock:
            return [dict(s) for e, s in self.subs.items() if endpoint is None or e == endpoint]

    def result(self, endpoint, status, now=None):
        """Record a push service answer. 404/410: the browser dropped the subscription -> forget it."""
        now = now or time.time()
        with self.lock:
            s = self.subs.get(endpoint)
            if s is None:
                return
            if status in (404, 410):
                del self.subs[endpoint]
            elif 200 <= status < 300:
                s.update(last_ok=now, last_error=None)
            else:
                s['last_error'] = f'HTTP {status}'
        if status in (404, 410) or not 200 <= status < 300:
            self.save()

    # --- alerts -> notifications ---
    def start_after(self, alerts):
        """Mark every alert that already exists as seen (call once at server start)."""
        self.last_alert = max((a['id'] for a in alerts), default=0)

    def select(self, alerts, now=None):
        """alerts: AlertEngine.alerts (oldest first). Returns [(key, payload)] for the new ones to push."""
        now = now or time.time()
        if self.last_alert is None:
            self.start_after(alerts)
            return []
        out = []
        fresh = [a for a in alerts if a['id'] > self.last_alert]
        if fresh:
            self.last_alert = fresh[-1]['id']
        for a in fresh:
            group = GROUPS.get(a.get('kind'))
            if group is None:
                continue
            inc = a.get('incident')
            if group in COOLDOWN:
                if now - self.last_group_time.get(group, -1e9) < COOLDOWN[group]:
                    continue
                key = f'{group}:{a["id"]}'
            elif inc is None:
                continue
            elif group == 'resolved':
                open_keys = [k for k in (f'{inc}:fault', f'{inc}:action') if k in self.sent]
                if not open_keys:
                    continue          # nothing on the phone to close
                # the phone now shows "resolved": if the same incident reopens, it must be notified again
                self.sent = [k for k in self.sent if k not in open_keys]
                key = f'{inc}:resolved:{a["id"]}'
            else:
                key = f'{inc}:{group}'
                if key in self.sent:
                    continue
            self.sent.append(key)
            del self.sent[:-MAX_SENT_KEYS]
            self.last_group_time[group] = now
            out.append((key, notification(a, self.url)))
        return out

    def log(self, key, title, delivered, failed, now=None):
        self.history.append({'time': now or time.time(), 'key': key, 'title': title, 'delivered': delivered,
                             'failed': failed})
        del self.history[:-20]

    def view(self):
        with self.lock:
            subs = [{'label': s.get('label'), 'service': s['endpoint'].split('/')[2], 'added': s.get('added'),
                     'last_ok': s.get('last_ok'), 'last_error': s.get('last_error')} for s in self.subs.values()]
        return {'subscriptions': subs, 'history': list(reversed(self.history))}
