#!/usr/bin/env python3
"""MCP (stdio) server for the remote-terminal device platform.

Wraps the HTTP API of https://dev.xzrobot.com/terminal so an agent can
list devices, run commands, move files and query collected logs.

Standard library only (Python 3.8+). Configure in OpenCode:

    {
      "mcp": {
        "servers": {
          "remote-terminal": {
            "type": "local",
            "command": ["python", "E:\\\\rosiwit_ws\\\\tools\\\\remote_terminal_mcp\\\\remote_terminal_mcp.py"],
            "environment": { "RT_DEVICE": "14003AO7" },
            "protocol": "legacy"
          }
        }
      }
    }

Environment:
    RT_BASE      API base (default https://dev.xzrobot.com/terminal)
    RT_PRODUCT   default product (default XZ-SC50)
    RT_DEVICE    default device  (default 14003AO7)
    RT_USER      unified-login username (auth.xzrobot.com); optional
    RT_PASSWORD  unified-login password; optional

The platform needs unified login (auth.xzrobot.com). When RT_USER/RT_PASSWORD
are set, the server logs in on first use, keeps the session cookie, and
re-logs in on 401/HTML-login redirects.

/api/exec runs commands as root on the device (the agent service runs as
root); treat every call as privileged.
"""
import http.cookiejar
import io
import json
import os
import re
import shutil
import sys
import threading
import urllib.error
import urllib.parse
import urllib.request

BASE = os.environ.get('RT_BASE', 'https://dev.xzrobot.com/terminal').rstrip('/')
DEFAULT_PRODUCT = os.environ.get('RT_PRODUCT', 'XZ-SC50')
DEFAULT_DEVICE = os.environ.get('RT_DEVICE', '14003AO7')
RT_USER = os.environ.get('RT_USER', '')
RT_PASSWORD = os.environ.get('RT_PASSWORD', '')
SERVER_NAME = 'remote-terminal'
SERVER_VERSION = '1.0.0'

_COOKIES = http.cookiejar.CookieJar()
_OPENER = urllib.request.build_opener(urllib.request.HTTPCookieProcessor(_COOKIES))
_LOGIN_LOCK = threading.Lock()
_LOGGED_IN = [False]

INSTRUCTIONS = (
    'Tools for the XZ robot remote-terminal platform (dev.xzrobot.com/terminal). '
    'The platform connects to devices over MQTT; `exec` runs as root on the '
    'device. Use `devices` first to confirm the device is online, then `exec` '
    'for read-only checks before changing anything. File paths on the device '
    'must be absolute. Large transfers are capped at 256 MiB by the platform.'
)


class ApiError(Exception):
    pass


def _sso_login(force=False):
    """用 RT_USER/RT_PASSWORD 走统一登录 (auth.xzrobot.com)。

    先 GET 一个 API 路径拿到 302 到登录页, 解析 tx/csrf, POST /login/password。
    成功后 cookie jar 里会有 sso_sid / rt_session。
    """
    with _LOGIN_LOCK:
        if _LOGGED_IN[0] and not force:
            return
        if not RT_USER or not RT_PASSWORD:
            raise ApiError('platform requires login; set RT_USER / RT_PASSWORD')
        req = urllib.request.Request(
            BASE + '/api/devices',
            headers={'User-Agent': 'Mozilla/5.0', 'Accept': 'text/html'})
        with _OPENER.open(req, timeout=30) as resp:
            html = resp.read().decode('utf-8', 'replace')
            login_url = resp.geturl()
        m_tx = re.search(r'name="tx"\s+value="([^"]+)"', html)
        m_csrf = re.search(r'name="csrf"\s+value="([^"]+)"', html)
        if not (m_tx and m_csrf):
            _LOGGED_IN[0] = True          # 没跳登录页 = 已有有效会话
            return
        post_url = login_url.split('?')[0].replace('/login', '/login/password')
        data = urllib.parse.urlencode({
            'tx': m_tx.group(1), 'csrf': m_csrf.group(1),
            'username': RT_USER, 'password': RT_PASSWORD,
        }).encode('utf-8')
        req = urllib.request.Request(
            post_url, data=data, method='POST',
            headers={'Content-Type': 'application/x-www-form-urlencoded',
                     'User-Agent': 'Mozilla/5.0'})
        with _OPENER.open(req, timeout=30) as resp:
            final = resp.geturl()
            resp.read()
        if '/login' in final:
            raise ApiError('unified login failed (check RT_USER / RT_PASSWORD)')
        _LOGGED_IN[0] = True


def _request(method, path, data=None, headers=None, timeout=60, raw=False):
    url = BASE + path
    if RT_USER and RT_PASSWORD and not _LOGGED_IN[0]:
        try:
            _sso_login()
        except ApiError:
            pass                          # 让下面的请求报出真正的错误
    for attempt in (0, 1):
        req = urllib.request.Request(url, data=data, method=method, headers=headers or {})
        try:
            resp = _OPENER.open(req, timeout=timeout)
            ctype = (resp.headers.get('Content-Type') or '').lower()
            if 'text/html' in ctype and attempt == 0 and RT_USER:
                resp.read()
                resp.close()
                _sso_login(force=True)
                continue
            with resp:
                if raw:
                    return io.BytesIO(resp.read())
                return resp.read()
        except urllib.error.HTTPError as e:
            body = e.read().decode('utf-8', 'replace')
            if e.code in (401, 403) and attempt == 0 and RT_USER:
                _sso_login(force=True)
                continue
            raise ApiError('%s %s -> HTTP %s: %s' % (method, path, e.code, body[:500]))
        except urllib.error.URLError as e:
            raise ApiError('%s %s -> %s' % (method, path, e.reason))
    raise ApiError('%s %s -> login retry failed' % (method, path))


def _json(method, path, payload=None, timeout=60):
    data = None
    headers = {}
    if payload is not None:
        data = json.dumps(payload).encode('utf-8')
        headers['Content-Type'] = 'application/json'
    return json.loads(_request(method, path, data=data, headers=headers, timeout=timeout))


def list_devices():
    out = _json('GET', '/api/devices')
    rows = []
    for d in out.get('devices', []):
        rows.append({
            'product': d.get('product'),
            'device': d.get('device'),
            'desc': d.get('desc'),
            'online': bool(d.get('online')),
            'uptime_s': d.get('uptime'),
            'load1': d.get('load1'),
            'cpu_percent': d.get('cpuPercent'),
            'mem_used_mb': round(d.get('memUsed', 0) / 1048576.0, 1),
            'mem_total_mb': round(d.get('memTotal', 0) / 1048576.0, 1),
            'disk_used_gb': round(d.get('diskUsed', 0) / 1073741824.0, 1),
            'disk_total_gb': round(d.get('diskTotal', 0) / 1073741824.0, 1),
            'last_seen_ms': d.get('lastSeen'),
            'adapter': d.get('adapterId'),
        })
    return {'online': out.get('online'), 'devices': rows}


def run_command(command, device=None, product=None, timeout=60):
    device = device or DEFAULT_DEVICE
    product = product or DEFAULT_PRODUCT
    timeout = max(1, min(300, int(timeout)))
    out = _json('POST', '/api/exec', {
        'devices': [{'product': product, 'device': device}],
        'command': command,
        'timeout': timeout,
    }, timeout=timeout + 30)
    results = out.get('results') or []
    if not results:
        raise ApiError('empty result: %s' % out)
    r = results[0]
    return {
        'device': r.get('device'),
        'code': r.get('code'),
        'stdout': r.get('stdout', ''),
        'stderr': r.get('stderr', ''),
        'error': r.get('error', ''),
        'truncated': r.get('truncated', False),
        'duration_ms': r.get('durationMs'),
    }


def list_files(path, device=None, product=None):
    device = device or DEFAULT_DEVICE
    product = product or DEFAULT_PRODUCT
    if not path.startswith('/'):
        raise ApiError('path must be absolute')
    q = urllib.parse.urlencode({'product': product, 'device': device, 'path': path})
    out = _json('GET', '/api/files/list?' + q)
    return {'path': out.get('path'), 'entries': out.get('entries', [])}


def upload(local_path, remote_path, mode='0644', device=None, product=None, timeout=600):
    device = device or DEFAULT_DEVICE
    product = product or DEFAULT_PRODUCT
    if not os.path.isfile(local_path):
        raise ApiError('local file not found: %s' % local_path)
    if not remote_path.startswith('/'):
        raise ApiError('remote path must be absolute')
    data = open(local_path, 'rb').read()
    q = urllib.parse.urlencode({'product': product, 'device': device,
                                'path': remote_path, 'mode': mode})
    # upload body is the raw file, not JSON
    if RT_USER and RT_PASSWORD and not _LOGGED_IN[0]:
        _sso_login()
    req = urllib.request.Request(BASE + '/api/files/upload?' + q, data=data, method='POST',
                                 headers={'Content-Type': 'application/octet-stream'})
    try:
        with _OPENER.open(req, timeout=timeout) as resp:
            out = json.loads(resp.read())
    except urllib.error.HTTPError as e:
        raise ApiError('upload -> HTTP %s: %s' % (e.code, e.read().decode('utf-8', 'replace')[:500]))
    return out


def download(remote_path, local_path, device=None, product=None, timeout=600):
    device = device or DEFAULT_DEVICE
    product = product or DEFAULT_PRODUCT
    if not remote_path.startswith('/'):
        raise ApiError('remote path must be absolute')
    q = urllib.parse.urlencode({'product': product, 'device': device, 'path': remote_path})
    resp = _request('GET', '/api/files/download?' + q, timeout=timeout, raw=True)
    parent = os.path.dirname(os.path.abspath(local_path))
    if parent and not os.path.isdir(parent):
        os.makedirs(parent, exist_ok=True)
    with open(local_path, 'wb') as f:
        shutil.copyfileobj(resp, f)
    return {'path': remote_path, 'local': local_path, 'size': os.path.getsize(local_path)}


def query_logs(q=None, source=None, device=None, product=None, level=None, limit=200):
    device = device or DEFAULT_DEVICE
    product = product or DEFAULT_PRODUCT
    params = {'product': product, 'device': device, 'limit': max(1, min(1000, int(limit)))}
    if q:
        params['q'] = q
    if source:
        params['source'] = source
    if level:
        params['level'] = level
    out = _json('GET', '/api/logs?' + urllib.parse.urlencode(params))
    return out


TOOLS = [
    {
        'name': 'devices',
        'description': 'List devices known to the remote-terminal platform, with online state, '
                       'load, CPU, memory and disk. Start here to confirm a device is online.',
        'inputSchema': {'type': 'object', 'properties': {}, 'additionalProperties': False},
    },
    {
        'name': 'exec',
        'description': 'Run a shell command on a device (agent runs as root). Returns exit code, '
                       'stdout, stderr. Timeout 1-300 s. Use absolute paths.',
        'inputSchema': {
            'type': 'object',
            'properties': {
                'command': {'type': 'string', 'description': 'Shell command (/bin/sh -c)'},
                'device': {'type': 'string', 'description': 'Device id, default RT_DEVICE'},
                'product': {'type': 'string', 'description': 'Product id, default RT_PRODUCT'},
                'timeout': {'type': 'integer', 'minimum': 1, 'maximum': 300, 'default': 60},
            },
            'required': ['command'],
            'additionalProperties': False,
        },
    },
    {
        'name': 'list_files',
        'description': 'List a directory on the device. Path must be absolute.',
        'inputSchema': {
            'type': 'object',
            'properties': {
                'path': {'type': 'string'},
                'device': {'type': 'string'},
                'product': {'type': 'string'},
            },
            'required': ['path'],
            'additionalProperties': False,
        },
    },
    {
        'name': 'upload',
        'description': 'Upload a local file to the device (max 256 MiB). Mode is octal, e.g. 0644 or 0755.',
        'inputSchema': {
            'type': 'object',
            'properties': {
                'local_path': {'type': 'string', 'description': 'Path on the machine running this MCP server'},
                'remote_path': {'type': 'string', 'description': 'Absolute path on the device'},
                'mode': {'type': 'string', 'default': '0644'},
                'device': {'type': 'string'},
                'product': {'type': 'string'},
            },
            'required': ['local_path', 'remote_path'],
            'additionalProperties': False,
        },
    },
    {
        'name': 'download',
        'description': 'Download a device file to the machine running this MCP server (max 256 MiB).',
        'inputSchema': {
            'type': 'object',
            'properties': {
                'remote_path': {'type': 'string', 'description': 'Absolute path on the device'},
                'local_path': {'type': 'string', 'description': 'Path on this machine'},
                'device': {'type': 'string'},
                'product': {'type': 'string'},
            },
            'required': ['remote_path', 'local_path'],
            'additionalProperties': False,
        },
    },
    {
        'name': 'logs',
        'description': 'Query logs collected by the platform (syslog/agent). Filter by keyword, '
                       'source and level; returns newest first.',
        'inputSchema': {
            'type': 'object',
            'properties': {
                'q': {'type': 'string', 'description': 'Substring match'},
                'source': {'type': 'string'},
                'level': {'type': 'string', 'enum': ['info', 'warn', 'error', 'debug']},
                'limit': {'type': 'integer', 'minimum': 1, 'maximum': 1000, 'default': 200},
                'device': {'type': 'string'},
                'product': {'type': 'string'},
            },
            'additionalProperties': False,
        },
    },
]


def dispatch(name, args):
    if name == 'devices':
        return list_devices()
    if name == 'exec':
        return run_command(args['command'], args.get('device'), args.get('product'),
                           args.get('timeout', 60))
    if name == 'list_files':
        return list_files(args['path'], args.get('device'), args.get('product'))
    if name == 'upload':
        return upload(args['local_path'], args['remote_path'], args.get('mode', '0644'),
                      args.get('device'), args.get('product'))
    if name == 'download':
        return download(args['remote_path'], args['local_path'],
                        args.get('device'), args.get('product'))
    if name == 'logs':
        return query_logs(args.get('q'), args.get('source'), args.get('device'),
                          args.get('product'), args.get('level'), args.get('limit', 200))
    raise ApiError('unknown tool: %s' % name)


def reply(msg_id, result=None, error=None):
    msg = {'jsonrpc': '2.0', 'id': msg_id}
    if error is not None:
        msg['error'] = error
    else:
        msg['result'] = result
    line = json.dumps(msg, ensure_ascii=False) + '\n'
    # MCP stdio is UTF-8 regardless of the host locale (Windows defaults to GBK).
    sys.stdout.buffer.write(line.encode('utf-8'))
    sys.stdout.buffer.flush()


def handle(req):
    method = req.get('method')
    msg_id = req.get('id')
    params = req.get('params') or {}
    is_notification = 'id' not in req

    if method == 'initialize':
        version = params.get('protocolVersion') or '2025-06-18'
        reply(msg_id, {
            'protocolVersion': version,
            'capabilities': {'tools': {'listChanged': False}},
            'serverInfo': {'name': SERVER_NAME, 'version': SERVER_VERSION},
            'instructions': INSTRUCTIONS,
        })
    elif method == 'notifications/initialized':
        return
    elif method == 'ping':
        reply(msg_id, {})
    elif method == 'tools/list':
        reply(msg_id, {'tools': TOOLS})
    elif method == 'tools/call':
        name = params.get('name')
        args = params.get('arguments') or {}
        try:
            out = dispatch(name, args)
            text = json.dumps(out, ensure_ascii=False, indent=1)
            reply(msg_id, {'content': [{'type': 'text', 'text': text}], 'isError': False})
        except ApiError as e:
            reply(msg_id, {'content': [{'type': 'text', 'text': str(e)}], 'isError': True})
        except Exception as e:  # noqa: BLE001 - surface any failure to the agent
            reply(msg_id, {'content': [{'type': 'text', 'text': '%s: %s' % (type(e).__name__, e)}],
                           'isError': True})
    else:
        if not is_notification:
            reply(msg_id, error={'code': -32601, 'message': 'method not found: %s' % method})


def main():
    for raw in sys.stdin.buffer:
        line = raw.decode('utf-8', 'replace').strip()
        if not line:
            continue
        try:
            req = json.loads(line)
        except json.JSONDecodeError as e:
            sys.stderr.write('invalid json: %s\n' % e)
            continue
        if isinstance(req, list):
            for item in req:
                handle(item)
        else:
            handle(req)


if __name__ == '__main__':
    main()
