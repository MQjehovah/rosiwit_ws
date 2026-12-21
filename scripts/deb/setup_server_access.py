#!/usr/bin/env python3
"""setup_server_access.py -- one-time: give this workstation password-less ssh access to the build server.

usage: python3 setup_server_access.py            (password prompted, or env ROSIWIT_BUILD_PW)
It generates a dedicated ed25519 key, appends its public key to the server's ~/.ssh/authorized_keys over a
single password login, writes a `Host rosiwit-build` block into ~/.ssh/config and tests the alias.
The password is used in memory only; nothing but the key is stored. Delete the line in the server's
authorized_keys (comment "opencode-rosiwit-build") to revoke.
Requires: openssh-client and python3 paramiko (sudo apt-get install python3-paramiko).
"""
import getpass
import os
import subprocess
import sys

import paramiko

HOST = os.environ.get('ROSIWIT_BUILD_HOST', '192.168.31.34')
USER = os.environ.get('ROSIWIT_BUILD_USER', 'xzrobot')
ALIAS = 'rosiwit-build'
KEY = os.path.expanduser('~/.ssh/rosiwit_build_ed25519')
CONFIG = os.path.expanduser('~/.ssh/config')

pw = os.environ.get('ROSIWIT_BUILD_PW') or getpass.getpass('password for %s@%s: ' % (USER, HOST))
if not os.path.exists(KEY):
    os.makedirs(os.path.dirname(KEY), mode=0o700, exist_ok=True)
    subprocess.check_call(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-C', 'opencode-rosiwit-build', '-f', KEY])
pub = open(KEY + '.pub').read().strip()

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect(HOST, username=USER, password=pw, timeout=20, look_for_keys=False, allow_agent=False)
cmd = ("mkdir -p ~/.ssh && chmod 700 ~/.ssh && touch ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys; "
       "grep -qF '%s' ~/.ssh/authorized_keys && echo key_present || { echo '%s' >> ~/.ssh/authorized_keys; echo key_added; }" % (pub, pub))
_, out, err = c.exec_command(cmd)
print(out.read().decode().strip(), err.read().decode().strip())
c.close()

block = ('Host %s\n  HostName %s\n  User %s\n  IdentityFile %s\n  IdentitiesOnly yes\n'
         '  StrictHostKeyChecking accept-new\n  ServerAliveInterval 30\n' % (ALIAS, HOST, USER, KEY))
have = open(CONFIG).read() if os.path.exists(CONFIG) else ''
if ('Host %s\n' % ALIAS) not in have:
    os.makedirs(os.path.dirname(CONFIG), mode=0o700, exist_ok=True)
    with open(CONFIG, 'a') as f:
        f.write(('' if have.endswith('\n') or not have else '\n') + block)
    os.chmod(CONFIG, 0o600)
    print('added `%s` block to %s' % (ALIAS, CONFIG))
r = subprocess.run(['ssh', '-o', 'BatchMode=yes', ALIAS, 'hostname'], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
print('key login:', 'OK' if r.returncode == 0 else 'FAILED', r.stdout.read().decode().strip() or r.stderr.read().decode().strip()[:200])
sys.exit(r.returncode)
