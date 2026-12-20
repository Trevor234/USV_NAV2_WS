"""Collect caster settings on the Jetson terminal and atomically save private ROS parameters."""

import getpass
import os
from pathlib import Path
import sys
import tempfile

import yaml


def required(prompt):
    while not (value := input(prompt).strip()):
        print('请按服务商资料填写此项。')
    return value


def main():
    if not sys.stdin.isatty():
        sys.exit('请在本机终端输入 NTRIP 配置。')
    host = required('Caster 主机名或 IP（不含协议）> ')
    port = int(required('Caster 端口 > '))
    if not 1 <= port <= 65535 or '/' in host or any(c.isspace() for c in host):
        sys.exit('主机名或端口格式错误。')
    mount = required('挂载点 Mountpoint > ').lstrip('/')
    tls = input('服务商是否要求 TLS？[y/N] > ').strip().lower()
    if tls not in ('', 'n', 'no', 'y', 'yes') or not mount:
        sys.exit('TLS 或挂载点输入无效。')
    username = required('NTRIP 用户名 > ')
    password = getpass.getpass('NTRIP 密码（输入隐藏）> ')
    if not password:
        sys.exit('密码为空。')
    params = {
        'host': host, 'port': port, 'mountpoint': mount, 'ssl': tls in ('y', 'yes'),
        'authenticate': True, 'username': username, 'password': password,
        'rtcm_message_package': 'rtcm_msgs', 'nmea_max_length': 256,
    }
    dest = Path(sys.argv[1])
    dest.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    with tempfile.NamedTemporaryFile(mode='w', dir=dest.parent, delete=False) as f:
        try:
            yaml.safe_dump({'/rtk982/ntrip_client': {'ros__parameters': params}}, f)
            f.flush()
            os.replace(f.name, dest)
        finally:
            Path(f.name).unlink(missing_ok=True)
    print(f'已保存到 {dest}，权限 0600。')


if __name__ == '__main__':
    main()
