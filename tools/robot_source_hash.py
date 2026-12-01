#!/usr/bin/env python3
"""计算部署源码内容摘要，忽略运行数据与构建缓存。"""
import hashlib
from pathlib import Path
import os
import sys

SKIP = {'.git', '.venv', '__pycache__', '.pytest_cache', 'rbnx-build', 'rbnx-boot',
        'target', 'node_modules', 'build', 'dist', 'run', 'logs', 'data', 'backups',
        '.robonix', 'recordings', 'packages', 'framework', 'bin', 'models', 'docs',
        'primitive-orbbec-camera'}
SECRETS = {'secrets.json', 'gnss.base.yaml', 'ground.local.json', 'preview-soul.md'}


def source_hash(root):
    digest = hashlib.sha256()
    roots = ['robonix', 'robot-deep_robotics-lynx_s10', 'primitive-g70-gnss-rbnx',
             'primitive-wit-imu-rbnx', 'service-localization-outdoor-rbnx',
             'service-map-outdoor-rbnx', 'service-navigation-outdoor-rbnx']
    for name in roots:
        for directory, dirs, files in os.walk(root / name):
            dirs[:] = sorted(d for d in dirs if d not in SKIP)
            for filename in sorted(files):
                if filename in SECRETS or filename.endswith(('.md', '.pyc', '.log', '.jsonl')) or '.bak-' in filename:
                    continue
                path = Path(directory) / filename
                digest.update(str(path.relative_to(root)).encode() + b'\0')
                if path.is_symlink():
                    digest.update(os.readlink(path).encode())
                else:
                    digest.update(path.read_bytes())
                digest.update(b'\0')
    return digest.hexdigest()


if __name__ == '__main__':
    print(source_hash(Path(sys.argv[1]).resolve()))
