#!/usr/bin/env python3
"""Spawn one static corridor model into the already-running Fortress empty world."""
import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET
from swarm_control.config import read_mission
from swarm_control.validation import validate_environment

MODEL = 'swarm_control_corridor'


def make_sdf(walls):
    root = ET.Element('sdf', version='1.7')
    model = ET.SubElement(root, 'model', name=MODEL)
    ET.SubElement(model, 'static').text = 'true'
    if not walls:
        raise ValueError('No wall rectangles in formation YAML')
    for i, wall in enumerate(walls):
        x0, y0, x1, y1 = map(float, wall)
        if not all(map(math.isfinite, (x0, y0, x1, y1))) or x0 >= x1 or y0 >= y1:
            raise ValueError(f'Invalid wall rectangle {wall}')
        link = ET.SubElement(model, 'link', name=f'wall_{i}')
        ET.SubElement(link, 'pose').text =f'{(x0+x1)/2:.6f} {(y0+y1)/2:.6f} 1.5 0 0 0'
        size =f'{x1-x0:.6f} {y1-y0:.6f} 3.0'
        for tag in ('collision', 'visual'):
            item = ET.SubElement(link, tag, name=tag)
            ET.SubElement(ET.SubElement(ET.SubElement(item, 'geometry'), 'box'), 'size').text = size
            if tag == 'visual':
                material = ET.SubElement(item, 'material')
                ET.SubElement(material, 'ambient').text = '0.55 0.62 0.68 1'
                ET.SubElement(material, 'diffuse').text = '0.55 0.62 0.68 1'
    return ET.tostring(root, encoding='unicode')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--formation', default='config/missions/compact_path.yaml')
    p.add_argument('--world', default='empty')
    p.add_argument('--dry-run', action='store_true')
    args = p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_]+', args.world):
        p.error('Invalid world name')
    sdf = make_sdf(validate_environment(read_mission(args.formation).get('environment', {})))
    if args.dry_run:
        print(sdf)
        return 0
    req =f'sdf: {json.dumps(sdf)} name: "{MODEL}" allow_renaming: false'
    try:
        result = subprocess.run(['ign', 'service', '-s',f'/world/{args.world}/create',
            '--reqtype', 'ignition.msgs.EntityFactory', '--reptype', 'ignition.msgs.Boolean',
            '--timeout', '10000', '--req', req], capture_output=True, text=True, timeout=15)
    except (OSError, subprocess.TimeoutExpired) as exc:
        p.exit(1,f'Corridor spawn failed: {exc}\n')
    print(result.stdout, end='')
    print(result.stderr, end='')
    if result.returncode or not re.search(r'\bdata:\s*true\b', result.stdout):
        p.exit(1, 'Corridor creation not confirmed. Check Gazebo service and whether model already exists.\n')
    print(f'{MODEL} created; verify with ign model --list before flight.')
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
