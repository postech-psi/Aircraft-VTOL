"""Apply the hardware overlay after backing up the installed source package."""
import argparse
import ast
import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET

ENTRIES = {
    'hardware_mission_router': 'drone_control.hardware_mission_router:main',
    'sitl_straight': 'drone_control.sitl_straight:main',
    'sitl_uturn': 'drone_control.sitl_uturn:main',
    'sitl_triangle': 'drone_control.sitl_triangle:main',
    'field_trial': 'drone_control.field_trial:main',
    'mission_test_tr_legacy': 'drone_control.mission_test_tr_legacy:main',
    'task6_generator': 'drone_control.task6:generator_main',
    'task6_supervisor': 'drone_control.task6:supervisor_main',
    'safety': 'drone_control.safety:main',
    'setpoint_mux': 'drone_control.setpoint_mux:main',
}

def merge_setup(text, files):
    tree = ast.parse(text)
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Name) and n.func.id == 'setup']
    if len(calls) != 1:
        raise ValueError('Expected exactly one setup() call')
    keywords = {n.arg:n.value for n in calls[0].keywords}
    entry = keywords.get('entry_points')
    data = keywords.get('data_files')
    if not isinstance(entry, ast.Dict) or not isinstance(data, ast.List):
        raise ValueError('setup.py entry_points/data_files need explicit dict/list values')
    scripts = next((v for k,v in zip(entry.keys,entry.values)
                    if isinstance(k,ast.Constant) and k.value=='console_scripts'),None)
    if not isinstance(scripts, ast.List):
        raise ValueError('setup.py console_scripts must be an explicit list')
    existing = [ast.literal_eval(n) for n in scripts.elts]
    names = {line.split('=')[0].strip():line.split('=',1)[1].strip() for line in existing}
    for name,value in ENTRIES.items():
        if name in names and names[name]!=value:
            raise ValueError('Conflicting console entry: '+name)
    additions = [repr(k+' = '+v) for k,v in ENTRIES.items() if k not in names]
    groups = []
    for directory in ('launch','config'):
        paths = sorted(str(p) for p in files if p.parts[0]==directory)
        group = ('share/drone_control/'+directory, paths)
        # Explicit entries make this work even if Jetson setup.py has no glob imports.
        present = False
        for item in data.elts:
            try:
                present |= ast.literal_eval(item) == group
            except (ValueError, TypeError):
                pass
        if not present:
            groups.append(repr(group))
    changes=[]
    lines=text.splitlines(keepends=True)
    for node,values in [(scripts,additions),(data,groups)]:
        if not values:
            continue
        pos=sum(len(line) for line in lines[:node.end_lineno-1])+node.end_col_offset-1
        prefix='' if not node.elts else ','
        changes.append((pos,prefix+chr(10)+'            '+(','+chr(10)+'            ').join(values)+chr(10)+'        '))
        # Existing list may have a trailing comma. Add another only when needed.
        previous=text[:pos].rstrip()
        if node.elts and previous.endswith(','):
            changes[-1]=(pos,changes[-1][1][1:])
    for pos,value in sorted(changes,reverse=True):
        text=text[:pos]+value+text[pos:]
    ast.parse(text)
    return text

def replace_file(path, content):
    fd, temporary=tempfile.mkstemp(prefix='.transition-', dir=str(path.parent))
    try:
        with os.fdopen(fd,'wb') as stream:
            stream.write(content)
        os.chmod(temporary,0o644)
        os.replace(temporary,path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--package',type=Path,required=True)
    args=parser.parse_args()
    target=args.package.expanduser().resolve(strict=True)
    if target.name!='drone_control' or not (target/'drone_control').is_dir():
        raise ValueError('Target must be the existing drone_control ROS source package')
    bundle=Path(__file__).resolve().parent
    manifest=json.loads((bundle/'manifest.json').read_text())
    payload={}
    for relative,checksum in manifest.items():
        rel=Path(relative)
        if rel.is_absolute() or '..' in rel.parts:
            raise ValueError('Invalid manifest path')
        content=(bundle/'files'/rel).read_bytes()
        if hashlib.sha256(content).hexdigest()!=checksum:
            raise ValueError('Bundle hash mismatch: '+relative)
        resolved=(target/rel).resolve()
        if target not in resolved.parents:
            raise ValueError('Target path escapes package: '+relative)
        payload[rel]=content
    setup=merge_setup((target/'setup.py').read_text(),payload.keys())
    package_tree=ET.parse(target/'package.xml')
    package_root=package_tree.getroot()
    dependencies={e.text for e in package_root if e.tag in ('depend','exec_depend')}
    for name in ('rclpy','px4_msgs','std_msgs','ament_index_python','launch_ros',
                 'python3-yaml','python3-numpy'):
        if name not in dependencies:
            ET.SubElement(package_root,'exec_depend').text=name
    xml=ET.tostring(package_root,encoding='utf-8',xml_declaration=True)
    backup=bundle/'backups'/datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    backup.parent.mkdir(exist_ok=True)
    print('Backup:',backup,flush=True)
    shutil.copytree(target,backup,ignore=shutil.ignore_patterns(
        '__pycache__','build','install','log','*_backup','.git'))
    for rel,content in payload.items():
        dest=target/rel
        dest.parent.mkdir(parents=True,exist_ok=True)
        replace_file(dest,content)
    replace_file(target/'setup.py',setup.encode())
    replace_file(target/'package.xml',xml)
    print('Applied',len(payload),'files. Existing q entry points were preserved.')
    print('Rebuild drone_control in ros2-vision before using this update.')

if __name__=='__main__':
    main()
