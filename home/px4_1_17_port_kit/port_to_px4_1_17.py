#!/usr/bin/env python3
"""Stage a conservative, auditable port of user-modified PX4 sources to v1.17.0.

Requires a LOCAL official PX4 git checkout with v1.15.0 and v1.17.0 tags.
This does not build or flash a firmware. It refuses ambiguous merges.
"""
from __future__ import annotations
import argparse
import difflib
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

KIT = Path(__file__).resolve().parent
OVERLAY = KIT / 'source_overlay'
FILES = sorted(p.relative_to(OVERLAY).as_posix() for p in OVERLAY.rglob('*') if p.is_file())
NEW_FILE = 'msg/VtolMcAssistStatus.msg'
HEADER = 'src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.hpp'


def run(cmd, cwd=None, ok=False):
    p = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if p.returncode and not ok:
        raise RuntimeError(f"Command failed ({p.returncode}): {' '.join(map(str, cmd))}\n{p.stderr.decode(errors='replace')}")
    return p


def read_at(repo, rev, path):
    p = run(['git', 'show', f'{rev}:{path}'], repo, ok=True)
    return p.stdout if p.returncode == 0 else None


def commonality(a, b):
    return difflib.SequenceMatcher(None, a.decode('utf-8','replace').splitlines(), b.decode('utf-8','replace').splitlines(), autojunk=False).ratio()


def merge_blob(base, ours, changed):
    import tempfile
    with tempfile.TemporaryDirectory(prefix='px4port-') as td:
        a,b,c=[Path(td)/x for x in ('ours','base','changed')]
        a.write_bytes(ours); b.write_bytes(base); c.write_bytes(changed)
        p=run(['git','merge-file','-p',str(a),str(b),str(c)],ok=True)
        return p.returncode, p.stdout, p.stderr.decode(errors='replace')


def patch_header(content):
    s=content.decode('utf-8')
    if '_land_descent_paused' in s:
        return content, False
    if 'class FlightTaskAuto' not in s:
        raise RuntimeError('FlightTaskAuto class not found in header')
    pos=s.rfind('};')
    if pos<0: raise RuntimeError('class close not found')
    s=s[:pos]+'\n\t// Pause automatic descent until horizontal error and velocity recover.\n\tbool _land_descent_paused{false};\n'+s[pos:]
    return s.encode(),True


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--repo',required=True,help='PX4-Autopilot git repo checkout')
    ap.add_argument('--out',default=str(KIT/'staged_1_17'),help='Output directory for merge results and report')
    ap.add_argument('--install',action='store_true',help='Copy fully clean merged files into a CLEAN v1.17 checkout (never flashes)')
    args=ap.parse_args()
    repo=Path(args.repo).resolve(); out=Path(args.out).resolve()
    if not (repo/'.git').exists(): sys.exit('ERROR: --repo must be a PX4 git checkout')
    rev=run(['git','rev-parse','HEAD'],repo).stdout.decode().strip()
    tag=run(['git','rev-parse','v1.17.0^{commit}'],repo,ok=True)
    if tag.returncode: sys.exit('ERROR: v1.17.0 tag unavailable; git fetch --tags')
    if rev != tag.stdout.decode().strip(): sys.exit('ERROR: checkout must be EXACT v1.17.0 (not release/1.17, not main)')
    dirty=run(['git','status','--porcelain'],repo).stdout.strip()
    if dirty: sys.exit('ERROR: checkout has changes. Back up and use a CLEAN v1.17.0 checkout.')
    if run(['git','rev-parse','v1.15.0^{commit}'],repo,ok=True).returncode:
        sys.exit('ERROR: v1.15.0 baseline tag not available. Run git fetch --tags.')
    out.mkdir(parents=True,exist_ok=True)
    staged=out/'files'
    staged.mkdir(exist_ok=True)
    report={'base_head':rev, 'install_requested':args.install, 'files':[], 'warnings':[], 'errors':[]}
    for rel in FILES:
        mod=(OVERLAY/rel).read_bytes()
        upstream=read_at(repo,'HEAD',rel)
        row={'path':rel,'sha256_input':hashlib.sha256(mod).hexdigest()}
        if rel == NEW_FILE:
            if upstream is not None and upstream!=mod:
                report['errors'].append(f'{rel}: already exists, content differs')
                row['status']='FAILED_ALREADY_EXISTS'
                report['files'].append(row)
                continue
            merged=mod
            row['status']='NEW_FILE' if upstream is None else 'ALREADY_IDENTICAL'
        else:
            if upstream is None:
                row['status']='FAILED_MISSING_IN_1_17'
                report['errors'].append(rel+': absent in v1.17.0')
                report['files'].append(row)
                continue
            candidates=[]
            for baseline in ('v1.15.0','v1.17.0'):
                old=read_at(repo,baseline,rel)
                if old is not None:
                    candidates.append((commonality(mod,old),baseline,old))
            if not candidates:
                row['status']='FAILED_NO_BASELINE';report['errors'].append(rel+': no baseline');report['files'].append(row);continue
            similarity,origin,base=max(candidates,key=lambda x:x[0]);row['estimated_base']=origin;row['base_similarity']=round(similarity,3)
            if similarity < 0.47:
                row['status']='FAILED_UNCERTAIN_ORIGIN';report['errors'].append(rel+f': low similarity ({similarity:.3f})');report['files'].append(row);continue
            if origin=='v1.17.0' and upstream == base:
                merged=mod
                row['status']='OVERLAY_ON_V1_17'
            else:
                code, merged, stderr=merge_blob(base,upstream,mod)
                if code != 0 or b'<<<<<<<' in merged or b'>>>>>>>' in merged:
                    row['status']='CONFLICT_REVIEW_REQUIRED'
                    report['errors'].append(rel+': three-way merge conflicts; see staged file')
                else:
                    row['status']='THREE_WAY_MERGE'
            row['changed_vs_1_17']=merged!=upstream
            if origin=='v1.15.0':
                report['warnings'].append(rel+': change appears based on 1.15; review API and behavior before build')
        dest=staged/rel;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(merged)
        report['files'].append(row)
    upstream_h=read_at(repo,'HEAD',HEADER)
    if upstream_h is None:
        report['errors'].append('missing '+HEADER)
    else:
        try:
            new_h,modified=patch_header(upstream_h)
            dest=staged/HEADER;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(new_h)
            report['files'].append({'path':HEADER,'status':'HEADER_FIELD_ADDED' if modified else 'HEADER_FIELD_ALREADY_PRESENT'})
        except Exception as e:
            report['errors'].append('header update: '+str(e))
    # Verify the custom message was registered in CMake (the merged file might have lost it).
    cfile=staged/'msg/CMakeLists.txt'
    if cfile.exists() and b'VtolMcAssistStatus.msg' not in cfile.read_bytes():
        report['errors'].append('New message not registered in msg/CMakeLists.txt')
    # Ensure the VT_PSI params are present in the merged 1.17 source.
    pfile=staged/'src/modules/vtol_att_control/vtol_att_control_params.c'
    if pfile.exists():
        for p in ('VT_PSI_MC_ONLY','VT_PSI_P_SLEW','VT_PSI_P_JMAX','VT_PSI_ARSP_MAX','VT_PSI_ST_TM','VT_PSI_VERR','VT_PSI_PITCH','VT_PSI_VZ_MAX'):
            if p.encode() not in pfile.read_bytes(): report['errors'].append('Missing custom param '+p)
    report['warnings'] += [
        'NOT COMPILE TESTED. Requires target toolchain, PX4 dependencies and board-specific build.',
        'Do not assume this passes 1.17 SITL or flight tests: runtime control semantics have not been validated.',
        'QGC flashing requires a successful build and independently confirmed flight-controller board target.',
        'ROS 2 px4_msgs and dds_topics.yaml need separate review if the custom status topic is transported to Jetson.'
    ]
    report_file=out/'port_report.json'
    report_file.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(f'Report: {report_file}')
    for row in report['files']:
        print('  ',row['status'].ljust(25),row['path'])
    if report['errors']:
        print('BLOCKED: '+str(len(report['errors']))+' conflict(s) / error(s), NO files installed')
        for err in report['errors']:print('  ERROR:',err)
        sys.exit(2)
    if args.install:
        for row in report['files']:
            rel=row['path']; src=staged/rel; dst=repo/rel;dst.parent.mkdir(parents=True,exist_ok=True)
            dst.write_bytes(src.read_bytes())
        print('Merged source files installed into local git checkout. NOT BUILT / NOT FLASHED.')
    else:
        print('STAGED ONLY. Review diff, rerun with --install to write checkout.')

if __name__=='__main__': main()
