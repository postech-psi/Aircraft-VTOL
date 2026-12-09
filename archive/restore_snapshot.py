"""Restore regular files for one archived aircraft workspace into a new directory."""
import argparse
import hashlib
import json
import os
import pathlib
import zipfile
from contextlib import ExitStack

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("index", type=pathlib.Path)
parser.add_argument("destination", type=pathlib.Path)
args = parser.parse_args()
index = json.loads(args.index.read_bytes())
dest = args.destination.resolve()
dest.mkdir(parents=True, exist_ok=False)
with ExitStack() as stack:
    parts = {}
    for name, (size, digest, mode) in index["files"].items():
        target = (dest / name).resolve()
        if not target.is_relative_to(dest):
            raise ValueError("Invalid destination path")
        part, member = index["objects"][digest]
        if pathlib.Path(part).name != part:
            raise ValueError("Invalid archive part")
        if part not in parts:
            parts[part] = stack.enter_context(zipfile.ZipFile(args.index.parent / part))
        data = parts[part].read(member)
        if len(data) != size or hashlib.sha256(data).hexdigest() != digest:
            raise ValueError(f"Data verification failed for {name}")
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("xb") as stream:
            stream.write(data)
        if os.name == "posix":
            target.chmod(mode & 0o777)
print(f"Verified and restored {len(index['files'])} files. See the index for symbolic links and upstream Git revisions.")
