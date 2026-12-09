"""Check source syntax and both English guides without accessing hardware.

Run after source/documentation edits, not before every experiment.
The report is written to support/static_report.json; no GPIO waveform is checked.
"""

import ast
import hashlib
import json
import re
from pathlib import Path
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[1]


def main():
    sources = sorted(path for path in ROOT.rglob("*") if path.is_file()
                     and "__pycache__" not in path.parts
                     and not any(part.startswith(".") for part in path.relative_to(ROOT).parts)
                     and path.suffix in (".py", ".c", ".ino", ".yaml", ".txt"))
    problems, hashes = [], {}
    for path in sources:
        relative = path.relative_to(ROOT).as_posix()
        hashes[relative] = hashlib.sha256(path.read_bytes()).hexdigest()
        if path.suffix == ".py":
            tree = ast.parse(path.read_text(encoding="utf-8"), filename=relative)
            if not ast.get_docstring(tree):
                problems.append(relative + ": 모듈 설명 누락")
    # The README explains the system; the implementation guide orders the actions.
    for relative in ("README.md", "Implementation guide.md", "docs/images/hardware_overview.png"):
        if not (ROOT / relative).is_file():
            problems.append(relative + ": 시작 안내 또는 그림 누락")
    guides = (ROOT / "README.md", ROOT / "Implementation guide.md",
              ROOT / "arduino_calibration" / "README.md")
    for readme in guides:
        if not readme.is_file():
            continue
        guide = readme.read_text(encoding="utf-8")
        anchors = set(re.findall(r'<a id="([^"]+)"', guide))
        if len(re.findall(r"^\s*```", guide, re.MULTILINE)) % 2:
            problems.append(str(readme.relative_to(ROOT)) + ": 닫히지 않은 코드 블록")
        for link in re.findall(r"\]\(([^)]+)\)", guide):
            if "://" in link:
                continue
            if link.startswith("#"):
                if link[1:] not in anchors:
                    problems.append(link + ": 이동할 단계 이름이 없음")
                continue
            target, separator, fragment = link.partition("#")
            destination = readme.parent / unquote(target)
            if target and not destination.exists():
                problems.append(link + ": README의 연결 대상이 없음")
            elif separator and fragment and destination.suffix == ".md":
                destination_anchors = set(re.findall(r'<a id="([^"]+)"',
                    destination.read_text(encoding="utf-8")))
                if unquote(fragment) not in destination_anchors:
                    problems.append(link + ": linked guide anchor does not exist")
    report = {"python_ast_files": sum(path.suffix == ".py" for path in sources),
        "source_files": len(sources), "problems": problems, "sha256": hashes,
        "checks": ["Python AST parse", "module docstrings", "both guides and hardware diagram",
                   "guide links including URL-encoded spaces and cross-file anchors", "guide code fences"],
        "not_checked_by_this_tool": ["Jetson GPIO waveform", "PX4 physical PWM", "C compilation", "Arduino compilation"]}
    output = ROOT / "support" / "static_report.json"
    output.parent.mkdir(exist_ok=True)
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({key: value for key, value in report.items() if key != "sha256"}, ensure_ascii=False))
    return bool(problems)


if __name__ == "__main__":
    raise SystemExit(main())
