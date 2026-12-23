"""Offline integrity checks. Run from a checkout or an extracted source ZIP."""
import ast
import configparser
import hashlib
import math
import re
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / "firmware"


def check(condition, message):
    if not condition:
        raise ValueError(message)


def check_links():
    count = 0
    for page in ROOT.rglob("*.md"):
        if ".git" in page.parts or "Debug" in page.parts:
            continue
        for url in re.findall(r"\]\(([^)\s]+)\)", page.read_text(encoding="utf-8")):
            if "://" in url or url.startswith("#"):
                continue
            file = (page.parent / url.split("#")[0]).resolve()
            name = file.relative_to(ROOT)
            check(file.is_file(), f"{page.name}: missing {url}")
            # Windows can resolve links with the wrong case. GitHub cannot.
            base = ROOT
            for part in name.parts:
                check(part in {p.name for p in base.iterdir()}, f"Case mismatch: {name}")
                base /= part
            count += 1
    for drawing in (ROOT / "docs/system.svg", ROOT / "hardware/pinout.svg"):
        ET.parse(drawing)
    print(f"PASS: {count} relative links and two SVG diagrams")


def check_sources():
    manifest = ET.parse(FW / "car26_mspm0g3507.projectspec")
    entries = [item.attrib["path"] for item in manifest.iter("file")]
    check(len(entries) == len(set(entries)), "Duplicate project entry")
    for entry in entries:
        check((FW / entry).is_file(), f"Missing CCS input: {entry}")
    for folder in ("app", "control", "middleware", "drivers", "bsp", "config"):
        for source in (FW / folder).iterdir():
            if source.suffix in (".h", ".c", ".syscfg", ".cmd"):
                check(source.relative_to(FW).as_posix() in entries, f"Absent from CCS: {source}")
    for name in (".project", ".cproject", ".ccsproject", "targetConfigs/MSPM0G3507.ccxml"):
        ET.parse(FW / name)
    for folder in ("hardware", "tools", "vision"):
        for source in (ROOT / folder).rglob("*.py"):
            compile(source.read_bytes(), str(source), "exec")
    print(f"PASS: {len(entries)} CCS inputs, XML and Python syntax")


def check_models():
    folder = ROOT / "vision/models/ball"
    # Check the deployed filenames without importing any MaixPy hardware modules.
    tree = ast.parse((ROOT / "vision/main.py").read_text(encoding="utf-8"))
    paths = [ast.literal_eval(node.value) for node in tree.body
             if isinstance(node, ast.Assign)
             and any(isinstance(t, ast.Name) and t.id == "MODEL_PATH" for t in node.targets)]
    check(paths == ["/root/models/ball/newbee.mud"], f"Unexpected MODEL_PATH: {paths}")
    descriptor = configparser.ConfigParser()
    descriptor.read(folder / "newbee.mud", encoding="utf-8-sig")
    check(descriptor.get("basic", "model") == "newbee.cvimodel", "Wrong weights in newbee.mud")
    check(descriptor.get("extra", "model_type") == "yolo11"
          and descriptor.get("extra", "labels") == "ball"
          and descriptor.get("extra", "input_type") == "rgb", "Unexpected detector metadata")
    remaining = {"newbee.cvimodel", "newbee.mud"}
    for line in (folder / "SHA256SUMS").read_text(encoding="ascii").splitlines():
        expected, name = line.split()
        check(name in remaining, f"Unknown or duplicate model file: {name}")
        remaining.remove(name)
        actual = hashlib.sha256((folder / name).read_bytes()).hexdigest()
        check(expected == actual, f"Unexpected model file: {name}")
    check(not remaining, f"Missing checksums: {remaining}")
    print("PASS: MaixCAM model path, detector metadata and both newbee checksums")


def check_geometry():
    """Recompute motor position using the law of cosines, independent of MATLAB."""
    config = (FW / "bsp/board_config.h").read_text(encoding="utf-8")
    header = (FW / "middleware/pendulum_lut.h").read_text(encoding="utf-8")
    source = (FW / "middleware/pendulum_lut.c").read_text(encoding="utf-8")
    defs = dict(re.findall(r"#define\s+(\w+)\s+\((-?[\d.]+)[fU]?\)", config + "\n" + header))

    def board(key):
        return float(defs["BOARD_PENDULUM_" + key])

    def angle(degrees):
        phi = -math.radians(degrees)
        c, s = math.cos(phi), math.sin(phi)
        x = board("HINGE_X_MM") - board("PIPE_MM") * c + board("OFFSET_MM") * s
        y = board("HINGE_Y_MM") - board("PIPE_MM") * s - board("OFFSET_MM") * c
        radius, link = board("CRANK_MM"), board("LINK_MM")
        d = math.hypot(x, y)
        check(d > 0 and abs(radius - link) <= d <= radius + link, f"Unreachable: {degrees}")
        cosine = (radius * radius + d * d - link * link) / (2 * radius * d)
        return math.degrees(math.atan2(y, x) + math.acos(max(-1, min(1, cosine))))

    start = angle(board("START_DEG"))
    ppr = int(defs["BOARD_X42_PULSES_PER_REV"])
    low, high, step = [int(board(k + "_CDEG")) for k in ("MIN", "MAX", "STEP")]
    check(step > 0 and low < high and (high - low) % step == 0, "Invalid angle interval")
    for key, value in (("MIN", low), ("MAX", high), ("STEP", step)):
        check(int(defs["PENDULUM_LUT_" + key + "_CDEG"]) == value, "Stale LUT header")
    entries = re.search(r"g_pipe_pulses\s*\[[^]]+\]\s*=\s*\{([^}]+)\}", source)
    table = [int(n) for n in re.findall(r"-?\d+", entries.group(1))]
    angles = range(low, high + 1, step)
    check(len(table) == len(angles) == int(defs["PENDULUM_LUT_COUNT"]), "Wrong LUT size")
    for cdeg, actual in zip(angles, table):
        delta = (angle(cdeg / 100) - start + 180) % 360 - 180
        pulses = delta * ppr / 360
        expected = int(math.copysign(math.floor(abs(pulses) + 0.5), pulses))
        check(expected == actual, f"{cdeg/100} deg: expected {expected}, got {actual}")
    direction = 1 if table[-1] > table[0] else -1
    check(all((b - a) * direction > 0 for a, b in zip(table, table[1:])), "Non-monotonic LUT")
    print(f"PASS: all {len(table)} linkage positions, level = {table[angles.index(0)]} pulses")


if __name__ == "__main__":
    check_links()
    check_sources()
    check_models()
    check_geometry()
    for args in (["hardware/extract.py", "--check"], ["vision/tests/test_protocol.py", "-v"]):
        subprocess.run([sys.executable, "-B", *args], cwd=ROOT, check=True)
