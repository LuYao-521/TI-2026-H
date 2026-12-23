"""Read this board's EasyEDA Pro export without modifying it. Python 3.8+."""

import argparse
import csv
import io
import json
import math
import re
from collections import defaultdict
from pathlib import Path
from zipfile import ZipFile

from pinout import render

HERE = Path(__file__).resolve().parent
BOARD = HERE / "TI_pcb_V1.0.epro2"


def read_documents(archive):
    """A .epru line has header JSON, ||, payload JSON and a trailing |."""
    (name,) = [n for n in archive.namelist() if n.endswith(".epru")]
    docs = defaultdict(dict)
    for line in archive.read(name).decode("utf-8-sig").splitlines():
        if not line.strip():
            continue
        first, rest = line.split("||", 1)
        header = json.loads(first)
        data = json.loads(rest.rstrip("|") or "null")
        kind = header["type"]
        if kind == "DOCHEAD":
            rows = defaultdict(dict)
            docs[data["docType"]][data["uuid"]] = rows
        elif data is not None:
            rows[kind][header["id"]] = data
    return docs


def attributes(rows):
    by_parent = defaultdict(dict)
    for attr in rows["ATTR"].values():
        by_parent[attr["parentId"]][attr["key"]] = attr["value"]
    return by_parent


def sorted_ref(ref):
    return [int(k) if k.isdigit() else k for k in re.split(r"(\d+)", ref)]


def read_board(docs, pcb, schematic):
    # Use placed components only. This export also contains removed pad records.
    schematic_by_ref = {a["Designator"]: a for a in attributes(schematic).values()
                        if a.get("Designator")}
    board_attrs = attributes(pcb)
    nets = {}
    for key, info in pcb["PAD_NET"].items():
        _, component, number, pad_id = json.loads(key)
        nets[component, number, pad_id] = info["padNet"]

    parts, pins = {}, {}
    for uid, placed in pcb["COMPONENT"].items():
        props = board_attrs[uid]
        ref = props["Designator"]
        inst = schematic_by_ref[ref]
        if (ref in parts or props["Device"] != inst["Device"]
                or placed["attrs"]["Unique ID"] != inst["Unique ID"]):
            raise ValueError(f"Check schematic and PCB link for {ref}")

        device = docs["DEVICE"][props["Device"]]["META"]["META"]
        fp = docs["FOOTPRINT"][props["Footprint"]]
        # Instance values take precedence. R4/R5 override the library's 10K.
        fields = {**device["attributes"],
                  **{k: v for k, v in inst.items() if v not in ("", None)}}
        side = {1: "顶层", 2: "底层"}[placed["layerId"]]
        parts[ref] = (device["title"], fields.get("Value", ""),
                      fields.get("Manufacturer Part", ""), fields.get("Supplier Part", ""),
                      fp["META"]["META"]["title"], side)

        symbol = attributes(docs["SYMBOL"][inst["Symbol"]])
        names = {a["Pin Number"]: a["Pin Name"] for a in symbol.values()
                 if "Pin Number" in a}
        angle = math.radians(placed["angle"])
        c, s = math.cos(angle), math.sin(angle)
        pins[ref] = {}
        for pid, pad in fp["PAD"].items():
            number = pad["num"]
            if number in pins[ref]:
                raise ValueError(f"Unexpected duplicate pad {ref}.{number}")
            net = nets[uid, number, pid]
            # Top view. This board's only bottom footprints are symmetric C1/C2.
            x, y = pad["centerX"], pad["centerY"]
            if placed["layerId"] == 2:
                y = -y
            px = placed["x"] + c*x - s*y
            py = placed["y"] + s*x + c*y
            pins[ref][number] = (names.get(number, ""), net, px, py)
    if parts.keys() != schematic_by_ref.keys():
        raise ValueError("Review schematic-only or missing parts before regenerating")
    return parts, pins


def csv_bytes(header, rows):
    stream = io.StringIO(newline="")
    writer = csv.writer(stream, lineterminator="\r\n")
    writer.writerow(header)
    writer.writerows(rows)
    return stream.getvalue().encode("utf-8-sig")


def export():
    with ZipFile(BOARD) as archive:
        docs = read_documents(archive)
        ((pcb_id, pcb),) = docs["PCB"].items()
        ((sch_id, schematic),) = docs["SCH_PAGE"].items()
        files = {"pcb.webp": archive.read(f"IMAGE/{pcb_id}.webp"),
                 "schematic.webp": archive.read(f"IMAGE/{sch_id}.webp")}

    parts, pins = read_board(docs, pcb, schematic)
    groups = defaultdict(list)
    pad_rows = []
    for ref in sorted(parts, key=sorted_ref):
        groups[parts[ref]].append(ref)
        for number in sorted(pins[ref], key=sorted_ref):
            name, net, *_ = pins[ref][number]
            pad_rows.append((ref, number, name, net))
    files["bom.csv"] = csv_bytes(
        ["位号", "数量", "器件库名称", "实例值", "制造商型号", "供应商编号", "PCB 封装", "安装面"],
        [(", ".join(refs), len(refs), *part) for part, refs in groups.items()])
    files["pads.csv"] = csv_bytes(["位号", "焊盘编号", "符号引脚名", "PCB 网络"], pad_rows)
    (outline,) = [p["path"] for p in pcb["POLY"].values() if p["polyType"] == "BOARD_OUTLINE"]
    files["pinout.svg"] = render(outline, pins).encode("utf-8")
    print(f"{len(parts)} parts, {len(groups)} BOM rows, {len(pad_rows)} pads")
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="compare instead of writing")
    args = parser.parse_args()
    for name, content in export().items():
        path = HERE / name
        if args.check:
            existing = path.read_bytes() if path.is_file() else b""
            if path.suffix in (".csv", ".svg"):
                existing = existing.replace(b"\r\n", b"\n")
                content = content.replace(b"\r\n", b"\n")
            if existing != content:
                raise SystemExit(f"Missing or stale file: {name}")
        else:
            path.write_bytes(content)
    print("OK")


if __name__ == "__main__":
    main()
