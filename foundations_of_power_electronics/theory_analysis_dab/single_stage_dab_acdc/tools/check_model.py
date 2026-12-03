#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
check_model.py - structural checks of ../single_stage_dab_acdc.slx without MATLAB.

Checks of library/masked_models/semiconductors_bridges/tools/check_slx.py (extended to the SIDs
"<sid>::<k>" inside the MATLAB Function blocks):
  * every XML part is well formed; content types and relationships agree with the parts;
  * SIDs unique, SIDHighWatermark >= max SID; every Simscape block has its instrumentation mxarray;
  * every line endpoint exists and is in range; every input / physical port is connected exactly once,
    every output is used (one line with branches);
  * port blocks (Inport, Outport, PMIOPort) appear in the order of their port numbers.
Checks of the MATLAB Function blocks (rules of power_supply_emulators/tools/check_emulators_mfcn.py):
  * chart name = Stateflow instance name = block path without the model name;
  * instance id = chart id + objects + 1, chart id above every SSID of the chart, target id last;
  * data in port order (inputs, outputs, parameters), explicit sizes of the port data;
  * the S-function lists the parameters, sorted, in Parameters, and its Tag names the chart file number;
  * the script is the file in mfcn_src/ and its signature matches the data;
  * private/ssdab_modulation.m is the same code as the local function of mfcn_src/ssdab_control.m.
It also lists every param.* name read by the blocks (block and mask parameters), for the check of the
init (tools/param_refs.txt is rewritten).

Usage: python3 tools/check_model.py [model.slx]
"""
import os
import re
import sys
import zipfile
import xml.etree.ElementTree as ET
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.dirname(HERE)
SID_RE = r"(\d+(?:::\d+)?)"


def P(el, name):
    for p in el.findall("P"):
        if p.get("Name") == name:
            return p.text
    return None


def check(path):
    errors = []
    err = errors.append
    z = zipfile.ZipFile(path)
    names = set(z.namelist())

    # content types, well-formedness, relationships
    ct = ET.fromstring(z.read("[Content_Types].xml"))
    ns = {"c": "http://schemas.openxmlformats.org/package/2006/content-types"}
    overrides = {o.get("PartName").lstrip("/") for o in ct.findall("c:Override", ns)}
    for o in overrides:
        if o not in names:
            err(f"content type override for missing part {o}")
    for n in names:
        if n.endswith(".xml") and n not in overrides and n not in ("[Content_Types].xml",
                                                                  "simulink/configSetInfo.xml"):
            err(f"xml part without content type override: {n}")
        if n.endswith(".xml") or n.endswith(".rels"):
            try:
                ET.fromstring(z.read(n))
            except ET.ParseError as e:
                err(f"{n}: {e}")
    for n in names:
        if n.endswith(".rels"):
            base = os.path.dirname(os.path.dirname(n))
            for r in ET.fromstring(z.read(n)):
                tgt = os.path.normpath(os.path.join(base, r.get("Target"))).replace("\\", "/")
                if n == "_rels/.rels":
                    tgt = r.get("Target")
                if tgt not in names:
                    err(f"{n}: relationship {r.get('Id')} -> missing part {tgt}")

    # systems and blocks
    systems = {}
    for n in names:
        m = re.match(r"simulink/systems/system_(\w+)\.xml$", n)
        if m:
            systems[m.group(1)] = ET.fromstring(z.read(n))
    blocks, parent_of = {}, {}
    ssc = []
    for key, root in systems.items():
        order = defaultdict(list)
        for b in root.findall("Block"):
            sid = b.get("SID")
            if sid in blocks:
                err(f"duplicate SID {sid}")
            blocks[sid] = (key, b)
            idata = b.find("InstanceData")
            if idata is not None:
                for p in idata.findall("P"):
                    if p.get("Name") == "SimscapeInstrumentationVariables":
                        ssc.append(sid)
                        part = "simulink/bdmxdata/" + p.get("Ref").split(":")[1] + ".mxarray"
                        if part not in names:
                            err(f"missing {part}")
            bt = b.get("BlockType")
            if bt in ("Inport", "Outport", "PMIOPort"):
                order[bt].append(int(P(b, "Port") or 1))
            sysref = b.find("System")
            if sysref is not None:
                ref = sysref.get("Ref").replace("system_", "")
                if ref != sid or ref not in systems:
                    err(f"block {sid} refers to system {ref}")
                parent_of[ref] = key
        for bt, nums in order.items():
            if nums != sorted(nums) or sorted(nums) != list(range(1, len(nums) + 1)):
                err(f"system {key}: {bt} numbers in XML order {nums}")
    high = int(P(systems["root"], "SIDHighWatermark") or 0)
    maxsid = max(int(s) for s in blocks if "::" not in s)
    if high < maxsid:
        err(f"SIDHighWatermark {high} < max SID {maxsid}")
    rel_ids = {r.get("Id") for r in ET.fromstring(z.read("simulink/_rels/blockdiagram.xml.rels"))}
    for sid in ssc:
        if f"SimscapeInstrumentationVariables_{sid}" not in rel_ids:
            err(f"no relationship for SimscapeInstrumentationVariables_{sid}")

    def counts(b):
        c = {"in": 0, "out": 0, "lconn": 0, "rconn": 0}
        pc = b.find("PortCounts")
        if pc is not None:
            for k, v in pc.attrib.items():
                c[k] = int(v)
        else:
            bt = b.get("BlockType")
            if bt in ("Inport", "Constant", "Clock", "Sin"):
                c["out"] = 1
            elif bt in ("Outport", "Terminator", "ToWorkspace"):
                c["in"] = 1
            elif bt == "PMIOPort":
                c["rconn"] = 1
        return c

    for key, root in systems.items():
        used = defaultdict(int)
        local = {b.get("SID"): b for b in root.findall("Block")}

        def endpoint(txt):
            m = re.match(SID_RE + r"#(in|out|lconn|rconn):(\d+)$", txt or "")
            if not m:
                err(f"system {key}: bad endpoint {txt!r}")
                return
            sid, typ, idx = m.group(1), m.group(2), int(m.group(3))
            if sid not in local:
                err(f"system {key}: endpoint {txt} of another system")
                return
            if idx < 1 or idx > counts(local[sid])[typ]:
                err(f"system {key}: {txt} out of range for {local[sid].get('Name')!r}")
            used[(sid, typ, idx)] += 1

        def walk(el):
            for k in ("Src", "Dst"):
                if P(el, k):
                    endpoint(P(el, k))
            for br in el.findall("Branch"):
                walk(br)

        for ln in root.findall("Line"):
            walk(ln)
        for sid, b in local.items():
            c = counts(b)
            for typ in ("in", "lconn", "rconn", "out"):
                for i in range(1, c[typ] + 1):
                    n = used[(sid, typ, i)]
                    if n != 1:
                        err(f"system {key}: {typ}:{i} of {b.get('Name')!r} in {n} lines")

    # path of every system (block names from the root)
    path_of = {"root": ""}

    def path(key):
        if key in path_of:
            return path_of[key]
        par = parent_of[key]
        name = blocks[key][1].get("Name")
        path_of[key] = (path(par) + "/" if path(par) else "") + name
        return path_of[key]

    # MATLAB Function blocks
    mlf = {sid: b for sid, (k, b) in blocks.items() if P(b, "SFBlockType") == "MATLAB Function"}
    machine = ET.fromstring(z.read("simulink/stateflow/machine.xml"))
    mid = int(machine.find("machine").get("id"))
    target = int(machine.find("machine/Children/target").get("id"))
    inst = {P(i, "name"): (int(i.get("id")), int(P(i, "chart"))) for i in machine.findall("instance")}
    charts = {}
    for n in names:
        m = re.match(r"simulink/stateflow/chart_(\d+)\.xml$", n)
        if m:
            charts[int(m.group(1))] = ET.fromstring(z.read(n))
    if len(charts) != len(mlf) or len(inst) != len(mlf):
        err(f"{len(mlf)} MATLAB Function blocks, {len(charts)} charts, {len(inst)} instances")
    ids = [mid]
    for cid in sorted(charts):
        ch = charts[cid]
        nobj = len(ch.find("Children"))
        name = P(ch, "name")
        if name not in inst or inst[name][1] != cid:
            err(f"chart {cid} {name!r}: no instance with that name")
            continue
        iid = inst[name][0]
        if iid != cid + nobj + 1:
            err(f"chart {cid}: instance id {iid} != chart id + {nobj} objects + 1")
        if cid <= int(P(ch, "ssIdHighWaterMark")):
            err(f"chart {cid}: id not above its SSIDs")
        ids += [cid, iid]
        sid = [s for s in mlf if path(s) == name]
        if len(sid) != 1:
            err(f"chart {name!r}: no MATLAB Function block with that path")
            continue
        sid = sid[0]
        state = ch.find("Children/state")
        script = P(state.find("eml"), "script")
        data = ch.findall("Children/data")
        scopes = [(d.get("name"), P(d, "scope"), P(d.find("props/array"), "size")) for d in data]
        ins = [n for n, s, _ in scopes if s == "INPUT_DATA"]
        outs = [n for n, s, _ in scopes if s == "OUTPUT_DATA"]
        pars = [n for n, s, _ in scopes if s == "PARAMETER_DATA"]
        order = [s for _, s, _ in scopes]
        if order != sorted(order, key=["INPUT_DATA", "OUTPUT_DATA", "PARAMETER_DATA"].index):
            err(f"chart {name}: data not in the order inputs, outputs, parameters")
        for n, s, size in scopes:
            if s != "PARAMETER_DATA" and size == "-1":
                err(f"chart {name}: port data {n} without explicit size")
        sig = re.search(r"^function\s*(\[.*?\]|\w+)\s*=\s*(\w+)\s*\((.*?)\)", script, re.M)
        souts = sig.group(1).strip("[]").replace(",", " ").split()
        sins = [x.strip() for x in sig.group(3).split(",")]
        if souts != outs or sins != ins + pars:
            err(f"chart {name}: signature {souts} = f({sins}) does not match the data")
        src = os.path.join(HERE, "mfcn_src", sig.group(2) + ".m")
        if os.path.isfile(src) and open(src, encoding="utf-8").read().replace("\r\n", "\n") != script:
            err(f"chart {name}: script differs from {os.path.relpath(src, MODEL_DIR)}")
        inner = systems[sid]
        sfun = [b for b in inner.findall("Block") if b.get("BlockType") == "S-Function"][0]
        if (P(sfun, "Parameters") or "") != ",".join(sorted(pars)):
            err(f"chart {name}: S-function Parameters {P(sfun, 'Parameters')!r}")
        if P(sfun, "Tag") != f"Stateflow S-Function {P(ch, 'chartFileNumber')}":
            err(f"chart {name}: S-function Tag {P(sfun, 'Tag')!r}")
        if P(ch, "updateMethod") != "DISCRETE" or not P(ch, "sampleTime"):
            err(f"chart {name}: not discrete")
    if target <= max(ids):
        err(f"target id {target} not last")
    # the modulation of the block and the copy used by the init for the design figures
    ctl = open(os.path.join(HERE, "mfcn_src", "ssdab_control.m"), encoding="utf-8").read()
    loc = ctl[ctl.index("function [x, y, md] = ssdab_modulation"):]
    prv = open(os.path.join(MODEL_DIR, "private", "ssdab_modulation.m"), encoding="utf-8").read()
    if loc.replace("\r\n", "\n") != prv.replace("\r\n", "\n"):
        err("private/ssdab_modulation.m differs from the local function of mfcn_src/ssdab_control.m")

    # param.* references
    refs = set()
    for sid, (key, b) in blocks.items():
        for el in b.iter():
            if el.text and "param." in el.text and el.tag in ("P", "Value"):
                refs.update(re.findall(r"param(?:\.[A-Za-z_]\w*)+", el.text))
    return errors, sorted(refs), {path(s): P(charts[inst[path(s)][1]], "sampleTime") for s in mlf}


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(MODEL_DIR, "single_stage_dab_acdc.slx")
    errors, refs, mlf = check(path)
    print(("OK  " if not errors else "ERR ") + os.path.relpath(path))
    for e in errors[:60]:
        print("   -", e)
    print(f"{len(mlf)} MATLAB Function blocks:", ", ".join(f"{k} (sample time {v})" for k, v in mlf.items()))
    print(f"{len(refs)} param.* references:", " ".join(refs))
    with open(os.path.join(HERE, "param_refs.txt"), "w") as fh:
        fh.write("\n".join(refs) + "\n")
    sys.exit(1 if errors else 0)


if __name__ == "__main__":
    main()
