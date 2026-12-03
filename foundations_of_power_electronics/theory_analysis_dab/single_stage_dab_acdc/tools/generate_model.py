#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
generate_model.py - writes ../single_stage_dab_acdc.slx without MATLAB.

The model is the 1 kW single-stage DAB AC/DC converter of D. Sha, D. Zhang, J. Zhang, IEEE TPEL 36(9),
2021, pp. 10081-10088 (see ../README.md):

    grid_voltage (Sine Wave) ---------------------------------------------+
    load_on - load_off (Steps) ------------------------------------------+|
                                                                          vv
    pwm (masked, MATLAB Function ssdab_pwm at param.pwm.tc) --g[8]--> power_stage --meas (bus)--+
      ^                                                                                         |
      +--m[4]-- control (masked: unit delays + MATLAB Function ssdab_control at Tc) <--vac, vdc--+
    logging: log_slow (To Workspace, param.sim.t_log), log_fast (To Workspace at tc, last
    param.sim.n_fast points), four scopes.

power_stage holds the Simscape network: Foundation blocks only (Controlled Voltage Source, Inductor,
Capacitor, Resistor, Ideal Transformer, sensors) and eight MOSFET cells (subsystems S1a ... S6, each a
Foundation Switch + piecewise-linear Diode + Capacitor Coss between D and S); Simscape local solver
Backward Euler at param.sim.tc. No block of pwr-control/library is used.

The code of the two MATLAB Function blocks is read from mfcn_src/ssdab_control.m and ssdab_pwm.m. The
generic writer of the .slx container (slxlib.py, sscblocks.py) is the one of pwr-control/library
(library/masked_models/semiconductors_bridges/tools); the MATLAB Function parts follow
library/masked_models/power_supply_emulators/tools/generate_emulators_mfcn.py and the rules checked
there (Stateflow ids, parameters after the inputs, sorted S-function parameters, explicit port sizes).
The file is written in the R2026a format; Simulink re-saves it in its own format.

Usage: python3 tools/generate_model.py [--lib <folder of the pwr-control/library clone>] [--out <file>]
"""
import argparse
import os
import re
import sys
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.dirname(HERE)
MODEL = "single_stage_dab_acdc"
SRCDIR = os.path.join(HERE, "mfcn_src")
LIB_TOOLS = os.path.join("library", "masked_models", "semiconductors_bridges", "tools")
SF_VERSION = "82600000"
REL_HEAD = ('<?xml version="1.0" encoding="UTF-8" standalone="yes" ?>\n'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n')


def find_library(arg):
    """Folder of the pwr-control/library clone: --lib, PWR_CONTROL_LIBRARY, or 'library' next to
    this repository (the rule of private/library_setup.m of the other models)."""
    cands = [arg, os.environ.get("PWR_CONTROL_LIBRARY")]
    d = MODEL_DIR
    while d != os.path.dirname(d) and not os.path.exists(os.path.join(d, ".git")):
        d = os.path.dirname(d)
    cands.append(os.path.join(os.path.dirname(d), "library"))
    for c in cands:
        if c and os.path.isfile(os.path.join(c, LIB_TOOLS, "slxlib.py")):
            return os.path.abspath(c)
    sys.exit("pwr-control/library not found: use --lib <path> or set PWR_CONTROL_LIBRARY")


# ============================================================================= MATLAB Function parts
def esc(text):
    from xml.sax.saxutils import escape
    return escape(str(text), {'"': "&quot;", "'": "&apos;"})


def esc_attr(text):
    from xml.sax.saxutils import escape
    return escape(str(text), {'"': "&quot;", "'": "&apos;", "\n": "&#xA;"})


def Pi(name, value, indent="    "):
    return f'{indent}<P Name="{name}">{esc(value)}</P>\n'


def read_function(path, name, inputs, outputs, params):
    """Read the code of a MATLAB Function block and check its signature against the block: port
    inputs, then the parameters (scope Parameter), as Simulink requires."""
    with open(path, encoding="utf-8") as fh:
        code = fh.read().replace("\r\n", "\n")
    sig = re.search(r"^function\s*(\[.*?\]|\w+)\s*=\s*(\w+)\s*\((.*?)\)", code, re.S | re.M)
    outs = [o.strip() for o in sig.group(1).strip("[]").replace("...", " ").replace(",", " ").split()]
    ins = [i.strip() for i in sig.group(3).replace("...", " ").split(",")]
    assert sig.group(2) == name, f"{path}: function name {sig.group(2)} != {name}"
    assert outs == outputs, f"{path}: outputs {outs} != {outputs}"
    assert ins == inputs + params, f"{path}: inputs {ins} != {inputs + params}"
    return code


def data_xml(ssid, name, scope, size):
    if scope == "OUTPUT_DATA":
        type_extra, frame = "", "SF_FRAME_NO"
    else:
        type_extra = ('          <P Name="isSigned">1</P>\n'
                      '          <P Name="wordLength">16</P>\n')
        frame = "SF_FRAME_INHERITED"
    return (f'    <data SSID="{ssid}" name="{esc_attr(name)}">\n'
            f'      <P Name="scope">{scope}</P>\n'
            "      <props>\n"
            "        <array>\n"
            f'          <P Name="size">{esc(size)}</P>\n'
            "        </array>\n"
            "        <type>\n"
            '          <P Name="method">SF_INHERITED_TYPE</P>\n'
            '          <P Name="primitive">SF_DOUBLE_TYPE</P>\n'
            + type_extra +
            "        </type>\n"
            '        <P Name="complexity">SF_COMPLEX_INHERITED</P>\n'
            f'        <P Name="frame">{frame}</P>\n'
            "        <unit>\n"
            '          <P Name="name">inherit</P>\n'
            "        </unit>\n"
            "      </props>\n"
            '      <P Name="dataType">Inherit: Same as Simulink</P>\n'
            "    </data>\n")


def chart_xml(chart_id, chart_name, file_number, fname, script, data, sample_time):
    """data = [(name, scope, size)] in the order inputs, outputs, parameters."""
    x = ('<?xml version="1.0" encoding="utf-8"?>\n'
         f'<chart id="{chart_id}">\n'
         f'  <P Name="name">{esc(chart_name)}</P>\n'
         '  <P Name="screen">[1 1 3600 1200 1.180555555555556]</P>\n'
         f'  <P Name="viewObj">{chart_id}</P>\n'
         f'  <P Name="ssIdHighWaterMark">{3 + len(data)}</P>\n'
         '  <P Name="decomposition">CLUSTER_CHART</P>\n'
         '  <P Name="type">EML_CHART</P>\n'
         '  <P Name="updateMethod">DISCRETE</P>\n'
         f'  <P Name="sampleTime">{esc(sample_time)}</P>\n'
         f'  <P Name="chartFileNumber">{file_number}</P>\n'
         '  <P Name="disableImplicitCasting">1</P>\n'
         "  <eml>\n"
         f'    <P Name="name">{esc(fname)}</P>\n'
         "  </eml>\n"
         "  <Children>\n"
         '    <state SSID="1">\n'
         '      <P Name="labelString">eML_blk_kernel()</P>\n'
         '      <P Name="position">[18 64.5 118 66]</P>\n'
         '      <P Name="fontSize">12</P>\n'
         '      <P Name="superState">SUBCHART</P>\n'
         f'      <P Name="subviewer">{chart_id}</P>\n'
         '      <P Name="type">FUNC_STATE</P>\n'
         '      <P Name="decomposition">CLUSTER_STATE</P>\n'
         "      <eml>\n"
         '        <P Name="isEML">1</P>\n'
         f'        <P Name="script">{esc(script)}</P>\n'
         '        <P Name="vectorOutputs1D">1</P>\n'
         "      </eml>\n"
         "    </state>\n")
    for i, (name, scope, size) in enumerate(data):
        x += data_xml(4 + i, name, scope, size)
    x += ('    <transition SSID="2">\n'
          '      <P Name="labelString">{eML_blk_kernel();}</P>\n'
          '      <P Name="labelPosition">[28.125 13.875 102.544 14.964]</P>\n'
          '      <P Name="fontSize">12</P>\n'
          "      <src>\n"
          '        <P Name="intersection">[0 0 1 0 23.5747 14.625 0 0]</P>\n'
          "      </src>\n"
          "      <dst>\n"
          '        <P Name="SSID">3</P>\n'
          '        <P Name="intersection">[1 0 -1 0 23.5747 42.5747 0 0]</P>\n'
          "      </dst>\n"
          '      <P Name="midPoint">[23.5747 24.9468]</P>\n'
          '      <P Name="dataLimits">[21.175 25.975 14.625 42.575]</P>\n'
          f'      <P Name="subviewer">{chart_id}</P>\n'
          '      <P Name="drawStyle">SMART</P>\n'
          "      <slide>\n"
          '        <P Name="sticky">BOTH_STICK</P>\n'
          "      </slide>\n"
          '      <P Name="executionOrder">1</P>\n'
          "    </transition>\n"
          '    <junction SSID="3">\n'
          '      <P Name="position">[23.5747 49.5747 7]</P>\n'
          f'      <P Name="subviewer">{chart_id}</P>\n'
          '      <P Name="type">CONNECTIVE_JUNCTION</P>\n'
          "    </junction>\n"
          "  </Children>\n"
          "</chart>\n")
    return x


def machine_xml(machine_id, target_id, charts):
    """charts = [(chart_id, instance_id, instance_name)]."""
    x = ('<?xml version="1.0" encoding="utf-8"?>\n<Stateflow>\n'
         f'  <machine id="{machine_id}">\n'
         f'    <P Name="sfVersion">{SF_VERSION}</P>\n'
         "    <Children>\n"
         f'      <target id="{target_id}" name="sfun">\n'
         '        <P Name="description">Default Simulink S-Function Target.</P>\n'
         "      </target>\n")
    for cid, _, _ in charts:
        x += f'      <chart Ref="chart_{cid}"/>\n'
    x += "    </Children>\n  </machine>\n"
    for cid, iid, name in charts:
        x += (f'  <instance id="{iid}">\n'
              f'    <P Name="machine">{machine_id}</P>\n'
              f'    <P Name="name">{esc(name)}</P>\n'
              f'    <P Name="chart">{cid}</P>\n'
              "  </instance>\n")
    return x + "</Stateflow>\n"


def mfcn_system_xml(sid, file_number, inputs, outputs, params):
    """Contents of a MATLAB Function subsystem: Inports -> ' SFunction ' -> Outports, output 1 of
    the S-function -> ' Demux ' -> ' Terminator '. Parameters: names sorted by character code."""
    nin, nout = len(inputs), len(outputs)
    in_sids = [f"{sid}::{k + 1}" for k in range(nin)]
    out_sids = [f"{sid}::{nin + k + 1}" for k in range(nout)]
    k = nin + nout
    sfun, demux, term = f"{sid}::{k + 1}", f"{sid}::{k + 2}", f"{sid}::{k + 3}"
    zo = [0]

    def z():
        zo[0] += 1
        return zo[0]

    def line(zorder, src, dst, name=None):
        x = "  <Line>\n"
        if name:
            x += Pi("Name", name)
        x += Pi("ZOrder", zorder)
        if name:
            x += Pi("Labels", "[0, 0]")
        return x + Pi("Src", src) + Pi("Dst", dst) + "  </Line>\n"

    x = ('<?xml version="1.0" encoding="utf-8"?>\n<System>\n' + Pi("SIDHighWatermark", k + 3, "  "))
    for i, (name, s) in enumerate(zip(inputs, in_sids)):
        y = 101 + 35 * i
        x += (f'  <Block BlockType="Inport" Name="{esc_attr(name)}" SID="{s}">\n'
              + Pi("Position", f"[20, {y}, 40, {y + 18}]") + Pi("ZOrder", z())
              + (Pi("Port", i + 1) if i else "") + "  </Block>\n")
    x += (f'  <Block BlockType="Demux" Name=" Demux " SID="{demux}">\n'
          '    <PortCounts in="1" out="1"/>\n'
          + Pi("Position", "[270, 230, 320, 270]") + Pi("ZOrder", z())
          + Pi("Outputs", 1) + "  </Block>\n")
    sf_h = max(60, 35 * max(nin, nout + 1))
    x += (f'  <Block BlockType="S-Function" Name=" SFunction " SID="{sfun}">\n'
          + Pi("Tag", f"Stateflow S-Function {file_number}")
          + f'    <PortCounts in="{nin}" out="{nout + 1}"/>\n'
          + Pi("Position", f"[180, 100, 230, {100 + sf_h}]") + Pi("ZOrder", z())
          + Pi("FunctionName", "sf_sfun")
          + (Pi("Parameters", ",".join(sorted(params))) if params else "")
          + Pi("PortCounts", f"[{nin} {nout + 1}]")
          + Pi("SFunctionDeploymentMode", "off") + Pi("EnableBusSupport", "off")
          + Pi("SFcnIsStateOwnerBlock", "off")
          + "    <PortProperties>\n")
    for i, name in enumerate(outputs):
        x += (f'      <Port Type="out" Index="{i + 2}">\n'
              + Pi("Name", name, "        ") + "      </Port>\n")
    x += "    </PortProperties>\n  </Block>\n"
    x += (f'  <Block BlockType="Terminator" Name=" Terminator " SID="{term}">\n'
          + Pi("Position", "[460, 241, 480, 259]") + Pi("ZOrder", z()) + "  </Block>\n")
    for i, (name, s) in enumerate(zip(outputs, out_sids)):
        y = 101 + 35 * i
        x += (f'  <Block BlockType="Outport" Name="{esc_attr(name)}" SID="{s}">\n'
              + Pi("Position", f"[460, {y}, 480, {y + 18}]") + Pi("ZOrder", z())
              + (Pi("Port", i + 1) if i else "")
              + Pi("VectorParamsAs1DForOutWhenUnconnected", "off") + "  </Block>\n")
    zl = 0
    for i, s in enumerate(in_sids):
        zl += 1
        x += line(zl, f"{s}#out:1", f"{sfun}#in:{i + 1}")
    for i, (name, s) in enumerate(zip(outputs, out_sids)):
        zl += 1
        x += line(zl, f"{sfun}#out:{i + 2}", f"{s}#in:1", name=name)
    zl += 1
    x += line(zl, f"{demux}#out:1", f"{term}#in:1")
    zl += 1
    x += line(zl, f"{sfun}#out:1", f"{demux}#in:1")
    return x + "</System>\n"


class RawSystem:
    """A system whose XML is written by hand (contents of a MATLAB Function block)."""

    def __init__(self, xml):
        self._xml = xml
        self.children = {}
        self.ssc_sids = []

    def xml(self, root=False, sid_high=None):
        return self._xml

    def all_systems(self):
        return iter(())

    def all_ssc_sids(self):
        return []


# ============================================================================= model
def build(lib_root, out_path):
    sys.path.insert(0, os.path.join(lib_root, LIB_TOOLS))
    import slxlib as S
    import sscblocks as B
    P, pos = S.P, S.pos

    sids = S.SidPool(1)
    root = S.System(sids, location="[60, 60, 1700, 950]")
    charts = []   # (chart_name, file_number, fname, script, data, sample_time)

    # ------------------------------------------------------------------ helpers (Simulink blocks)
    def block(s, btype, name, position, params, counts=None, extra=""):
        sid = s.sids()
        pc = ""
        if counts:
            pc = "    <PortCounts " + " ".join(f'{k}="{v}"' for k, v in counts.items()) + "/>\n"
        xml = (f'  <Block BlockType="{btype}" Name="{S.esc_attr(name)}" SID="{sid}">\n' + pc
               + P("Position", position) + P("ZOrder", s.z()) + extra
               + "".join(P(k, v) for k, v in params) + "  </Block>\n")
        return s.add(xml, sid)

    def step(s, name, position, time):
        return block(s, "Step", name, position,
                     [("Time", time), ("InitialValue", "0"), ("FinalValue", "1"), ("SampleTime", "0")],
                     {"out": 1})

    def unit_delay(s, name, position, ic, ts):
        return block(s, "UnitDelay", name, position, [("InitialCondition", ic), ("SampleTime", ts)],
                     {"in": 1, "out": 1})

    def demux(s, name, position, n):
        return block(s, "Demux", name, position, [("Outputs", n)], {"in": 1, "out": n})

    def to_ws(s, name, var, position, ts, maxpts="inf"):
        return block(s, "ToWorkspace", name, position,
                     [("VariableName", var), ("MaxDataPoints", maxpts), ("SampleTime", ts),
                      ("SaveFormat", "Timeseries")], {"in": 1})

    def mlf(s, name, position, chart_name, src, inputs, outputs, params, sample_time):
        """MATLAB Function block. inputs/outputs = [(name, size)], params = [names]."""
        sid = s.sids()
        fnum = len(charts) + 1
        fname = os.path.splitext(src)[0]
        script = read_function(os.path.join(SRCDIR, src), fname, [n for n, _ in inputs],
                               [n for n, _ in outputs], params)
        data = ([(n, "INPUT_DATA", z) for n, z in inputs] + [(n, "OUTPUT_DATA", z) for n, z in outputs]
                + [(n, "PARAMETER_DATA", "-1") for n in params])
        charts.append((chart_name, fnum, fname, script, data, sample_time))
        pp = "".join(f'      <Port Type="out" Index="{i + 1}">\n        <P Name="Name">{S.esc(n)}</P>\n'
                     "      </Port>\n" for i, (n, _) in enumerate(outputs))
        xml = (f'  <Block BlockType="SubSystem" Name="{S.esc_attr(name)}" SID="{sid}">\n'
               f'    <PortCounts in="{len(inputs)}" out="{len(outputs)}"/>\n'
               + P("Position", position) + P("ZOrder", s.z())
               + P("ErrorFcn", "Stateflow.Translate.translate")
               + P("PermitHierarchicalResolution", "ExplicitOnly")
               + P("TreatAsAtomicUnit", "on")
               + P("SFBlockType", "MATLAB Function")
               + P("TreatAsGroupedWhenPropagatingVariantConditions", "off")
               + "    <PortProperties>\n" + pp + "    </PortProperties>\n"
               + f'    <System Ref="system_{sid}"/>\n  </Block>\n')
        s.add(xml, sid)
        s.children[sid] = RawSystem(mfcn_system_xml(sid, fnum, [n for n, _ in inputs],
                                                    [n for n, _ in outputs], params))
        return sid

    # ------------------------------------------------------------------ helpers (Simscape)
    IV = [("i", "off", "None", "0", "A"), ("v", "off", "None", "0", "V")]

    def cap(s, name, position, c, r, vc0, **kw):
        return s.ssc(name, "fl_lib/Electrical/Electrical Elements/Capacitor",
                     "foundation.electrical.elements.capacitor", "capacitor",
                     [("c", c, "F"), ("r", r, "Ohm"), ("g", "0", "1/Ohm")],
                     [("lconn", 1, "p"), ("rconn", 1, "n")], position,
                     variables=IV + [("vc", "on", "High", vc0, "V")], **kw)

    def ind(s, name, position, l, r, **kw):
        return s.ssc(name, "fl_lib/Electrical/Electrical Elements/Inductor",
                     "foundation.electrical.elements.inductor", "inductor",
                     [("l", l, "H"), ("r", r, "Ohm"), ("g", "0", "1/Ohm")],
                     [("lconn", 1, "p"), ("rconn", 1, "n")], position,
                     variables=IV + [("i_L", "on", "High", "0", "A")], **kw)

    def cvs(s, name, position, **kw):
        return s.ssc(name, "fl_lib/Electrical/Electrical Sources/Controlled Voltage\nSource",
                     "foundation.electrical.sources.controlled_voltage", "controlled_voltage", [],
                     [("lconn", 1, "p"), ("rconn", 1, "vT"), ("rconn", 2, "n")], position, **kw)

    def transformer(s, name, position, n, **kw):
        return s.ssc(name, "fl_lib/Electrical/Electrical Elements/Ideal Transformer",
                     "foundation.electrical.elements.ideal_transformer", "ideal_transformer",
                     [("n", n, "1")],
                     [("lconn", 1, "p1"), ("lconn", 2, "n1"), ("rconn", 1, "p2"), ("rconn", 2, "n2")],
                     position,
                     variables=[("i1", "off", "None", "0", "A"), ("v1", "off", "None", "0", "V"),
                                ("i2", "off", "None", "0", "A"), ("v2", "off", "None", "0", "V")], **kw)

    def mosfet_cell(parent, name, position, dev, vc0, rotation):
        """MOSFET: channel (Foundation Switch, R_closed = Ron, G_open 1e-8, closed when g > 0.5),
        body diode (piecewise linear Vf, Ron = Rd, anode on S), output capacitance Coss (series
        resistance rCoss, initial voltage vc0), all between D (port 1, left) and S (port 2, right)."""
        sid = parent.sids()
        c = S.System(sids, location="[100, 100, 800, 500]")
        g = c.inport("g", 1, pos(30, 133, 30, 14))
        conv = c.sl2ps("gate", pos(100, 132, 15, 16), unit="1")
        D = c.pmio("D", 1, "Left", pos(30, 40, 30, 14))
        Sx = c.pmio("S", 2, "Right", pos(560, 220, 30, 14), mirror=True)
        sw = B.switch(c, "channel", pos(200, 120, 50, 40), f"param.dev.{dev}.Ron", "0.5")
        dio = B.diode(c, "body_diode", pos(340, 120, 50, 40), f"param.dev.{dev}.Vf",
                      f"param.dev.{dev}.Rd", rotation="180")
        co = cap(c, "Coss", pos(460, 120, 50, 40), f"param.dev.{dev}.Coss", "param.dev.rCoss", vc0,
                 rotation="90")
        c.sig(f"{g}#out:1", f"{conv}#in:1")
        c.conn(f"{conv}#rconn:1", f"{sw}#rconn:1")
        c.conn(f"{D}#rconn:1", f"{sw}#lconn:1", f"{dio}#rconn:1", f"{co}#lconn:1")
        c.conn(f"{Sx}#rconn:1", f"{sw}#rconn:2", f"{dio}#lconn:1", f"{co}#rconn:1")
        return parent.subsystem(name, position, {"in": 1, "lconn": 1, "rconn": 1}, c,
                                extra=P("BlockRotation", rotation), sid=sid)

    # ================================================================== power stage
    ps_sid = sids()
    s = S.System(sids, location="[40, 40, 1900, 1000]")
    vg_in = s.inport("vg", 1, pos(20, 233, 30, 14))
    g_in = s.inport("g", 2, pos(20, 23, 30, 14))
    ld_in = s.inport("load_cmd", 3, pos(1600, 653, 30, 14))
    gdem = demux(s, "gates", pos(90, 5, 5, 50), 8)
    s.sig(f"{g_in}#out:1", f"{gdem}#in:1", name="g")

    # grid, L1, C1 / C2
    vg_ps = s.sl2ps("vg_ps", pos(80, 232, 15, 16), unit="V")
    grid = cvs(s, "grid", pos(120, 280, 40, 50), rotation="90")
    isen_ac = B.current_sensor(s, "iac_sensor", pos(190, 150, 40, 40))
    L1 = ind(s, "L1", pos(270, 160, 50, 20), "param.hw.L1", "param.hw.R1")
    C1 = cap(s, "C1", pos(400, 210, 30, 50), "param.hw.C1", "param.hw.rC", "0", rotation="90")
    C2 = cap(s, "C2", pos(400, 380, 30, 50), "param.hw.C2", "param.hw.rC", "0", rotation="90")
    vsen_ac = B.voltage_sensor(s, "vac_sensor", pos(330, 290, 40, 40), rotation="90")
    vsen_c2 = B.voltage_sensor(s, "vC2_sensor", pos(460, 380, 40, 40), rotation="90")
    ref1 = B.electrical_reference(s, "ref_primary", pos(250, 520, 30, 30))
    solver = s.solver_configuration("Solver Configuration", pos(130, 500, 50, 32),
                                    sample_time="param.sim.tc",
                                    nonlin_iter="param.sim.nonlinear_iterations",
                                    mode_iter="param.sim.mode_iterations")
    s.sig(f"{vg_in}#out:1", f"{vg_ps}#in:1", name="vg")
    s.conn(f"{vg_ps}#rconn:1", f"{grid}#rconn:1")

    # half bridge of the two bidirectional switches (each an anti-series MOSFET pair)
    S1a = mosfet_cell(s, "S1a", pos(560, 90, 50, 70), "primary", "0", "90")
    S1b = mosfet_cell(s, "S1b", pos(560, 200, 50, 70), "primary", "0", "270")
    S2a = mosfet_cell(s, "S2a", pos(560, 330, 50, 70), "primary", "0", "90")
    S2b = mosfet_cell(s, "S2b", pos(560, 440, 50, 70), "primary", "0", "270")
    for k, cell in enumerate((S1a, S1b, S2a, S2b)):
        s.sig(f"{gdem}#out:{k + 1}", f"{cell}#in:1", name=["g_S1a", "g_S1b", "g_S2a", "g_S2b"][k])

    # Lk, Lm, transformer
    isen_lk = B.current_sensor(s, "iLk_sensor", pos(660, 270, 40, 40))
    Lk = ind(s, "Lk", pos(740, 280, 50, 20), "param.hw.Lk", "param.hw.Rk")
    vsen_ab = B.voltage_sensor(s, "vab_sensor", pos(660, 360, 40, 40), rotation="90")
    isen_lm = B.current_sensor(s, "iLm_sensor", pos(830, 330, 40, 40), rotation="90")
    Lm = ind(s, "Lm", pos(840, 420, 20, 50), "param.hw.Lm", "0", rotation="90")
    tr = transformer(s, "transformer", pos(930, 270, 70, 110), "param.hw.n")
    isen_s = B.current_sensor(s, "is_sensor", pos(1050, 250, 40, 40))
    vsen_cd = B.voltage_sensor(s, "vcd_sensor", pos(1060, 400, 40, 40), rotation="90")

    # full bridge on the secondary: leg c = S5 (upper) / S6, leg d = S3 (upper) / S4
    S5 = mosfet_cell(s, "S5", pos(1180, 110, 50, 70), "secondary", "param.load.vdc0", "90")
    S6 = mosfet_cell(s, "S6", pos(1180, 400, 50, 70), "secondary", "0", "90")
    S3 = mosfet_cell(s, "S3", pos(1300, 110, 50, 70), "secondary", "param.load.vdc0", "90")
    S4 = mosfet_cell(s, "S4", pos(1300, 400, 50, 70), "secondary", "0", "90")
    for k, cell in enumerate((S3, S4, S5, S6)):
        s.sig(f"{gdem}#out:{k + 5}", f"{cell}#in:1", name=["g_S3", "g_S4", "g_S5", "g_S6"][k])

    # output capacitor and load
    C3 = cap(s, "C3", pos(1430, 270, 30, 50), "param.hw.C3", "param.hw.rC3", "param.load.vdc0",
             rotation="90")
    vsen_dc = B.voltage_sensor(s, "vdc_sensor", pos(1490, 270, 40, 40), rotation="90")
    isen_ld = B.current_sensor(s, "iload_sensor", pos(1560, 150, 40, 40))
    R_base = B.resistor(s, "R_base", pos(1650, 270, 20, 50), "param.load.R_base", rotation="90")
    ld_ps = s.sl2ps("load_ps", pos(1650, 652, 15, 16), unit="1")
    ld_sw = B.switch(s, "load_switch", pos(1730, 560, 50, 40), "1e-3", "0.5", rotation="90")
    R_step = B.resistor(s, "R_step", pos(1745, 410, 20, 50), "param.load.R_step", rotation="90")
    ref2 = B.electrical_reference(s, "ref_secondary", pos(1430, 600, 30, 30))
    s.sig(f"{ld_in}#out:1", f"{ld_ps}#in:1", name="load_cmd")
    s.conn(f"{ld_ps}#rconn:1", f"{ld_sw}#rconn:1")

    # ---- nodes
    D_, S_ = "lconn:1", "rconn:1"      # MOSFET cell: D (left port), S (right port)
    s.conn(f"{grid}#lconn:1", f"{isen_ac}#lconn:1")                                  # grid +
    s.conn(f"{isen_ac}#rconn:2", f"{L1}#lconn:1")
    s.conn(f"{L1}#rconn:1", f"{C1}#lconn:1", f"{vsen_ac}#lconn:1", f"{S1a}#{D_}")    # P
    s.conn(f"{C1}#rconn:1", f"{C2}#lconn:1", f"{vsen_c2}#lconn:1", f"{vsen_ab}#rconn:2",
           f"{Lm}#rconn:1", f"{tr}#lconn:2")                                         # b
    s.conn(f"{grid}#rconn:2", f"{C2}#rconn:1", f"{vsen_ac}#rconn:2", f"{vsen_c2}#rconn:2",
           f"{S2b}#{D_}", f"{ref1}#lconn:1", f"{solver}#rconn:1")                    # N
    s.conn(f"{S1a}#{S_}", f"{S1b}#{S_}")                                             # m1
    s.conn(f"{S1b}#{D_}", f"{S2a}#{D_}", f"{isen_lk}#lconn:1", f"{vsen_ab}#lconn:1")  # a
    s.conn(f"{S2a}#{S_}", f"{S2b}#{S_}")                                             # m2
    s.conn(f"{isen_lk}#rconn:2", f"{Lk}#lconn:1")
    s.conn(f"{Lk}#rconn:1", f"{isen_lm}#lconn:1", f"{tr}#lconn:1")                   # t1
    s.conn(f"{isen_lm}#rconn:2", f"{Lm}#lconn:1")
    s.conn(f"{tr}#rconn:1", f"{isen_s}#lconn:1")                                     # secondary dot
    s.conn(f"{isen_s}#rconn:2", f"{vsen_cd}#lconn:1", f"{S5}#{S_}", f"{S6}#{D_}")     # c
    s.conn(f"{tr}#rconn:2", f"{vsen_cd}#rconn:2", f"{S3}#{S_}", f"{S4}#{D_}")          # d
    s.conn(f"{S5}#{D_}", f"{S3}#{D_}", f"{C3}#lconn:1", f"{vsen_dc}#lconn:1",
           f"{isen_ld}#lconn:1")                                                     # DC+
    s.conn(f"{S6}#{S_}", f"{S4}#{S_}", f"{C3}#rconn:1", f"{vsen_dc}#rconn:2", f"{R_base}#rconn:1",
           f"{R_step}#rconn:1", f"{ref2}#lconn:1")                                   # DC-
    s.conn(f"{isen_ld}#rconn:2", f"{R_base}#lconn:1", f"{ld_sw}#lconn:1")             # load
    s.conn(f"{ld_sw}#rconn:2", f"{R_step}#lconn:1")

    # ---- measurements -> bus meas
    meas = [("iac", isen_ac, "A"), ("vac", vsen_ac, "V"), ("vab", vsen_ab, "V"), ("iLk", isen_lk, "A"),
            ("iLm", isen_lm, "A"), ("vcd", vsen_cd, "V"), ("is", isen_s, "A"), ("vdc", vsen_dc, "V"),
            ("iload", isen_ld, "A"), ("vC2", vsen_c2, "V")]
    bc = s.bus_creator(len(meas), pos(1880, 700, 5, 30 * len(meas)), name="meas_bus", out_name="meas")
    for k, (nm, sen, unit) in enumerate(meas):
        y = 700 + 30 * k + 7
        cv = s.ps2sl(f"{nm}_ps", pos(1800, y, 15, 16), unit)
        s.conn(f"{sen}#rconn:1", f"{cv}#lconn:1")
        s.sig(f"{cv}#out:1", f"{bc}#in:{k + 1}", name=nm)
    mo = s.outport("meas", 1, pos(1940, 693 + 15 * len(meas), 30, 14))
    s.sig(f"{bc}#out:1", f"{mo}#in:1", name="meas")
    root.subsystem("power_stage", pos(620, 220, 220, 160), {"in": 3, "out": 1}, s, sid=ps_sid)

    # ================================================================== control (masked)
    ct_sid = sids()
    c = S.System(sids, location="[100, 100, 900, 500]")
    vac_in = c.inport("vac", 1, pos(30, 93, 30, 14))
    vdc_in = c.inport("vdc", 2, pos(30, 173, 30, 14))
    ud1 = unit_delay(c, "vac_delay", pos(110, 82, 40, 36), "0", "pc.Tc")
    ud2 = unit_delay(c, "vdc_delay", pos(110, 162, 40, 36), "pc.vdc0", "pc.Tc")
    mf = mlf(c, "ssdab_control", pos(220, 70, 200, 140), "control/ssdab_control", "ssdab_control.m",
             [("vac", "1"), ("vdc", "1")], [("m", "[4 1]"), ("clog", "[11 1]")], ["pc"], "pc.Tc")
    om = c.outport("m", 1, pos(500, 98, 30, 14))
    oc = c.outport("clog", 2, pos(500, 168, 30, 14))
    c.sig(f"{vac_in}#out:1", f"{ud1}#in:1", name="vac")
    c.sig(f"{vdc_in}#out:1", f"{ud2}#in:1", name="vdc")
    c.sig(f"{ud1}#out:1", f"{mf}#in:1", name="vac_s")
    c.sig(f"{ud2}#out:1", f"{mf}#in:2", name="vdc_s")
    c.sig(f"{mf}#out:1", f"{om}#in:1", name="m")
    c.sig(f"{mf}#out:2", f"{oc}#in:1", name="clog")
    ct_mask = S.mask_xml(
        "single-stage DAB AC/DC control",
        "Control of the single-stage DAB AC/DC converter (Sha, Zhang, Zhang, IEEE TPEL 2021): SOGI PLL, "
        "100 Hz notch + PI voltage loop -> A, real-time phase shifts x and y (mode 1 / mode 2), polarity "
        "and zero-crossing block. Discrete at pc.Tc; the inputs pass through a unit delay (one control "
        "period of ADC and computation delay).\n\nOutputs: m = [x; y; pol; en] to the PWM, "
        "clog = [A; x; y; mode; iref; vdc_f; vamp; theta; w; pol; en].\n\n"
        "Code: tools/mfcn_src/ssdab_control.m of the model folder.",
        [("pc", "Control parameters (numeric struct)", "param.ctrl.mlf")], [("Parameters", ["pc"])],
        icon="disp('control')")
    root.subsystem("control", pos(620, 470, 220, 90), {"in": 2, "out": 2}, c, mask_xml=ct_mask, sid=ct_sid)

    # ================================================================== pwm (masked)
    pw_sid = sids()
    w = S.System(sids, location="[100, 100, 700, 400]")
    m_in = w.inport("m", 1, pos(30, 103, 30, 14))
    mfp = mlf(w, "ssdab_pwm", pos(130, 70, 180, 80), "pwm/ssdab_pwm", "ssdab_pwm.m",
              [("m", "[4 1]")], [("g", "[8 1]")], ["pp"], "pp.tc")
    og = w.outport("g", 1, pos(400, 103, 30, 14))
    w.sig(f"{m_in}#out:1", f"{mfp}#in:1", name="m")
    w.sig(f"{mfp}#out:1", f"{og}#in:1", name="g")
    pw_mask = S.mask_xml(
        "single-stage DAB AC/DC PWM",
        "Gate signals [S1a; S1b; S2a; S2b; S3; S4; S5; S6] of the single-stage DAB AC/DC converter, with "
        "dead time, discrete at pp.tc (the step of the power-stage solver). x, y, pol and en are latched "
        "at the start of each switching period.\n\nCode: tools/mfcn_src/ssdab_pwm.m of the model folder.",
        [("pp", "PWM parameters (numeric struct)", "param.pwm")], [("Parameters", ["pp"])],
        icon="disp('PWM')")
    root.subsystem("pwm", pos(320, 200, 160, 60), {"in": 1, "out": 1}, w, mask_xml=pw_mask, sid=pw_sid)

    # ================================================================== root level
    sine = root.sine("grid_voltage", "param.grid.V1", "param.grid.w0", "0", pos(320, 300, 40, 40))
    st_on = step(root, "load_on", pos(320, 360, 40, 40), "param.load.t_on")
    st_off = step(root, "load_off", pos(320, 420, 40, 40), "param.load.t_off")
    ldsum = root.sum("load_cmd", "+-", pos(410, 380, 30, 40))
    root.sig(f"{st_on}#out:1", f"{ldsum}#in:1")
    root.sig(f"{st_off}#out:1", f"{ldsum}#in:2")
    root.sig(f"{ldsum}#out:1", f"{ps_sid}#in:3", name="load_cmd")

    sel_names = ["iac", "vac", "vab", "iLk", "iLm", "vcd", "is", "vdc", "iload", "vC2"]
    bsel = root.bus_selector(sel_names, pos(920, 200, 5, 30 * len(sel_names)))
    root.sig(f"{ps_sid}#out:1", f"{bsel}#in:1", name="meas")
    o = {n: f"{bsel}#out:{k + 1}" for k, n in enumerate(sel_names)}

    root.sig(f"{ct_sid}#out:1", f"{pw_sid}#in:1", name="m")
    cdem = demux(root, "clog", pos(900, 475, 5, 330), 11)
    root.sig(f"{ct_sid}#out:2", f"{cdem}#in:1", name="clog")
    cl = ["A", "x", "y", "mode", "iref", "vdc_f", "vamp", "theta", "w", "pol", "en"]
    c_out = {n: f"{cdem}#out:{k + 1}" for k, n in enumerate(cl)}

    # logging
    slow = [("vg", f"{sine}#out:1"), ("iac", o["iac"]), ("vac", o["vac"]), ("vdc", o["vdc"]),
            ("iload", o["iload"]), ("vC2", o["vC2"])] + [(n, c_out[n]) for n in cl]
    fast = [("vab", o["vab"]), ("iLk", o["iLk"]), ("iLm", o["iLm"]), ("vcd", o["vcd"]), ("is", o["is"]),
            ("vac", o["vac"]), ("g", f"{pw_sid}#out:1")]
    mx_s = root.mux(len(slow), pos(1150, 520, 5, 20 * len(slow)), name="log_slow_mux")
    mx_f = root.mux(len(fast), pos(1150, 120, 5, 30 * len(fast)), name="log_fast_mux")
    tw_s = to_ws(root, "log_slow", "log_slow", pos(1220, 660, 90, 30), "param.sim.t_log")
    tw_f = to_ws(root, "log_fast", "log_fast", pos(1220, 210, 90, 30), "param.sim.tc", "param.sim.n_fast")
    root.sig(f"{mx_s}#out:1", f"{tw_s}#in:1", name="log_slow")
    root.sig(f"{mx_f}#out:1", f"{tw_f}#in:1", name="log_fast")

    # scopes
    sc_grid = root.scope("scope_grid", 3, pos(1400, 40, 40, 60))
    sc_dc = root.scope("scope_dc", 3, pos(1400, 140, 40, 60))
    sc_mod = root.scope("scope_modulation", 3, pos(1400, 240, 40, 60))
    sc_hf = root.scope("scope_hf", 3, pos(1400, 340, 40, 60))

    # fan-out of each source: logging + scopes + control
    dst = {}

    def add(src, d):
        dst.setdefault(src, []).append(d)

    for k, (_, src) in enumerate(slow):
        add(src, f"{mx_s}#in:{k + 1}")
    for k, (_, src) in enumerate(fast):
        add(src, f"{mx_f}#in:{k + 1}")
    for k, src in enumerate((f"{sine}#out:1", o["iac"], o["vac"])):
        add(src, f"{sc_grid}#in:{k + 1}")
    for k, src in enumerate((o["vdc"], c_out["vdc_f"], c_out["A"])):
        add(src, f"{sc_dc}#in:{k + 1}")
    for k, src in enumerate((c_out["x"], c_out["y"], c_out["mode"])):
        add(src, f"{sc_mod}#in:{k + 1}")
    for k, src in enumerate((o["vab"], o["vcd"], o["iLk"])):
        add(src, f"{sc_hf}#in:{k + 1}")
    add(f"{sine}#out:1", f"{ps_sid}#in:1")
    add(f"{pw_sid}#out:1", f"{ps_sid}#in:2")
    add(o["vac"], f"{ct_sid}#in:1")
    add(o["vdc"], f"{ct_sid}#in:2")
    names = {f"{sine}#out:1": "vg", f"{pw_sid}#out:1": "g"}
    names.update({v: k for k, v in o.items()})
    names.update({v: k for k, v in c_out.items()})
    for src, dl in dst.items():
        root.sig(src, dl, name=names.get(src))

    # unused control outputs: none (all 11 logged); unused meas: none
    desc = ("Single-stage DAB AC/DC converter, 220 V 50 Hz to 60 V, 1 kW, 100 kHz (Sha, Zhang, Zhang, IEEE "
            "TPEL 36(9), 2021). Run init_model.m first. Generated by tools/generate_model.py.")
    tmp = out_path + ".tmp"
    S.write_slx(tmp, root, False, MODEL,
                solver_xml=S.solver_model("param.sim.simlength", "param.sim.tc"),
                dataio_xml=S.DATAIO_MODEL, description=desc)
    add_stateflow(tmp, out_path, charts)
    os.remove(tmp)
    return out_path, charts


def add_stateflow(src, dst, charts):
    """Copy the .slx written by slxlib and add the Stateflow parts of the MATLAB Function blocks.
    Ids as Simulink numbers them: machine, then each chart followed by its objects (state,
    transition, junction, data) and its instance, the target last."""
    machine_id = 100            # chart ids above every SSID inside a chart
    nxt = machine_id + 1
    parts, inst = {}, []
    for chart_name, fnum, fname, script, data, ts in charts:
        cid = nxt
        iid = cid + 3 + len(data) + 1
        nxt = iid + 1
        parts[f"simulink/stateflow/chart_{cid}.xml"] = chart_xml(cid, chart_name, fnum, fname, script, data, ts)
        inst.append((cid, iid, chart_name))
    target_id = nxt
    parts["simulink/stateflow/machine.xml"] = machine_xml(machine_id, target_id, inst)
    machine_rels = REL_HEAD + "".join(
        f'  <Relationship Id="chart_{cid}" Target="chart_{cid}.xml" '
        'Type="http://schemas.mathworks.com/simulinkModel/2018/relationships/stateflowMachine"/>\n'
        for cid, _, _ in inst) + "</Relationships>\n"
    zin = zipfile.ZipFile(src)
    with zipfile.ZipFile(dst, "w") as zout:
        for info in zin.infolist():
            data = zin.read(info.filename)
            if info.filename == "[Content_Types].xml":
                t = data.decode()
                add = "".join(
                    f'  <Override ContentType="application/vnd.mathworks.stateflow.chart+xml" '
                    f'PartName="/simulink/stateflow/chart_{cid}.xml"/>\n' for cid, _, _ in inst)
                add += ('  <Override ContentType="application/vnd.mathworks.stateflow.machine+xml" '
                        'PartName="/simulink/stateflow/machine.xml"/>\n')
                t = t.replace('  <Override ContentType="application/vnd.mathworks.simulink.mdl+xml" '
                              'PartName="/simulink/systems/system_root.xml"/>\n',
                              add + '  <Override ContentType="application/vnd.mathworks.simulink.mdl+xml" '
                              'PartName="/simulink/systems/system_root.xml"/>\n')
                data = t.encode()
            elif info.filename == "simulink/_rels/blockdiagram.xml.rels":
                t = data.decode()
                t = t.replace('  <Relationship Id="system_root"',
                              '  <Relationship Id="stateflow_machine" Target="stateflow/machine.xml" '
                              'Type="http://schemas.mathworks.com/simulinkModel/2014/relationships/'
                              'stateflowMachine"/>\n  <Relationship Id="system_root"')
                data = t.encode()
            zi = zipfile.ZipInfo(info.filename, date_time=(1980, 1, 1, 0, 0, 0))
            zi.compress_type = info.compress_type
            zi.external_attr = 0
            zout.writestr(zi, data)
        for name, text in parts.items():
            zi = zipfile.ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
            zi.compress_type = zipfile.ZIP_STORED
            zi.external_attr = 0
            zout.writestr(zi, text.encode("utf-8"))
        zi = zipfile.ZipInfo("simulink/stateflow/_rels/machine.xml.rels", date_time=(1980, 1, 1, 0, 0, 0))
        zi.compress_type = zipfile.ZIP_DEFLATED
        zi.external_attr = 0
        zout.writestr(zi, machine_rels.encode())


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--lib", help="folder of the pwr-control/library clone")
    ap.add_argument("--out", default=os.path.join(MODEL_DIR, MODEL + ".slx"))
    a = ap.parse_args()
    path, charts = build(find_library(a.lib), a.out)
    print("written", os.path.relpath(path, MODEL_DIR), "with", len(charts), "MATLAB Function blocks")


if __name__ == "__main__":
    main()
