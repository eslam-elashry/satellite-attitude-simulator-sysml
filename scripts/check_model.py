#!/usr/bin/env python3
"""Check the SysML model against itself and against the Python it describes.

The model in ../model is written in the SysML v2 textual notation. This script
is not a SysML tool: it reads the subset of the notation used here, so the model
can be checked in CI without installing a modelling tool. It enforces:

  1. every parameter in the model matches the value in the simulator source
  2. every implementation reference points at code that exists
  3. every requirement has a unique id, a verification case and a satisfier
  4. every verification case points at a test that exists
  5. every connection joins two ports that are declared and of the same type
  6. the acceptance thresholds in verification/acceptance.py match the model

It also writes docs/verification-matrix.md.

Usage:
    python scripts/check_model.py [--simulator PATH] [--no-matrix]

Exit status is 1 if any check fails.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MODEL_DIR = ROOT / "model"
TEST_FILE = ROOT / "verification" / "test_attitude_sim.py"
ACCEPTANCE_FILE = ROOT / "verification" / "acceptance.py"
MATRIX_FILE = ROOT / "docs" / "verification-matrix.md"

MODEL_FILES = [
    "parameters.sysml",
    "architecture.sysml",
    "requirements.sysml",
    "verification.sysml",
    "attitude_simulator.sysml",
]

PACKAGE_FILES = {
    "AttitudeSimulatorParameters": "parameters.sysml",
    "AttitudeSimulatorArchitecture": "architecture.sysml",
    "AttitudeSimulatorRequirements": "requirements.sysml",
    "AttitudeSimulatorVerification": "verification.sysml",
    "AttitudeSimulator": "attitude_simulator.sysml",
}


# --------------------------------------------------------------------------
# Reading the SysML subset
# --------------------------------------------------------------------------

def strip_line_comments(text):
    """Remove // comments, leaving /* */ blocks (the doc strings) alone."""
    out = []
    i = 0
    in_block = False
    while i < len(text):
        if not in_block and text.startswith("/*", i):
            in_block = True
            out.append("/*")
            i += 2
            continue
        if in_block and text.startswith("*/", i):
            in_block = False
            out.append("*/")
            i += 2
            continue
        if not in_block and text.startswith("//", i):
            j = text.find("\n", i)
            i = len(text) if j < 0 else j
            continue
        out.append(text[i])
        i += 1
    return "".join(out)


def split_members(body):
    """Split a block body into its members: brace blocks and ';' statements.

    Block comments and string literals are copied whole, so a ';' inside either
    of them does not end a member.
    """
    members = []
    buf = ""
    depth = 0
    i = 0
    while i < len(body):
        if body.startswith("/*", i):
            j = body.find("*/", i)
            j = len(body) if j < 0 else j + 2
            chunk = body[i:j]
            if depth == 0:
                # A block comment is a member of its own when it follows a
                # keyword such as doc, and is dropped when it stands alone.
                if buf.strip():
                    members.append((buf + chunk).strip())
                buf = ""
            else:
                buf += chunk
            i = j
            continue
        if body[i] == '"':
            j = body.find('"', i + 1)
            j = len(body) if j < 0 else j + 1
            buf += body[i:j]
            i = j
            continue
        ch = body[i]
        buf += ch
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                members.append(buf.strip())
                buf = ""
        elif ch == ";" and depth == 0:
            members.append(buf.strip())
            buf = ""
        i += 1
    if buf.strip():
        members.append(buf.strip())
    return [m for m in members if m]


DECLARATIONS = [
    ("package", r"package\s+(\w+)\s*\{"),
    ("portdef", r"port\s+def\s+(\w+)\s*\{"),
    ("partdef", r"part\s+def\s+(\w+)\s*\{"),
    ("actiondef", r"action\s+def\s+(\w+)\s*\{"),
    ("reqdef", r"requirement\s+def\s+(\w+)\s*\{"),
    ("vcdef", r"verification\s+def\s+(\w+)\s*\{"),
    ("objective", r"objective\s*\{"),
    ("part", r"part\s+(\w+)\s*:\s*([\w:]+)\s*;"),
    ("port", r"port\s+(\w+)\s*:\s*([\w:]+)\s*;"),
    ("action", r"action\s+(\w+)\s*:\s*([\w:]+)\s*;"),
    ("req", r"requirement\s+(\w+)\s*:\s*([\w:]+)\s*;"),
    ("subject", r"subject\s+(\w+)\s*:\s*([\w:]+)\s*;"),
    ("attr", r'attribute\s+(\w+)\s*:\s*([\w\[\]]+)\s*=\s*("(?:[^"]*)"|[^;]*?)\s*;'),
    ("connection", r"connection\s+(\w+)\s+connect\s+([\w.]+)\s+to\s+([\w.]+)\s*;"),
    ("satisfy", r"satisfy\s+([\w:]+)\s*;"),
    ("verify", r"verify\s+([\w:]+)\s*;"),
    ("flow", r"flow\s+from\s+([\w.]+)\s+to\s+([\w.]+)\s*;"),
    ("direction", r"(inout|in|out)\s+(\w+)\s*:\s*([\w\[\]]+)\s*;"),
]

BLOCK_KINDS = {"package", "portdef", "partdef", "actiondef", "reqdef", "vcdef", "objective"}


class Element:
    def __init__(self, kind):
        self.kind = kind
        self.name = None
        self.type = None
        self.value = None
        self.doc = None
        self.members = []

    def of(self, kind):
        return [m for m in self.members if m.kind == kind]

    def attr(self, name, default=None):
        for m in self.of("attr"):
            if m.name == name:
                return m.value
        return default

    def attrs(self):
        return {m.name: m.value for m in self.of("attr")}


def parse_one(text):
    t = text.strip()
    if not t or t.startswith("import"):
        return None
    m = re.match(r"doc\s*/\*(.*)\*/\s*$", t, re.S)
    if m:
        e = Element("doc")
        e.doc = " ".join(m.group(1).split())
        return e

    for kind, pattern in DECLARATIONS:
        m = re.match(pattern, t, re.S)
        if not m:
            continue
        e = Element(kind)
        groups = m.groups()
        if kind in BLOCK_KINDS:
            e.name = groups[0] if groups else None
            body = t[t.index("{") + 1: t.rindex("}")]
            e.members = parse_members(body)
            for member in e.members:
                if member.kind == "doc" and not e.doc:
                    e.doc = member.doc
        elif kind in ("part", "port", "action", "req", "subject"):
            e.name, e.type = groups[0], groups[1]
        elif kind == "attr":
            e.name, e.type, e.value = groups[0], groups[1], groups[2].strip()
        elif kind == "connection":
            e.name, e.value = groups[0], (groups[1], groups[2])
        elif kind in ("satisfy", "verify"):
            e.name = groups[0]
        elif kind == "flow":
            e.value = (groups[0], groups[1])
        elif kind == "direction":
            e.value, e.name, e.type = groups[0], groups[1], groups[2]
        return e

    e = Element("unknown")
    e.name = " ".join(t.split())[:80]
    return e


def parse_members(body):
    out = []
    for member in split_members(body):
        parsed = parse_one(member)
        if parsed is not None:
            out.append(parsed)
    return out


def unquote(value):
    if value is None:
        return None
    v = value.strip()
    if len(v) >= 2 and v[0] == '"' and v[-1] == '"':
        return v[1:-1]
    return v


def as_number(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


class Model:
    def __init__(self):
        self.params = {}        # name -> float or int
        self.reqdefs = {}       # def name -> Element
        self.reqs = {}          # usage name -> def name
        self.vcs = {}           # case name -> Element
        self.partdefs = {}      # part def name -> Element
        self.portdefs = {}      # port def name -> Element
        self.actiondefs = {}    # action def name -> Element
        self.unknown = []       # (file, text) of unparsed members

    def requirement_ids(self):
        return {name: unquote(d.attr("reqId")) for name, d in self.reqdefs.items()}


def load_model(model_dir=MODEL_DIR):
    model = Model()
    for fname in MODEL_FILES:
        path = model_dir / fname
        if not path.exists():
            raise SystemExit("missing model file: %s" % path)
        text = strip_line_comments(path.read_text())
        package = parse_one(text)
        if package is None or package.kind != "package":
            raise SystemExit("%s does not start with a package" % fname)
        for member in package.members:
            if member.kind == "unknown":
                model.unknown.append((fname, member.name))
            elif member.kind == "reqdef":
                model.reqdefs[member.name] = member
            elif member.kind == "req":
                model.reqs[member.name] = member.type
            elif member.kind == "vcdef":
                model.vcs[member.name] = member
            elif member.kind == "partdef":
                model.partdefs[member.name] = member
            elif member.kind == "portdef":
                model.portdefs[member.name] = member
            elif member.kind == "actiondef":
                model.actiondefs[member.name] = member
            elif member.kind == "attr" and package.name == "AttitudeSimulatorParameters":
                number = as_number(unquote(member.value))
                model.params[member.name] = number if number is not None else unquote(member.value)
    return model


# --------------------------------------------------------------------------
# Reading the code under verification
# --------------------------------------------------------------------------

def read_source(sim_dir, name):
    path = Path(sim_dir) / name
    if not path.exists():
        return None
    return path.read_text()


def code_values(sim_dir):
    """The numbers the simulator scripts actually use."""
    s1 = read_source(sim_dir, "step1_free_drift.py")
    s2 = read_source(sim_dir, "step2_pd_control.py")
    s3 = read_source(sim_dir, "step3_gyro_noise.py")
    if not (s1 and s2 and s3):
        return None

    def diag(text, var):
        m = re.search(var + r"\s*=\s*np\.diag\(\[([^\]]*)\]\)", text)
        if not m:
            raise ValueError("cannot find %s in source" % var)
        return [float(x) for x in m.group(1).split(",")]

    def array(text, var):
        m = re.search(var + r"\s*=\s*np\.array\(\[([^\]]*)\]\)", text)
        if not m:
            raise ValueError("cannot find %s in source" % var)
        return [float(x) for x in m.group(1).split(",")]

    def number(text, var):
        m = re.search(r"\b" + var + r"\s*=\s*([-\d.]+)", text)
        if not m:
            raise ValueError("cannot find %s in source" % var)
        return float(m.group(1))

    inertia = diag(s1, "I")
    attitude0 = array(s1, "theta")
    rate0 = array(s1, "omega")
    kp = diag(s2, "Kp")
    kd = diag(s2, "Kd")
    bias = array(s3, "gyro_bias")
    step = number(s2, "dt")
    control = number(s2, "t_end")
    drift = number(s1, "t_end")
    seed = re.search(r"default_rng\((\d+)\)", s3)

    return {
        "inertiaRoll": inertia[0],
        "inertiaPitch": inertia[1],
        "inertiaYaw": inertia[2],
        "attitude0Roll": attitude0[0],
        "attitude0Pitch": attitude0[1],
        "attitude0Yaw": attitude0[2],
        "rate0Roll": rate0[0],
        "rate0Pitch": rate0[1],
        "rate0Yaw": rate0[2],
        "kpRoll": kp[0],
        "kpPitch": kp[1],
        "kpYaw": kp[2],
        "kdRoll": kd[0],
        "kdPitch": kd[1],
        "kdYaw": kd[2],
        "torqueLimit": number(s2, "tau_max"),
        "stepSize": step,
        "driftDuration": drift,
        "controlDuration": control,
        "controlSteps": int(round(control / step)),
        "driftSteps": int(round(drift / step)),
        "gyroBiasRoll": bias[0],
        "gyroBiasPitch": bias[1],
        "gyroBiasYaw": bias[2],
        "gyroNoiseStd": number(s3, "gyro_noise_std"),
        "randomSeed": int(seed.group(1)) if seed else None,
    }


ACCEPTANCE_MAP = {
    "inertiaRoll": "INERTIA", "attitude0Roll": "INITIAL_ATTITUDE", "rate0Roll": "INITIAL_RATE",
    "kpRoll": "KP", "kdRoll": "KD", "torqueLimit": "TORQUE_LIMIT", "stepSize": "STEP_SIZE",
    "driftDuration": "DRIFT_DURATION", "controlDuration": "CONTROL_DURATION",
    "controlSteps": "CONTROL_STEPS", "driftSteps": "DRIFT_STEPS",
    "gyroBiasRoll": "GYRO_BIAS", "gyroNoiseStd": "GYRO_NOISE_STD", "randomSeed": "RANDOM_SEED",
    "settlingBand": "SETTLING_BAND", "settlingDeadline": "SETTLING_DEADLINE",
    "overshootLimit": "OVERSHOOT_LIMIT", "overshootFrom": "OVERSHOOT_FROM",
    "finalErrorLimit": "FINAL_ERROR_LIMIT", "driftThreshold": "DRIFT_THRESHOLD",
    "maxPointingError": "MAX_POINTING_ERROR", "minPointingError": "MIN_POINTING_ERROR",
}


def acceptance_values():
    namespace = {}
    exec(compile(ACCEPTANCE_FILE.read_text(), str(ACCEPTANCE_FILE), "exec"), namespace)
    return {k: v for k, v in namespace.items() if k.isupper()}


def test_functions():
    text = TEST_FILE.read_text()
    return set(re.findall(r"def (test_\w+)\(", text))


# --------------------------------------------------------------------------
# Checks
# --------------------------------------------------------------------------

def check_parameters(model, values):
    failures = []
    if values is None:
        return failures, 0
    compared = 0
    for name, expected in values.items():
        if expected is None:
            failures.append("cannot read %s from the simulator source" % name)
            continue
        if name not in model.params:
            failures.append("model has no parameter %s" % name)
            continue
        actual = model.params[name]
        compared += 1
        if isinstance(expected, (int, float)) and isinstance(actual, (int, float)):
            if abs(actual - expected) > 1e-9:
                failures.append(
                    "%s: model says %s, code says %s" % (name, actual, expected)
                )
        elif str(actual) != str(expected):
            failures.append("%s: model says %s, code says %s" % (name, actual, expected))
    return failures, compared


def check_acceptance(model):
    failures = []
    values = acceptance_values()
    for model_name, const_name in ACCEPTANCE_MAP.items():
        if model_name not in model.params:
            failures.append("model has no parameter %s" % model_name)
            continue
        if const_name not in values:
            failures.append("acceptance.py has no constant %s" % const_name)
            continue
        expected = values[const_name]
        actual = model.params[model_name]
        if isinstance(expected, (list, tuple)):
            model_pair = [model.params.get(n) for n in _axis_names(model_name)]
            if any(v is None for v in model_pair):
                failures.append("model is missing an axis of %s" % model_name)
            elif any(abs(a - b) > 1e-9 for a, b in zip(model_pair, expected)):
                failures.append(
                    "%s: model says %s, acceptance.py says %s"
                    % (model_name, model_pair, list(expected))
                )
        elif abs(float(actual) - float(expected)) > 1e-9:
            failures.append(
                "%s: model says %s, acceptance.py says %s" % (model_name, actual, expected)
            )
    return failures


def _axis_names(name):
    stem = name[:-4] if name.endswith("Roll") else name
    if stem != name:
        return [stem + axis for axis in ("Roll", "Pitch", "Yaw")]
    return [name]


def check_implementation_refs(model, sim_dir):
    failures = []
    checked = 0
    for kind, defs in (("part", model.partdefs), ("action", model.actiondefs)):
        for name, element in defs.items():
            ref = unquote(element.attr("implementation"))
            if not ref:
                failures.append("%s %s has no implementation reference" % (kind, name))
                continue
            for chunk in ref.split(";"):
                chunk = chunk.strip()
                if not chunk:
                    continue
                if ":" in chunk:
                    fname, symbols = chunk.split(":", 1)
                else:
                    fname, symbols = chunk, ""
                text = read_source(sim_dir, fname)
                if text is None:
                    failures.append("%s %s points at missing file %s" % (kind, name, fname))
                    continue
                for symbol in [s.strip() for s in symbols.split(",") if s.strip()]:
                    checked += 1
                    if symbol not in text:
                        failures.append(
                            "%s %s: %r not found in %s" % (kind, name, symbol, fname)
                        )
    return failures, checked


def check_requirements(model):
    failures = []
    ids = {}
    for name, element in model.reqdefs.items():
        req_id = unquote(element.attr("reqId"))
        if not req_id:
            failures.append("requirement def %s has no reqId" % name)
            continue
        if req_id in ids:
            failures.append("duplicate requirement id %s" % req_id)
        ids[req_id] = name
        if not element.doc:
            failures.append("requirement %s has no text" % req_id)

    verified = {}
    for case_name, case in model.vcs.items():
        objective = case.of("objective")
        targets = []
        for block in objective:
            targets += [m.name for m in block.of("verify")]
        if not targets:
            failures.append("verification case %s verifies nothing" % case_name)
        for target in targets:
            if target not in model.reqs:
                failures.append(
                    "verification case %s verifies unknown requirement %s" % (case_name, target)
                )
                continue
            verified.setdefault(target, []).append(case_name)

    for usage in model.reqs:
        if usage not in verified:
            failures.append("requirement %s has no verification case" % usage)

    satisfied = {}
    for name, element in model.partdefs.items():
        for sat in element.of("satisfy"):
            satisfied.setdefault(sat.name, []).append(name)
    for usage in model.reqs:
        if usage not in satisfied:
            failures.append("requirement %s is not satisfied by any part" % usage)

    return failures


def check_verification_cases(model):
    failures = []
    tests = test_functions()
    for case_name, case in model.vcs.items():
        method = unquote(case.attr("method"))
        test = unquote(case.attr("test"))
        if not unquote(case.attr("caseId")):
            failures.append("verification case %s has no caseId" % case_name)
        if method not in ("Test", "Inspection", "Analysis", "Demonstration"):
            failures.append("verification case %s has method %r" % (case_name, method))
        if method == "Test":
            if not test:
                failures.append("verification case %s is a test but names none" % case_name)
            elif test not in tests:
                failures.append(
                    "verification case %s points at %s, which is not defined in %s"
                    % (case_name, test, TEST_FILE.name)
                )
    return failures


def check_ports_and_connections(model):
    failures = []
    for name, partdef in model.partdefs.items():
        for port in partdef.of("port"):
            if port.type not in model.portdefs:
                failures.append("%s.%s is typed %s, which is not a port def"
                                % (name, port.name, port.type))

    resolved = 0
    for name, partdef in model.partdefs.items():
        parts = {p.name: p.type for p in partdef.of("part")}
        for connection in partdef.of("connection"):
            ends = []
            for end in connection.value:
                if "." not in end:
                    failures.append("%s: connection %s end %r is not a port reference"
                                    % (name, connection.name, end))
                    break
                part_name, port_name = end.split(".", 1)
                if part_name not in parts:
                    failures.append("%s: connection %s refers to unknown part %r"
                                    % (name, connection.name, part_name))
                    break
                part_type = parts[part_name]
                if part_type not in model.partdefs:
                    failures.append("%s: part %s is typed %s, which is not a part def"
                                    % (name, part_name, part_type))
                    break
                ports = {p.name: p.type for p in model.partdefs[part_type].of("port")}
                if port_name not in ports:
                    failures.append("%s: connection %s refers to %s.%s, but %s has no port %s"
                                    % (name, connection.name, part_name, port_name,
                                       part_type, port_name))
                    break
                ends.append(ports[port_name])
            else:
                if len(set(ends)) != 1:
                    failures.append("%s: connection %s joins %s and %s"
                                    % (name, connection.name, ends[0], ends[1]))
                else:
                    resolved += 1
    return failures, resolved


def check_no_absolute_sensor(model, sim_dir):
    failures = []
    pattern = re.compile(r"(StarTracker|SunSensor|AttitudeEstimator|star_tracker|sun_sensor|attitude_estimator)")
    for path in sorted(MODEL_DIR.glob("*.sysml")):
        for match in pattern.finditer(strip_line_comments(path.read_text())):
            failures.append("%s names %s, but REQ-011 says there is none"
                            % (path.name, match.group(0)))
    for fname in ("step1_free_drift.py", "step2_pd_control.py", "step3_gyro_noise.py"):
        text = read_source(sim_dir, fname) or ""
        for match in pattern.finditer(text):
            failures.append("%s implements %s, but REQ-011 says there is none"
                            % (fname, match.group(0)))
    return failures


# --------------------------------------------------------------------------
# Verification matrix
# --------------------------------------------------------------------------

def first_sentence(text, limit=220):
    if not text:
        return ""
    sentence = text.split(". ")[0].strip()
    if len(sentence) > limit:
        sentence = sentence[:limit - 3].rstrip() + "..."
    return sentence


def write_matrix(model, path=MATRIX_FILE):
    satisfied = {}
    for name, element in model.partdefs.items():
        for sat in element.of("satisfy"):
            satisfied.setdefault(sat.name, []).append(name)

    cases = {}
    for case_name, case in model.vcs.items():
        for block in case.of("objective"):
            for verify in block.of("verify"):
                cases.setdefault(verify.name, []).append(case)

    rows = []
    for usage, defname in model.reqs.items():
        definition = model.reqdefs.get(defname)
        if definition is None:
            continue
        req_id = unquote(definition.attr("reqId")) or ""
        rows.append((
            req_id,
            usage,
            first_sentence(definition.doc),
            ", ".join(sorted(satisfied.get(usage, []))) or "-",
            ", ".join(sorted(unquote(c.attr("caseId")) or "?" for c in cases.get(usage, []))) or "-",
            ", ".join(sorted({unquote(c.attr("method")) or "?" for c in cases.get(usage, [])})) or "-",
            ", ".join(sorted({unquote(c.attr("test")) or "inspection"
                              for c in cases.get(usage, [])})) or "-",
        ))
    rows.sort()

    lines = [
        "# Verification matrix",
        "",
        "Generated by `scripts/check_model.py` from `model/`. Do not edit by hand.",
        "",
        "| Requirement | Usage | Text | Satisfied by | Case | Method | Test |",
        "| --- | --- | --- | --- | --- | --- | --- |",
    ]
    for row in rows:
        lines.append("| " + " | ".join(cell.replace("|", "/") for cell in row) + " |")

    lines += [
        "",
        "%d requirements, %d verification cases, %d part definitions, %d parameters."
        % (len(rows), len(model.vcs), len(model.partdefs), len(model.params)),
        "",
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines))
    return len(rows)


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simulator", default=os.environ.get("SIMULATOR_PATH"),
                        help="path to the satellite-attitude-simulator checkout")
    parser.add_argument("--no-matrix", action="store_true",
                        help="do not rewrite docs/verification-matrix.md")
    args = parser.parse_args(argv)

    sim_dir = Path(args.simulator) if args.simulator else ROOT.parent / "satellite-attitude-simulator"

    model = load_model()
    results = []

    def record(label, failures, extra=""):
        ok = not failures
        results.append(ok)
        print(("PASS  " if ok else "FAIL  ") + label + ((" " + extra) if extra else ""))
        for failure in failures:
            print("      - " + failure)

    if model.unknown:
        record("every model member is understood", ["unparsed member in %s: %s" % item
                                                    for item in model.unknown])

    values = code_values(sim_dir) if Path(sim_dir).exists() else None
    if values is None:
        print("SKIP  simulator source not found at %s (set --simulator or SIMULATOR_PATH)"
              % sim_dir)
    else:
        failures, compared = check_parameters(model, values)
        record("parameters match the simulator source", failures, "(%d values)" % compared)

    record("acceptance thresholds match the model", check_acceptance(model))

    if values is None:
        print("SKIP  implementation references (no simulator source)")
    else:
        failures, checked = check_implementation_refs(model, sim_dir)
        record("implementation references resolve to code", failures,
               "(%d symbols)" % checked)

    record("requirements are complete and traced", check_requirements(model))
    record("verification cases point at real tests", check_verification_cases(model))

    failures, resolved = check_ports_and_connections(model)
    record("connections join declared ports of one type", failures,
           "(%d connections)" % resolved)

    record("no absolute attitude sensor is modelled", check_no_absolute_sensor(model, sim_dir))

    if not args.no_matrix:
        rows = write_matrix(model)
        print("      wrote %s (%d requirements)" % (MATRIX_FILE.relative_to(ROOT), rows))

    print()
    if all(results):
        print("model check passed: %d checks" % len(results))
        return 0
    print("model check failed: %d of %d checks" % (results.count(False), len(results)))
    return 1


if __name__ == "__main__":
    sys.exit(main())
