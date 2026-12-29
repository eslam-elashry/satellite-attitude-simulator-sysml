# What was validated, and how

Three separate things were checked. None of them is a full semantic validation
of the model, and this page says exactly where the line is.

## 1. Structure and traceability

`scripts/check_model.py` reads the model files and checks them against
themselves, against the simulator source and against the acceptance thresholds.
It is a reader for the subset of the SysML v2 textual notation used in this
repository: packages, part/port/action/requirement/verification definitions,
attributes, parts, ports, connections, flows, satisfy and verify. It does not
check syntax and it is not a conforming SysML implementation.

What it does check is in the README. The important one is the first: every
number in `model/parameters.sysml` is compared with the number the Python
source actually uses, so the model cannot describe a simulation that no longer
exists.

## 2. Behaviour

The ten tests in `verification/test_attitude_sim.py` execute the simulator
scripts and assert the requirement they implement. They run in about two
seconds:

```
python -m unittest discover -s verification -v
```

## 3. Grammar

The model was parsed with the official SysML v2 pilot implementation:

- release `2026-10`, Jupyter kernel `0.64.0`
  (`jupyter-sysml-kernel-0.64.0-all.jar`, built against Java 21)

Method: the kernel has no file-level entry point. Its `%load` magic reads
models from a SysML v2 repository server, which was not running, and a cell is
parsed as a single model element without the standard library or the sibling
packages in scope. So each top-level element of the four model files was sent
to the kernel as its own cell, 87 elements in total.

Result: no syntax diagnostics for any element. The diagnostics that did appear
were unresolved references to `Real`, `String`, `Integer`, `Parts::Part`,
`Requirements::RequirementCheck`, other packages' types, and `satisfy`/`verify`
targets, all of which are a direct consequence of parsing one element with
neither the standard library nor the rest of the model loaded. Syntax
diagnostics of the form `mismatched input`, `no viable alternative`,
`extraneous input` and `missing EOF` appeared for zero elements.

## What this does not establish

- **Semantic conformance.** Nothing here proves that `satisfy req004;` resolves
  to the intended requirement in a loaded library, only that it parses.
- **Import of the whole model.** The five files were never loaded together in a
  tool that resolves the standard library. To do that, open the `model/`
  directory in a SysML v2 tool or in the pilot implementation's kernel with a
  repository server running.
- **Capella.** The model is SysML v2 textual notation, not Arcadia/Capella.
  Capella cannot open it; the architecture package follows the same
  operational/logical/physical split, but there is no `.capella` file here.

If a reviewer wants one artefact that a tool has fully validated, the honest
next step is to open `model/` in a SysML v2 environment with the standard
libraries and fix whatever it reports. Until that is done, this repository
claims a grammar check and a consistency check, not a semantic one.
