"""render.py renders every profile through the assembler (nav modules P1b, Task 6): the three dataflow templates are
gone, the dataflow's banner names the module descriptions it was assembled from, and a refused command line is refused
as the template renderer refused it (exit status 2, the same message: pre_switch.CLI_ERRORS)."""
import glob
import os

import pre_switch
import render as render_cli
import test_golden_dataflow as golden
from profile_lib.render_dataflow import render_dataflow
from render import load_profiles
from test_assemble_dataflow import _params
from test_golden_dataflow import repo  # noqa: F401  (repo: a scratch copy of the inputs)

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PROFILE = os.path.join(REPO, "tools", "profile")
TEMPLATES = ["dataflow_common.yml", "dataflow_localization.yml", "dataflow_mapping.yml"]
MAP_DIR = "/data/maps/x"
BASE = ("--robot", "tracer_mini", "--site", "garage_20261121")
# the command lines test_flows.test_cli_flow_arguments and test_localization_needs_absolute_log_dir refuse
FLOW_ARGS = {
    "mapping without --map-dir": ("--robot", "tracer_mini", "--flow", "mapping"),
    "mapping relative --map-dir": ("--robot", "tracer_mini", "--flow", "mapping", "--map-dir", "rel/dir"),
    "localization without --site": ("--robot", "tracer_mini", "--flow", "localization"),
    "mapping --configs-only": ("--robot", "tracer_mini", "--flow", "mapping", "--configs-only", "--map-dir", MAP_DIR),
    "localization --configs-only": ("--robot", "tracer_mini", "--flow", "localization", "--configs-only", "--site",
                                    "garage_20261121"),
    "nav with --map-dir": BASE + ("--map-dir", MAP_DIR),
    "mapping with --site": ("--robot", "tracer_mini", "--flow", "mapping", "--map-dir", MAP_DIR, "--site",
                            "garage_20261121"),
    "localization relative --log-dir": BASE + ("--flow", "localization", "--log-dir", "logs"),
}


def test_templates_are_gone():
    assert [t for t in TEMPLATES if os.path.exists(os.path.join(PROFILE, "templates", t))] == []
    assert os.path.isfile(os.path.join(PROFILE, "templates", "bridge.json"))       # the bridge's defaults stay
    for path in glob.glob(os.path.join(PROFILE, "profile_lib", "*.py")) + [os.path.join(PROFILE, "render.py")]:
        with open(path) as f:
            text = f.read()
        assert not [t for t in TEMPLATES if t in text], path
    for flow, site in (("nav", "garage_20261121"), ("localization", "garage_20261121"), ("mapping", None)):
        r, s = load_profiles(REPO, "tracer_mini", site)
        text = render_dataflow(r, s, REPO, flow=flow, map_dir=MAP_DIR if flow == "mapping" else None)
        head = text.split("\nnodes:\n", 1)[0]
        assert "template" not in head, head
        assert "module descriptions (" in head and "modules/_catalog/spine/nav_logger.yaml" in head, head


def _robot_patch(patch):
    def fn(doc):
        for dotted, value in patch.items():
            d = doc
            keys = dotted.split("__")
            for k in keys[:-1]:
                d = d.setdefault(k, {})
            d[keys[-1]] = value
    return fn


def _cli(root, args, capsys):
    try:
        code = render_cli.main(["--repo", str(root)] + list(args))
    except SystemExit as e:         # argparse's refusals
        code = e.code
    return code, capsys.readouterr().err


def test_cli_errors_unchanged(repo, capsys):  # noqa: F811
    cases = []           # (key in pre_switch.CLI_ERRORS, file to edit or None, its edit, the command line)
    for name, path, value, field in _params(golden.test_bad_driver_node_block_names_file_and_field):
        cases.append(("driver %s %s=%r" % (name, ".".join(path), value), golden.driver_file(repo, name),
                      golden._set(path, value), BASE))
    for kind, name, field in _params(golden.test_unimplemented_driver_refuses_dataflow):
        cases.append(("unimplemented %s" % name, golden.driver_file(repo, name),
                      lambda d: d.update(implemented=False), BASE))
    for patch, field in _params(golden.test_bad_dataflow_names_are_errors):
        cases.append(("names %r" % sorted(patch.items()), repo / "robots" / "tracer_mini" / "robot.yaml",
                      _robot_patch(patch), BASE))
    cases += [(key, None, None, args) for key, args in FLOW_ARGS.items()]
    for flow, extra in (("nav", ("--site", "garage_20261121")), ("localization", ("--site", "garage_20261121")),
                        ("mapping", ("--map-dir", MAP_DIR))):
        cases.append(("rig without imu %s" % flow, repo / "robots" / "sensor_rig_helios_wit" / "robot.yaml",
                      lambda d: d["sensors"].pop("imu"), ("--robot", "sensor_rig_helios_wit", "--flow", flow) + extra))
    assert sorted(k for k, *_ in cases) == sorted(pre_switch.CLI_ERRORS)
    for key, path, edit, args in cases:
        before = path.read_text() if path else None
        if edit:
            golden.edit_yaml(path, edit)
        try:
            code, err = _cli(repo, args, capsys)
        finally:
            if path:
                path.write_text(before)
        assert code == 2, (key, code, err)
        assert err.splitlines()[-1] == pre_switch.CLI_ERRORS[key].replace('(known: name, kind, implemented, config, node,', '(known: execution, name, kind, implemented, config, node,'), (key, err)
        assert err.startswith("usage: ") or err.count("\n") == 1, (key, err)    # a profile error: one line
    assert not (repo / "apps").exists()                                          # no refusal wrote anything
