"""new_kit.py --package: scaffold a robot package outside the Dora Nav tree (R2, plan
docs/superpowers/plans/2026-11-30-r2-package-tooling.md; docs/INTEGRATION.md section 9).

A new package (the directory is missing or empty) gets everything a package needs, laid out like the tree:
  dora_nav_package.yaml                 manifest in this Dora Nav's format (package_manifest), requires = its
                                        interface versions (">=X.Y,<X+1", contracts/versions.yaml) and the sensor
                                        formats of the chosen lidar / IMU, verified: [], provides
  robots/<robot>/robot.yaml, kit.yaml   as new_kit.py writes them in the tree (every physical value TODO)
  robots/_drivers/<driver>.yaml         paths relative to the package, implemented: false, double.bind TODO
  sites/<site>/site.yaml                placeholder (TODO map, start pose, goals)
  the adapter                           --lang python (default): <py package>/core.py (the contract logic, complete),
                                        link.py (the base's protocol: TODO), chassis_node.py (the dora node), double/,
                                        config/, nodes/*.py, pyproject.toml, tests/test_core.py;
                                        --lang cpp: CMakeLists.txt, src/<driver>_{core,link,node}, tests/, config/,
                                        double/, third_party/dora_nav/chassis_contract.hpp (a copy of contracts/cpp)
  tests/test_package_files.py, README.md, .gitignore
The templates are in tools/conformance/templates/package/{common,python,cpp}/ (@TOKEN@ placeholders, also in paths).
An existing package (it has a manifest) gets only another robot (and a site): its chassis driver must already exist
(--driver, in the package or in Dora Nav); a second adapter in one package is not scaffolded. Nothing is overwritten:
when any target exists nothing is written (exit 2)."""
import json
import os
import re

import yaml

from conflib.kit import EVENTS
from conflib.report import EnvError

HERE = os.path.dirname(os.path.abspath(__file__))
TEMPLATES = os.path.join(HERE, "templates", "package")
CORE = os.path.dirname(os.path.dirname(HERE))
MANIFEST = "dora_nav_package.yaml"
LANGS = ("python", "cpp")
PACKAGE_RE = re.compile(r"[A-Za-z][A-Za-z0-9_.-]*")
CONTRACT_HEADER = os.path.join("contracts", "cpp", "include", "dora_nav", "chassis_contract.hpp")
DOTFILES = {"gitignore": ".gitignore"}   # template names that are dotfiles in the package

CONVERSION = {"ackermann": "steer = atan(wheelbase * w / v) capped at max_steering_angle, v in [-max_reverse, max_v], "
                           "|v| ~ 0 -> no motion",
              "differential": "v in [-max_reverse, max_v], |w| <= max_w"}
X_MEANING = {"ackermann": "the steering angle, rad, the centre (bicycle) angle: convert it to the angle the base "
                          "takes, e.g. the inner wheel's",
             "differential": "the yaw rate w, rad/s"}
FROM_PROFILE = {"ackermann": ("max_v: kinematics.max_linear", "max_reverse: kinematics.max_reverse",
                              "wheelbase: kinematics.wheelbase", "max_steering_angle: kinematics.max_steering_angle"),
                "differential": ("max_v: kinematics.max_linear", "max_w: kinematics.max_angular")}

DRIVER_YAML = """\
# Chassis driver {name} of the {package} package, scaffolded by Dora Nav tools/conformance/new_kit.py --package. NOT
# implemented yet: write the hardware link ({link}), check the double against the real hardware (Dora Nav
# docs/ROBOT_KIT.md), fill every placeholder value and set implemented: true. The node keeps Dora Nav's
# docs/CHASSIS_CONTRACT.md ({core}: the contract logic, complete as scaffolded).
# Every relative path here is relative to this package's root (Dora Nav tools/profile/profile_lib/layout.py).
name: {name}
kind: chassis
chassis_contract_version: {major}       # Dora Nav docs/CHASSIS_CONTRACT.md major this driver keeps
implemented: false
config:                           # gen/chassis.json = default <- chassis.params <- from_profile
  default: {config}
  required_params: [port]         # chassis.params.port: the hardware link
  from_profile:                   # config key: profile field (that field is the only source)
{from_profile}# bringup_link_param: port        # if chassis.params.port is a network link (e.g. can0): autostart waits until it is UP
node:                             # the dataflow node block; its id is the profile's chassis.node_id
  path: {node_path}{node_pad}# {node_note}
  restart_policy: on-failure      # a crash restarts it, disarmed (contract rule 1; L1 C1.restart_disarmed)
  restart_delay: 1.0
  max_restart_delay: 10.0
  args: "@GEN@/chassis.json"
  inputs:
    cmd_vel: cmd_gate/cmd_vel
    arm: navcmd/arm
    estop: navcmd/estop
    tick: dora/timer/millis/20
  outputs: [state]                # odom is optional (the scaffolded core reports none)
double:                           # the conformance kit's stand-in for the hardware (Dora Nav tools/conformance)
  program: {double}{double_pad}# protocol in the program's docstring
  args: []                        # the arguments the double needs, e.g. [--iface, vcan0] ([] when none)
  bind: {{params: {{port: TODO}}}}   # chassis.params overrides for the test run: the double's link (e.g. vcan0), never the real one
  requires: [vcan0]               # host prerequisites the runner checks first (vcan0: a SocketCAN double; [] otherwise)
  events: {{{events}}}   # event: the state.reason the driver reports
  not_ready: [no_feedback]        # add low_battery if the hardware reports battery (the core refuses below min_battery_v)
"""

SITE_YAML = """\
# Site {site} of the {package} package, scaffolded by Dora Nav tools/conformance/new_kit.py --package: where the robot
# drives, with its map (Dora Nav docs/ROBOT_PROFILE.md "场地"; make the map with Dora Nav's mapping flow and
# tools/map/pcd_to_grid.py). Map paths are absolute or relative to this directory.
site: {site}
map:
  pcd: TODO                       # the 3D map (super_lio's map.pcd): hdl localization, loc_refine, Studio
  grid_yaml: TODO                 # the 2D grid (map.yaml + map.pgm): the planner, Studio
start_pose: TODO                  # {{x: m, y: m, yaw_deg: deg}} a marked start in the map frame
# Conformance sim goals (map frame, L2): A straight, B lateral shift, C 90 deg turn, D U-turn
test_goals: TODO                  # [{{id: A, x: .., y: .., yaw_deg: ..}}, ...]
"""

MANIFEST_YAML = """\
# A robot package for Dora Nav (Dora Nav docs/INTEGRATION.md section 9: manifest format {manifest}), scaffolded by Dora
# Nav tools/conformance/new_kit.py --package. Dora Nav's tools look up robots/, robots/_drivers/ and sites/ here first,
# then in Dora Nav (its sensor drivers are reused): render.py / run.py --package <this directory> --workspace <a
# directory outside Dora Nav>. Dora Nav checks `requires` before it reads anything else here.
manifest_version: "{manifest}"
package: {package}
requires:                          # the interface versions this package needs (Dora Nav contracts/README.md)
  robot_profile: "{robot_profile}"
  driver_description: "{driver_description}"
  chassis_contract: "{chassis_contract}"
  sensor_formats: [{formats}]{formats_pad}# the lidar's point format{imu_note}
verified: []                       # accepted combinations, after a conformance run: {{core: {{repo, commit}},
                                   # package_commit, date, levels, report}} (records only, not a compatibility check)
provides:
  robots: [{robot}]
  drivers: [{drivers}]
  sites: [{site}]
"""

README = """\
# {package}

{robot} for [Dora Nav](https://github.com/bobdingAI/DORA_NAV-private): a robot package that plugs into Dora Nav from
outside its source tree, scaffolded by Dora Nav `tools/conformance/new_kit.py --package` ({lang}). Dora Nav provides
planning, localization, control and the safety gate; this package provides what is specific to this robot.

| Part | Where |
| --- | --- |
| Robot profile and conformance kit | `robots/{robot}/` |
| Chassis driver description (paths relative to this package) | `robots/_drivers/{driver}.yaml` |
| Chassis adapter: contract logic (complete) | `{core}` |
| Chassis adapter: the base's protocol (**TODO**) | `{link}` |
| Chassis adapter: the dora node | `{node}` |
| Hardware double for Dora Nav's conformance L1 (**TODO**: the hardware model) | `{double}` |
| Site (**TODO**: map, start pose, goals) | `sites/{site}/` |
| Package manifest (format {manifest}: the interface versions it requires) | `dora_nav_package.yaml` |

## To do (Dora Nav `docs/ROBOT_KIT.md`, `docs/CHASSIS_CONTRACT.md`)

1. Fill every `TODO` in `robots/{robot}/robot.yaml` (from the vendor's material), `robots/_drivers/{driver}.yaml`
   (`double.bind`) and `sites/{site}/site.yaml`.
2. Write the link (`{link}`) and the double's hardware model (`{double}`); then `implemented: true`.
3. {build}
4. From a Dora Nav checkout (R1 or later: it checks `requires` first):

```bash
P=<this package>; W=<a workspace outside Dora Nav and this package>
python3 tools/profile/render.py --robot {robot} --site {site} --package $P --workspace $W
python3 tools/conformance/run.py check --robot {robot} --site {site} --level 0 --package $P --workspace $W   # then 1, 2
```

L1 needs `vcan0` (for a SocketCAN double), L2 the Studio nav-bridge build (`STUDIO_BRIDGE_DIR`). Boot from the
workspace: Dora Nav `apps/common/README.md` (`NAV_WORKSPACE`, `NAV_PACKAGE`). After a run, add it to `verified` in
`dora_nav_package.yaml`.

dora: the version Dora Nav pins (dora 1.1.0: the `dora` CLI, the Python `dora-rs` and the C node API must match).
"""

BUILD = {"python": "Tests: `python3 -m pytest -q tests` (pyyaml, pytest; dora is not needed). Install: "
                   "`pip install -e .[dev]` (optional: `nodes/*.py` run from the checkout).",
         "cpp": "Build and test: `cmake -S . -B build -DDORA_ROOT=<dora C node API 1.1.0> && cmake --build build -j4 "
                "&& (cd build && ctest)`; `python3 -m pytest -q tests` checks the package files (pyyaml, pytest). "
                "`third_party/dora_nav/chassis_contract.hpp` is a copy of Dora Nav's `contracts/cpp` header "
                "(`-DDORA_NAV_ROOT=<Dora Nav>` uses that one instead)."}


def _pad(text, col):
    return " " * max(1, col - len(text))


def py_name(package):
    """The Python package name of a package (letters, digits, _): hunter-se-dora-node -> hunter_se_dora_node."""
    name = re.sub(r"[^A-Za-z0-9_]", "_", package)
    return ("pkg_" + name) if name[0].isdigit() else name


def is_empty_dir(path):
    return os.path.isdir(path) and not os.listdir(path)


def sensor_formats(roots, lidar, imu_used, drivers_of_kind):
    """[point format of the lidar] + IMU_JSON when an IMU is used (the lidar's built-in one or a separate one)."""
    out = []
    desc = drivers_of_kind(roots, "lidar").get(lidar, {})
    if desc.get("point_format"):
        out.append(desc["point_format"])
    if imu_used:
        out.append("IMU_JSON")
    return out


def _range(versions, name):
    v = versions["interfaces"][name]["version"]
    return ">=%s,<%d" % (v, v.major + 1)


def _tokens(package, robot, driver, kinematics):
    ns = re.sub(r"[^A-Za-z0-9_]", "_", driver)
    return {"@PACKAGE@": package, "@ROBOT@": robot, "@DRIVER@": driver, "@PYPKG@": py_name(package),
            "@NS@": ns + "_adapter", "@CMAKE_PROJECT@": re.sub(r"[^A-Za-z0-9_]", "_", package),
            "@SCRIPT_PREFIX@": package.replace("_", "-"), "@KINEMATICS@": kinematics,
            "@ACKERMANN@": "true" if kinematics == "ackermann" else "false",
            "@ACKERMANN_PY@": "True" if kinematics == "ackermann" else "False",
            "@CONVERSION@": CONVERSION[kinematics], "@X_MEANING@": X_MEANING[kinematics]}


def _subst(text, tokens):
    for k, v in tokens.items():
        text = text.replace(k, v)
    return text


def template_files(lang, tokens):
    """[(path in the package, text, executable)] from templates/package/{common,<lang>}/."""
    out = []
    for part in ("common", lang):
        base = os.path.join(TEMPLATES, part)
        for dirpath, dirnames, files in os.walk(base):
            dirnames[:] = sorted(d for d in dirnames if d != "__pycache__")
            for fn in sorted(files):
                if fn.endswith((".pyc", ".pyo")):
                    continue
                src = os.path.join(dirpath, fn)
                rel = os.path.relpath(src, base)
                rel = os.path.join(os.path.dirname(rel), DOTFILES.get(os.path.basename(rel), os.path.basename(rel)))
                with open(src) as f:
                    text = f.read()
                out.append((_subst(rel, tokens), _subst(text, tokens), os.access(src, os.X_OK)))
    return out


def contract_header(core):
    """third_party/dora_nav/chassis_contract.hpp: Dora Nav's contracts/cpp header with a line naming its source."""
    with open(os.path.join(core, CONTRACT_HEADER)) as f:
        text = f.read()
    stamp = ("// Copied from Dora Nav %s by tools/conformance/new_kit.py --package --lang cpp. Do not edit here: copy "
             "a newer one\n// from Dora Nav (or build with -DDORA_NAV_ROOT=<Dora Nav>).\n" % CONTRACT_HEADER)
    return stamp + text


def default_config(kinematics, driver, lang):
    keys = ("max_v", "max_reverse", "wheelbase", "max_steering_angle") if kinematics == "ackermann" \
        else ("max_v", "max_w")
    cfg = {"_comment": "Driver %s's default (robots/_drivers/%s.yaml, %s adapter). Dora Nav's tools/profile renders "
                       "the node config (gen/chassis.json) from this file, then the robot profile's chassis.params "
                       "(port), then %s from kinematics. cmd_timeout_s <= 0.5 and base_silent_s <= 1.0 (contract)."
                       % (driver, driver, lang, ", ".join(keys)),
           "port": None, "cmd_timeout_s": 0.5, "stop_hold_s": 0.5, "base_silent_s": 1.0, "link_fresh_s": 0.15,
           "min_battery_v": 0.0}
    return json.dumps(cfg, indent=2) + "\n"


def plan(pkg, robot, driver, kinematics, lidar, imu, lang, package, site, reuse_desc, versions, core, roots):
    """[(path relative to pkg, text, executable)] for a new package (driver: the new one) or, with reuse_desc, only the
    robot and the site of an existing package."""
    import new_kit as nk
    files = [(os.path.join("robots", robot, "robot.yaml"),
              nk.robot_yaml(roots, robot, driver, kinematics, lidar, reuse=reuse_desc, imu=imu), False),
             (os.path.join("robots", robot, "kit.yaml"), nk.KIT_YAML.format(robot=robot), False),
             (os.path.join("sites", site, "site.yaml"), SITE_YAML.format(site=site, package=package), False)]
    if reuse_desc is not None:
        return files
    tokens = _tokens(package, robot, driver, kinematics)
    pyp = tokens["@PYPKG@"]
    if lang == "python":
        paths = {"core": "%s/core.py" % pyp, "link": "%s/link.py" % pyp, "node": "%s/chassis_node.py" % pyp,
                 "config": "%s/config/%s_default.json" % (pyp, driver), "node_path": "nodes/chassis.py",
                 "node_note": "or the pip entry point %s-chassis (found on PATH)" % tokens["@SCRIPT_PREFIX@"],
                 "double": "nodes/fake_base.py", "double_impl": "%s/double/fake_%s.py" % (pyp, driver)}
    else:
        paths = {"core": "src/%s_core.cpp" % driver, "link": "src/%s_link.cpp" % driver,
                 "node": "src/%s_node.cpp" % driver, "config": "config/%s_default.json" % driver,
                 "node_path": "build/%s_node" % driver, "node_note": "cmake -S . -B build (CMakeLists.txt)",
                 "double": "double/fake_%s.py" % driver, "double_impl": "double/fake_%s.py" % driver}
    fmts = sensor_formats(roots, lidar, True, nk._drivers_of_kind)   # lio3d always has an IMU (built in or separate)
    mv = versions["interfaces"]["package_manifest"]["version"]
    imu_note = " and the IMU's (IMU_JSON)" if "IMU_JSON" in fmts else ""
    files += [
        ("dora_nav_package.yaml", MANIFEST_YAML.format(
            manifest=mv, package=package, robot_profile=_range(versions, "robot_profile"),
            driver_description=_range(versions, "driver_description"),
            chassis_contract=_range(versions, "chassis_contract"), formats=", ".join(fmts),
            formats_pad=_pad(", ".join(fmts), 15), imu_note=imu_note, robot=robot, drivers=driver, site=site), False),
        (os.path.join("robots", "_drivers", driver + ".yaml"), DRIVER_YAML.format(
            name=driver, package=package, link=paths["link"], core=paths["core"],
            major=versions["interfaces"]["chassis_contract"]["version"].major, config=paths["config"],
            from_profile="".join("    %s\n" % line for line in FROM_PROFILE[kinematics]),
            node_path=paths["node_path"], node_pad=_pad(paths["node_path"], 26), node_note=paths["node_note"],
            double=paths["double"], double_pad=_pad(paths["double"], 30),
            events=", ".join("%s: %s" % (e, e) for e in EVENTS)), False),
        (paths["config"], default_config(kinematics, driver, lang), False),
        (paths["double_impl"], nk.DOUBLE_PY.format(name=driver, events_tuple=repr(tuple(EVENTS)),
                                                   not_ready_tuple=repr(("no_feedback", "low_battery"))), True),
        ("README.md", README.format(package=package, robot=robot, driver=driver, site=site, lang=lang, manifest=mv,
                                    core=paths["core"], link=paths["link"], node=paths["node"],
                                    double=paths["double_impl"], build=BUILD[lang]), False),
    ]
    if lang == "cpp":
        files.append((os.path.join("third_party", "dora_nav", "chassis_contract.hpp"), contract_header(core), False))
    files += template_files(lang, tokens)
    return files


def scaffold(pkg, robot, driver=None, kinematics=None, lidar=None, reuse=None, imu=None, lang="python", package=None,
             site=None, core=CORE):
    """Write a new package at pkg (missing or empty), or add a robot to the existing package at pkg. EnvError (writes
    nothing) on a bad name or option, or an existing target. Returns the written paths relative to pkg."""
    import new_kit as nk
    from profile_lib.versions import load_versions
    from profile_lib.schema import ProfileError
    pkg = os.path.abspath(str(pkg))
    core = os.path.abspath(str(core))
    if lang not in LANGS:
        raise EnvError("--lang %s: one of %s" % (lang, ", ".join(LANGS)))
    if pkg == core or pkg.startswith(core.rstrip(os.sep) + os.sep):
        raise EnvError("--package %s: inside the Dora Nav tree %s; a robot package lives outside it" % (pkg, core))
    existing = os.path.isfile(os.path.join(pkg, MANIFEST))
    if os.path.lexists(pkg) and not existing and not is_empty_dir(pkg):
        raise EnvError("--package %s: exists and is neither empty nor a robot package (no %s): nothing written"
                       % (pkg, MANIFEST))
    try:
        versions = load_versions(core)
    except ProfileError as e:
        raise EnvError(str(e))
    if existing:
        try:
            with open(os.path.join(pkg, MANIFEST)) as f:
                package = (yaml.safe_load(f) or {}).get("package") or os.path.basename(pkg)
        except (OSError, yaml.YAMLError) as e:
            raise EnvError("%s: cannot read: %s" % (os.path.join(pkg, MANIFEST), e))
        if driver is not None:
            raise EnvError("--new-driver %s: %s is an existing package; the scaffold writes one adapter per package. "
                           "Add a robot that reuses a driver (--driver), or scaffold the new driver as a package of its "
                           "own" % (driver, pkg))
        if reuse is None:
            raise EnvError("--package %s is an existing package: name the chassis driver the new robot uses "
                           "(--driver <name>, in the package or in Dora Nav)" % pkg)
    else:
        package = package or os.path.basename(pkg)
        if reuse is None and driver is None:
            driver = robot + "_base"
    if not PACKAGE_RE.fullmatch(package or ""):
        raise EnvError("package name %r: letters, digits, _ . -, starting with a letter" % (package,))
    nk._names(robot, driver)
    site = site or robot + "_site"
    if not nk.ID_RE.fullmatch(site):
        raise EnvError("site name %r: only letters, digits, _ and -, not starting with a digit or -" % (site,))
    roots = [pkg, core]
    kinematics, desc = nk.resolve(roots, driver, kinematics, reuse)
    files = plan(pkg, robot, driver or reuse, kinematics, lidar or nk.DEFAULT_LIDAR, imu, lang, package, site, desc, versions,
                 core, roots)
    for rel, _, _ in files:
        if os.path.lexists(os.path.join(pkg, rel)):
            raise EnvError("%s already exists: nothing written (remove it first if you really mean to start over)"
                           % os.path.join(pkg, rel))
    for d in (os.path.join(pkg, "robots", robot), os.path.join(pkg, "sites", site)):
        if os.path.lexists(d):
            raise EnvError("%s already exists: nothing written" % d)
    written = []
    try:
        for rel, text, exe in files:
            path = os.path.join(pkg, rel)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "x") as f:
                f.write(text)
            if exe:
                os.chmod(path, 0o755)
            written.append(rel)
    except OSError as e:
        raise EnvError("cannot write %s: %s" % (rel, e.strerror or e))
    return written, {"package": package, "driver": driver or reuse, "site": site, "lang": lang,
                     "existing": existing, "kinematics": kinematics}
