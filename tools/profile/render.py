#!/usr/bin/env python3
"""render.py --robot NAME --site NAME [--configs-only [--out DIR]] [--repo DIR] [--package DIR --workspace DIR]
          [--env-file FILE]
render.py --robot NAME --flow mapping --map-dir DIR [--map-origin X,Y,YAW_DEG] [--repo DIR] [--package DIR --workspace DIR]
render.py --robot NAME --site NAME --flow localization [--log-dir DIR] [--repo DIR] [--package DIR --workspace DIR]
render.py --robot NAME --site NAME --execution PROFILE [--configs-only [--out DIR]] [--repo DIR]
          [--package DIR --workspace DIR] [--env-file FILE]

Renders robots/<robot>/robot.yaml and sites/<site>/site.yaml (with robots/_drivers/, the module descriptions
modules/_catalog/ and their default configs, and tools/profile/templates/bridge.json) into apps/<apps_dir>/ of the
repository, assembled from the descriptions (profile_lib/assemble.py):
  <dataflow_name>.gen.yml   the Dora dataflow; run it from apps/<apps_dir>/ with --name <dataflow_name>
  gen/<config>              every node's config (hdl.json, super_lio.yaml, ..., chassis.json, lidar.json)
  gen/bridge.json           the viz bridge config
  gen/ports.json            the nav flow's role ports, {port: node/output} (the viz bridge's sources; nav, not --configs-only)
  gen/bringup.env           what autostart.sh sources: the dataflow's name and file, what to wait for, units to refuse
All are generated files: git-ignored, never edited. The dataflow's banner ("# render id: <id>") and bringup.env
(RENDER_ID=<id>) carry the same render id: 16 hex digits of a sha256 over every file of the render (without the id).

--flow          nav (the default: everything above), mapping or localization. Neither of the last two has a planner
                or a controller (the car is driven by its RC remote), nor a chassis that can move (only a listening
                one when a module there reads its odometry), and neither writes bringup.env:
  mapping       no --site (none exists before a map is made); needs --map-dir DIR, absolute: super_lio saves
                DIR/map.pcd when dora stops the dataflow gracefully, nav_logger writes DIR/log. Writes
                <dataflow_name>-mapping.gen.yml and the configs of the mapping flow's modules and sensors (with the
                default modules: gen/{lidar.json, imu.json (a separate IMU), super_lio_mapping.yaml}).
  localization  needs --site; --log-dir DIR (absolute) is nav_logger's NAV_LOG_DIR (default: nav_logger's own).
                Writes <dataflow_name>-localization.gen.yml, the node configs of the nav and localization flows'
                modules (with the default modules: those of the nav render) and bridge.json. Not with --configs-only.
--map-origin    --flow mapping only: X,Y,YAW_DEG (metres, degrees), the pose the mapping starts at in the map frame being made
                (default 0,0,0); modules take it as @MAP_ORIGIN@ in their node environment.
--configs-only  the node configs and bridge.json only (no dataflow, no bringup.env); a driver that is not
                implemented yet is no error then.
--out DIR       with --configs-only only: write them into DIR instead of apps/<apps_dir>/gen/ (sims and tests,
                which so never touch the gen/ the robot runs from).
--repo DIR      the DORA_NAV tree to read from and write into (default: the one holding this script).
--package DIR   (repeatable) a robot package outside the tree (profile_lib/layout.py, docs/INTEGRATION.md): its robots/, sites/ and
                robots/_drivers/ are searched before the tree's; needs --workspace.
--workspace DIR write the render into DIR/apps/<apps_dir>/ instead of the tree's apps/ (node paths then absolute):
                the tree is only read.
--execution PROFILE  the robot's execution /2 render (nav flow only; profile_lib/render_execution.py): the nav render
                with the /2 overlay of PROFILE (a YAML mapping, an execution /2 profile; examples in
                tests/execution_v2/profiles/) applied to its configs and wired into its dataflow. Written as an app of
                its own, apps/<apps_dir>-execution/<dataflow_name>-execution.gen.yml and its gen/, never over the /1
                render, and without bringup.env (autostart.sh never starts it). /2 admits simulation profiles only.
--env-file FILE a KEY=VALUE file such as ~/.config/dora-nav/env to take the declared variables from
                (NAV_VIZ_CMD_GOAL_ENABLED); without it they come from the environment. Nothing else in the
                environment changes the output.

Everything is rendered before anything is written, and the files are replaced as one set (write_outputs): first
every file is written and fsynced as a temporary file in gen/ while the previous render stays untouched; only then
are they renamed into place, and if a rename fails the files already renamed get their previous version back. So a
profile error or a write error leaves the last render as it was. A crash (power loss) during the renames can still
leave a mix: the dataflow is renamed first and bringup.env last, so a mix shows as two different render ids.
Exit status: 0 written; 2 profile error (one line on stderr: <file>: <field>: <reason>) or bad arguments; 1 cannot
write (one line on stderr).
"""
import argparse
import errno
import hashlib
import math
import os
import secrets
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from profile_lib.render_configs import dumps_config  # noqa: E402
from profile_lib.render_dataflow import (DATAFLOW_SUFFIX, DECLARED_ENV, FLOWS, GEN_DIR, NAME_RE, check_names,  # noqa: E402
                                         load_drivers, render_bridge, render_bringup_env, with_render_id)
from profile_lib.assemble import assemble_configs, assemble_dataflow, assemble_ports, pin_site_for  # noqa: E402
from profile_lib.layout import Layout, as_layout  # noqa: E402
from profile_lib.render_execution import (execution_configs, execution_dataflow, execution_overlay,  # noqa: E402
                                          execution_robot, load_execution_profile)
from profile_lib.schema import ProfileError, load_robot, load_site  # noqa: E402


def default_repo():
    """The repository holding this script (tools/profile/render.py)."""
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def read_env_file(path):
    """The declared variables (DECLARED_ENV) set in a KEY=VALUE file, systemd EnvironmentFile style: blank lines,
    # and ; comments, an optional `export ` and quotes around the value are allowed; other variables are ignored."""
    try:
        with open(path) as f:
            text = f.read()
    except (OSError, UnicodeDecodeError) as e:
        raise ProfileError("%s: --env-file: cannot read: %s" % (path, getattr(e, "strerror", None) or e))
    out = {}
    for line in text.splitlines():
        line = line.strip()
        if not line or line[0] in "#;":
            continue
        if line.startswith("export "):
            line = line[len("export "):].lstrip()
        key, sep, value = line.partition("=")
        key, value = key.strip(), value.strip()
        if not sep or key not in DECLARED_ENV:
            continue
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "'\"":
            value = value[1:-1]
        out[key] = value
    return out


def declared_env(env_file, environ):
    """The declared variables: from env_file when given (the environment is not consulted then), else environ."""
    if env_file is not None:
        return read_env_file(env_file)
    return {k: environ[k] for k in DECLARED_ENV if k in environ}


def load_profiles(repo, robot_name, site_name):
    """robots/<robot_name>/robot.yaml and sites/<site_name>/site.yaml; each must name its own directory. site_name
    None (the mapping flow): (robot, None)."""
    for flag, name, kind in (("--robot", robot_name, "robots"), ("--site", site_name, "sites")):
        if name is not None and not NAME_RE.fullmatch(name):
            raise ProfileError("%s: %r is not a profile name (a directory in %s/)" % (flag, name, kind))
    layout = as_layout(repo)                     # robots/ and sites/ of a robot package first, then the tree's
    robot_path, _ = layout.robot(robot_name)
    robot = load_robot(robot_path)
    if robot["robot"] != robot_name:
        raise ProfileError("%s: robot: %r does not match its directory robots/%s/"
                           % (robot_path, robot["robot"], robot_name))
    if site_name is None:
        return robot, None
    site_path, _ = layout.site(site_name)
    site = load_site(site_path)
    if site["site"] != site_name:
        raise ProfileError("%s: site: %r does not match its directory sites/%s/" % (site_path, site["site"], site_name))
    return robot, site


def compute_render_id(files):
    """16 hex digits of a sha256 over {name: text}, by name: each name, NUL, its length in bytes, NUL, its bytes."""
    h = hashlib.sha256()
    for name in sorted(files):
        data = files[name].encode("utf-8")
        h.update(name.encode("utf-8") + b"\0" + str(len(data)).encode("ascii") + b"\0" + data)
    return h.hexdigest()[:16]


def parse_map_origin(text):
    """(x, y, yaw_deg) of "x,y,yaw_deg"; ValueError (with the reason) when it is not three finite numbers."""
    parts = text.split(",")
    try:
        vals = tuple(float(p) for p in parts)
    except ValueError:
        vals = ()
    if len(vals) != 3 or not all(math.isfinite(v) for v in vals):
        raise ValueError("expected X,Y,YAW_DEG (three finite numbers, degrees for the yaw), got %r" % text)
    return vals


def render_outputs(repo, robot_name, site_name, env, configs_only=False, out_dir=None, flow="nav", map_dir=None,
                   log_dir=None, map_origin=None, execution=None):
    """One render, nothing written yet: (directory of the configs, [(path, text)] in the order write_outputs renames
    them, render id). ProfileError on any profile error. out_dir: configs-only output somewhere else than gen/.
    The dataflow and the node configs are assembled from the module descriptions (assemble_dataflow, assemble_configs);
    flow "mapping" / "localization": see render_dataflow.render_dataflow; no bringup.env, and mapping has no site
    (site_name None) and writes only the configs its flow needs. execution: (path, profile, its bytes) of
    --execution (nav only): the /2 render (render_execution), into apps/<apps_dir>-execution/, without bringup.env."""
    robot, site = load_profiles(repo, robot_name, site_name)
    if execution is not None:
        robot = execution_robot(robot)
    check_names(robot)
    nav = flow == "nav"
    load_drivers(robot, repo, chassis=nav)
    if flow != "mapping":      # the site's map bundles are resolved once here; every renderer below gets this copy
        site = pin_site_for(robot, site, repo, ["nav"] if nav else ["nav", flow])
    app = as_layout(repo).apps(robot["apps_dir"])     # the tree's apps/<apps_dir>/, or the workspace's
    gen = os.path.abspath(out_dir) if out_dir is not None else os.path.join(app, GEN_DIR)
    raw = assemble_configs(robot, site, env, repo, flow=flow, map_dir=map_dir, map_origin=map_origin)
    if execution is not None:
        overlay = execution_overlay(robot, as_layout(repo), execution[1], execution[0])
        raw = execution_configs(raw, overlay)
    configs = {name: dumps_config(name, value) for name, value in raw.items()}
    if flow != "mapping":
        configs["bridge.json"] = dumps_config("bridge.json", render_bridge(robot, site, env, repo))
    dataflow = robot["dataflow_name"] + ("" if nav else "-" + flow) + DATAFLOW_SUFFIX
    kw = dict(flow=flow, map_dir=map_dir, log_dir=log_dir, map_origin=map_origin)
    named = {GEN_DIR + "/" + name: text for name, text in configs.items()}   # names relative to apps/<apps_dir>/
    if not configs_only:
        named[dataflow] = (assemble_dataflow(robot, site, repo, **kw) if execution is None else
                           execution_dataflow(robot, site, repo, overlay, execution[0], execution[2]))
        if nav:
            configs["ports.json"] = dumps_config("ports.json", assemble_ports(robot, repo))
            named[GEN_DIR + "/ports.json"] = configs["ports.json"]
            if execution is None:
                named[GEN_DIR + "/bringup.env"] = render_bringup_env(robot, repo)
    rid = compute_render_id(named)
    files = []
    if not configs_only:          # first and last: a set renamed only in part shows as two different ids
        files.append((os.path.join(app, dataflow), with_render_id(named[dataflow], rid)))
    files += [(os.path.join(gen, name), configs[name]) for name in sorted(configs)]
    if not configs_only and nav and execution is None:
        files.append((os.path.join(gen, "bringup.env"), render_bringup_env(robot, repo, render_id=rid)))
    return gen, files, rid


def _fsync_dir(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _unlink(path):
    if path:
        try:
            os.unlink(path)
        except FileNotFoundError:
            pass


def write_outputs(tmp_dir, files):
    """Write [(path, text)] as one set.

    Phase 1, while every target keeps its previous content: each target must be a regular file or absent; each text
    is written and fsynced as a temporary file in tmp_dir (on the targets' file system); each existing target gets a
    backup hard link there (a copy where links fail). Any error: the temporary files and backups are removed, the
    error raised.
    Phase 2: the temporary files are renamed onto their targets in the given order. If a rename fails, the targets
    already renamed get their backup back (or are removed when they did not exist), the rest is removed, the error
    raised."""
    os.makedirs(tmp_dir, exist_ok=True)
    staged = []                                     # [temporary file, target, backup]
    try:
        for path, text in files:
            if os.path.lexists(path) and not os.path.isfile(path):
                code = errno.EISDIR if os.path.isdir(path) else errno.EINVAL
                raise OSError(code, "%s, cannot replace it" % os.strerror(code), path)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            entry = [os.path.join(tmp_dir, ".%s.%s.tmp" % (os.path.basename(path), secrets.token_hex(4))), path, None]
            fd = os.open(entry[0], os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o666)
            staged.append(entry)
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                f.write(text)
                f.flush()
                os.fsync(f.fileno())
            if os.path.lexists(path):
                entry[2] = os.path.join(tmp_dir, ".%s.%s.old" % (os.path.basename(path), secrets.token_hex(4)))
                try:
                    os.link(path, entry[2])
                except OSError:
                    shutil.copy2(path, entry[2])
    except BaseException:
        for tmp, _, backup in staged:
            _unlink(tmp)
            _unlink(backup)
        raise
    done = []
    try:
        for tmp, path, backup in staged:
            os.replace(tmp, path)
            done.append((path, backup))
    except BaseException:
        for path, backup in reversed(done):
            try:
                if backup:
                    os.replace(backup, path)
                else:
                    os.unlink(path)
            except OSError:
                pass
        for tmp, _, backup in staged:
            _unlink(tmp)
            _unlink(backup)
        raise
    for _, _, backup in staged:
        _unlink(backup)
    for d in sorted({tmp_dir} | {os.path.dirname(path) for _, path, _ in staged}):
        _fsync_dir(d)


def main(argv=None):
    parser = argparse.ArgumentParser(prog="render.py", description="Render a robot profile and a site profile into "
                                     "apps/<apps_dir>/ (dataflow, gen/ node configs, bridge.json, bringup.env).")
    parser.add_argument("--robot", required=True, help="robots/<ROBOT>/robot.yaml")
    parser.add_argument("--site", help="sites/<SITE>/site.yaml (not with --flow mapping)")
    parser.add_argument("--flow", choices=FLOWS, default="nav",
                        help="nav (default), or mapping / localization: no chassis, planner or controller")
    parser.add_argument("--map-dir", help="--flow mapping: absolute directory super_lio saves map.pcd into "
                                          "(nav_logger writes MAP_DIR/log)")
    parser.add_argument("--map-origin", help="--flow mapping: X,Y,YAW_DEG, the mapping start pose in the map frame "
                                             "being made (default 0,0,0)")
    parser.add_argument("--log-dir", help="--flow localization: absolute directory for nav_logger (NAV_LOG_DIR)")
    parser.add_argument("--configs-only", action="store_true",
                        help="node configs and bridge.json only; unimplemented drivers are no error")
    parser.add_argument("--out", help="with --configs-only: write into OUT instead of apps/<apps_dir>/gen/")
    parser.add_argument("--repo", default=default_repo(), help="repository root (default: %(default)s)")
    parser.add_argument("--package", action="append", help="robot package outside the tree (searched before it); needs "
                        "--workspace; repeat it to use several, searched in the order given, the tree last")
    parser.add_argument("--workspace", help="write into WORKSPACE/apps/<apps_dir>/ instead of the tree's apps/")
    parser.add_argument("--execution", metavar="PROFILE", help="the execution /2 render of PROFILE (nav flow only) into "
                        "apps/<apps_dir>-execution/, beside the /1 render; no bringup.env")
    parser.add_argument("--env-file", help="KEY=VALUE file for NAV_VIZ_CMD_GOAL_ENABLED (default: the environment)")
    args = parser.parse_args(argv)
    if args.flow != "nav" and args.configs_only:
        parser.error("--configs-only does not go with --flow %s (that flow renders its dataflow and the configs it "
                     "needs together)" % args.flow)
    if args.flow == "mapping":
        if args.site is not None:
            parser.error("--site: not with --flow mapping (no site exists before a map is made)")
        if args.map_dir is None:
            parser.error("--flow mapping needs --map-dir DIR (an absolute directory for the map)")
    elif args.site is None:
        parser.error("the following arguments are required: --site")
    if args.map_dir is not None and args.flow != "mapping":
        parser.error("--map-dir goes with --flow mapping only")
    map_origin = None
    if args.map_origin is not None:
        if args.flow != "mapping":
            parser.error("--map-origin goes with --flow mapping only")
        try:
            map_origin = parse_map_origin(args.map_origin)
        except ValueError as e:
            parser.error("--map-origin: %s" % e)
    if args.log_dir is not None and args.flow != "localization":
        parser.error("--log-dir goes with --flow localization only")
    if args.execution is not None and args.flow != "nav":
        parser.error("--execution goes with the nav flow only (the /2 overlay wires navcmd, cmd_gate and the chassis)")
    if args.out is not None and (not args.configs_only or not args.out):
        parser.error("--out DIR needs --configs-only (a full render writes apps/<apps_dir>/gen/, which the dataflow "
                     "names)" if not args.configs_only else "--out: empty directory name")
    repo = None
    try:
        repo = Layout(os.path.abspath(args.repo), args.package, args.workspace)   # checks the package's versions first
        for w in repo.warnings:
            print("render.py: warning: %s" % w.replace("\n", " "), file=sys.stderr)
        env = declared_env(args.env_file, os.environ)
        execution = None
        if args.execution is not None:
            execution = (args.execution,) + load_execution_profile(args.execution)
        gen, files, rid = render_outputs(repo, args.robot, args.site, env, args.configs_only, args.out,
                                         args.flow, args.map_dir, args.log_dir, map_origin, execution)
        if map_origin is not None:       # a different origin that changes nothing: no file reads @MAP_ORIGIN@
            probe = (map_origin[0] + 1.0,) + tuple(map_origin[1:])
            if render_outputs(repo, args.robot, args.site, env, args.configs_only, args.out, args.flow,
                              args.map_dir, args.log_dir, probe)[2] == rid:
                print("render.py: warning: --map-origin has no effect: no node of this render uses @MAP_ORIGIN@",
                      file=sys.stderr)
    except ProfileError as e:
        for w in (repo.warnings if repo is not None else []):      # the package warnings come before the error
            print("render.py: warning: %s" % w, file=sys.stderr)
        print("render.py: %s" % str(e).replace("\n", " "), file=sys.stderr)
        return 2
    try:
        write_outputs(gen, files)
    except OSError as e:
        print("render.py: cannot write the render into %s: %s" % (gen, str(e).replace("\n", " ")), file=sys.stderr)
        return 1
    flow = [os.path.basename(p) for p, _ in files if p.endswith(DATAFLOW_SUFFIX)]
    in_gen = sum(1 for p, _ in files if os.path.dirname(p) == gen)
    for w in repo.warnings:
        print("render.py: warning: %s" % w, file=sys.stderr)
    src = "%s (package %s)" % (args.robot, ", ".join(repo.packages)) if repo.package else "robots/%s" % args.robot
    print("render.py: %s%s -> %s%s (%d files), render id %s"
          % (src, " + sites/" + args.site if args.site else "", flow[0] + " + " if flow else "", gen, in_gen, rid))
    return 0


if __name__ == "__main__":
    sys.exit(main())
