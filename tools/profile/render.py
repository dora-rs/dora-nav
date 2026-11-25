#!/usr/bin/env python3
"""render.py --robot NAME --site NAME [--configs-only] [--repo DIR] [--env-file FILE]

Renders robots/<robot>/robot.yaml and sites/<site>/site.yaml (with robots/_drivers/, the module defaults and
tools/profile/templates/) into apps/<apps_dir>/ of the repository:
  <dataflow_name>.gen.yml   the Dora dataflow; run it from apps/<apps_dir>/ with --name <dataflow_name>
  gen/<config>              every node's config (hdl.json, super_lio.yaml, ..., chassis.json, lidar.json)
  gen/bridge.json           the viz bridge config
  gen/bringup.env           what autostart.sh sources: the dataflow's name and file, what to wait for, units to refuse
Both are generated files: git-ignored, never edited.

--configs-only  the node configs and bridge.json only (no dataflow, no bringup.env); a driver that is not
                implemented yet is no error then.
--repo DIR      the DORA_NAV tree to read from and write into (default: the one holding this script).
--env-file FILE a KEY=VALUE file such as ~/.config/dora-nav/env to take the declared variables from
                (NAV_VIZ_CMD_GOAL_ENABLED); without it they come from the environment. Nothing else in the
                environment changes the output.

Everything is rendered before anything is written, and each file is replaced atomically (temporary file in gen/,
then rename; the dataflow last), so a failed render leaves the last good one as it was.
Exit status: 0 written; 2 profile error (one line on stderr: <file>: <field>: <reason>); 1 cannot write.
"""
import argparse
import os
import secrets
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from profile_lib.render_configs import dumps_config, render_configs  # noqa: E402
from profile_lib.render_dataflow import (DATAFLOW_SUFFIX, DECLARED_ENV, GEN_DIR, NAME_RE, check_names,  # noqa: E402
                                         load_drivers, render_bridge, render_bringup_env, render_dataflow)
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
    """robots/<robot_name>/robot.yaml and sites/<site_name>/site.yaml; each must name its own directory."""
    for flag, name, kind in (("--robot", robot_name, "robots"), ("--site", site_name, "sites")):
        if not NAME_RE.fullmatch(name):
            raise ProfileError("%s: %r is not a profile name (a directory in %s/)" % (flag, name, kind))
    robot_path = os.path.join(str(repo), "robots", robot_name, "robot.yaml")
    site_path = os.path.join(str(repo), "sites", site_name, "site.yaml")
    robot = load_robot(robot_path)
    if robot["robot"] != robot_name:
        raise ProfileError("%s: robot: %r does not match its directory robots/%s/"
                           % (robot_path, robot["robot"], robot_name))
    site = load_site(site_path)
    if site["site"] != site_name:
        raise ProfileError("%s: site: %r does not match its directory sites/%s/" % (site_path, site["site"], site_name))
    return robot, site


def render_outputs(repo, robot_name, site_name, env, configs_only=False):
    """(gen directory, {path relative to repo: text}) of one render; ProfileError before anything is written."""
    robot, site = load_profiles(repo, robot_name, site_name)
    check_names(robot)
    load_drivers(robot, repo)
    app = os.path.join("apps", robot["apps_dir"])
    gen = os.path.join(app, GEN_DIR)
    out = {os.path.join(gen, name): dumps_config(name, value)
           for name, value in render_configs(robot, site, env, repo).items()}
    out[os.path.join(gen, "bridge.json")] = dumps_config("bridge.json", render_bridge(robot, site, env, repo))
    if not configs_only:
        out[os.path.join(app, robot["dataflow_name"] + DATAFLOW_SUFFIX)] = render_dataflow(robot, site, repo)
        out[os.path.join(gen, "bringup.env")] = render_bringup_env(robot, repo)
    return gen, out


def _fsync_dir(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def write_outputs(repo, gen, outputs):
    """Each file through a temporary file in gen/ (git-ignored, the same file system) and a rename; the dataflow
    last, so that a dataflow on disk never names configs older than itself."""
    repo = str(repo)
    tmp_dir = os.path.join(repo, gen)
    os.makedirs(tmp_dir, exist_ok=True)
    dirs = set()
    for rel in sorted(outputs, key=lambda p: (p.endswith(DATAFLOW_SUFFIX), p)):
        path = os.path.join(repo, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = os.path.join(tmp_dir, ".%s.%s.tmp" % (os.path.basename(rel), secrets.token_hex(4)))
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o666)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                f.write(outputs[rel])
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, path)
        except BaseException:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise
        dirs.add(os.path.dirname(path))
    for d in sorted(dirs):
        _fsync_dir(d)


def main(argv=None):
    parser = argparse.ArgumentParser(prog="render.py", description="Render a robot profile and a site profile into "
                                     "apps/<apps_dir>/ (dataflow, gen/ node configs, bridge.json, bringup.env).")
    parser.add_argument("--robot", required=True, help="robots/<ROBOT>/robot.yaml")
    parser.add_argument("--site", required=True, help="sites/<SITE>/site.yaml")
    parser.add_argument("--configs-only", action="store_true",
                        help="node configs and bridge.json only; unimplemented drivers are no error")
    parser.add_argument("--repo", default=default_repo(), help="repository root (default: %(default)s)")
    parser.add_argument("--env-file", help="KEY=VALUE file for NAV_VIZ_CMD_GOAL_ENABLED (default: the environment)")
    args = parser.parse_args(argv)
    repo = os.path.abspath(args.repo)
    try:
        env = declared_env(args.env_file, os.environ)
        gen, outputs = render_outputs(repo, args.robot, args.site, env, args.configs_only)
    except ProfileError as e:
        print("render.py: %s" % str(e).replace("\n", " "), file=sys.stderr)
        return 2
    try:
        write_outputs(repo, gen, outputs)
    except OSError as e:
        print("render.py: cannot write in %s: %s" % (os.path.join(repo, gen), e), file=sys.stderr)
        return 1
    app = os.path.dirname(gen)
    in_gen = sum(1 for p in outputs if os.path.dirname(p) == gen)
    flow = [os.path.basename(p) for p in outputs if p.endswith(DATAFLOW_SUFFIX)]
    print("render.py: robots/%s + sites/%s -> %s/ (%s%d files in %s/)"
          % (args.robot, args.site, app, flow[0] + ", " if flow else "", in_gen, GEN_DIR))
    return 0


if __name__ == "__main__":
    sys.exit(main())
