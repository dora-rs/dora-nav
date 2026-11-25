#!/usr/bin/env python3
"""render.py --robot NAME --site NAME [--configs-only [--out DIR]] [--repo DIR] [--env-file FILE]

Renders robots/<robot>/robot.yaml and sites/<site>/site.yaml (with robots/_drivers/, the module defaults and
tools/profile/templates/) into apps/<apps_dir>/ of the repository:
  <dataflow_name>.gen.yml   the Dora dataflow; run it from apps/<apps_dir>/ with --name <dataflow_name>
  gen/<config>              every node's config (hdl.json, super_lio.yaml, ..., chassis.json, lidar.json)
  gen/bridge.json           the viz bridge config
  gen/bringup.env           what autostart.sh sources: the dataflow's name and file, what to wait for, units to refuse
All are generated files: git-ignored, never edited. The dataflow's banner ("# render id: <id>") and bringup.env
(RENDER_ID=<id>) carry the same render id: 16 hex digits of a sha256 over every file of the render (without the id).

--configs-only  the node configs and bridge.json only (no dataflow, no bringup.env); a driver that is not
                implemented yet is no error then.
--out DIR       with --configs-only only: write them into DIR instead of apps/<apps_dir>/gen/ (sims and tests,
                which so never touch the gen/ the robot runs from).
--repo DIR      the DORA_NAV tree to read from and write into (default: the one holding this script).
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
import os
import secrets
import shutil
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


def compute_render_id(files):
    """16 hex digits of a sha256 over {name: text}, by name: each name, NUL, its length in bytes, NUL, its bytes."""
    h = hashlib.sha256()
    for name in sorted(files):
        data = files[name].encode("utf-8")
        h.update(name.encode("utf-8") + b"\0" + str(len(data)).encode("ascii") + b"\0" + data)
    return h.hexdigest()[:16]


def render_outputs(repo, robot_name, site_name, env, configs_only=False, out_dir=None):
    """One render, nothing written yet: (directory of the configs, [(path, text)] in the order write_outputs renames
    them, render id). ProfileError on any profile error. out_dir: configs-only output somewhere else than gen/."""
    robot, site = load_profiles(repo, robot_name, site_name)
    check_names(robot)
    load_drivers(robot, repo)
    app = os.path.join(str(repo), "apps", robot["apps_dir"])
    gen = os.path.abspath(out_dir) if out_dir is not None else os.path.join(app, GEN_DIR)
    configs = {name: dumps_config(name, value) for name, value in render_configs(robot, site, env, repo).items()}
    configs["bridge.json"] = dumps_config("bridge.json", render_bridge(robot, site, env, repo))
    flow = robot["dataflow_name"] + DATAFLOW_SUFFIX
    named = {GEN_DIR + "/" + name: text for name, text in configs.items()}   # names relative to apps/<apps_dir>/
    if not configs_only:
        named[flow] = render_dataflow(robot, site, repo)
        named[GEN_DIR + "/bringup.env"] = render_bringup_env(robot, repo)
    rid = compute_render_id(named)
    files = []
    if not configs_only:          # first and last: a set renamed only in part shows as two different ids
        files.append((os.path.join(app, flow), render_dataflow(robot, site, repo, render_id=rid)))
    files += [(os.path.join(gen, name), configs[name]) for name in sorted(configs)]
    if not configs_only:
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
    parser.add_argument("--site", required=True, help="sites/<SITE>/site.yaml")
    parser.add_argument("--configs-only", action="store_true",
                        help="node configs and bridge.json only; unimplemented drivers are no error")
    parser.add_argument("--out", help="with --configs-only: write into OUT instead of apps/<apps_dir>/gen/")
    parser.add_argument("--repo", default=default_repo(), help="repository root (default: %(default)s)")
    parser.add_argument("--env-file", help="KEY=VALUE file for NAV_VIZ_CMD_GOAL_ENABLED (default: the environment)")
    args = parser.parse_args(argv)
    if args.out is not None and (not args.configs_only or not args.out):
        parser.error("--out DIR needs --configs-only (a full render writes apps/<apps_dir>/gen/, which the dataflow "
                     "names)" if not args.configs_only else "--out: empty directory name")
    repo = os.path.abspath(args.repo)
    try:
        env = declared_env(args.env_file, os.environ)
        gen, files, rid = render_outputs(repo, args.robot, args.site, env, args.configs_only, args.out)
    except ProfileError as e:
        print("render.py: %s" % str(e).replace("\n", " "), file=sys.stderr)
        return 2
    try:
        write_outputs(gen, files)
    except OSError as e:
        print("render.py: cannot write the render into %s: %s" % (gen, str(e).replace("\n", " ")), file=sys.stderr)
        return 1
    flow = [os.path.basename(p) for p, _ in files if p.endswith(DATAFLOW_SUFFIX)]
    in_gen = sum(1 for p, _ in files if os.path.dirname(p) == gen)
    print("render.py: robots/%s + sites/%s -> %s%s (%d files), render id %s"
          % (args.robot, args.site, flow[0] + " + " if flow else "", gen, in_gen, rid))
    return 0


if __name__ == "__main__":
    sys.exit(main())
