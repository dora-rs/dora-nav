#!/usr/bin/env python3
"""daemon_overlay.py <absolute path of the overlay>

Exit 0 when exactly one `dora daemon` of this user is running and it carries the zenoh overlay at that path; else one
line on stderr saying why, exit 1 (2: bad arguments). autostart.sh runs it after `dora up` for a render of a profile
with dora.zenoh_real_time_queue (robot_profile 1.5; docs/ROBOT_PROFILE.md "开机"), and does not start the dataflow when
it fails.

Why the daemon: Dora takes DORA_ZENOH_CONFIG_OVERLAY only from the daemon's environment, which every node it spawns
inherits; it drops the variable from a node's `env:` (Dora 1.1 binaries/daemon/src/spawn/spawner.rs
DEPLOYMENT_ZENOH_ENV). `dora up` leaves a daemon that is already running as it is, so the overlay autostart.sh exports
before `dora up` reaches only a daemon that `dora up` starts. A daemon started with `--zenoh-config-overlay PATH` sets
the variable from it for its nodes: the flag counts, and wins over the daemon's inherited environment.

The overlay of a daemon is read from /proc/<pid>/cmdline and /proc/<pid>/environ (readable for this user's own
processes); a process that ends while /proc is listed is skipped. An absolute path names the render's overlay when it
is the same file (symbolic links resolved); a relative one never does, since each process reads it from its own
working directory.
"""
import os
import sys

VAR = "DORA_ZENOH_CONFIG_OVERLAY"
FLAG = "--zenoh-config-overlay"
USAGE = "usage: daemon_overlay.py <absolute path of the overlay>"


def _read(path):
    with open(path, "rb") as f:
        return f.read()


def _argv(pid_dir):
    """The process's argv, or None when it ended (or is a kernel thread: empty cmdline)."""
    try:
        data = _read(os.path.join(pid_dir, "cmdline"))
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return None
    return [a.decode("utf-8", "replace") for a in data.split(b"\0")[:-1]] or None


def is_daemon(argv):
    """`dora daemon ...`, or `<interpreter> [its flags] .../dora daemon ...`."""
    return any(os.path.basename(argv[i]) == "dora" and argv[i + 1] == "daemon" for i in range(len(argv) - 1))


def flag_value(argv):
    """The daemon's --zenoh-config-overlay value, or None."""
    for i, a in enumerate(argv):
        if a == FLAG and i + 1 < len(argv):
            return argv[i + 1]
        if a.startswith(FLAG + "="):
            return a[len(FLAG) + 1:]
    return None


def env_value(environ):
    """DORA_ZENOH_CONFIG_OVERLAY in a /proc/<pid>/environ blob, or None."""
    for entry in environ.split(b"\0"):
        key, sep, value = entry.partition(b"=")
        if sep and key.decode("utf-8", "replace") == VAR:
            return value.decode("utf-8", "replace")
    return None


def daemons(proc_root="/proc", uid=None):
    """[(pid, argv)] of this user's (uid's) dora daemons, by pid."""
    uid = os.getuid() if uid is None else uid
    out = []
    for name in os.listdir(proc_root):
        if not name.isdigit():
            continue
        d = os.path.join(proc_root, name)
        try:
            if os.stat(d).st_uid != uid:
                continue
        except FileNotFoundError:
            continue
        argv = _argv(d)
        if argv is not None and is_daemon(argv):
            out.append((int(name), argv))
    return sorted(out)


def check(path, proc_root="/proc", uid=None):
    """None when exactly one dora daemon of this user carries the overlay `path`; else the reason (one line)."""
    found = daemons(proc_root, uid)
    if not found:
        return "no dora daemon of this user is running"
    if len(found) > 1:
        return "%d dora daemons of this user are running (pids %s)" % (len(found), ", ".join(str(p) for p, _ in found))
    pid, argv = found[0]
    have = flag_value(argv)
    if have is None:
        try:
            have = env_value(_read(os.path.join(proc_root, str(pid), "environ")))
        except OSError as e:
            return "cannot read the environment of the dora daemon (pid %d): %s" % (pid, e.strerror)
    if have is None:
        return "the dora daemon (pid %d) has no %s; this render needs %s" % (pid, VAR, path)
    if not os.path.isabs(have):
        return ("the dora daemon (pid %d) has a relative %s=%s, which each process reads from its own directory; "
                "this render needs %s" % (pid, VAR, have, path))
    if have != path and os.path.realpath(have) != os.path.realpath(path):
        return "the dora daemon (pid %d) has %s=%s; this render needs %s" % (pid, VAR, have, path)
    return None


def main(argv, proc_root="/proc"):
    if len(argv) != 2 or not os.path.isabs(argv[1]):
        print(USAGE, file=sys.stderr)
        return 2
    why = check(argv[1], proc_root)
    if why is not None:
        print(why, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
