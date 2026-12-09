"""daemon_overlay.py: does the running Dora daemon carry the render's zenoh overlay (robot profile
dora.zenoh_real_time_queue, docs/ROBOT_PROFILE.md "开机")? Dora takes DORA_ZENOH_CONFIG_OVERLAY only from the daemon's
environment (or its --zenoh-config-overlay flag), so autostart.sh checks the daemon before it starts the dataflow.
Every test reads a fake /proc tree; none looks at a real process."""
import os
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import daemon_overlay  # noqa: E402

OV = "/ws/apps/hunter/gen/zenoh-overlay.json5"
DAEMON = ["/opt/venv/bin/dora", "daemon", "--quiet", "--coordinator-port", "6013"]   # Xavier's, and what `dora up` runs


def proc(root, pid, argv, env=None):
    """A fake /proc/<pid> with its cmdline and environ (NUL-separated, as the kernel writes them)."""
    d = root / str(pid)
    d.mkdir(parents=True)
    (d / "cmdline").write_bytes(b"".join(a.encode() + b"\0" for a in argv))
    (d / "environ").write_bytes(b"".join(("%s=%s" % kv).encode() + b"\0" for kv in (env or {}).items()))
    return d


def check(root, path=OV, **kw):
    return daemon_overlay.check(path, proc_root=str(root), **kw)


def test_the_daemon_with_the_overlay_in_its_environment(tmp_path):
    proc(tmp_path, 100, DAEMON, {"PATH": "/bin", "DORA_ZENOH_CONFIG_OVERLAY": OV})
    proc(tmp_path, 101, ["/opt/venv/bin/dora", "coordinator", "--quiet"], {})
    proc(tmp_path, 102, ["/usr/bin/python3", "nav_logger.py"], {"DORA_ZENOH_CONFIG_OVERLAY": OV})   # a node
    (tmp_path / "self").mkdir()                                     # not a pid
    assert check(tmp_path) is None


@pytest.mark.parametrize("args", [["--zenoh-config-overlay", OV], ["--zenoh-config-overlay=" + OV]])
def test_the_flag_counts_and_wins_over_the_environment(tmp_path, args):
    # the daemon sets the variable from its flag for the nodes it spawns
    proc(tmp_path, 100, DAEMON + args, {"DORA_ZENOH_CONFIG_OVERLAY": "/other.json5"})
    assert check(tmp_path) is None


@pytest.mark.parametrize("argv", [["/opt/venv/bin/python3", "/opt/venv/bin/dora", "daemon"],
                                  ["/opt/venv/bin/python3", "-I", "-X", "utf8", "/opt/venv/bin/dora", "daemon"]])
def test_a_dora_run_by_its_interpreter_is_a_daemon_too(tmp_path, argv):
    # a console script, with or without the interpreter's own flags from its shebang
    proc(tmp_path, 7, argv, {"DORA_ZENOH_CONFIG_OVERLAY": OV})
    assert check(tmp_path) is None


def test_a_daemon_without_the_overlay(tmp_path):
    proc(tmp_path, 100, DAEMON, {"PATH": "/bin"})
    assert check(tmp_path) == ("the dora daemon (pid 100) has no DORA_ZENOH_CONFIG_OVERLAY; this render needs %s" % OV)


def test_a_daemon_with_another_overlay(tmp_path):
    proc(tmp_path, 100, DAEMON, {"DORA_ZENOH_CONFIG_OVERLAY": "/ws/apps/tracer/gen/zenoh-overlay.json5"})
    assert check(tmp_path) == ("the dora daemon (pid 100) has DORA_ZENOH_CONFIG_OVERLAY=/ws/apps/tracer/gen/"
                               "zenoh-overlay.json5; this render needs %s" % OV)


def test_the_same_file_by_another_absolute_path_is_the_overlay(tmp_path):
    gen = tmp_path / "ws" / "apps" / "hunter" / "gen"
    gen.mkdir(parents=True)
    (gen / "zenoh-overlay.json5").write_text("{}")
    (tmp_path / "link").symlink_to(tmp_path / "ws")
    proc(tmp_path / "proc", 100, DAEMON, {"DORA_ZENOH_CONFIG_OVERLAY": str(tmp_path / "link/apps/hunter/gen/zenoh-overlay.json5")})
    assert check(tmp_path / "proc", str(gen / "zenoh-overlay.json5")) is None


def test_a_relative_overlay_is_not_the_render_s(tmp_path):
    # each process reads it from its own working directory: the daemon's is not the dataflow's
    proc(tmp_path, 100, DAEMON, {"DORA_ZENOH_CONFIG_OVERLAY": "gen/zenoh-overlay.json5"})
    assert check(tmp_path) == ("the dora daemon (pid 100) has a relative DORA_ZENOH_CONFIG_OVERLAY=gen/zenoh-overlay."
                               "json5, which each process reads from its own directory; this render needs %s" % OV)


def test_no_daemon(tmp_path):
    proc(tmp_path, 101, ["dora", "coordinator"], {})
    proc(tmp_path, 102, ["dora", "start", "x.yml", "--", "daemon"], {})     # "daemon" not right after dora
    assert check(tmp_path) == "no dora daemon of this user is running"


def test_two_daemons(tmp_path):
    proc(tmp_path, 200, DAEMON, {"DORA_ZENOH_CONFIG_OVERLAY": OV})
    proc(tmp_path, 100, DAEMON, {"DORA_ZENOH_CONFIG_OVERLAY": OV})
    assert check(tmp_path) == "2 dora daemons of this user are running (pids 100, 200)"


def test_another_user_s_daemon_is_not_this_user_s(tmp_path):
    proc(tmp_path, 100, DAEMON, {"DORA_ZENOH_CONFIG_OVERLAY": OV})
    assert check(tmp_path, uid=os.getuid() + 1) == "no dora daemon of this user is running"


def test_a_process_that_ended_while_listing_is_skipped(tmp_path):
    (tmp_path / "99").mkdir()                                       # its cmdline is gone
    proc(tmp_path, 100, DAEMON, {"DORA_ZENOH_CONFIG_OVERLAY": OV})
    assert check(tmp_path) is None


@pytest.mark.skipif(os.geteuid() == 0, reason="root reads a mode-000 file")
def test_a_daemon_whose_environment_cannot_be_read(tmp_path):
    d = proc(tmp_path, 100, DAEMON, {"DORA_ZENOH_CONFIG_OVERLAY": OV})
    (d / "environ").chmod(0)
    try:
        assert check(tmp_path).startswith("cannot read the environment of the dora daemon (pid 100): ")
    finally:
        (d / "environ").chmod(0o600)


def test_the_command_line(tmp_path, capsys):
    proc(tmp_path, 100, DAEMON, {"DORA_ZENOH_CONFIG_OVERLAY": OV})
    assert daemon_overlay.main(["daemon_overlay.py", OV], proc_root=str(tmp_path)) == 0
    assert capsys.readouterr() == ("", "")
    assert daemon_overlay.main(["daemon_overlay.py", OV + ".x"], proc_root=str(tmp_path)) == 1
    err = capsys.readouterr().err
    assert err == "the dora daemon (pid 100) has DORA_ZENOH_CONFIG_OVERLAY=%s; this render needs %s.x\n" % (OV, OV)
    for argv in (["daemon_overlay.py"], ["daemon_overlay.py", "gen/zenoh-overlay.json5"], ["daemon_overlay.py", OV, OV]):
        assert daemon_overlay.main(argv, proc_root=str(tmp_path)) == 2
        assert "usage: daemon_overlay.py <absolute path of the overlay>" in capsys.readouterr().err
