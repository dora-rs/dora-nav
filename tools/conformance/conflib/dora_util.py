"""The dora CLI as the conformance runs use it, and the local port check. Every refusal and every failure to reach
dora is an EnvError (exit 2): an environment problem never counts against the driver under test.

Only dataflows named conf-* are ever started or stopped; one that is already Running is never started a second time
(the car's own tracer-nav is never touched). The coordinator is never started here (no `dora up`). The binary:
$DORA_BIN, else `dora` on PATH, else ~/.local/bin/dora."""
import json
import os
import re
import shutil
import socket
import subprocess

from conflib.report import EnvError

CONF_PREFIX = "conf-"
COORDINATOR_DOWN = ("dora coordinator not reachable: start the car's stack (systemctl --user start dora-nav) or run "
                    "`dora up` yourself")
UUID_RE = re.compile(r"[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}")


def dora_bin():
    b = os.environ.get("DORA_BIN") or shutil.which("dora")
    if not b:
        cand = os.path.expanduser("~/.local/bin/dora")
        b = cand if os.path.isfile(cand) else None
    if not b:
        raise EnvError("dora not found: put it on PATH or set DORA_BIN")
    return b


def _dora(args, cwd=None, timeout=30):
    cmd = [dora_bin()] + list(args)
    try:
        return subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                              universal_newlines=True, timeout=timeout)
    except OSError as e:
        raise EnvError("cannot run %s: %s" % (cmd[0], e.strerror or e))
    except subprocess.TimeoutExpired:
        raise EnvError("dora %s did not finish within %d s" % (" ".join(args[:1]), timeout))


def _tail(r, n=2):
    text = (r.stderr or "").strip() or (r.stdout or "").strip()
    return " ".join(text.splitlines()[-n:]) or "exit %d" % r.returncode


def running():
    """{name: "Running"} of the running dataflows (an unnamed one under its uuid). EnvError when `dora list` cannot
    reach the coordinator: the tool never starts one (R41, spec section 3: it checks and prints the command; on the
    car the coordinator belongs to the dora-nav unit)."""
    r = _dora(["list", "-f", "json"])
    if r.returncode != 0:
        raise EnvError(COORDINATOR_DOWN)
    out = {}
    for line in r.stdout.splitlines():
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if isinstance(d, dict) and d.get("status") == "Running":
            out[d.get("name") or d.get("uuid")] = d["status"]
    return out


def start(yml, name, cwd):
    """dora start <yml> --name <name> --detach in cwd; returns the dataflow uuid (node logs: log_dir(cwd, uuid))."""
    if not isinstance(name, str) or not name.startswith(CONF_PREFIX):
        raise EnvError("refusing to start dataflow %r: conformance dataflow names start with %r" % (name, CONF_PREFIX))
    if name in running():
        raise EnvError("dataflow %s is already running: dora stop --name %s" % (name, name))
    r = _dora(["start", yml, "--name", name, "--detach"], cwd=cwd, timeout=60)
    if r.returncode != 0:
        raise EnvError("dora start %s failed: %s" % (name, _tail(r)))
    m = UUID_RE.search(r.stdout + "\n" + r.stderr)
    if not m:
        raise EnvError("dora start %s: no dataflow uuid in its output: %s" % (name, _tail(r)))
    return m.group(0)


def stop(name, grace_s=10):
    """dora stop --name <name> (Stop to every node; SIGTERM after grace_s, SIGKILL after 1.5 grace_s). Quiet when the
    dataflow is not running; EnvError when it is still running afterwards. Like start, only conf-* names: the car's
    own tracer-nav is never stopped from here."""
    if not isinstance(name, str) or not name.startswith(CONF_PREFIX):
        raise EnvError("refusing to stop dataflow %r: conformance dataflow names start with %r" % (name, CONF_PREFIX))
    r = _dora(["stop", "--name", name, "--grace-duration", "%dms" % round(grace_s * 1000)],
              timeout=int(grace_s * 1.5) + 20)
    if r.returncode != 0 and name in running():
        raise EnvError("cannot stop dataflow %s (%s): dora stop --name %s" % (name, _tail(r), name))


def log_dir(cwd, uuid):
    """Where dora writes the node logs (log_<node>.jsonl) of a dataflow started in cwd."""
    return os.path.join(cwd, "out", uuid)


def ports_free(tcp, udp):
    """EnvError listing every port of tcp / udp that cannot be bound on 127.0.0.1 (someone has it). TCP is tried with
    SO_REUSEADDR: a listener still refuses the bind, a previous run's connection in TIME_WAIT does not."""
    busy = []
    for kind, ports in (("tcp", tcp), ("udp", udp)):
        for p in ports:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM if kind == "tcp" else socket.SOCK_DGRAM)
            try:
                if kind == "tcp":
                    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                s.bind(("127.0.0.1", p))
            except OSError:
                busy.append("%s %d" % (kind, p))
            finally:
                s.close()
    if busy:
        raise EnvError("port(s) in use: %s (a leftover probe or bridge? find it: ss -lunpt | grep -E '%s')"
                       % (", ".join(busy), "|".join(b.split()[1] for b in busy)))
