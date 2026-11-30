"""L0 static.no_ros (design 11.1): Dora Nav must not need ROS. A rendered robot's nodes never link /opt/ros (ldd, RPATH,
RUNPATH), Python nodes never import rclpy / rospy, no node env carries ROS_* / AMENT_*, and the package's build caches
never name /opt/ros. Reads files and runs ldd / readelf only."""
import os
import re
import shutil
import subprocess

ROS_PREFIX = "/opt/ros"
_PY_IMPORT = re.compile(r"^\s*(import|from)\s+(rclpy|rospy)\b", re.M)
_ROS_ENV = re.compile(r"^(ROS_|AMENT_)")


def _resolve(path, apps_dir):
    """The file a node's path names, or None. Relative paths with a '/' are relative to apps_dir; bare names are
    commands looked up on PATH."""
    if os.path.isabs(path):
        p = path
    elif "/" in path:
        p = os.path.normpath(os.path.join(apps_dir, path))   # lexical, as render_dataflow.node_path
    else:
        if os.path.isfile(os.path.join(apps_dir, path)):
            p = os.path.join(apps_dir, path)
        else:
            p = shutil.which(path)
    return p if p and os.path.isfile(p) else None


def _tool(run, cmd):
    """(exit code, output); exit code None when the tool cannot be started."""
    try:
        p = run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    except OSError as e:
        return None, "%s: %s" % (cmd[0], e.strerror or e)
    return p.returncode, p.stdout or ""


def _kind(p):
    """'elf', 'script' (starts with #!, or a .py file) or 'other' (read as a script too)."""
    with open(p, "rb") as f:
        head = f.read(4)
    if head == b"\x7fELF":
        return "elf"
    return "script"


def _check_elf(nid, p, run, bad):
    rc, out = _tool(run, ["ldd", p])
    if rc is None:
        bad.append("node %s: cannot run ldd on %s (%s)" % (nid, p, out))
        return False
    static = "not a dynamic executable" in out or "statically linked" in out
    if rc != 0 and not static:
        bad.append("node %s: ldd %s failed (exit %s): %s" % (nid, p, rc, out.strip()[:200]))
        return False
    if ROS_PREFIX in out:
        bad.append("node %s: ldd of %s shows %s" % (nid, p, ROS_PREFIX))
    rc, out = _tool(run, ["readelf", "-d", p])
    if rc is None or rc != 0:
        bad.append("node %s: readelf -d %s failed (exit %s): %s" % (nid, p, rc, out.strip()[:200]))
        return False
    for line in out.splitlines():
        if ROS_PREFIX in line and ("RPATH" in line or "RUNPATH" in line):
            bad.append("node %s: %s has %s in %s" % (nid, p, ROS_PREFIX, "RUNPATH" if "RUNPATH" in line else "RPATH"))
    return True


def scan_no_ros(dataflow, apps_dir, cmake_caches, run=subprocess.run):
    """(problems, ids not built, number of binaries fully inspected, number of scripts scanned)."""
    bad, missing, binaries, scripts = [], [], 0, 0
    for node in (dataflow or {}).get("nodes") or []:
        nid = node.get("id", "?")
        for k in (node.get("env") or {}):
            if _ROS_ENV.match(str(k)):
                bad.append("node %s: env %s" % (nid, k))
        path = node.get("path")
        if not isinstance(path, str):
            continue
        p = _resolve(path, apps_dir)
        if p is None:
            missing.append(nid)
        elif _kind(p) == "elf":
            binaries += _check_elf(nid, p, run, bad)
        else:
            scripts += 1
            with open(p, errors="replace") as f:
                m = _PY_IMPORT.search(f.read())
            if m:
                bad.append("node %s: %s imports %s" % (nid, p, m.group(2)))
    for c in cmake_caches:
        with open(c, errors="replace") as f:
            if ROS_PREFIX in f.read():
                bad.append("build cache %s names %s" % (c, ROS_PREFIX))
    return bad, missing, binaries, scripts


def check_no_ros(dataflow, apps_dir, cmake_caches, run=subprocess.run):
    """(problems, ids of nodes whose file does not exist (not built yet))."""
    bad, missing, _, _ = scan_no_ros(dataflow, apps_dir, cmake_caches, run)
    return bad, missing


def evidence(binaries, scripts, missing):
    """PASS evidence: always visible how much was really looked at."""
    done = binaries + scripts
    return "%s%d inspected, %d not built, %d scripts%s" % (
        "" if done else "nothing inspected: ", done, len(missing), scripts,
        " (not built: %s)" % ", ".join(missing) if missing else "")
