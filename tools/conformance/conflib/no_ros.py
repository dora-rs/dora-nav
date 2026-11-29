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
        p = os.path.join(apps_dir, path)
    else:
        if os.path.isfile(os.path.join(apps_dir, path)):
            p = os.path.join(apps_dir, path)
        else:
            p = shutil.which(path)
    return p if p and os.path.isfile(p) else None


def _out(run, cmd):
    try:
        p = run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    except OSError:
        return ""
    return p.stdout or ""


def check_no_ros(dataflow, apps_dir, cmake_caches, run=subprocess.run):
    """(problems, ids of nodes whose file does not exist (not built yet))."""
    bad, missing = [], []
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
        elif p.endswith(".py"):
            with open(p, errors="replace") as f:
                m = _PY_IMPORT.search(f.read())
            if m:
                bad.append("node %s: %s imports %s" % (nid, p, m.group(2)))
        else:
            if ROS_PREFIX in _out(run, ["ldd", p]):
                bad.append("node %s: ldd of %s shows %s" % (nid, p, ROS_PREFIX))
            for line in _out(run, ["readelf", "-d", p]).splitlines():
                if ROS_PREFIX in line and ("RPATH" in line or "RUNPATH" in line):
                    bad.append("node %s: %s has %s in %s" % (nid, p, ROS_PREFIX, "RUNPATH" if "RUNPATH" in line
                                                             else "RPATH"))
    for c in cmake_caches:
        with open(c, errors="replace") as f:
            if ROS_PREFIX in f.read():
                bad.append("build cache %s names %s" % (c, ROS_PREFIX))
    return bad, missing
