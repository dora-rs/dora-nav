#!/usr/bin/env python3
"""core_boundary.py: the core's source and dependency boundary (master spec G3; plan R6,
docs/superpowers/plans/2026-12-01-r6-clean-core-build.md).

   core_boundary.py names [--repo DIR] [--json] [--verbose]
   core_boundary.py links BUILD_DIR [--repo DIR] [--core-only] [--json] [--verbose]

The core targets are everything the top-level CMakeLists.txt adds with a literal add_subdirectory() outside
modules/drivers/ and modules/chassis/ (the chassis drivers are found by a glob, the sensor drivers sit under
BUILD_DRIVER): exactly what a build with BUILD_DRIVER=OFF BUILD_CHASSIS=OFF compiles (core_dirs()).

names: scans the core targets' C/C++ sources and CMake files (code copied in from elsewhere -- third_party/,
3rdparty/, thirdparty/ inside a module -- is not ours and not scanned) for robot and vendor names:
  vehicle   tracer hunter agilex ranger mickrobot go2 unitree ugv_sdk: none allowed in a core source outside its
            tests, in code or in comments (a FAIL each)
  sensor    livox mid360 rslidar robosense helios witmotion wit_imu hwt9073: a comment may name a sensor (listed); in
            code a hit must match an ALLOWED entry (each with its reason: a public wire-format name, upstream
            algorithm code), else a FAIL
  test      any hit in a test source (test/, tests/): listed, not a FAIL (the Tracer goldens and test fixtures move
            with the robots in R5)
links: looks at the core targets in a configured and built Makefile build tree (CMakeFiles/<target>.dir/): the link
  command (link.txt: static libraries too, which ldd cannot see), the headers each object really included
  (compiler_depend.make), the include flags (flags.make) and ldd of each linked executable / shared library. A vendor
  SDK or a driver-only library (VENDOR_LINK) in any of them is a FAIL; a shared library only a generic library pulls
  in (ALLOWED_TRANSITIVE: PCL io -> OpenNI) is listed. An include or rpath directory that merely *holds* vendor files
  (a mixed deps prefix) is listed as "reachable", not a FAIL. --core-only (a BUILD_DRIVER=OFF BUILD_CHASSIS=OFF build):
  also FAIL when the tree has any driver / chassis / vendor build directory or a CMakeCache value names a vendor SDK.
Exit 0 no FAIL, 1 a FAIL, 2 usage error. Runs anywhere Python 3.8+ runs; links needs ldd for the ldd part (missing:
the ldd part is skipped and said so).
"""
import argparse
import fnmatch
import json
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))

NON_CORE_PREFIXES = ("modules/drivers/", "modules/chassis/")
COPIED_DIRS = ("third_party", "3rdparty", "thirdparty")
SOURCE_EXT = (".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".cu", ".cuh", ".inl", ".ipp")

VEHICLE = ("tracer", "hunter", "agilex", "ranger", "mickrobot", "go2", "unitree", "ugv_sdk")
SENSOR = ("livox", "mid-360", "mid360", "rslidar", "robosense", "helios", "witmotion", "wit_imu", "hwt9073")
NAME_RE = re.compile("|".join(re.escape(n) for n in sorted(VEHICLE + SENSOR, key=len, reverse=True)), re.I)

# Sensor names allowed in core code: (path glob, regex on the matched line's code part, reason).
ALLOWED = [
    ("modules/localization/hdl_localization_dora/src/*", r"MID360|mid360ToPointCloud|Mid360",
     "MID360 is a wire-format name of the sensor format contract 1.0 (scan_matching.input_format); renaming it is a "
     "breaking change of a public interface"),
    ("modules/odometry/super_lio_dora/src/*", r"MID360|Mid360|parseMid360|kMid360",
     "MID360 is a wire-format name of the sensor format contract 1.0 (lio.dora.point_format); the parser and its "
     "point struct carry the format's name"),
    ("modules/odometry/super_lio_dora/core/*", r"LIVOX|MID360|LivoxSIM",
     "upstream Super-LIO algorithm code (core/): its lidar-type enums, kept as upstream"),
    ("modules/mapping/lightning_lm_mapping/src/common/params.*", r"LIVOX|MID360|livox|mid360",
     "upstream lightning-lm's sensor-type enum and its config strings, kept as upstream"),
    ("modules/odometry/super_lio_dora/CMakeLists.txt", r"livox_ros_driver2",
     "the no-ROS guard: a pattern of forbidden #includes, not a dependency"),
    ("contracts/cpp/include/dora_nav/source_packet.hpp", r'format=="MID360"',
     "MID360 is a wire-format name of the sensor format contract (sensor_formats MID360 1.0): the nav-source/1 cloud "
     "envelope checks the length of the raw format it wraps (contracts/source_basis.md); renaming it is a breaking "
     "change of a public interface"),
]

# links: substrings (lower case) of a library / header / include path / cache value that mean a vendor SDK or a
# driver-only I/O library
VENDOR_LINK = {
    "Livox-SDK2": ("livox_lidar_sdk", "livox_lidar_api", "livox_lidar_def", "livox_lidar_cfg", "livox-sdk2",
                   "livox_sdk"),
    "RoboSense rs_driver": ("rs_driver", "rslidar"),
    "AgileX ugv_sdk": ("ugv_sdk", "libugv"),
    "Unitree": ("unitree",),
    "ROS": ("/opt/ros/", "rclcpp", "librcl"),
    "libpcap (driver-only)": ("libpcap", "/pcap.h", "/pcap/"),
    "libserial (driver-only)": ("libserial.", "/serial/serial.h"),
}
VENDOR_FILES = ("livox_lidar_api.h", "liblivox_lidar_sdk_shared.so", "liblivox_lidar_sdk_static.a", "pcap.h",
                "libpcap.so", "libserial.so")
# shared libraries a generic library pulls in (ldd shows them): listed, not a FAIL -- unless the core binary itself
# names one as NEEDED (readelf -d), which is a direct dependency
ALLOWED_TRANSITIVE = {"libOpenNI": "PCL io (Ubuntu's libpcl-io) links OpenNI: a generic library's dependency",
                      "libOpenNI2": "PCL io (Ubuntu's libpcl-io) links OpenNI2: a generic library's dependency",
                      "libusb": "PCL io -> OpenNI's libusb: a generic library's dependency",
                      "libpcap": "PCL io (Ubuntu's libpcl-io, its HDL grabber) links the system libpcap: a generic "
                                 "library's dependency"}


def core_dirs(repo=REPO):
    """Source directories (relative to repo) of the core targets: the literal add_subdirectory() calls of the top-level
    CMakeLists.txt, comments stripped, outside modules/drivers/ and modules/chassis/."""
    out = []
    with open(os.path.join(repo, "CMakeLists.txt"), encoding="utf-8") as f:
        for line in f:
            code = line.split("#", 1)[0]
            m = re.search(r"add_subdirectory\(\s*([^)\s$]+)\s*\)", code)
            if m:
                d = m.group(1).strip("/")
                if not (d + "/").startswith(NON_CORE_PREFIXES) and d not in out:
                    out.append(d)
    return out


def _git_files(repo, d):
    try:
        out = subprocess.run(["git", "-C", repo, "ls-files", "--", d], stdout=subprocess.PIPE,
                             stderr=subprocess.DEVNULL, check=True).stdout.decode()
        files = [f for f in out.splitlines() if f]
        if files:
            return files
    except (OSError, subprocess.CalledProcessError):
        pass
    files = []
    for root, dirs, names in os.walk(os.path.join(repo, d)):
        dirs[:] = [x for x in dirs if x not in ("build", ".git", "__pycache__")]
        files += [os.path.relpath(os.path.join(root, n), repo) for n in names]
    return sorted(files)


def scanned_files(repo=REPO):
    out = []
    for d in core_dirs(repo):
        for f in _git_files(repo, d):
            parts = f.split("/")
            if any(p in COPIED_DIRS for p in parts[:-1]):
                continue
            base = parts[-1]
            if base.endswith(SOURCE_EXT) or base == "CMakeLists.txt" or base.endswith(".cmake"):
                out.append(f)
    return out


def split_code_comment(text, cmake):
    """[(code, comment)] per line. C/C++: // and /* */ (strings and char literals respected); CMake: # (strings
    respected; bracket comments are not used in this tree)."""
    lines, code, com = [], [], []
    i, n = 0, len(text)
    state = None   # None, "line", "block", '"', "'"
    while i < n:
        c = text[i]
        if c == "\n":
            lines.append(("".join(code), "".join(com)))
            code, com = [], []
            if state == "line":
                state = None
            elif state in ('"', "'"):
                state = None          # an unterminated literal ends at the line (raw strings are not used here)
            i += 1
            continue
        if state is None:
            if cmake and c == "#":
                state = "line"
                com.append(c)
            elif not cmake and text.startswith("//", i):
                state = "line"
                com.append("//")
                i += 1
            elif not cmake and text.startswith("/*", i):
                state = "block"
                com.append("/*")
                i += 1
            elif c == '"' or (c == "'" and not cmake):
                state = c
                code.append(c)
            else:
                code.append(c)
        elif state in ("line", "block"):
            if state == "block" and text.startswith("*/", i):
                state = None
                com.append("*/")
                i += 1
            else:
                com.append(c)
        else:                         # inside a literal: code
            code.append(c)
            if c == "\\" and i + 1 < n and text[i + 1] != "\n":
                code.append(text[i + 1])
                i += 1
            elif c == state:
                state = None
        i += 1
    lines.append(("".join(code), "".join(com)))
    return lines


def _kind(word):
    w = word.lower()
    return "vehicle" if any(w == v for v in VEHICLE) else "sensor"


def _hits(s):
    """Robot / vendor names in s, skipping lower-case runs inside an English word (backtracer, arranger)."""
    out = []
    for m in NAME_RE.finditer(s):
        a = m.start()
        if a > 0 and s[a - 1].isalpha() and s[a - 1].islower() and m.group(0)[0].islower():
            continue
        out.append(m.group(0))
    return out


def _allowed(path, code):
    for glob, rx, why in ALLOWED:
        if fnmatch.fnmatch(path, glob) and re.search(rx, code):
            return why
    return None


def scan_names(repo=REPO):
    """[{path, line, kind, where, name, text, verdict, reason}] for every name hit; verdict FAIL / ALLOWED / COMMENT /
    TEST."""
    hits = []
    for rel in scanned_files(repo):
        try:
            with open(os.path.join(repo, rel), encoding="utf-8", errors="replace") as f:
                text = f.read()
        except OSError:
            continue
        cmake = rel.endswith("CMakeLists.txt") or rel.endswith(".cmake")
        is_test = bool(re.search(r"(^|/)tests?/", rel))
        for ln, (code, com) in enumerate(split_code_comment(text, cmake), 1):
            for where, part in (("code", code), ("comment", com)):
                seen = set()
                for name in _hits(part):
                    kind = _kind(name)
                    if kind in seen:          # one hit per line, place and kind
                        continue
                    seen.add(kind)
                    h = {"path": rel, "line": ln, "kind": kind, "where": where, "name": name,
                         "text": (code + com).strip()[:200]}
                    if is_test:
                        h["verdict"], h["reason"] = "TEST", "test source: listed for R5"
                    elif kind == "vehicle":
                        h["verdict"], h["reason"] = "FAIL", "a vehicle name in a core source"
                    elif where == "comment":
                        h["verdict"], h["reason"] = "COMMENT", "a sensor named in a comment"
                    else:
                        why = _allowed(rel, code)
                        h["verdict"], h["reason"] = ("ALLOWED", why) if why else ("FAIL", "a sensor name in core code "
                                                                                          "with no ALLOWED entry")
                    hits.append(h)
    return hits


# ---------------------------------------------------------------- links

def _vendor_in(s):
    low = s.lower()
    for sdk, subs in VENDOR_LINK.items():
        for sub in subs:
            if sub.lower() in low:
                return sdk
    return None


def _target_dirs(build, repo):
    """[(core source dir, CMakeFiles/<t>.dir path)] of the core targets in the build tree."""
    out = []
    for d in core_dirs(repo):
        bd = os.path.join(build, d)
        for root, dirs, _ in os.walk(bd):
            if os.path.basename(root) == "CMakeFiles":
                out += [(d, os.path.join(root, x)) for x in sorted(dirs) if x.endswith(".dir")]
                dirs[:] = []
    return out


def _link_output(link_txt):
    try:
        with open(link_txt, encoding="utf-8") as f:
            toks = f.read().split()
    except OSError:
        return None, []
    out = None
    for i, t in enumerate(toks):
        if t == "-o" and i + 1 < len(toks):
            out = toks[i + 1]
    return out, toks


def _depend_headers(tdir):
    p = os.path.join(tdir, "compiler_depend.make")
    hdrs = set()
    try:
        with open(p, encoding="utf-8", errors="replace") as f:
            for line in f:
                line = line.strip().rstrip("\\").strip()
                if not line or line.startswith("#"):
                    continue
                if ":" in line and line.split(":", 1)[0].endswith(".o"):
                    line = line.split(":", 1)[1]
                for tok in line.split():
                    if tok.endswith(":"):
                        continue
                    hdrs.add(tok)
    except OSError:
        pass
    return hdrs


def _include_dirs(tdir):
    dirs = []
    try:
        with open(os.path.join(tdir, "flags.make"), encoding="utf-8") as f:
            for line in f:
                if "_INCLUDES" in line:
                    toks = line.split("=", 1)[1].split()
                    for i, t in enumerate(toks):
                        if t.startswith("-I") and len(t) > 2:
                            dirs.append(t[2:])
                        elif t in ("-I", "-isystem") and i + 1 < len(toks):
                            dirs.append(toks[i + 1])
    except OSError:
        pass
    return dirs


def _holds_vendor(d):
    try:
        names = set(os.listdir(d))
    except OSError:
        return []
    found = sorted(n for n in VENDOR_FILES if n in names)
    if "serial" in names and os.path.isfile(os.path.join(d, "serial", "serial.h")):
        found.append("serial/serial.h")
    return found


def _ldd(path):
    try:
        r = subprocess.run(["ldd", path], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=30)
    except (OSError, subprocess.TimeoutExpired):
        return None
    libs = []
    for line in r.stdout.decode(errors="replace").splitlines():
        line = line.strip()
        if "=>" in line:
            name, rest = line.split("=>", 1)
            libs.append((name.strip(), rest.split("(")[0].strip()))
        elif line:
            libs.append((line.split()[0], ""))
    return libs


def _needed(path):
    """The binary's direct NEEDED entries (readelf -d), or None without readelf."""
    try:
        r = subprocess.run(["readelf", "-d", path], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=30)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return set(re.findall(r"\(NEEDED\)\s+Shared library: \[([^\]]+)\]", r.stdout.decode(errors="replace")))


def _transitive(lib):
    for pre, why in ALLOWED_TRANSITIVE.items():
        if lib.startswith(pre + ".") or lib.startswith(pre + "-"):
            return why
    return None


def check_links(build, repo=REPO, core_only=False):
    """{targets, fails, transitive, reachable, ldd} for the core targets of build (a Makefile build tree)."""
    build = os.path.abspath(build)
    fails, transitive, reachable, targets = [], {}, {}, []
    have_ldd = shutil.which("ldd") is not None
    for d, tdir in _target_dirs(build, repo):
        name = os.path.basename(tdir)[:-4]
        out, toks = _link_output(os.path.join(tdir, "link.txt"))
        targets.append({"dir": d, "target": name, "output": out})
        for t in toks:
            sdk = _vendor_in(t)
            if sdk:
                fails.append({"target": name, "check": "link", "item": t, "sdk": sdk})
            if t.startswith("-Wl,-rpath,"):
                for p in t[len("-Wl,-rpath,"):].split(":"):
                    held = _holds_vendor(p)
                    if held:
                        reachable.setdefault(p, set()).update(held)
        for h in sorted(_depend_headers(tdir)):
            sdk = _vendor_in(h)
            if sdk:
                fails.append({"target": name, "check": "header", "item": h, "sdk": sdk})
        for inc in _include_dirs(tdir):
            sdk = _vendor_in(inc)
            if sdk:
                fails.append({"target": name, "check": "include", "item": inc, "sdk": sdk})
            held = _holds_vendor(inc)
            if held:
                reachable.setdefault(inc, set()).update(held)
        if out and have_ldd and not out.endswith(".a"):
            binary = os.path.normpath(os.path.join(os.path.dirname(os.path.dirname(tdir)), out))
            libs = _ldd(binary) if os.path.isfile(binary) else None
            if libs is None:
                continue
            targets[-1]["ldd"] = len(libs)
            needed = _needed(binary) or set()
            for lib, path in libs:
                why = _transitive(lib)
                if why and lib not in needed:
                    transitive.setdefault(lib, {"why": why, "targets": []})["targets"].append(name)
                    continue
                sdk = _vendor_in(lib) or _vendor_in(path)
                if sdk:
                    fails.append({"target": name, "check": "ldd", "item": "%s => %s" % (lib, path), "sdk": sdk})
    if core_only:
        for sub in ("modules/drivers", "modules/chassis", "third_party/Livox-SDK2"):
            if os.path.isdir(os.path.join(build, sub)):
                fails.append({"target": "-", "check": "tree", "item": sub, "sdk": "driver / chassis / vendor build "
                                                                                    "directory in a core-only build"})
        try:
            with open(os.path.join(build, "CMakeCache.txt"), encoding="utf-8", errors="replace") as f:
                for line in f:
                    if line.startswith(("#", "//")) or "=" not in line:
                        continue
                    key, val = line.rstrip("\n").split("=", 1)
                    sdk = _vendor_in(val)
                    if sdk and not key.startswith("CHASSIS_EXCLUDE"):
                        fails.append({"target": "-", "check": "cache", "item": line.strip()[:200], "sdk": sdk})
        except OSError:
            fails.append({"target": "-", "check": "cache", "item": "no CMakeCache.txt", "sdk": "-"})
    return {"build": build, "targets": targets, "fails": fails, "have_ldd": have_ldd,
            "transitive": transitive, "reachable": {k: sorted(v) for k, v in reachable.items()}}


# ---------------------------------------------------------------- CLI

def _print_names(hits, verbose):
    by = {}
    for h in hits:
        by.setdefault(h["verdict"], []).append(h)
    for v in ("FAIL", "ALLOWED", "COMMENT", "TEST"):
        lst = by.get(v, [])
        print("%-8s %d" % (v, len(lst)))
        if v == "FAIL" or verbose:
            for h in lst:
                print("  %s:%d [%s %s] %s  -- %s" % (h["path"], h["line"], h["kind"], h["where"], h["text"],
                                                    h["reason"]))
        elif v in ("ALLOWED", "COMMENT", "TEST"):
            files = {}
            for h in lst:
                files[h["path"]] = files.get(h["path"], 0) + 1
            for p, k in sorted(files.items()):
                print("  %4d  %s" % (k, p))


def _print_links(r, verbose):
    print("build %s: %d core targets, ldd %s" % (r["build"], len(r["targets"]),
                                                 "yes" if r["have_ldd"] else "not found (ldd part skipped)"))
    if verbose:
        for t in r["targets"]:
            print("  %-40s %s  ldd %s" % (t["target"], t["output"], t.get("ldd", "-")))
    print("FAIL     %d" % len(r["fails"]))
    for f in r["fails"]:
        print("  %s [%s] %s (%s)" % (f["target"], f["check"], f["item"], f["sdk"]))
    print("allowed transitive shared libraries: %d" % len(r["transitive"]))
    for lib, v in sorted(r["transitive"].items()):
        print("  %s: %s (%d targets)" % (lib, v["why"], len(set(v["targets"]))))
    print("include / rpath directories that hold vendor files (reachable, not used): %d" % len(r["reachable"]))
    for d, held in sorted(r["reachable"].items()):
        print("  %s: %s" % (d, ", ".join(held)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd")
    n = sub.add_parser("names", help="robot / vendor names in the core targets' sources")
    n.add_argument("--repo", default=REPO)
    n.add_argument("--json", action="store_true")
    n.add_argument("--verbose", "-v", action="store_true")
    lk = sub.add_parser("links", help="vendor SDKs in the core targets' links, headers and ldd")
    lk.add_argument("build")
    lk.add_argument("--repo", default=REPO)
    lk.add_argument("--core-only", action="store_true")
    lk.add_argument("--json", action="store_true")
    lk.add_argument("--verbose", "-v", action="store_true")
    a = ap.parse_args(argv)
    if a.cmd == "names":
        if not os.path.isfile(os.path.join(a.repo, "CMakeLists.txt")):
            print("core_boundary: %s has no CMakeLists.txt" % a.repo, file=sys.stderr)
            return 2
        hits = scan_names(a.repo)
        if a.json:
            print(json.dumps(hits, indent=1))
        else:
            print("core dirs: %s" % ", ".join(core_dirs(a.repo)))
            print("files scanned: %d" % len(scanned_files(a.repo)))
            _print_names(hits, a.verbose)
        return 1 if any(h["verdict"] == "FAIL" for h in hits) else 0
    if a.cmd == "links":
        if not os.path.isfile(os.path.join(a.build, "CMakeCache.txt")):
            print("core_boundary: %s is not a configured build tree" % a.build, file=sys.stderr)
            return 2
        r = check_links(a.build, a.repo, a.core_only)
        if not r["targets"]:
            print("core_boundary: no core target in %s" % a.build, file=sys.stderr)
            return 2
        if a.json:
            print(json.dumps(r, indent=1))
        else:
            _print_links(r, a.verbose)
        return 1 if r["fails"] else 0
    ap.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
