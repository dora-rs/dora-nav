"""core_boundary.py (R6, master spec G3): the core targets' names and links."""
import os

import pytest

import core_boundary as cb

REPO = cb.REPO


def _write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


def test_core_dirs_are_the_core():
    dirs = cb.core_dirs(REPO)
    assert "contracts/cpp" in dirs and "modules/planner/nav_costmap" in dirs and "modules/simulation/sim2d_dora" in dirs
    assert not [d for d in dirs if d.startswith(("modules/drivers", "modules/chassis"))]


def test_split_code_comment():
    lines = cb.split_code_comment('int a; // tracer\nconst char* s = "// not a comment"; /* hunter\n go2 */ int b;\n',
                                  cmake=False)
    assert lines[0] == ("int a; ", "// tracer")
    assert lines[1][0].startswith('const char* s = "// not a comment"; ') and "hunter" in lines[1][1]
    assert lines[2] == (" int b;", " go2 */")
    assert cb.split_code_comment('set(X "a#b") # tracer\n', cmake=True)[0] == ('set(X "a#b") ', "# tracer")


def test_hits_skip_english_words():
    assert cb._hits("backtracer_type arranger") == []
    assert cb._hits("parseMid360 TracerBase hunter_v2") == ["Mid360", "Tracer", "hunter"]


def test_repo_names_clean():
    """The enforcement: no vehicle name in a core source outside tests, no unlisted sensor name in core code."""
    fails = [h for h in cb.scan_names(REPO) if h["verdict"] == "FAIL"]
    assert fails == [], "\n".join("%s:%d %s" % (h["path"], h["line"], h["text"]) for h in fails)


def test_every_allowed_entry_is_used():
    used = {h["reason"] for h in cb.scan_names(REPO) if h["verdict"] == "ALLOWED"}
    assert used == {why for _, _, why in cb.ALLOWED}


def _tree(tmp_path):
    r = tmp_path / "repo"
    _write(str(r / "CMakeLists.txt"), "add_subdirectory(modules/core_a)\nif(BUILD_DRIVER)\n"
           "  add_subdirectory(modules/drivers/x)\nendif()\n# add_subdirectory(modules/commented)\n")
    return r


def test_names_verdicts(tmp_path):
    r = _tree(tmp_path)
    _write(str(r / "modules/core_a/src/a.cpp"), "int tracer_speed = 1;\n// a Livox scan\nint livox = 2;\n")
    _write(str(r / "modules/core_a/src/b.h"), "// made for the Hunter\n")
    _write(str(r / "modules/core_a/test/t.cpp"), "auto robot = \"tracer_mini\";\n")
    _write(str(r / "modules/core_a/third_party/lib/c.cpp"), "int hunter;\n")
    _write(str(r / "modules/drivers/x/d.cpp"), "int livox;\n")
    assert cb.core_dirs(str(r)) == ["modules/core_a"]
    got = sorted((h["path"].split("/")[-1], h["line"], h["verdict"]) for h in cb.scan_names(str(r)))
    assert got == [("a.cpp", 1, "FAIL"), ("a.cpp", 2, "COMMENT"), ("a.cpp", 3, "FAIL"), ("b.h", 1, "FAIL"),
                   ("t.cpp", 1, "TEST")]


def _target(build, d, name, link, depend="", flags=""):
    t = os.path.join(build, d, "CMakeFiles", name + ".dir")
    _write(os.path.join(t, "link.txt"), link)
    _write(os.path.join(t, "compiler_depend.make"), depend)
    _write(os.path.join(t, "flags.make"), flags)


def test_links_verdicts(tmp_path):
    r = _tree(tmp_path)
    b = str(tmp_path / "build")
    _write(os.path.join(b, "CMakeCache.txt"), "CMAKE_PREFIX_PATH:UNINITIALIZED=/deps\n")
    vendor_inc = str(tmp_path / "mixed" / "include")
    _write(os.path.join(vendor_inc, "livox_lidar_api.h"), "")
    _target(b, "modules/core_a", "ok", "/usr/bin/c++ a.o -o ok_node libx.a /dora/libdora_node_api_c.a\n",
            "a.o: ../a.cpp /usr/include/stdio.h\n", "CXX_INCLUDES = -I/dora/include -isystem %s\n" % vendor_inc)
    r1 = cb.check_links(b, str(r))
    assert [t["target"] for t in r1["targets"]] == ["ok"] and r1["fails"] == []
    assert list(r1["reachable"].values()) == [["livox_lidar_api.h"]]
    _target(b, "modules/core_a", "bad", "/usr/bin/c++ b.o -o bad_node /deps/lib/liblivox_lidar_sdk_static.a\n",
            "b.o: ../b.cpp /deps/include/pcap.h\n")
    _write(os.path.join(b, "modules/drivers/x/CMakeFiles/drv.dir/link.txt"), "-o drv /deps/lib/libugv_sdk.a\n")
    r2 = cb.check_links(b, str(r))
    assert sorted((f["target"], f["check"]) for f in r2["fails"]) == [("bad", "header"), ("bad", "link")]
    r3 = cb.check_links(b, str(r), core_only=True)
    assert ("-", "tree") in {(f["target"], f["check"]) for f in r3["fails"]}


def test_cli_usage(tmp_path, capsys):
    assert cb.main(["links", str(tmp_path)]) == 2
    assert cb.main(["names", "--repo", str(tmp_path)]) == 2


@pytest.mark.skipif(not os.path.isfile(os.path.join(REPO, "build", "CMakeCache.txt")), reason="no build/ here")
def test_repo_build_core_targets_link_no_vendor_sdk():
    """This checkout's own build (full or core-only): its core targets link no vendor SDK."""
    r = cb.check_links(os.path.join(REPO, "build"), REPO)
    assert r["targets"]
    assert r["fails"] == [], "\n".join("%s [%s] %s" % (f["target"], f["check"], f["item"]) for f in r["fails"])
