"""The site's resource table and versioned map bundles (nav modules P1b, Task 3; spec 9.2, 12.1): a module description
declares `bundles`, the site gives `map: {<resource type>: <dir>/current}`; the renderer resolves `current` once,
verifies the manifest and pins the version directory into every config (@MAP_<TYPE>@). The resource type here is a
neutral test name; the core knows none."""
import copy
import hashlib
import json
import os

import pytest
import yaml

from profile_lib import bundles
from profile_lib.assemble import assemble_configs, assemble_dataflow, pin_site_for
from profile_lib.render_dataflow import render_bridge
from profile_lib.bundles import bundle_file, resolve_bundle
from profile_lib.matrix import BASELINE, snapshot, tree_cases, compare_dirs
from profile_lib.modules import check_module
from profile_lib.schema import ProfileError
from profile_lib.types import load_types
from render import load_profiles, render_outputs
from test_sensors_pipeline import FRONT, REPO, SITE, TEST_LOC, TRACER, make_pkg

RTYPE = "test.map-v1"                      # `.` and `-` become `_`: @MAP_TEST_MAP_V1@
FILES = ["map.dat", "map.yaml", "extra.bin"]
SPEC = {"files": FILES, "provides": {"grid_yaml": "map.yaml"}}
SITE_YAML = "site: box\nmap: {%s: maps/current}\nstart_pose: {x: 1.0, y: 1.0, yaw_deg: 0.0}\n" % RTYPE


def make_version(map_dir, name="20261130T010203Z", content=b"v1", rtype=RTYPE, link=True):
    """<map_dir>/versions/<name> with FILES, a manifest as the map store writes it, and `current` -> versions/<name>."""
    v = os.path.join(str(map_dir), "versions", name)
    os.makedirs(v)
    entries = []
    for f in FILES:
        data = content + f.encode()
        with open(os.path.join(v, f), "wb") as fh:
            fh.write(data)
        entries.append({"name": f, "sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data)})
    with open(os.path.join(v, "manifest.yaml"), "w") as fh:
        yaml.safe_dump({"bundle": rtype, "bundle_version": 1, "created_utc": "2026-11-30T01:02:03Z",
                        "files": entries, "extra": {}}, fh, sort_keys=False)
    if link:
        set_current(map_dir, "versions/" + name)
    return v


def set_current(map_dir, target):
    cur = os.path.join(str(map_dir), "current")
    if os.path.lexists(cur):
        os.remove(cur)
    os.symlink(target, cur)


def resolve(map_dir):
    return resolve_bundle(os.path.join(str(map_dir), "current"), SPEC, "site.yaml: map." + RTYPE, RTYPE)


def test_resolve_pins_the_version(tmp_path):
    v1 = make_version(tmp_path)
    got = resolve(tmp_path)
    assert got == v1 and os.path.isabs(got) and got.endswith(os.path.join("versions", "20261130T010203Z"))
    v2 = make_version(tmp_path, name="20261130T010204Z", content=b"v2")       # a later save switches `current`
    assert got == v1                                                          # what was returned does not move
    assert resolve(tmp_path) == v2
    assert bundle_file(got, "map.yaml") == os.path.join(v1, "map.yaml")
    with pytest.raises(ProfileError):
        bundle_file(got, "../x")


@pytest.mark.parametrize("damage, named", [
    ("dangling", "current"), ("absolute_link", "current"), ("dot_link", "current"), ("slash_link", "current"),
    ("up_link", "current"), ("not_a_link", "current"), ("no_current", "current"), ("no_manifest", "manifest.yaml"),
    ("missing_file", "map.dat"), ("bad_sha", "map.yaml"), ("bad_size", "extra.bin"), ("unlisted", "manifest.yaml"),
    ("wrong_bundle", "manifest.yaml"), ("bad_version", "manifest.yaml"), ("bad_entry", "manifest.yaml"),
    ("garbage_manifest", "manifest.yaml")])
def test_bad_bundle_names_the_file(tmp_path, damage, named):
    v = make_version(tmp_path)
    manifest = os.path.join(v, "manifest.yaml")

    def edit(fn):
        with open(manifest) as f:
            m = yaml.safe_load(f)
        fn(m)
        with open(manifest, "w") as f:
            yaml.safe_dump(m, f)

    if damage == "dangling":
        set_current(tmp_path, "versions/gone")
    elif damage == "absolute_link":
        set_current(tmp_path, v)
    elif damage == "dot_link":
        set_current(tmp_path, "./versions/20261130T010203Z")
    elif damage == "slash_link":
        set_current(tmp_path, "versions/20261130T010203Z/")
    elif damage == "up_link":
        set_current(tmp_path, "versions/..")
    elif damage == "not_a_link":
        os.remove(tmp_path / "current")
        (tmp_path / "current").mkdir()
    elif damage == "no_current":
        os.remove(tmp_path / "current")
    elif damage == "no_manifest":
        os.remove(manifest)
    elif damage == "missing_file":
        os.remove(os.path.join(v, "map.dat"))
    elif damage == "bad_sha":
        with open(os.path.join(v, "map.yaml"), "r+b") as f:       # same size, other content
            data = f.read()
            f.seek(0)
            f.write(data[:-1] + (b"y" if data[-1:] != b"y" else b"z"))
    elif damage == "bad_size":
        edit(lambda m: m["files"][2].update(bytes=999))
    elif damage == "unlisted":
        edit(lambda m: m["files"].pop(0))
    elif damage == "wrong_bundle":
        edit(lambda m: m.update(bundle="other"))
    elif damage == "bad_version":
        edit(lambda m: m.update(bundle_version=2))
    elif damage == "bad_entry":
        edit(lambda m: m["files"].__setitem__(0, {"name": "../x", "sha256": "0" * 64, "bytes": 1}))
    elif damage == "garbage_manifest":
        with open(manifest, "w") as f:
            f.write("- a\n- b\n")
    with pytest.raises(ProfileError) as e:
        resolve(tmp_path)
    msg = str(e.value)
    assert named in msg and "site.yaml: map." + RTYPE in msg, msg


# --- a site with a bundle and no pcd ---

LOC_B = copy.deepcopy(TEST_LOC)           # test_loc, declaring the bundle and requiring it by flow
LOC_B.update(module="test_locb", bundles={RTYPE: SPEC})
LOC_B["requires"]["site"] = {"nav": [RTYPE, "grid_yaml"], "localization": [RTYPE]}
LOC_B["nodes"][0]["env"] = {"MAP_DIR": "@MAP_TEST_MAP_V1@"}
LOC_B["nodes"][0]["id"] = "test_locb"
LOC_B["provides"] = {k: dict(v, **{"from": v["from"].replace("test_loc/", "test_locb/")}) for k, v in
                     LOC_B["provides"].items()}
LOC_B["config"]["test_loc"]["node"] = "test_locb"


def bundle_pkg(tmp_path, site_yaml=SITE_YAML, loc=LOC_B, versions=True):
    layout = make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": loc["module"]}, modules=[(loc["module"], loc)])
    site_dir = os.path.join(layout.package, "sites", "box")
    os.makedirs(os.path.join(site_dir, "maps"))
    with open(os.path.join(site_dir, "site.yaml"), "w") as f:
        f.write(site_yaml)
    vdir = make_version(os.path.join(site_dir, "maps")) if versions else None
    return layout, vdir


def _render(layout, flow="nav"):
    _, files, _ = render_outputs(layout, "twod_bot", "box", {}, flow=flow)
    return {os.path.relpath(p, layout.apps("tracer")): t for p, t in files}


def test_site_without_pcd_when_no_module_needs_it(tmp_path):
    layout, vdir = bundle_pkg(tmp_path)
    files = _render(layout)
    n = {x["id"]: x for x in yaml.safe_load(files["tracer-nav.gen.yml"])["nodes"]}
    assert n["test_locb"]["env"]["MAP_DIR"] == vdir                 # the pinned version directory, absolute
    assert json.loads(files["gen/bridge.json"])["map_pcd"] is None  # decision 12
    assert json.loads(files["gen/bridge.json"])["map_yaml"] == os.path.join(vdir, "map.yaml")
    loc = _render(layout, "localization")                           # the other flow pins the same version
    assert vdir in loc["tracer-nav-localization.gen.yml"]


def test_grid_yaml_comes_from_the_bundle(tmp_path):
    layout, vdir = bundle_pkg(tmp_path)
    files = _render(layout)
    want = os.path.join(vdir, "map.yaml")
    assert json.loads(files["gen/astar_planner.json"])["map_yaml"] == want
    assert json.loads(files["gen/sim2d.json"])["map_yaml"] == want
    # the site's own grid_yaml wins when it gives one
    layout2, _ = bundle_pkg(tmp_path / "b", SITE_YAML.replace("map: {", "map: {grid_yaml: /x/own.yaml, "))
    assert json.loads(_render(layout2)["gen/astar_planner.json"])["map_yaml"] == "/x/own.yaml"


def test_one_render_pins_one_version(tmp_path):
    # render_outputs pins once and hands one pinned copy to every renderer: the dataflow env, the planner's and
    # sim2d's map_yaml and bridge.json all carry the same version directory
    layout, vdir = bundle_pkg(tmp_path)
    files = _render(layout)
    seen = {json.loads(files["gen/%s.json" % n])["map_yaml"] for n in ("astar_planner", "sim2d", "bridge")}
    assert seen == {os.path.join(vdir, "map.yaml")}
    assert vdir in files["tracer-nav.gen.yml"]


def test_current_switching_between_renderers_is_not_seen(tmp_path):
    layout, vdir = bundle_pkg(tmp_path)
    robot, site = load_profiles(layout, "twod_bot", "box")
    pinned = pin_site_for(robot, site, layout, ["nav"])
    maps = os.path.dirname(site["map"][RTYPE])
    first = assemble_configs(robot, pinned, {}, layout)
    v2 = make_version(maps, name="20261130T010299Z", content=b"v2")        # current moves after the pin
    assert assemble_configs(robot, pinned, {}, layout) == first
    assert vdir in assemble_dataflow(robot, pinned, layout) and v2 not in assemble_dataflow(robot, pinned, layout)
    assert "_pinned" not in site                                             # the caller's site is untouched
    robot, site = load_profiles(layout, "twod_bot", "box")                  # a new render sees the new version
    assert v2 in assemble_dataflow(robot, site, layout)


def test_renders_never_change_the_callers_site(tmp_path):
    layout, vdir = bundle_pkg(tmp_path)
    robot, site = load_profiles(layout, "twod_bot", "box")
    before = copy.deepcopy(site)
    assemble_dataflow(robot, site, layout)
    assemble_configs(robot, site, {}, layout)
    render_bridge(robot, site, {}, layout)
    assert site == before and "_pinned" not in site
    render_outputs(layout, "twod_bot", "box", {})
    robot2, site2 = load_profiles(layout, "twod_bot", "box")
    assert site2 == before
    # standalone renders on the one object: switching `current` in between is seen by the next one
    v2 = make_version(os.path.dirname(site["map"][RTYPE]), name="20261130T010299Z", content=b"v2")
    assert v2 in assemble_dataflow(robot, site, layout) and vdir not in assemble_dataflow(robot, site, layout)


def test_a_pinned_site_is_verified_against_each_modules_files(tmp_path):
    # the pin was made for a module listing fewer files; a module listing more verifies its own on a cache hit
    layout, vdir = bundle_pkg(tmp_path)
    robot, site = load_profiles(layout, "twod_bot", "box")
    small = {"module": "s", "_file": "s.yaml", "bundles": {RTYPE: {"files": ["map.yaml"]}}}
    pinned = bundles.pin_site(site, "sites/box/site.yaml", [small])
    assert pinned["_pinned"] == {RTYPE: vdir}
    big = {"module": "b", "_file": "b.yaml", "bundles": {RTYPE: SPEC}}
    bundles.pin_site(pinned, "sites/box/site.yaml", [big])                  # the wider list verifies too
    with open(os.path.join(vdir, "extra.bin"), "ab") as f:                  # a pinned version changed on disk
        f.write(b"!")
    with pytest.raises(ProfileError) as e:
        bundles.pin_site(pinned, "sites/box/site.yaml", [big])
    assert "extra.bin" in str(e.value)
    wider = {"module": "w", "_file": "w.yaml", "bundles": {RTYPE: {"files": ["map.yaml", "never.bin"]}}}
    with pytest.raises(ProfileError) as e:                                  # a file the manifest does not list
        bundles.pin_site(pinned, "sites/box/site.yaml", [wider])
    assert "never.bin" in str(e.value) and "w.yaml" not in str(e.value) or "never.bin" in str(e.value)


def test_symlinks_in_a_version_are_refused(tmp_path):
    v = make_version(tmp_path / "a")
    outside = tmp_path / "outside.dat"
    data = open(os.path.join(v, "map.dat"), "rb").read()
    outside.write_bytes(data)                                             # same bytes: the hash would pass
    os.remove(os.path.join(v, "map.dat"))
    os.symlink(str(outside), os.path.join(v, "map.dat"))
    with pytest.raises(ProfileError) as e:
        resolve(tmp_path / "a")
    assert "map.dat" in str(e.value) and "symlink" in str(e.value)
    real = make_version(tmp_path / "b", name="20261130T010203Z")
    moved = str(tmp_path / "elsewhere")
    os.rename(real, moved)
    os.symlink(moved, real)                                               # versions/<name> itself a symlink
    with pytest.raises(ProfileError) as e:
        resolve(tmp_path / "b")
    assert "20261130T010203Z" in str(e.value) and "symlink" in str(e.value)


def test_requires_site_is_checked_per_flow(tmp_path):
    layout, _ = bundle_pkg(tmp_path, site_yaml="site: box\nmap: {pcd: /nowhere/map.pcd}\nstart_pose: {x: 1, y: 1}\n",
                           versions=False)
    robot, site = load_profiles(layout, "twod_bot", "box")
    mfile = os.path.join(layout.package, "modules", "_catalog", "test_locb.yaml")
    with pytest.raises(ProfileError) as e:                  # nav needs the resource
        assemble_dataflow(robot, site, layout)
    assert RTYPE in str(e.value) and "test_locb.yaml" in str(e.value) and "sites/box/site.yaml" in str(e.value), e.value
    with pytest.raises(ProfileError) as e:                  # localization needs it too
        assemble_dataflow(robot, site, layout, flow="localization")
    assert RTYPE in str(e.value)
    assert mfile in str(e.value) or "test_locb" in str(e.value)
    # a mapping per flow: a flow without a key needs nothing (nav only)
    loc = copy.deepcopy(LOC_B)
    loc["requires"]["site"] = {"nav": ["pcd"]}
    del loc["nodes"][0]["env"]                              # (its bundle is not in this site)
    layout2, _ = bundle_pkg(tmp_path / "b", site_yaml="site: box\nmap: {pcd: /nowhere/map.pcd, grid_yaml: /m.yaml}\n"
                                                       "start_pose: {x: 1, y: 1}\n", loc=loc, versions=False)
    robot, site = load_profiles(layout2, "twod_bot", "box")
    assert "test_locb" in assemble_dataflow(robot, site, layout2, flow="localization")


def test_requires_site_list_applies_to_every_flow(tmp_path):
    loc = copy.deepcopy(LOC_B)
    loc["requires"]["site"] = ["pcd"]
    layout, _ = bundle_pkg(tmp_path, loc=loc)               # the site has the bundle, not the pcd
    robot, site = load_profiles(layout, "twod_bot", "box")
    for flow in ("nav", "localization"):
        with pytest.raises(ProfileError) as e:
            assemble_dataflow(robot, site, layout, flow=flow)
        assert "map.pcd" in str(e.value) and "test_locb.yaml" in str(e.value), str(e.value)


def test_a_broken_bundle_stops_the_render(tmp_path):
    layout, vdir = bundle_pkg(tmp_path)
    with open(os.path.join(vdir, "map.dat"), "ab") as f:
        f.write(b"!")
    robot, site = load_profiles(layout, "twod_bot", "box")
    for fn in (lambda: assemble_dataflow(robot, site, layout), lambda: assemble_configs(robot, site, {}, layout)):
        with pytest.raises(ProfileError) as e:
            fn()
        assert "map.dat" in str(e.value) and "sites/box/site.yaml" in str(e.value), str(e.value)


def test_two_bundles_providing_grid_yaml_are_refused(tmp_path):
    other = copy.deepcopy(LOC_B)
    other.update(module="test_other", bundles={"other.map": SPEC})
    other["provides"] = {}
    # a second declaring module is not needed: a site with two bundle types and one module declaring both
    loc = copy.deepcopy(LOC_B)
    loc["bundles"]["other.map"] = SPEC
    layout, vdir = bundle_pkg(tmp_path, site_yaml=SITE_YAML.replace("}\nstart", ", other.map: o/current}\nstart"),
                              loc=loc)
    os.makedirs(os.path.join(layout.package, "sites", "box", "o"))
    make_version(os.path.join(layout.package, "sites", "box", "o"), rtype="other.map")
    robot, site = load_profiles(layout, "twod_bot", "box")
    with pytest.raises(ProfileError) as e:
        assemble_configs(robot, site, {}, layout)
    assert "grid_yaml" in str(e.value) and "other.map" in str(e.value) and RTYPE in str(e.value), str(e.value)


def test_same_type_declared_differently_is_refused():
    a = {"module": "a", "_file": "a.yaml", "bundles": {"t": {"files": ["x"]}}}
    b = {"module": "b", "_file": "b.yaml", "bundles": {"t": {"files": ["y"]}}}
    with pytest.raises(ProfileError) as e:
        bundles.declared([a, b])
    assert "a.yaml" in str(e.value) and "b.yaml" in str(e.value)


# --- the description's `bundles` field ---

def _desc(b):
    d = copy.deepcopy(LOC_B)
    d["bundles"] = b
    return d


@pytest.mark.parametrize("b, field", [
    ([], "bundles"), ({}, "bundles"), ({"Bad": SPEC}, "bundles.Bad"), ({"pcd": SPEC}, "bundles.pcd"),
    ({"t": []}, "bundles.t"), ({"t": {"files": []}}, "files"), ({"t": {"files": ["a/b"]}}, "files"),
    ({"t": {"files": ["manifest.yaml"]}}, "files"), ({"t": {"files": ["a", "a"]}}, "files"),
    ({"t": {"files": ["a"], "x": 1}}, "x"),
    ({"t": {"files": ["a"], "provides": {"grid_yaml": "b"}}}, "provides.grid_yaml"),
    ({"t": {"files": ["a"], "provides": {"nope": "a"}}}, "provides.nope")])
def test_bundles_field_shape(b, field):
    with pytest.raises(ProfileError) as e:
        check_module(_desc(b), "pkg/m.yaml", load_types([REPO]))
    assert "pkg/m.yaml" in str(e.value) and field in str(e.value), str(e.value)


def test_bundles_field_accepted():
    m = check_module(_desc({RTYPE: SPEC}), "pkg/m.yaml", load_types([REPO]))
    assert m["bundles"][RTYPE]["provides"] == {"grid_yaml": "map.yaml"}


# --- every existing site renders as before ---

def test_legacy_site_unchanged(tmp_path):
    snapshot(REPO, tree_cases(), str(tmp_path / "snap"), None, str(tmp_path / "ws"))
    assert compare_dirs(os.path.join(REPO, "tests", "render_baseline", BASELINE), str(tmp_path / "snap")) == []


def test_legacy_profile_with_a_bundle_only_site_names_the_file(tmp_path):
    site = tmp_path / "site.yaml"
    site.write_text(SITE_YAML.replace("site: box", "site: x"))
    from profile_lib.schema import load_robot, load_site
    robot = load_robot(TRACER)
    from profile_lib.render_dataflow import render_dataflow
    with pytest.raises(ProfileError) as e:
        render_dataflow(robot, load_site(str(site)), REPO)
    # the module that needs the file, and where it says so (the template renderer said "(the localization needs it)")
    assert str(e.value) == ("sites/x/site.yaml: map.pcd: missing (module lio3d_hdl needs it: "
                            "modules/_catalog/lio3d_hdl.yaml: requires.site)")


@pytest.mark.parametrize("rtype", ["out", "origin"])
def test_resource_types_named_like_a_flow_placeholder_are_reserved(tmp_path, rtype):
    """@MAP_OUT@ / @MAP_ORIGIN@ are the flow placeholders: a site's map table and a module's bundles refuse the type."""
    from profile_lib.schema import load_site
    path = tmp_path / "site.yaml"
    path.write_text("site: g\nmap: {%s: maps/current}\nstart_pose: {x: 0, y: 0}\n" % rtype)
    with pytest.raises(ProfileError) as e:
        load_site(str(path))
    assert str(e.value).startswith("%s: map.%s: reserved" % (path, rtype)), str(e.value)
    loc = copy.deepcopy(LOC_B)
    loc["bundles"] = {rtype: SPEC}
    layout = make_pkg(tmp_path / "p", {"lidar2d": FRONT}, {"localization": loc["module"]},
                      modules=[(loc["module"], loc)])
    with pytest.raises(ProfileError) as e:
        render_outputs(layout, "twod_bot", SITE, {}, flow="nav")
    assert "bundles.%s: reserved" % rtype in str(e.value), str(e.value)
