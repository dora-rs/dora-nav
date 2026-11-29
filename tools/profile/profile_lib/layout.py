"""Where a render or a conformance run reads its inputs and writes its outputs (robot packages, 2026-11-29; plan
docs/superpowers/plans/2026-11-29-robot-package-plan.md).

A Layout is the Dora Nav tree -- its string value is that tree's root, so every caller that joins module defaults,
templates or tools onto `repo` keeps working unchanged -- plus, optionally:

  package    a robot package outside the tree, laid out like the tree: robots/<robot>/{robot,kit}.yaml,
             robots/_drivers/<driver>.yaml, sites/<site>/site.yaml (docs/INTEGRATION.md). Robots, sites and driver
             descriptions are looked up in the package first, then in the tree, so the tree's sensor drivers are
             reused. A name found in both is an error: a package never shadows the tree.
  workspace  where renders go: <workspace>/apps/<apps_dir>/ instead of the tree's apps/. A package needs one (the
             tree stays read-only); the tree's own robots may use one too.

Relative paths in a driver description are relative to the root that holds it. In the tree, node.path keeps its
historical convention (relative to apps/<apps_dir>/, where dora runs the dataflow) and config.default /
double.program are relative to the tree root; in a package every one of them, node.path included, is relative to
the package root. A render into a workspace writes absolute node paths, since the dataflow no longer sits in the
tree's apps/ (render_dataflow.node_path). Without a package and a workspace everything is as before."""
import os

from .schema import ProfileError

PACKAGE_MANIFEST = "dora_nav_package.yaml"   # marks a robot package's root (name, the Dora Nav version it pins)


class Layout(str):
    """The Dora Nav tree root (the str value), a robot package root (or None) and a workspace (or None)."""

    def __new__(cls, core, package=None, workspace=None):
        self = super().__new__(cls, os.path.abspath(str(core)))
        self.core = str.__str__(self)
        self.package = os.path.abspath(str(package)) if package else None
        self.workspace = os.path.abspath(str(workspace)) if workspace else None
        if self.package is not None and self.workspace is None:
            raise ProfileError("--package %s: needs --workspace: a package's renders and reports never go into the "
                               "Dora Nav tree" % self.package)
        if self.package is not None and not os.path.isfile(os.path.join(self.package, PACKAGE_MANIFEST)):
            raise ProfileError("--package %s: no %s, not a robot package (docs/INTEGRATION.md)"
                               % (self.package, PACKAGE_MANIFEST))
        if self.workspace is not None and _inside(self.workspace, self.core):
            raise ProfileError("--workspace %s: inside the Dora Nav tree %s; a workspace is outside it"
                               % (self.workspace, self.core))
        return self

    @property
    def external(self):
        """Renders go outside the tree (a workspace): node paths are written absolute."""
        return self.workspace is not None

    def roots(self):
        return ([self.package] if self.package else []) + [self.core]

    def _find(self, kind, rel):
        hits = [r for r in self.roots() if os.path.exists(os.path.join(r, rel))]
        if len(hits) > 1:
            raise ProfileError("%s: both in the robot package %s and in Dora Nav %s; a package may not shadow a %s "
                               "of Dora Nav, give it another name" % (rel, self.package, self.core, kind))
        root = hits[0] if hits else self.core   # not found: the tree's path, so the loader's error names it
        return os.path.join(root, rel), root

    def robot(self, name):
        """(robots/<name>/robot.yaml, the root holding it)."""
        return self._find("robot", os.path.join("robots", name, "robot.yaml"))

    def site(self, name):
        return self._find("site", os.path.join("sites", name, "site.yaml"))

    def driver(self, name):
        return self._find("driver", os.path.join("robots", "_drivers", name + ".yaml"))

    def kit(self, robot):
        """robots/<robot>/kit.yaml next to that robot's robot.yaml."""
        _, root = self.robot(robot)
        return os.path.join(root, "robots", robot, "kit.yaml")

    def apps(self, apps_dir):
        """The directory a robot's dataflow and gen/ are rendered into."""
        return os.path.join(self.workspace or self.core, "apps", apps_dir)

    def in_package(self, root):
        return self.package is not None and os.path.abspath(root) == self.package

    def display(self, path):
        """A path as messages name it: relative to the tree for the tree's files (as before packages existed),
        absolute for a package's."""
        path = os.path.abspath(path)
        if self.package is not None and _inside(path, self.package):
            return path
        if _inside(path, self.core):
            return os.path.relpath(path, self.core)
        return path


def as_layout(repo):
    """repo as a Layout (a plain path: the tree alone, as before packages existed)."""
    return repo if isinstance(repo, Layout) else Layout(repo)


def _inside(path, root):
    path, root = os.path.abspath(path), os.path.abspath(root)
    return path == root or path.startswith(root.rstrip(os.sep) + os.sep)
