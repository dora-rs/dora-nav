# apps/tracer

The Tracer Mini's app directory: `tools/profile/render.py --robot tracer_mini ...` writes its dataflow
(`tracer-nav.gen.yml`) and `gen/` here. The boot scripts, the viz-bridge overlay and `nav_logger.py` are shared by
every robot and live in `apps/common/` (see its README). The files here are thin wrappers that keep the Tracer's
defaults, because the Orin's installed `dora-nav.service` runs `apps/tracer/autostart.sh` / `autostop.sh`;
`nav_logger.py` is a link to `../common/nav_logger.py` (the Tracer's dataflow names it without a directory).
