#!/bin/sh
# Re-vendor data-ui into vendor/data-ui with data-ui's own vendor tool (a clean archive of one commit, built, every file checked
# against the build's manifest; VENDOR.json records the commit and each file's sha256). Then re-pin the site:
#   python3 /home/bam/sim2real/site/build.py --repin
# Usage: sh /home/bam/sim2real/tools/vendor_kit.sh [ref]   (default main; a version, branch or commit works too)
# WHY this script (data-ui docs/migrations/vendor-sim2real.md, 2026-11-30 theme lane): the hand-run git archive recipe in the old
# VENDOR.md is gone; the --also paths keep the schemas, fixture and gallery data from the same commit as the kit.
set -eu
REF="${1:-main}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"
exec node /home/bam/data-ui/bin/data-ui.mjs vendor "$REF" --into "$HERE/vendor/data-ui" --kit-dir dist --without site/ \
  --also gallery/robotics/CONTRACT.md --also gallery/robotics/schemas --also gallery/robotics/fixture.py \
  --also gallery/robotics/fixtures/difference \
  --also gallery/examples/sim-to-real/samples.json=gallery/sim-to-real/samples.json \
  --also gallery/examples/sim-to-real/media.json=gallery/sim-to-real/media.json \
  --also gallery/examples/sim-to-real/media=gallery/sim-to-real/media \
  --also gallery/examples/sim-to-real/motors.json=gallery/sim-to-real/motors.json \
  --also gallery/examples/sim-to-real/README.md=gallery/sim-to-real/README.md \
  --also gallery/examples/pid-tuning/media/ur5e_links.glb=gallery/pid-tuning/media/ur5e_links.glb
