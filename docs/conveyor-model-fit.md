# Raw points → fitted conveyor belt model (`sim2real.fit.conveyor_model`)

One fitter for every belt calibration source. Zach, 2026-12-01: every source is "raw measurements you see as points, and
then we fit something to it". The output is one record shape, `bam-conveyor-fit/1`, that a dashboard can draw.

```python
from sim2real.fit.conveyor_model import ConveyorNominal, fit_conveyor, fit_board_corners, points_from_touch_record

nominal = ConveyorNominal(ref_xyz_m=(0.40, 0.0, -0.150), travel_yaw_rad=0.0, rail_inner_m=0.205)
fit = fit_conveyor(cloud_xyz, nominal, sigma_m=0.6e-3, frame="arm_via_hand_eye")        # depth: no labels
pts, labels, sigma = points_from_touch_record(record)                                   # bam-touch-record/1
fit = fit_conveyor(pts, nominal, labels=labels, sigma_m=sigma, frame="arm_commanded")   # touch: labelled
board = fit_board_corners(frames, thickness_m=0.003, edge_margin_m=0.040)               # ChArUco: all corners, all frames
fit.model.plane(); fit.model.rails_at(0.40); fit.model.to_urdf(); fit.record("depth")
```

| source | points | fitted | gives | not observed |
|---|---|---|---|---|
| depth | the empty-belt cloud, unlabelled | belt (plane + crown + sag) + both rails' faces and tops | height, tilts, shape, yaw, rails | (the camera's range bias and hand-eye are in it) |
| touch | belt, rail-top and rail-side contacts, labelled | the same model | everything the touches reach | what nobody touched (frozen at nominal, listed in `free`) |
| ChArUco | every corner of every jogged frame | a plane, the jog direction, the footprint rectangle | height, tilts, yaw | rails, cross-belt centring, shape |

The model: belt coordinates `u` along travel, `v` across (positive left), `w` up; the belt frame is the CAD reference
raised by `height_m` and rotated by `Rz(travel_yaw + yaw) Ry(pitch) Rx(roll)`; the belt top is `crown (1 − (2v/W)²)` plus a
sine/cosine sag at the idler pitch; each rail is a vertical inner face at `v = face` and a flat top at `w = top`.
Depth points are not segmented first: the residual is against the model's top-most surface with each rail's step softened
by a logistic of width 6 → 3 → 1.5 → 0.8 mm (continuation), so the model segments the cloud and the face position has a
gradient. Huber IRLS with a robust (MAD) scale; numpy + robot_msgs only; this package's Levenberg-Marquardt.

## Frames: joint vs Cartesian

The fitter never transforms; a fit carries the name of the frame its points were in, and the record says it. Three
frames matter on a belt cell, and a comparison between sources must name both of its frames:

- **The arm's commanded chart** (`arm_commanded`): the nominal forward kinematics of the joints measured at contact.
  Touches live here. A model fitted here is the belt *where the controller must command the fingertip to meet it*,
  which is what a picker needs, and it already contains the arm's kinematic error over the touched patch. It is not
  the physical belt: on a UR5e with 1–5 mm of DH error the commanded chart bends a straight rail by up to 1.6 mm, and
  a Cartesian plane fitted to touches misses by ~0.5 mm p95 where a joint-space keep-out misses by ~0.05 mm (bed level
  ruler v2). So the rigid URDF fitted to touches is good to ~0.2–0.4 mm away from the touches (table below); the
  touches themselves, read locally, and the joint keep-out are the sub-0.1 mm answers.
- **The physical frame through the hand-eye** (`arm_via_hand_eye`): camera points moved by the hand-eye estimate. This
  is the physical belt plus the hand-eye's error; it differs from the commanded chart by the arm's error away from
  where the hand-eye was made. A camera-vs-touch disagreement is then a hand-eye or kinematics finding, not a belt one.
- **The camera frame** (or the true camera pose, sim only): the fitter's own accuracy, free of both calibrations.

## Proof: hidden ground truth in sim

`tests/test_conveyor_model_fit.py` (test-local generator: an exact ray cast of the truth's vertical faces and flat tops
from a D435-class camera 0.65 m up, D400 stereo noise σ = 0.08 z²/(f b), 1 mm units, 2 % holes, 30 frames; touches on
the truth's surfaces with 30 µm noise; ChArUco corners with PnP-like pose noise). Max |error| over 5 seeds:

| parameter | depth (true camera pose) | touch | ChArUco |
|---|---|---|---|
| height at reference (mm) | 0.018 | 0.034 | 0.089 |
| tilt across / along (deg) | 0.003 / 0.0003 | 0.003 / 0.004 | 0.015 / 0.045 |
| yaw (deg) | 0.002 | 0.005 | 0.162 |
| crown / sag amplitude (mm) | 0.093 / 0.010 | 0.047 / 0.013 | – |
| left / right face y (mm) | 0.052 / 0.060 | 0.024 / 0.020 | – |
| left / right top z (mm) | 0.114 / 0.108 | 0.023 / 0.021 | – |

On the bed level box's ruler-v2 stage (arm DH error, hand-eye residual, force-sensor touches, the stage's depth bias),
`bed_level_calibration_agent/tools/belt_model_fit_study.py` gives the same table per world and per frame
(`site/analysis/media/belt-model-fit/study.json`; gated by its `tests/test_belt_model_fit.py`). Worst over five worlds:
touch in the commanded chart 0.21 mm height, 0.014 deg tilt, 0.022 deg yaw, 0.42 mm face (the rigid model vs a rail the
arm's error bends), 0.10 mm top; depth through the true camera pose 0.08 deg tilt, 0.08 deg yaw, 0.3 mm crown, but height
and tops carry the stage camera's ~2.5 mm range bias and the faces 3-7 mm, because the stage ray-marches a heightfield
and returns the visible face's pixels at rail-top height inside the belt (the exact ray cast above gets 0.06 mm).
