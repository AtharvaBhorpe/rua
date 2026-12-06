---
name: thread-and-hand-over
description: Push a long soft object (a foam tube, a rod) through a standing ring with one arm and hand it to another arm in the air on the far side. Use it when an object must pass through an opening and change hands without being put down.
---

1. **Measure the ring.** A thin hoop reads 1-2 cm low in depth. Take its diameter from the operator, its plane and
   its two feet from a top view (`camera("overhead")`, a ray to table height), and the hole centre as plate + radius.
   `define_object` the hoop as a thin standing box and its base plate as a flat one.
2. **Model the object** as one box (`segment` on the scene camera gives length and axis), and `forget_object` the
   pieces perception adds on it. Do this before every plan: a new box on the tip or tail blocks a line at 0 %.
3. **Grasp** from above with enough tip ahead of the jaws to come out the far side with room for the other arm's
   whole gripper: at least 10 cm past the ring for the SO-101 (its jaw body is 7 cm wide). The giver's jaws stop at
   the base plate, so a shorter tip means a regrip (step 6).
4. **Turn and line up.** `plan_pose` above, with the yaw that points the tip at the hole, then `plan_line` down to the
   hole's height with the tip 1 cm short. Check sideways from a top view and height from a side view; shift with a
   short `plan_line`. A soft tube is bowed: line up the tip, not the jaws.
5. **Push** with `plan_line` at speed 0.05, `allow_contact(object, hoop)` and `(object, plate)` first. Stop after
   3 cm and look: the ring must not have moved.
6. **More through, if needed:** open, slide the jaws back along the object, close, push again. It rests in the ring
   meanwhile.
7. **Take.** The taker's jaws cannot plan to an object attached to another arm. Giver: `detach(in_air=True)` with
   the jaws still closed; both arms `allow_touch(object)`. Taker: hover, open, straight down on the object's measured
   axis, 3 cm in from the tip, close. `stalled` False: it missed; look from the side before changing anything.
   The jaws close evenly from both sides: aim the tool point at the axis.
8. **Let go.** Taker `attach`. Giver opens; to move it away, taker `detach(in_air=True)`, giver backs off (tilt back
   and up if straight up is refused), taker `attach` again.

9. **Pull through.** "Through the ring" means all of it: the taker pulls along the object's axis with `plan_line` at
   speed 0.05 until the tail is past the ring, in two moves with a look between.

Done when the taker alone holds the object on the far side of the ring, all of it through (seen from the side), and
the giver's jaws are open and clear.

## How it was done on 6 Dec 2026 (orange gives, SO-101 takes; foam 21.5 cm x 31 mm, hoop 60 mm)

1. `segment` -> foam centre (-0.192, 0.038), along y. Hoop feet from the overhead view at y -0.035 and 0.031,
   x -0.094; hole centre z 0.038.
2. Orange: hover (-0.192, 0.03, 0.08) yaw 0, down to 0.016, close (`stalled`, 31 mm), lift to 0.09 (0.10 refused
   at 94 %).
3. `plan_pose([-0.215, -0.004, 0.09], yaw_deg=90)`, down to 0.038. Tip 1 cm toward -y of the hole: line +8 mm in y.
4. Push to x -0.18, look, to -0.15 (the plate stops the jaws there): 5 cm through.
5. SO-101 at (-0.055, y, 0.04): closed on nothing 4 times. Its jaws were on the foam's end (real jaws 8 mm in +x of
   the model); then I moved them 2 cm sideways, wrongly, onto the foam's top.
6. Orange: open, back to x -0.21, close, push to -0.15: 10 cm through, tip at x +0.006.
7. SO-101: `plan_line` to (-0.032, -0.006, 0.06), down to 0.04, close -> `stalled` True. Orange open, up to 0.07,
   `plan_pose([-0.20, 0.003, 0.12], pitch_deg=60)`. SO-101 up to 0.055: the foam rose with it.
8. Orange to rest stopped part way twice (`PATH_TOLERANCE_VIOLATED`, someone at the table); left standing.
9. SO-101: `plan_line` to x 0.04, then to x 0.115 (same y, z 0.055): the tail came out of the hoop, 3 cm clear.
10. Back again, same day: SO-101 down to 0.040, 6 mm in -y, lines to x 0.066, 0.0, -0.05. The orange measured the
    foam's axis from the overhead picture (y -0.002), took it at x -0.16 first try (aim at the measured axis, not at
    the other arm's tool point), pulled to x -0.265, lifted, laid it at (-0.205, 0.16).
11. `plan_named("rest")` at the default speed stopped part way 5 times in 6 (`PATH_TOLERANCE_VIOLATED`), once with
    the lidar clear; at `speed=0.12` it ran through.

## Second run, 6 Dec 2026 (foam lying at 13 degrees, 15 cm of tip ahead of the jaws)

1. Foam axis and ends from the overhead picture (blue pixels, rays to its top, PCA). Orange hover 7 cm up
   (8 cm had no IK there), down with the tool's own quaternion, close, lift.
2. `plan_pose([-0.275, hole_y, 0.07], yaw_deg=-90)`, line down to hole height at x -0.265. Check which way the
   gripper ended up: half a turn round, its tag bracket points at the ring and costs the taker 2 cm.
3. The foam turns in the jaws. Do not trust the jaw yaw: measure the tip's y from above and shift the jaws
   sideways with short lines until it reads on the hole (here +2.4 cm).
4. Push to x -0.235, look, then -0.20, -0.16. Tip only at x -0.02: open, back to -0.205, close, push to -0.16 again:
   tip at +0.019.
5. SO-101 at (tip - 4.3 cm, measured y, 0.06), down to 0.04, close: `stalled` True. Orange opens, up to 0.07, back.
6. SO-101 pulls to x 0.03, 0.08, 0.13: all of it through. Then one line to (0.21, -0.06, 0.045), down to 0.021,
   open, `detach`, up to 0.045 (0.07 has no IK there), rest. Draw the put-down line with `annotate(points=...)`
   first: the first place chosen lay across a ring stand.
