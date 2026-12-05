---
name: pick-and-place
description: Pick an object up from the table with one arm and put it down somewhere else (a spot, the board, on another object). Use it for any single-arm pick, carry and place, in the cell or on one arm.
---

1. **Look.** `o.reperceive()`, then `show(o.annotate("overhead"))` and `show(o.annotate("scene"))`.
   Find the object by position and look, not by id or colour word alone (ids change after every motion;
   colour changes with the light). Check the model against the picture:
   - every real object near the target has a box (one seen only from above may be missing: measure it off
     the overhead picture, the board's 10 cm axis gives the scale, and `define_object` it with a few mm margin);
   - no phantom boxes: `forget_object` boxes where nothing is, often where an arm's link stood;
   - the target's size is right (look 2-3 times; still wrong, `define_object` at the real size, `replace=[id]`).
2. **Who reaches it.** `cell.who_reaches(id)`. If the arm you want is not in the list, use `pass-object`, or ask
   the operator to bring it closer. An ElRobot works well within about 30 cm of its base; at 33-36 cm
   grasps fail or lifts stop part way.
3. **Grasp.** `g = o.grasps(id)["best"]`. None: read `message` (phantom in the way, out of reach) and fix that,
   see `recover`. `p = o.plan_pose(g["hover"], quat=g["quat"])`, then
   `show(o.annotate("overhead", plan=p, grasp=g))`: the open jaws (yellow) must not cover a neighbour.
4. **Hover, open, check.** `o.execute(p)`, `o.gripper("open")`, then `g = o.grasps(id)["best"]` again from the hover
   point (the object may have been re-measured) and `show(o.annotate("scene", grasp=g, zoom=id))`. A few mm
   off: `nudge`. More: plan again.
5. **Pick.** `r = o.pick(id, grasp=g)`. `r["holding"]` False: the jaws met nothing, look again and grasp from the
   new measurement. Expect `gripper` about 45 % for a 33 mm cube on the orange (`stalled: True`).
   If the lift back out stops part way (`straight line blocked`), the cube is still held: lift 2-4 cm less, or
   go straight on to the place from where the arm stands.
6. **Place.** `o.place([x, y], pitch_deg=70)` (pitch 70 reaches farther than straight down). On another object: its
   `top` gives the height, and `allow_contact(held, other)` first. If the carry is refused part way, ask which
   heights the arm reaches there (`o.ik([x, y, z], pitch_deg=90)` for z from 0.06 up) and lower the hover
   (`hover=0.03`): the SO-101 points straight down only up to 9 cm above a spot 22 cm from its base (5 Dec). Then `o.execute(o.plan_pose(<a point toward the base, 10 cm up>))` to clear it.
7. **Check.** `o.reperceive()` and `show(o.annotate("overhead"))`: the object stands where you meant, within 1-2 cm.
   Report what the picture shows, not what you commanded.

Done when the object is where it was meant to go (seen), the jaws are open, and the arm is clear of it.

## How it was done on 5 Dec 2026 (the orange, a 42 x 33 x 30 mm pink cube, 33 cm from its base)

1. `reperceive`: SAM 3 measured the pink 46 x 38 x 28 mm; the cyan cube touching it was not in the model.
   `define_object(obb={"center": [-0.244, -0.056], "size": [0.045, 0.05, 0.035]}, label="cyan cube")`.
2. A box 12 cm tall where the orange's own link had been: `forget_object`.
3. `grasps` -> across the short side, pitch 75, jaws 48 mm open around 32 mm; `plan_pose(hover)` ok.
4. `execute`, `gripper("open")`, `pick` -> held (`gripper` 46 %), but the lift stopped at 92 %; a lift to
   6 cm stopped at 62 %.
5. `place([-0.105, -0.065], pitch_deg=70)` from where the arm stood -> on the board's near corner.
