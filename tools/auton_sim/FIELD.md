# Field model and starting inventory

## Dimension-based rendering revision — 2026-11-03

The simulator reconstructs the goal's rounded-square profile (5.61-inch flats,
3.22-inch corner radius), open 2.37-inch bore, riser and reinforcement details.
Pins retain their published 6.50-inch envelope, with shoulders, flange and ribs.
Cups retain their 6.48-inch envelope, 3.16-inch ends and 2.32-inch waist, with
open ends, flared rims and a translucent lower half. Fine ribs, fillets, shell
thickness and fasteners remain approximate visual detail, not CAD tessellation.

Loader frames/panels use the low configuration shown in `LoaderSpecs.png`:
14.37-inch top, 3.25-inch lower opening, 3.39-inch opening envelope, 3.74-inch
depth and 4.02-inch frame width. The 22.97-inch extended alternative is recorded
in dimensions, not silently used. Four field toggles are visible: 25.99-inch
length, 13.20-inch axle height, 2.03-inch triangular section. These are static
fixtures; the robot's deploy command does not imply a field toggle flipped.

Metal perimeter is nominally 140.50 inches inside, 11.50 high and 1.27 thick.
Selectable portable perimeter is 140.40 inside, 11.54 high and 2.00 thick.
The placement drawing's **140.41-inch reference is separate**: changing the
perimeter does not stretch the drawing or move its dimensioned anchors.
The floor is intentionally simplified to uniform gray, nominal 24-inch tiles;
outer tiles are trimmed at the inside perimeter. No floor textures or tape
overlays are drawn. This visual grid does not relocate any field element.

Official references inspected:

- [VEX field CAD download](https://link.vex.com/docs/26-27/v5rc/field-cad)
- [Appendix A v2.1](https://manuals.vex.com/v5/override/v2.1/appendix-a/)
- [Loader drawing](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/LoaderSpecs.png)
- [Toggle drawing](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/ToggleSpecs.png)
- [Tape drawing](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/TapeLineSpecs.png)
- [Official field view](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/SideView.png)

The official CAD link was found, but the archive was blocked by access challenges
in this environment. **No STEP/CAD mesh was imported.** Dimensioned artwork is
credited to VEX Robotics. This reconstruction is for the team's VEX rehearsal;
it is not certified CAD/contact geometry.

### Orientation relative to the current Skills route

Default `fieldRotationDeg = 90` is counterclockwise from the official drawing:
`(x, y) -> (-y, x)`. Fixture headings subtract 90 degrees because robot headings
are clockwise-positive. Every goal, loader, object and toggle is
rotated once before object physics. C++ route coordinates/headings are unchanged;
their existing field Y offset remains -48 inches.

IDs retain their original drawing identity, not their new compass location.
The table below is the **unrotated** reference. After the default rotation:

| Fixture | Rotated X | Rotated Y | Role |
|---|---:|---:|---|
| R-W | 23.545 | -47.095 | First red scoring goal |
| R-S | 47.095 | -23.545 | Second red scoring goal |
| LOADER-R-S | 58.765 | -68.335 | Skills loader |

The optional four-pin rehearsal stack is on **R-W**, not a neutral goal.
Skills starts with both red alliance goals empty by default.
The 18-inch robot remains a ghost envelope, **not a physical hitbox**. Rotating
the field fixes alignment; it does not validate physical scoring, collisions,
or human match-loading. Fine starting-object nesting remains approximate.

Sources: [official Appendix A v2.1](https://manuals.vex.com/v5/override/v2.1/appendix-a/),
including `references/FieldElementLocations.png`, `ScoringObjectLocations.png`,
`GoalSpecs.png`, `PinSpecs.png`, `CupSpecs.png`. Drawings downloaded and visually
read on 2026-10-31. Their printed release date is 2026-04-27. This is a geometry
baseline, not an assertion that these rules stay current for future events.

## Coordinate conversion

The location drawings use the lower-left inside wall as zero, with a 140.41-inch
span. Subtract 70.205 inches from each drawing X and Y to get field-center
coordinates. This model uses that drawing span for consistent placement; real
metal/plastic perimeters differ slightly. +X right, +Y toward top/0° of drawing,
+Z upward in the unrotated drawing. The selected field quarter-turn is applied
after this subtraction; motion coordinates are mapped separately, once
(`routeOffsetY`).

## Goals (dimensioned inches)

| ID | X | Y | Top height | Color |
|---|---:|---:|---:|---|
| R-S | -23.545 | -47.095 | 3.25 | Red |
| R-W | -47.095 | -23.545 | 3.25 | Red |
| B-N | 23.545 | 47.095 | 3.25 | Blue |
| B-E | 47.095 | 23.545 | 3.25 | Blue |
| N-S | 23.545 | -47.095 | 5.77 | Neutral |
| N-E | 47.095 | -23.545 | 5.77 | Neutral |
| N-N | -23.545 | 47.095 | 5.77 | Neutral |
| N-W | -47.095 | 23.545 | 5.77 | Neutral |
| CENTER | 0 | 0 | 8.77 | Neutral |

Published base envelope 5.61 in, top 3.49 in, opening diameter 2.37 in. The model
reconstructs rounded-square outlines and the ribbed plinth; fillets are approximate.
The upper opening remains empty in both visible and collision meshes.

## Scoring-object positions

`field.mjs` is the editable inventory generator. Every body gets a stable ID and
evidence label. The UI's Export field inventory produces the **complete numeric
list** of initial XYZ, rotation, type and provenance for the selected preset.

Dimensioned standing-pin anchors (field XY):

| IDs | Anchors |
|---|---|
| PIN-1 through PIN-4 | (-47.095,-47.095), (-23.545,-23.545), (23.545,23.545), (47.095,47.095) |
| PIN-5 through PIN-8 | (-23.545,0), (0,-23.545), (0,23.545), (23.545,0) |
| WALL-PIN-1 through 4 | (±23.545,-68.625), (±23.545,68.625) |
| WALL-PIN-5 through 8 | (-68.625,±23.545), (68.625,±23.545) |
| CROSS clusters 1–4 | (-47.095,47.095), (-23.545,23.545), (23.545,-23.545), (47.095,-47.095) |

Stand-ins, not certified placements:

- Each of the eight interior anchors and eight wall-center anchors starts
  with a cup below a pin at the same XY. At each wall cluster, two additional
  empty cups stand 3.16 inches to either side. Only the center pair travels
  together during assisted pickup. See `references/SideView.png` for the
  arrangement; exact nesting depth is estimated.
- Cross clusters use a central cup plus four horizontal pins, each 5.3 inches
  from the hub. Hub anchors are dimensioned; radial bodies/orientations are inferred
  from the overview. End-color detail and the exact interlocked stack are deferred.
- Horizontal pins are not paired with their hub cup. Assisted pickup checks
  the lower piece's horizontal edge distance and vertical center against the
  grip window. A missed close cannot claim a distant stack. Scored pieces
  cannot be picked up again.
- Match includes five yellow neutral-goal pins; insertion depth is inferred.
  Skills removes them. The loader inventory is separate from these goal pins.
- Robot preload defaults to None. An optional red pin/cup at the rear grip is scenario configuration,
  not a claim of the legal/physical preload arrangement. Select Pin/Cup explicitly if needed.
- Loaders use dimensioned anchors near X=±68.335,Y=±58.765 before rotation.
  In assisted mode the first successful matchload is a single pin; later
  loads are cup then pin, bottom to top. A staged piece keeps its identity
  when carried and scored. Misses do not consume stock.
- Toggle commands are reported, but moving field toggle physics is not modeled.

## Dimensions and assumed contact properties

Pins: 6.50-inch total height; 3.16-inch flange, 2.35-inch shoulders, 1.40-inch ends.
Cups: 6.48-inch height; 3.16-inch ends, 2.32-inch waist. Cup thickness 0.09 inches
is an assumption. Shell segments preserve holes, but molded ribs/flex are omitted.
The pin center and upright orientation are stand-ins for some starting stacks.

Physics uses assumed 90 g pin / 60 g cup masses, friction .55, restitution .05.
These can be changed in `physics.mjs` once measured. Never describe these values
as hardware characterization or draw scoring-accuracy conclusions from them.

## Custom scoring-stack rehearsal override

Skills defaults to zero starting pins on the alliance goals. Match retains a
custom rehearsal stack of four upright, pre-scored yellow pins on R-W. This
override is separate from the standard field inventory above. `makeField()` still
provides the base preset; `stacks.mjs` applies the explicit custom settings.
The robot preload is configured separately and can add another pin during the
route. Set it to None when the real robot begins empty.

The bottom pin's lower chamfer is seated against the modeled 2.37-inch opening.
That puts its center about 0.316 inch above the rim, with its tip inside the
depression. This follows the simplified pin profile used by the simulator, not
an independent measurement of the real goal's seat. Upper pins retain the
illustrative 6.5-inch pitch. Initial scored pieces are fixed fixtures and are
excluded from pickup; they do not certify stack stability.

Assisted placements retain the held object IDs. A matchload stays in feed
order on every goal. For field combos, the configured first goal displays
cup below pin and the others display pin below cup. These layouts are
illustrative, not evidence of a physical score. Cups are translucent in the viewport only;
their existing physical shell geometry is unchanged.

## Robot reference

The rear grip is 9 inches behind the odometry center. Its estimated Z coordinate
is the carriage-top height minus 2.75 inches. With the carriage lowered to
6 inches, the jaw center is 3.25 inches above the floor. The side view shows
this estimated alignment; it does not certify physical clearance.
