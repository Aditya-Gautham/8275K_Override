#pragma once

/**
 * @file field.hpp
 *
 * Static model of the V5RC Override (2026-27) field, used by the wall
 * localizer to decide which distance-sensor readings can be trusted.
 *
 * Field frame: origin at field center, +X east, +Y north, walls at +/- HALF.
 * Heading: compass convention, 0 = north (+Y), clockwise positive.
 *
 * Sources: Override Game Manual v1.1 (Aug 6, 2026). Numbers marked VERIFY
 * could not be pulled from Appendix A drawings — measure them on a real field
 * (tape measure from the wall/goal to the tile seams) and update. Everything
 * here is data-only; getting a number wrong degrades filtering, never crashes.
 */

#include <cstdint>

namespace field {

// Override v2.2 Appendix A: metal-frame perimeter (278-1501), measured
// between the inside faces. Portable perimeter (276-8242) is nominally 140.40 in.
// https://manuals.vex.com/v5/override/v2.2/appendix-a/
inline constexpr float INSIDE_WALL_TO_WALL_IN = 140.50f;
inline constexpr float HALF = INSIDE_WALL_TO_WALL_IN / 2; // in, wall coordinate magnitude

enum Wall : uint8_t { WALL_NORTH = 0, WALL_SOUTH, WALL_EAST, WALL_WEST, WALL_NONE };

// ---------------------------------------------------------------------------
// Toggles — manual, definition "Toggle": triangular prisms mounted on the
// Field Perimeter, 25.8" long, face width 2.05". One per wall, centered on the
// wall (one per Quadrant). A beam that hits a Toggle instead of the wall reads
// up to ~1.78" short, off an angled face — so we REJECT beams that would land
// within the Toggle span instead of trying to model the reflection.
// ---------------------------------------------------------------------------
inline constexpr float TOGGLE_HALF_LENGTH = 12.9; // in, along the wall from wall center
inline constexpr float TOGGLE_PROTRUSION = 1.78; // in, apex of the triangular prism
// Vertical band the toggle occupies on the wall. VERIFY on a real field, then
// tighten. If your sensors are mounted clear of this band, corrections through
// the wall centers become usable again for free.
inline constexpr float TOGGLE_BAND_LOW = 2.0; // in above tiles
inline constexpr float TOGGLE_BAND_HIGH = 8.5; // in above tiles

// ---------------------------------------------------------------------------
// Generic wall obstructions (loaders, and anything else bolted to a wall).
// A beam whose wall hit lands inside a span (at a height inside the band) is
// rejected. Toggle spans are generated automatically; list extras here.
// ---------------------------------------------------------------------------
struct WallSpan {
        Wall wall;
        float lo; // in, along-wall coordinate (x for N/S walls, y for E/W walls)
        float hi; // in
        float bandLow; // in, vertical extent above tiles
        float bandHigh; // in
};

// Loaders: two adjacent to each Alliance Station (manual, "Loader"). Exact
// wall + span VERIFY — placed here assuming stations behind the east and west
// walls with loaders near the corners. Fix after one look at a real field:
// watch the per-sensor status row on the Compare screen; a sensor that streams
// rejects/outliers against a bare wall means a span here is wrong.
inline constexpr WallSpan EXTRA_OBSTRUCTIONS[] = {
    {WALL_EAST, HALF - 16.0, HALF, 0.0, 12.0}, // VERIFY loader, east wall north end
    {WALL_EAST, -HALF, -HALF + 16.0, 0.0, 12.0}, // VERIFY loader, east wall south end
    {WALL_WEST, HALF - 16.0, HALF, 0.0, 12.0}, // VERIFY loader, west wall north end
    {WALL_WEST, -HALF, -HALF + 16.0, 0.0, 12.0}, // VERIFY loader, west wall south end
};

// ---------------------------------------------------------------------------
// Goals — nine octagonal towers (manual, definition "Goal"):
//   1 neutral tall (center, 8.7"), 4 neutral short (5.8"), 4 alliance (3.25").
// Each quadrant holds one neutral short + one alliance goal; the tall goal is
// the Midfield goal at field center. A beam passing near a goal below its
// height is rejected (unknown reflection). Positions marked VERIFY are
// estimates from manual figures — measure center-of-goal to the two nearest
// walls and update. Radius is a conservative circumscribed octagon.
// ---------------------------------------------------------------------------
struct Goal {
        float x, y; // in, field frame
        float radius; // in, blocking radius for raycasts
        float height; // in, beams above this pass over
};

inline constexpr Goal GOALS[] = {
    {0.0, 0.0, 7.0, 8.7}, // neutral tall — field center
    {36.0, 36.0, 6.0, 5.8}, // VERIFY neutral short, NE quadrant
    {-36.0, 36.0, 6.0, 5.8}, // VERIFY neutral short, NW quadrant
    {-36.0, -36.0, 6.0, 5.8}, // VERIFY neutral short, SW quadrant
    {36.0, -36.0, 6.0, 5.8}, // VERIFY neutral short, SE quadrant
    {58.0, 58.0, 5.0, 3.25}, // VERIFY alliance goal, NE
    {-58.0, 58.0, 5.0, 3.25}, // VERIFY alliance goal, NW
    {-58.0, -58.0, 5.0, 3.25}, // VERIFY alliance goal, SW
    {58.0, -58.0, 5.0, 3.25}, // VERIFY alliance goal, SE
};

// Midfield (visual only, for the brain-screen map): the contested center area.
// Drawn as a diamond with this half-diagonal. VERIFY against the white tape.
inline constexpr float MIDFIELD_HALF_DIAG = 34.0; // in

// ---------------------------------------------------------------------------
// Scoring cheat-sheet (manual v1.1) — kept next to the code that plans autons:
//   Alliance pin scored: 5 | Yellow pin scored: 10 (needs Toggle/Midfield
//   ownership) | Robot ending in Midfield: 8 | Autonomous Bonus: 12 (6/6 tie)
// AWP (rule SC8): >=7 pins scored your side of the auton line, >=3 goals with
// >=2 of your pins, and NEITHER robot touching the Field Perimeter at 0:00.
// AWP criteria get HARDER for Worlds-qualifying events in the Sept 3, 2026
// manual update — re-check SC8 then.
// ---------------------------------------------------------------------------

} // namespace field
