# Revision 3 - v3 spreader, teardrop clamp ear, LLG gussets, trap clamp

Source file: `..._heat_spreader_v3_-_DB9.FCStd` (the heat spreader mirrored in X; all measurements redone against it).

| # | Change |
|---|---|
| 1 | `dmd_wall_unit`: the two +Z base-plate corners are now rounded to the same radius (R6) as the other corners. (A fillet, not a chamfer: a chamfer cannot have "the same radius".) |
| 2 | Condenser clamp ear is a **teardrop** (profile in the plane across the bolt, `CLAMP_EAR_*`): ear thickness 4.5 mm per ear (`CLAMP_EAR_T`), flexure gap 2.0 mm (`SLIT_W`), nut pocket 5.7 AF x 2.6 deep (floor behind it 1.9), round head R7.0 about the bolt axis (`CLAMP_EAR_EDGE_R`; 3.7 mm wall around the nut, >= 3.0 required), 45 deg taper (`CLAMP_EAR_TAPER_ANGLE`) down to the ring's own 5.0 mm length along the lens axis. The taper leaves the ring width 1.0 mm outside the bore radius (`CLAMP_EAR_APERTURE_MARGIN`); to get that, the bolt sits 21.15 mm above the lens axis (ear top 28.1). Checked: no ear material inside the aperture cylinder in front of or behind the ring. M3x12 bolt head seat leaves 3.0 mm under the head (`CLAMP_UNDER_HEAD`). |
| 3 | Trap clamp gap 3.0 mm (`TRAP_SLIT_W`). Each ear keeps 15.5 mm of thickness (`TRAP_EAR_T`: 13.7 insert pocket + 1.8 floor), so the ear pair grows to +-17.0. M6 head seat keeps 3.5 mm under the head (`TRAP_UNDER_HEAD`). Insert walls 4.0, floors 1.8 as before. |
| 4 | Trap mount: second -X gusset, identical to the first (18 x 80 x 6), on the +Z side of the z = 18.2 counterbore, its +Z face flush with the post's +Z face (z 26.9 ... 32.9; 3.2 mm clear of the counterbore column). |
| 5 | Base rectangle under the condenser clamp now runs toward the LLG to the centre plane of the frontmost LLG gusset, fusing with the LLG mount and that gusset (`CLAMP_NECK_TO_LLG`). |
| 6 | LLG gussets (all six) rise to the top of the LLG (collar radius above its axis; `LLG_GUSSET_TO_LLG_TOP`): height 14 -> 25.1, base 10 -> 17.9 (proportional). Where a foot would overhang the pedestal top, the base is shortened and the slope steepens: three gussets (11.8 / 16.2 mm bases, 64.8 / 57.2 deg; the rest 54.5 deg). |

Checks: 48 run, 1 failed - `overlap_real[optics_block]`, the 0.016 mm3 condenser shell that was already in the previously delivered optics_block.step.
BOM unchanged (11 unique lines).

---

# Revision 2 - accurate heat spreader, M3x5.7 inserts

Source file: `DLP_Scope_-_Minmal_layout_for_Flexture_design_-_DLP_heat_spreader_v2_-_DB9.FCStd` (put it in `input/`, or set FCSTD_PATH).
The spreader is the object labelled **Heat spreader** (a compound: body, back plate, stud, plate; zero-volume pins are ignored).

## What changed
| # | Change |
|---|---|
| 1 | `dmd_ring`: all layered-silhouette code removed. The opening is the real Heat spreader grown by `SPREADER_LATERAL_MIN` (2.0, x / y) and `SPREADER_AXIAL_MIN` (1.0, z), built per z band from thin-slab outlines. |
| 2 | Ring board bosses: radius = insert hole r + `DMD_RING_INSERT_WALL` (3.0). The spreader never trims them: every pocket keeps the full 3.0 mm wall. |
| 3 | Ring board inserts are M3x5.7 (`DMD_RING_INSERT`). The ring stays 9.0 mm thick (`DMD_MOUNT_MAX_D`); it thickens automatically (limit: spreader back - 1 mm, d 11.3) only if the pockets need it. Floors: 2.3 mm (top / bottom), **1.465 mm (left / right: the spreader plate tab sits over those axes)**, accepted as `DMD_RING_FLOOR_MIN` = 1.46. |
| 4 | LLG mount: M3x5.7 inserts (`LLG_INSERT`), M3x10 nylon-tip set screws, chimneys 4 mm taller. Wall >= 3.0, floor >= 2.4. |
| 5 | Plossl flange: M3x5.7 inserts. Flange thickened 7.4 -> 8.2 mm toward the mirror (only as far as 6.7 + 1.5 needs). All 12 bolts kept: the optics-block cut stays > 3 mm from every pocket. The script searches 12 -> 6 bolts and clocking (`PLOSSL_N_BOLTS_MAX/MIN`, `PLOSSL_BOLT_PHASE`) and stops with an error if even 6 cannot clear. Retainer screw stays M3x6 (3.9 mm into the insert). |
| 6 | `dmd_ring`: the two top corners are squared, so the +y top is one flat face across ring and tongues. |
| 7 | Last M3x3: the condenser clamp ear. Replaced by an M3x12 bolt through both ears + an M3 hex nut in a nut trap (`CLAMP_NUT`): the clamp load is carried by metal threads and the nut bears flat on the ear, with no insert pull-out in creeping plastic; both ears stay symmetric (`CLAMP_EAR_HW` 5.0, floor behind the nut 1.9 mm). **No M3x3 insert is left.** |

## Side effects
* `dmd_wall_unit` and `dmd_left_post_arm` moved ~0.6 mm toward the ring: the new spreader is narrower than the old scan, so the ring edge (not the heat-sink zone) now sets their position.
* Sliver faces / edges left by booleans are removed automatically in `Part` (every part now passes `check_solid`).
* New checks: `check_insert_pockets` (every insert pocket: depth, wall, floor; counts remaining M3x3) and `check_spreader_clearance`.

## BOM (11 unique lines)
M6x16, M3x6 low-head, M3x12, M3 washer, ring shim, #4-40x1/2, dowel, **M3 hex nut (new)**, **M3x10 nylon-tip set screw (replaces M3x6 nylon)**, insert M3x5.7, insert M6x12.7. The M3x3 insert line is gone.
Unverified links: #4-40 length, M3x10 nylon-tip part number.

## Open item
`overlap_real[optics_block]` reports 0.0165 mm3 against the condenser (a sub-micron shell). It is identical in the previously delivered `optics_block.step`; not changed here.

---

# DLP scope fixtures - merged build (Fable + Sonnet)

Run: `python dlp_scope_fixtures.py [--list] [--parts a,b] [--check] [--quick]`  (see the docstring at the top of the script).
Each fixture is a class (`PlosslHolder`, `PlosslSpacer`, `PlosslRetainer`, `DmdRing`, `DmdWallUnit`, `DmdLeftPostArm`,
`OpticsBlock`, `TrapMount`); `--parts optics_block` rebuilds and exports only that part.

## What was implemented (from your prompts; the rough_ CAD was used only to read intent)
| fixture | change |
|---|---|
| dmd_ring | tongue tops level with the ring top (y 37.7); upper tongue screw as far below the tongue top (7 mm) as the lower one is above its bottom; the 4 board holes are D4.0 M3x3 pockets (>= 4.0 deep) |
| dmd_wall_unit | post raised to 37.7; one rectangular rebate open at the top; plate ends at the gap line (z -95.3); +Z gussets keep their apex height and end 1.5 mm inside the plate edge (steeper slope); holes: rows z -106.8 (x 37.3, 87.3 only), -131.8, -156.8; joint dowels removed |
| dmd_left_post_arm | post/arm raised to 37.7; same rectangular rebate; slotted counterbored pad geometry and gusset heights unchanged; M3x5.7 inserts (D4.0 x 6.7) |
| optics_block | single rectangular base plate z -93.3 ... 26 (R4 corners, the -Z tab and the joint dowels are gone); rear LLG set screw on the 9 mm collar (z -5.0 from the collar face, 3.0 mm wall to the sleeve step; rough CAD had -4.5) |
| plossl_holder | optics_block swept 0 ... PLOSSL_BLOCK_CUT_TRAVEL = 7.7 mm toward the DLP is subtracted; PLOSSL_BLOCK_CUT_MARGIN (default 0.0, = your manual cut, 14.3 mm3) is the tuning variable |
| trap_mount, plossl_spacer, plossl_retainer | unchanged geometry |

Plate gap: PLATE_GAP = 2.0 mm, centred between the nearest M6 rows (wall z -106.8 / optics z -81.8 -> mid -94.3); measured gap 2.000 mm.

## Hardware (11 unique lines, see out/BOM.md / BOM.csv)
M6x16 (41) - M3x6 low-head (17) - M3x12 (4) - M3 washer (8) - M3x6 nylon-tip set screw (2) - #4-40x1/2 (3) - dowel 1/8x3/8 (2) -
shim 0.102 mm (as needed) - inserts: M3x3 (19), M3x5.7 (4), M6x12.7 (2).
Inserts follow the Prusa chart: M3x3 D4.0 x >=4.0, M3x5.7 D4.0 x >=6.7, M6x12.7 D8.0 x >=13.7 (INSERTS table, INSERT_DEPTH_EXTRA adds depth).
M3x5.7 is used wherever the material allows (wall / arm rebate floors).  M3x3 remains where it cannot fit: DMD ring bosses (heat spreader),
plossl flange (7.1 mm thick, needs 8.2), condenser clamp ear, and the LLG set screws (an M3x5.7 there needs an M3x10 nylon-tip screw:
`LLG_INSERT = 'M3x5.7'`, which adds a BOM line, so the default stays M3x3 + M3x6).
Counterbore / clearance variables: M6_CLEAR_D, M6_CBORE_D, M6_CBORE_DEPTH, M3_*, PLOSSL_RETAINER_CBORE_DEPTH, M4_* (#4-40), TRAP_CLAMP_*.

## Things to know
* In the attached .FCStd the heat spreader sits ~0.65 mm further -X than in the file the Fable parts were built from, so the wall unit and arm
  tip land 0.65 mm differently from your rough parts (the wall unit 0.67 mm closer to the ring axis, the arm tip 0.6 mm farther out). `DMD_ZONE_SHIFT_X` moves them back if you prefer the old position.
* The ring's 3 mm insert wall is impossible next to the spreader (3 of 4 board holes would disappear); the ring keeps a 1.0 mm wall (as in the Fable model).
* Inherited from the Sonnet model, not changed: 4 / 1 micro-sliver faces (< 0.01 mm2) in optics_block / trap_mount and a 0.016 mm3 contact of the condenser lip with the lens.
* Checks (`--check`): single valid solid, collisions vs the real parts at slide -5 / 0 / +25 mm, fixture vs fixture, counterbore columns - all pass except the two inherited items above.
  The upper-left tongue-screw hex-key column (D7) grazes the real beam trap 40-50 mm out (0.05 mm3); a D4 key clears it.
* Vendor links: McMaster numbers marked "yes" come from the Fable BOM; Prusa listings were found online; #4-40 x 1/2 (91251A110) and the M3x10 nylon screw are NOT verified.
