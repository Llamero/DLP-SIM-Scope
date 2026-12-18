#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""dlp_scope_fixtures.py - merged, parametric, FDM-printable fixture set for the DLP SIM scope (CadQuery -> STEP).

One script, eight fixtures, each a class that can be tuned and rebuilt on its own (see MODULE fixtures.py at the end):

    from Fable model :  plossl_holder, plossl_spacer, plossl_retainer, dmd_ring, dmd_wall_unit, dmd_left_post_arm
    from Sonnet model:  optics_block, trap_mount

Set FCSTD_PATH (the FreeCAD file with the real parts), put every adjustable value in the USER VARIABLES block below, then:

    python dlp_scope_fixtures.py --list
    python dlp_scope_fixtures.py --parts optics_block,trap_mount      # only these (STEP -> out/parts, out/print)
    python dlp_scope_fixtures.py                                      # everything + assembly.step + BOM.csv / BOM.md
    python dlp_scope_fixtures.py --check                              # + collision / validity checks (slow)

The first run measures the CAD (a few minutes per topic, cached in ./cache); later runs only rebuild the geometry.
Requires: cadquery (OCP), numpy.  Units mm; global frame of the CAD (+Z = image axis, +Y up; breadboard top y = -89.30).

Changes relative to the two source models (the manual 'rough_' CAD edits, re-implemented with simple geometry):
  * dmd_ring tongues, dmd_wall_unit, dmd_left_post_arm: tongue top = ring top, posts raised to the same height, one rectangular rebate
    open at the top, upper tongue screws as far below the tongue top as the lower ones are above its bottom (M3x5.7 inserts, 6.7 deep).
  * dmd_wall_unit: base plate ends at the gap line to the optics block, +Z gussets re-sloped to end inside the plate, M6 rows z -106.8
    (x 37.3, 87.3; none under the post), -131.8, -156.8.  optics_block: rectangular base plate to the same gap line, rear LLG set screw
    on the 9 mm collar, joint dowels removed.  plossl_holder: optics_block swept clearance cut.
  * hardware unified (see BOM); insert pockets follow the Prusa / CNC Kitchen chart (M3x3: D4.0 x 4.0, M3x5.7: D4.0 x 6.7, M6x12.7: D8.0 x 13.7).
"""
# IMPORTS
# ====================================================================================================================
# standard library only; the third-party imports follow the USER VARIABLES
import hashlib
import importlib
import io
import json
import math
import os
import queue
import re
import subprocess
import sys
import threading
import time
import traceback
import xml.etree.ElementTree as ET
import zipfile
from datetime import datetime
from pathlib import Path

# ####################################################################################################################
# USER VARIABLES - every adjustable value (mm, degrees); FCSTD_PATH is the input CAD file
# ####################################################################################################################
# --------------------------------------------------------------------------------------------------------------------

# ====================================================================================================================
# USER VARIABLES (everything adjustable is here; each fixture reads only its own block + COMMON)
# ====================================================================================================================
# ---- COMMON ----
# USER VARIABLES (uv_common.py)
# --------------------------------------------------------------------------------------------------------------------
# ============================================================================================================
# USER VARIABLES - project-wide part (uv_common).  Units: mm, degrees, g/cm3.  Global frame of the FreeCAD
# document: +Y up, +Z image axis, breadboard top y = -89.3.  Slide shift s: -5 (toward the DLP) ... +25.
# Every fixture part is modelled in the GLOBAL frame with the slide at s = 0.
# (No imports here: this block is pasted verbatim at the top of the final single script.)
# ============================================================================================================

# ---- files and folders -------------------------------------------------------------------------------------
PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))     # the folder this script is in; the only folder anything is written to
FCSTD_PATH = os.path.join(PROJECT_DIR, 'input', 'DLP_Scope_-_Minmal_layout_for_Flexture_design_-_DLP_heat_spreader_v3_-_DB9.FCStd')  # input CAD, read only (any file that holds the real parts; the rough_* fixtures in it are ignored)
OUT_DIR = os.path.join(PROJECT_DIR, 'out')                   # STEP files, BOM and report (parts/, print/, assembly.step)
CACHE_DIR = os.path.join(PROJECT_DIR, 'cache')               # derived data keyed to the .FCStd (rebuildable): real/ = real parts as BRep, measure/ = measurements
MEASURE_DIR = os.path.join(PROJECT_DIR, 'measure')           # unused here (kept for the measurement modules)

# ---- slide motion --------------------------------------------------------------------------------------------
SLIDE_SHIFTS = (-5.0, 0.0, 25.0)       # mm, slide shifts every check must pass (SPEC: -5 / 0 / +25)
S_HARD_STOP = -7.0                     # mm, shift where the slide meets the fixed stop block (fixture pairs: overlap 0 enforced; real parts: report only)
SWEEP_CHECK_STEP = 2.5                 # mm, extra shifts every this many mm between the listed ones (moving vs fixed)

# ---- printer and material ------------------------------------------------------------------------------------
PRINTER_VOLUME = (330.0, 320.0, 325.0)  # mm, build volume x, y, z (Bambu Lab H2C); z = print height
PC_DENSITY = 1.20                       # g/cm3, polycarbonate; parts are counted solid (100 % infill)

# ---- fits (all on DIAMETER unless stated) --------------------------------------------------------------------
BORE_CLEARANCE = 0.20                  # mm, added to a real part's diameter for a free bore around it
SLIP_FIT = 0.20                        # mm, total clearance of a slip fit (tongue in rebate, left arm)
SNUG_FIT = 0.10                        # mm, total clearance of a snug fit (tongue in the right wall)
DOWEL_PRESS_INTERFERENCE = 0.05        # mm, dowel bore = DOWEL_PIN_D - this (pin pressed into the fixture)
DOWEL_PIN_D = 3.175                    # mm, mirror dowel pin diameter (1/8 in; the mirror's holes are 3.188); change MIRROR_DOWEL_LENGTHS with it

# ---- screws: socket-head cap screws (clearance d, counterbore d, counterbore depth, head height) --------------
M6_CLEAR_D = 6.6                       # mm, M6 clearance hole
M6_CBORE_D = 11.0                      # mm, M6 counterbore diameter
M6_CBORE_DEPTH = 6.5                   # mm, M6 counterbore depth below the plate top
M6_HEAD_H = 6.0                        # mm, M6 socket head height
M3_CLEAR_D = 3.4                       # mm, M3 clearance hole
M3_CBORE_D = 6.5                       # mm, M3 counterbore diameter (head 5.5)
M3_CBORE_DEPTH = 3.5                   # mm, M3 counterbore depth
M3_HEAD_H = 3.0                        # mm, M3 socket head height
N440_CLEAR_D = 3.3                     # mm, #4-40 clearance hole (free fit 3.26)
N440_CBORE_D = 5.6                     # mm, #4-40 counterbore diameter (head 4.65)
N440_CBORE_DEPTH = 3.2                 # mm, #4-40 counterbore depth
N440_HEAD_H = 2.84                     # mm, #4-40 socket head height
SCREWS = {                             # lookup table of the three screw sizes above (same numbers; round 3: M4 / M5 dropped)
    'M6': {'clear_d': M6_CLEAR_D, 'cbore_d': M6_CBORE_D, 'cbore_depth': M6_CBORE_DEPTH, 'head_h': M6_HEAD_H},
    'M3': {'clear_d': M3_CLEAR_D, 'cbore_d': M3_CBORE_D, 'cbore_depth': M3_CBORE_DEPTH, 'head_h': M3_HEAD_H},
    '#4-40': {'clear_d': N440_CLEAR_D, 'cbore_d': N440_CBORE_D, 'cbore_depth': N440_CBORE_DEPTH,
              'head_h': N440_HEAD_H},
}
M3_INSERT_HOLE = (4.0, 6.5)            # mm, heat-set insert hole for M3: (diameter, depth)
M3_NUT_POCKET = (5.7, 2.6)             # mm, hex nut pocket for M3: (across flats incl. 0.2 clearance, depth)

# ---- breadboard and base plates ------------------------------------------------------------------------------
BOARD_TOP_Y = -89.3                    # mm, breadboard top face (MB3030_M; checked against the CAD at run time)
BOARD_REAR_Z = -219.3                  # mm, breadboard rear edge (-Z end, behind the DMD; checked against the CAD)
BOARD_T = 12.7                         # mm, breadboard thickness, tapped through (checked against the CAD)
M6_THREAD_MIN = 8.0                    # mm, min M6 thread engagement in the breadboard
M6_BOARD_LENGTHS = (12, 16, 20, 25)    # mm, stock M6 SHCS lengths for the board bolts (longest that stays 0.5 inside the board is used)
BASE_T = 12.0                          # mm, base plate thickness (plates stand on BOARD_TOP_Y)
BASE_FILLET_R = 6.0                    # mm, fillet radius of the vertical edges of base plates
ACCESS_COLUMN_TOP_Y = 130.0            # mm, counterbore access columns run from the screw seat up to this y
ACCESS_FREE_HEIGHT_MIN = 65.0          # mm, no other fixture part may enter an M6 access column (board or slide slot) lower than this above its head seat (Ryan, answer 1)

# ---- keep-outs and clearances --------------------------------------------------------------------------------
STAGE_KEEPOUT_RADIAL = 3.0             # mm, SPEC: radial (x, y) margin around slide (swept) and stage body
STAGE_KEEPOUT_AXIAL = 10.0             # mm, SPEC: axial (z) margin around slide (swept) and stage body
MOVING_GAP_MIN = 1.0                   # mm, min gap moving plossl parts <-> fixed fixture parts near the mirror
BEAM_MARGIN = 3.0                      # mm, min gap of any fixture to the off-state beam hull
SPREADER_LATERAL_MIN = 2.0             # mm, clearance of the DMD ring opening around the real heat spreader in x / y (the opening is the spreader grown by this)
SPREADER_AXIAL_MIN = 1.0               # mm, clearance of the DMD ring opening around the real heat spreader in z (also: the ring back stays this far in front of the spreader back)
DB9_MIN = 5.0                          # mm, min clearance to the DB9 cable and the stage's DB9 receptacle
HEATSINK_MARGIN = 10.0                 # mm, heat-sink zone = spreader footprint grown by this
HEATSINK_ZONE_START = 9.0              # mm, the zone starts this far behind the board back surface (along n = -Z)
RESERVE_MIRROR_R = 11.0                # mm, reserved disc radius about the mirror axis (mirror seat, plossl builder keeps free)
RESERVE_MIRROR_T = 12.0                # mm, reserved disc depth behind the mirror back plane (c = 0 ... this, along +n)
RESERVE_KEY_D = 7.0                    # mm, reserved hex-key column diameter on each #4-40 screw axis
RESERVE_KEY_LEN = 80.0                 # mm, reserved hex-key column length along +n from the back plane

# ---- light paths ----------------------------------------------------------------------------------------------
LENS_APERTURE_R = 23.4                 # mm, lens B front aperture radius used for the DMD -> lens path (lip, spacer and retainer bores are 23.5, i.e. 0.1 outside it)
IMAGE_OUT_R = 23.4                     # mm, radius of the image-side cylinder behind lens A (same clear aperture as the front; the retainer bore is 23.5)
IMAGE_OUT_Z_END = 85.0                 # mm, z where the image-side cylinder ends

# ---- check tolerances ----------------------------------------------------------------------------------------
OVERLAP_TOL = 1e-6                     # mm3, a boolean common volume above this counts as a collision ...
CONTACT_THICKNESS = 1e-3               # mm, ... unless its mean thickness 2V/A is below this (coincident-face contact)
NODE_DEFLECTION = 0.1                  # mm, mesh deflection for the mesh-node distance cross-check
ARTEFACT_NODE_MIN = 0.05               # mm, exact 0 with no overlap and node distance above this = BRepExtrema artefact
SLIVER_FACE_AREA = 0.01                # mm2, faces smaller than this count as slivers
SLIVER_EDGE_LEN = 0.01                 # mm, edges shorter than this count as slivers
PIN_TEST_OVERSIZE = 0.8                # mm, check_pin_in_hole: a pin this much larger must overlap the real part

# ---- output ----------------------------------------------------------------------------------------------------
ASSEMBLY_WITH_REAL_PARTS = False       # True: assembly.step also carries the real parts as reference bodies
PART_COLORS = {                        # (r, g, b) 0..1 per part in assembly.step: hue steps of 40 deg
    'optics_block': (0.85, 0.21, 0.21), 'dmd_wall_unit': (0.85, 0.64, 0.21), 'dmd_ring': (0.64, 0.85, 0.21),
    'dmd_left_post_arm': (0.21, 0.85, 0.21), 'plossl_holder': (0.21, 0.64, 0.85),
    'plossl_retainer': (0.21, 0.21, 0.85), 'plossl_spacer': (0.64, 0.21, 0.85), 'trap_mount': (0.85, 0.21, 0.64),
    'trap_mount_lower': (0.85, 0.21, 0.64), 'trap_mount_upper': (0.95, 0.55, 0.80)}
PART_COLOR_MIN_DIST = 0.25             # RGB distance every two of the eight parts' colours must keep (cross check)

# --------------------------------------------------------------------------------------------------------------------
# ---- heat-set inserts (Prusa / CNC Kitchen chart https://www.prusa3d.com/content/wysiwyg/fotky/cnc-k/sizes_chart.png) ----
# hole_d = pilot hole, min_depth = chart minimum blind depth, length = insert length.  Fixtures that can take the long insert use
# M3x5.7 ("standard", far better pull-out and alignment); the short M3x3 is used only where there is not enough material.
INSERTS = {
    'M3x3':    {'hole_d': 4.0, 'min_depth': 4.0,  'length': 3.0,  'od': 4.6, 'prusa': 'Heat Set Inserts - M3 short 100 pcs'},
    'M3x5.7':  {'hole_d': 4.0, 'min_depth': 6.7,  'length': 5.7,  'od': 4.6, 'prusa': 'Heat Set Inserts - M3 standard 100 pcs'},
    'M6x12.7': {'hole_d': 8.0, 'min_depth': 13.7, 'length': 12.7, 'od': 8.7, 'prusa': 'Heat Set Inserts - M6 standard 20 pcs'},
}
INSERT_DEPTH_EXTRA = 0.0               # mm, added to the chart's minimum blind depth in every insert pocket
INSERT_WALL_MIN = 3.0                  # mm, min material around an insert pocket
INSERT_FLOOR_MIN = 1.5                 # mm, min floor under a blind insert pocket

# ---- optics block <-> DMD wall unit base-plate interface and the plossl holder cut ---------------------------------------------
PLATE_GAP = 2.0                        # mm, clearance between the dmd_wall_unit and optics_block base plates; the gap is centred between the
                                       #     nearest M6 counterbore rows of the two plates (each plate reaches the midpoint minus PLATE_GAP / 2)
WALL_PLATE_X = (24.8, 99.8)            # mm, x span of the dmd_wall_unit base plate
DMD_WALL_FOOT_INSET = 1.5              # mm, the wall unit's +Z gussets end this far inside the plate edge
PLOSSL_BLOCK_CUT = True                # cut the optics block (swept toward the DLP) out of the plossl holder
PLOSSL_BLOCK_CUT_TRAVEL = 7.7          # mm, the holder is checked this far toward the DLP (spec travel 5 + margin; the slide's hard stop is at 7)
PLOSSL_BLOCK_CUT_MARGIN = 0.0          # mm, radial (all-around) clearance added to the optics block in that cut (tuning variable; 0 = as in the rough CAD)
PLOSSL_BLOCK_CUT_STEP = 0.5            # mm, sweep step of the cut


# ---- PLOSSL HOLDER / SPACER / RETAINER (Fable) ----
# USER VARIABLES (uv_plossl.py)
# --------------------------------------------------------------------------------------------------------------------
# USER VARIABLES - plossl holder, spacer and retainer (filled by the plossl builder).
# Units mm / degrees.  Lens frame = fx.frames()['lens']: origin on the lens B front vertex (s = 0), axes global;
# z' = z - origin.z.  Azimuth 0 = +X, 90 = +Y.  (No imports: this block is pasted verbatim into the final script.)

# ---- lens seats and stack ------------------------------------------------------------------------------------
SEAT_R_IN = 23.5                       # mm, inner radius of the conical seat band (also the cone-fit band start)
SEAT_R_OUT = 24.5                      # mm, outer radius of the conical seat band (cone-fit band end = glass rim)
SEAT_GAP = 0.02                        # mm, every seat sits this far off its glass surface, along the surface normal
PLOSSL_BORE_FIT = 0.20                 # mm, on diameter: holder lens bore = lens OD (49.000, measured) + this
PLOSSL_LIP_R_IN = 23.5                 # mm, inner radius of the holder's front lip
PLOSSL_SPACER_R_IN = 23.5              # mm, inner radius of the spacer
PLOSSL_RETAINER_R_IN = 23.5            # mm, inner radius of the retainer
PLOSSL_SPACER_FIT = 0.20               # mm, on diameter: spacer OD = lens bore - this (slides into the bore)
PLOSSL_RETAINER_FIT = 0.20             # mm, on diameter: retainer nose OD = lens bore - this
PLOSSL_REAR_FACE_BEYOND = 0.30         # mm, holder rear face lies this far behind lens A's back rim corner (z)

# ---- ring and flange -----------------------------------------------------------------------------------------
LIP_T = 3.0                            # mm, lip front face at z' = -LIP_T (lens B front vertex plane = z' 0)
RING_WALL = 6.0                        # mm, radial ring wall around the lens bore for z' < RING_FLANGE_Z0
RING_FLANGE_Z0 = 22.0                  # mm, z' where the rear flange starts at most (it starts earlier, toward the mirror, if the insert holes + PLOSSL_INSERT_FLOOR_MIN need a thicker flange)
RING_FLANGE_R = 36.0                   # mm, outer radius of the holder flange and the retainer flange (lead max 38)
RING_OPEN_ZMAX = 13.0                  # mm, z' up to which the mirror-side opening cuts ring wall and lip
RING_OPEN_AZ_MARGIN = 3.0              # deg, widening of the measured 2 mm mirror span (achromats topic) per side
PLOSSL_OPEN_RAMP_DEG = 46.0            # deg from horizontal (print pose, +Y up): the opening's former flat downward cut face at its upper azimuth becomes ONE plane sloping along z (round 3, point 1; >= 45)
PLOSSL_OPEN_RAMP_ADD = 9.4             # mm, material added below the former cut face at z' = RING_OPEN_ZMAX, along its normal (ramp depth there); in front of zA = RING_OPEN_ZMAX - this / slope the ramp removes holder material instead (point 1: add where clearances allow, the optics wall trimmed toward the mirror base radius, the rest cut from the holder)
PLOSSL_N_BOLTS_MAX = 12                # count, most M3 bolts / heat-set inserts on the flange (the most that fit is used; evenly spaced)
PLOSSL_N_BOLTS_MIN = 6                 # count, fewest accepted: if even this many cannot be clocked clear of the optics block, the build stops and asks
PLOSSL_BOLT_PHASE = None              # deg, azimuth of the first bolt (then every 360 / n); None = searched: the clocking with the most angular room to the optics-block cut
PLOSSL_BOLT_PHASE_PREF = 15.0          # deg, clocking used when several clockings have equal room (the earlier fixed value)
PLOSSL_BOLT_SCAN_STEP = 1.0            # deg, azimuth step of the bolt-clocking scan
PLOSSL_BOLT_PHASE_STEP = 0.25          # deg, step of the clocking search
PLOSSL_BOLT_ANG_MARGIN = 1.0           # deg, extra azimuth room kept either side of a blocked sector
PLOSSL_RETAINER_T = 4.4                # mm, retainer flange thickness behind the holder rear face (limited by the
                                       #     access columns of the z = 35.7 slots, which start at z = 25.2)
PLOSSL_RETAINER_CBORE_DEPTH = 2.3      # mm, M3 counterbore depth in the retainer (DIN 7984 head 2.0 + 0.3, HARDWARE_SPEC 8; was 2.2)
PLOSSL_M3_LOWHEAD_H = 2.0              # mm, head height of the M3 low-head cap screw (DIN 7984, McMaster 93070A061)
PLOSSL_M3_LENGTHS = (5, 6)             # mm, stock M3 DIN 7984 lengths allowed for the retainer screws (longest whose tip stays PLOSSL_SCREW_TIP_CLEAR short of the hole bottom; 8 left out to keep one M3x6 line in the BOM)
PLOSSL_INSERT = 'M3x5.7'            # insert of the flange (INSERTS key)
PLOSSL_INSERT_HOLE_DEPTH = INSERTS[PLOSSL_INSERT]['min_depth'] + INSERT_DEPTH_EXTRA   # mm, depth of the flange insert holes (Prusa chart: M3x5.7 -> 6.7)
PLOSSL_INSERT_LEN = INSERTS[PLOSSL_INSERT]['length']   # mm, length of those inserts (the screw must reach into it)
PLOSSL_INSERT_WALL_MIN = INSERT_WALL_MIN           # mm, CNC Kitchen min wall W around the D4.0 insert hole (checked radially in the flange)
PLOSSL_INSERT_FLOOR_MIN = INSERT_FLOOR_MIN          # mm, min flange material behind every insert hole bottom (the flange is thickened toward the mirror only as far as this needs)
PLOSSL_SCREW_TIP_CLEAR = 0.5           # mm, min free depth between a retainer screw tip and its insert hole bottom (checked)

# ---- column, plate, braces -----------------------------------------------------------------------------------
PLOSSL_PLATE_T = 14.0                  # mm, plate thickness on the slide top (round 3: 12 -> 14 so that the common M6x16 engages 8.5 <= 9.0 in the slide with the head 0.5 below the plate top, no washer)
SLOT_HALF_TRAVEL = 5.0                 # mm, M6 slot half travel along global Z (+-5 adjust)
PLOSSL_SLOT_HOLES = ((-0.2, -26.8), (-62.7, 35.7), (-37.7, 35.7), (12.3, 35.7),
                     (-50.2, -26.8), (-50.2, -1.8), (-50.2, 23.2))   # (x, z) slide M6 holes used (Ryan, answer 1)
PLOSSL_PLATE_MINUS_Z_INSET = 0.5       # mm, plate -Z edge this far inside the slide's -Z edge
PLOSSL_PLATE_SIDE_INSET = 0.0          # mm, plate x edges this far inside the slide's sides (no side overhang)
PLOSSL_PLATE_REAR_MARGIN = 4.0         # mm, plate material behind the last slot counterbore (+Z overhang)
PLOSSL_PLATE_FILLET_R = 6.0            # mm, fillet radius of the plate's vertical edges
PLOSSL_M6_ENGAGE_MAX = 9.0             # mm, max M6 thread engagement into the slide (rails 1 mm under the plate)
PLOSSL_M6_LENGTHS = (12, 16, 20)       # mm, M6 SHCS lengths already in the BOM (McMaster 91290A; longest one within the limit is used: M6x16, the board-bolt length)
PLOSSL_SLOT_CLEAR_W = 6.8             # mm, M6 slot clearance width (HARDWARE_SPEC 8: slots 6.8; the core's slot tool cuts 6.6, the holder widens it)
PLOSSL_M6_HEAD_H = 6.0                 # mm, ISO 4762 M6 head height (McMaster 91290A667); counterbore depth must be >= this + 0.3
PLOSSL_PRINT_OVERHANG_MAX = 45.0      # deg from vertical: steepest downward face allowed in the print pose (check print_downward_faces)
PLOSSL_PRINT_HOLE_R_MAX = 2.5          # mm, horizontal holes up to this radius print without support (listed, allowed)
PLOSSL_PRINT_BRIDGE_MAX = 8.0          # mm, a downward planar face whose narrower side is at most this counts as a small bridge (listed, allowed)
PLOSSL_PRINT_SAMPLES = 8               # samples per face direction (u, v) for the downward-face check
PLOSSL_COLUMN_X = (-26.0, 6.0)         # mm, x span of the saddle column under the ring (right edge clear of the
                                       #     mirror-side opening)
PLOSSL_GUSSET_T = 6.0                  # mm, gusset thickness
PLOSSL_GUSSET_EMBED = 2.0              # mm, gusset tips reach this far into the ring wall (radially) to fuse
PLOSSL_LEFT_GUSSET_ZP = (3.0, 18.0)    # mm, z' of the two transverse (XY-plane) gussets left of the column
PLOSSL_LEFT_GUSSET_W = 17.0            # mm, their reach along -X from the column's left face (slot columns at -44.7)
PLOSSL_FRONT_GUSSET_X = -16.0          # mm, x of the longitudinal (YZ-plane) gusset in front of the ring
PLOSSL_FRONT_GUSSET_L = 12.0           # mm, its reach along -Z from the ring front face
PLOSSL_REAR_GUSSET_X = -16.0           # mm, x of the longitudinal gusset behind the holder (under the retainer)
PLOSSL_REAR_GUSSET_L = 12.0            # mm, its reach along +Z from the holder rear face
PLOSSL_RETAINER_CLEAR = 1.0            # mm, radial clearance of the rear gusset below the retainer flange
PLOSSL_PIN_TEST_D = 4.9                # mm, pin used to prove a slot centre lines up with its slide hole (d 5.0)
PLOSSL_PIN_TEST_DEPTH = 9.0            # mm, its depth into the slide hole

# --------------------------------------------------------------------------------------------------------------------

# ---- DMD RING / WALL UNIT / LEFT POST + ARM (Fable) ----
# USER VARIABLES (uv_dmd.py)
# --------------------------------------------------------------------------------------------------------------------
# USER VARIABLES - DMD wall unit, ring and the fused left post + arm (filled by the DMD builder; round 3 2026-12-01).
# Units mm.  Board frame fx.frames()['board']: u = -X, v = +Y, n = -Z (behind the board); d = depth behind the board
# back surface along n.  Absolute positions are global (x, y, z) unless the comment says (u, v) or d.

# ---- shim and depth limits ---------------------------------------------------------------------------------------
DMD_SHIM = 0.0                    # mm, seat faces of the four bosses at d = this (washer stack of this thickness restores)
DMD_RING_TOP_D = 3.2              # mm, d of the ring's top face (clears the back-side components, max 2.70)
DMD_MOUNT_MAX_D = 9.0             # mm, d of the ring's back face; the ring is thickened automatically (up to the spreader back minus SPREADER_AXIAL_MIN, ~11.3) only if the board inserts need it

# ---- hardware dimensions (dev\HARDWARE_SPEC.md / hardware_spec.json, lead decisions of 2026-12-01) ------------------
# ONE M3 insert type in the whole group: CNC Kitchen M3 x 3 SHORT (OD 4.6, hole D4.0 straight, min hole depth 4.0).
DMD_RING_FLOOR_MIN = 1.46              # mm, accepted floor behind the two side board inserts (the spreader plate tab limits it to 1.465; approved as an exception to INSERT_FLOOR_MIN)
DMD_RING_INSERT = 'M3x5.7'          # insert of the four board bosses in the ring (INSERTS key)
DMD_RING_INSERT_HOLE_D = INSERTS[DMD_RING_INSERT]['hole_d']   # mm, insert hole diameter in the ring bosses (Prusa chart: D4.0)
DMD_RING_INSERT_WALL = INSERT_WALL_MIN   # mm, material around each ring insert pocket; the spreader opening trims a boss where it must (wall is reported per hole)
DMD_M3_INSERT_D = 4.0             # mm, insert hole diameter in the wall unit / arm rebate floors (Prusa chart: D4.0)
DMD_M3_CLEAR_D = 3.4              # mm, M3 clearance hole (ISO 273 medium; tongue screw holes, 5.8 long)
DMD_M3_HEAD_D = 5.5               # mm, M3 socket head diameter (ISO 4762)
DMD_M3_HEAD_H = 3.0               # mm, M3 socket head height (ISO 4762)
DMD_M3_WASHER_OD = 7.0            # mm, M3 washer outer diameter (ISO 7089, McMaster 93475A210: 3.2 x 7.0 x 0.5)
DMD_BOARD_WASHER_T = 0.5          # mm, washer under each board screw head (the same 93475A210) on the DMD side of the board
DMD_WASHER_M3_T = 0.5             # mm, washer under the tongue screw heads (the same 93475A210)
DMD_SHIM_WASHER = (3.175, 4.76, (0.102,))   # mm, ring shim 1/8 in ID x 3/16 in OD (McMaster 18-8): (ID, OD, stock thicknesses) - tongue tip / tilt shims and the board-boss DMD_SHIM stack
DMD_M3_LENGTHS = (4, 5, 6, 8, 10, 12, 14, 16, 20)   # mm, stock M3 SHCS lengths (ISO 4762, HARDWARE_SPEC); the SHORTEST that engages is used (fewest lengths)
DMD_KEY_COLUMN_D = 7.0            # mm, hex-key / screwdriver access column diameter checked above every tongue screw head
# M6 board bolts: clearance / counterbore D and depth come from uv_common (M6_*: D6.6 / D11.0 x 6.5 = DIN 974-1, no washer), used through fx.m6_cbore.

# ---- screw engagement rules ----------------------------------------------------------------------------------------
DMD_ZONE_SHIFT_X = 0.0            # mm, shifts the measured heat-sink zone in x (the wall unit / arm positions follow it); 0 = as measured in the CAD
DMD_INSERT_DEPTH_STEP = 0.1       # mm, insert depths are rounded down to this step
DMD_SCREW_BOTTOM_CLEAR = 0.3      # mm, min free depth left below a screw tip in its insert hole
DMD_SCREW_ENGAGE_MIN = 3.0        # mm, a screw must reach through the full insert length (>= DMD_M3_INSERT_LEN into the insert; tongue screws also with DMD_TONGUE_SHIM_MAX of shims)
DMD_SHIM_TESTS = (1.0, 3.0)       # mm, DMD_SHIM values the extra:dmd step rebuilds the ring with (four seats must move by exactly that, valid solid)
DMD_SHIM_PROBES = (6.0, 10.0)     # mm, larger values rebuilt report-only: valid solid, which seats / inserts the ring can no longer hold

# ---- ring ----------------------------------------------------------------------------------------------------------
DMD_RING_MARGIN_X = 10.3          # mm, ring outer edge beyond the two side mounting holes (x)
DMD_RING_MARGIN_Y = 7.2           # mm, ring outer edge beyond the top / bottom mounting holes (y)
DMD_RING_CORNER_R = 6.0           # mm, corner radius of the ring's outer rectangle (edges parallel to Z)

# ---- tongues, rebates and tongue screws (two per tongue, one above the other: tip / tilt by shims) ------------------
DMD_TONGUE_H = 28.0               # mm, tongue height (y), centred DMD_TONGUE_Y_OFFSET above the side mounting holes' row (round 3: 24 -> 28 for two screws)
DMD_TONGUE_Y_OFFSET = 3.5         # mm, tongue (and screw pair) centre above the side holes' row: the D7 key columns (to z -40) pass above the optics block (lower right, needs y >= -8.9) and below the real trap (upper left, needs y <= ~7.5)
DMD_TONGUE_SCREW_EDGE_Y = 7.0     # mm, tongue screw axes this far inside the tongue's bottom and top edge (upper screw as far below the top as the lower one is above the bottom)
DMD_TONGUE_TOP_AT_RING = True     # the tongues' top edge is level with the top of the ring (False: tongue = DMD_TONGUE_H centred as before)
DMD_PART_TOP_AT_RING = True       # wall unit, post and arm tops are level with the top of the ring (False: DMD_WALL_TOP_Y / DMD_ARM_TOP_Y)
DMD_TONGUE_INSERT = 'M3x5.7'      # insert type in the rebate floors of the wall unit and the arm
DMD_TONGUE_SCREW_EDGE = 6.0       # mm, tongue screw axis beyond the board's side edge (x): reachable from the front
DMD_TONGUE_BEYOND_SCREW = 6.0     # mm, tongue end beyond its screw axis (x)
DMD_SIDE_GAP = 1.0                # mm, gap (x) between the ring body and the arm end / wall face
DMD_ZONE_CLEAR = 0.5              # mm, arm end and wall face at least this far outside the heat-sink zone bbox (x)
DMD_ARM_END_GAP = 0.5             # mm, play (x) between the left tongue end and the end of the arm's rebate
DMD_LEFT_SLOT_HALF = 1.0          # mm, the left tongue's screw holes are slots +-this along X (slip side)
DMD_TONGUE_INSERT_LEN = INSERTS[DMD_TONGUE_INSERT]['length']
DMD_WALL_TONGUE_INSERT_DEPTH = INSERTS[DMD_TONGUE_INSERT]['min_depth'] + INSERT_DEPTH_EXTRA   # mm, insert hole depth in the wall's rebate floor (two holes)
DMD_ARM_TONGUE_INSERT_DEPTH = INSERTS[DMD_TONGUE_INSERT]['min_depth'] + INSERT_DEPTH_EXTRA    # mm, insert hole depth in the arm's rebate floor (two holes)
DMD_TONGUE_INSERT_WALL_MIN = 3.0  # mm, min wall / arm material around every tongue insert hole (over its depth)
DMD_TONGUE_SHIM_MAX = 1.0         # mm, thickest shim stack under one tongue pair the tongue screws must still hold (>= DMD_SCREW_ENGAGE_MIN)
DMD_TILT_TEST_DEG = 0.5           # deg, tip and tilt of the ring at which the tongue fits must not bind (check)

# ---- right wall unit (wall + base strip) ---------------------------------------------------------------------------
DMD_WALL_W = 38.0                 # mm, wall width (x) from its face next to the ring
DMD_WALL_BACK_Z = -125.3          # mm, z of the wall's rear face (front face = ring top plane d 3.2); clears row z -131.8
DMD_WALL_TOP_Y = 20.0             # mm, y of the wall top when DMD_PART_TOP_AT_RING is False
DMD_BASE_REAR_Z = -166.3          # mm, z of the base strip's rear edge (two hole rows behind the wall + 4 mm material)
DMD_BASE_BOLTS = ((37.3, -106.8), (87.3, -106.8), (37.3, -131.8), (62.3, -131.8), (87.3, -131.8),
                  (37.3, -156.8), (62.3, -156.8), (87.3, -156.8))   # (x, z) board holes of the base plate: rows z -106.8 (in front of the post, bolts on both sides of it; no hole under the post), -131.8 and -156.8
DMD_GUSSET_T = 6.0                # mm, gusset thickness (all DMD parts)
DMD_GUSSET_EMBED = 0.5            # mm, gussets reach this far into the faces they join (fused, not touching)
DMD_WALL_FRONT_GUSSETS = ((53.3, -16.0, None), (75.0, 5.0, None))   # (x, y of apex on the wall face, z of foot end; None = DMD_WALL_FOOT_INSET inside the plate's front edge) y-z plane, in front of the wall, between the access columns; the apex height is kept, only the slope follows the shorter plate
DMD_WALL_BACK_GUSSETS = ((50.0, 0.0, -163.0), (75.0, 0.0, -163.0))     # (x, y of apex on the wall face, z of foot end) y-z plane, behind the wall
DMD_WALL_SIDE_GUSSETS = ((-120.3, 26.0, -45.0), (-120.3, 99.3, 0.0))   # (z, x of foot end, y of apex on the wall face) x-y plane, left and right

# ---- left post + arm, ONE part dmd_left_post_arm (round 3, Ryan's point 8) ----------------------------------------
DMD_POST_X = (-102.8, -74.3)      # mm, x range of the straight column = the old arm-root footprint (right face 1.1 left of the stage keep-out)
DMD_POST_Z = (-146.3, -113.3)     # mm, z range of the column (front face 1.0 behind the counterbore of (-87.7, -106.8))
DMD_PAD_X = (-147.2, -74.3)       # mm, x range of the base pad (hole column x -137.7 added; 4 mm outside its counterbore)
DMD_PAD_Z = (-166.3, -72.3)       # mm, z range of the base pad (hole row z -81.8 added; 4 mm outside its counterbore)
DMD_PAD_BOLTS = ((-137.7, -81.8), (-137.7, -106.8), (-137.7, -131.8), (-137.7, -156.8),
                 (-112.7, -81.8), (-112.7, -106.8), (-112.7, -131.8), (-112.7, -156.8),
                 (-87.7, -81.8), (-87.7, -106.8), (-87.7, -156.8))   # (x, z) M6 counterbored ((-87.7, -131.8) lies under the column)
DMD_POST_FB_GUSSETS = ((-99.8, -10.0, -74.3), (-77.3, -10.0, -74.3), (-99.8, -30.0, -164.0), (-77.3, -30.0, -164.0))  # (x, y of apex on the column face, z of foot end) y-z plane, front (+Z) / back; x flush with the column's side faces
DMD_POST_SIDE_GUSSETS = ((-119.8, -145.0, 0.0), (-141.8, -145.0, 0.0))  # (z, x of foot end, y of apex) x-y plane, left (-X) of the column
DMD_ARM_TOP_Y = 20.0              # mm, y of the arm top = column top when DMD_PART_TOP_AT_RING is False
DMD_ARM_BACK_Z = -128.6           # mm, z of the arm beam's rear face (front face = ring top plane d 3.2)
DMD_ARM_BUTTRESS = (-56.0, -143.0)   # (x of tip along the beam, z of tip along the column) x-z triangle behind the beam, full height (arm bottom = ramp ... arm top) (Ryan's point 6)
DMD_RAMP_ANGLE = 45.0             # deg from horizontal, arm underside ramp rising from the column to the tip (Ryan: 45)
DMD_RAMP_KEEPOUT_GAP = 0.5        # mm, ramp at least this far (perpendicular) above every stage / DB9 keep-out box under the arm
DMD_REBATE_LIP_MIN = 3.0          # mm, the arm's front lip under the left rebate ends where it would be thinner than this (rebate open at the bottom from there to the tip)

# ---- print checks ----------------------------------------------------------------------------------------------------
DMD_PRINT_OVERHANG_MAX = 45.0     # deg from vertical, steepest downward face allowed in the print pose (Y up)
DMD_PRINT_BRIDGE_MAX = 8.0        # mm, a downward planar face whose narrower horizontal side is at most this counts as a small bridge (stated, allowed)
DMD_PRINT_HOLE_R_MAX = 2.5        # mm, horizontal holes up to this radius print without support (allowed, stated)
DMD_PRINT_SAMPLES = 9             # samples per face direction (u, v) for the downward-face check

# --------------------------------------------------------------------------------------------------------------------

# ---- OPTICS BLOCK and TRAP MOUNT (Sonnet) ----
# ---- OPTICS BLOCK (optics_block: mirror seat + condenser clamp + LLG mount + pedestal + base, one piece) ---------
# shim offsets (change value, regenerate; unbounded): the seat plane moves AWAY from the optic along its mounting-face
# normal by this amount, leaving a gap that a washer / shim stack of the same thickness fills.  0.0 = no gap.
MIRROR_SHIM_OFFSET = 0.0     # along the mirror back-face normal (away from the mirror)
DOWEL_PIN_DIA          = 3.2   # diameter of the dowel pins installed in the fixture (1/8 in)
DOWEL_HOLE_CLEARANCE   = 0.0   # added to the pin diameter for the fixture hole (0 = press fit; ream after printing)
PIN_HOLE_DEPTH         = 7.5   # 1/8 in x 3/8 in (9.5 mm) pins: 2.0 mm stands proud of the seat (it engages 2.0 - shim in the mirror)
MIRROR_PLATE_T         = 10.0  # seat-plate thickness behind the mirror
MIRROR_BOSS_R          = 13.5
M4_CLEAR_DIA, M4_CBORE_DIA, M4_CBORE_DEPTH = 3.4, 6.6, 3.6     # #4-40 clearance / socket-head counterbore (diameters, depth)
M4_ACCESS_LEN          = 40.0  # driver access channel behind each counterbore
# condenser lens (TL ACL25416U-A) flexure clamp
LENS_DIA         = 25.4
LENS_BORE_CLEAR  = 0.10
LENS_LIP_OFFSET  = 1.0    # moves the back (upstream) lip toward the lens by this amount
LENS_LIP_T       = 1.5
LENS_LIP_DIA     = 23.4
LENS_BAND_LEN    = 3.5    # clamped edge-band length behind the lip
LENS_WALL        = 4.5
SLIT_W           = 2.0    # mm, flexure gap between the condenser clamp ears (1.5 - 2.5: room to close before the ears touch)
CLAMP_EAR_T = 4.5       # mm, thickness of each clamp ear along the bolt (x), 4.0 - 5.0; the half-width of the ear pair is SLIT_W / 2 + this
CLAMP_NECK_HZ = 5.0     # mm, half-length (along the lens axis) of the base rectangle under the clamp on the mirror side (its LLG side runs on to the LLG mount, see CLAMP_NECK_TO_LLG)
CLAMP_NECK_TO_LLG = True # extend the base rectangle under the clamp toward the LLG until it fuses with the LLG mount and its frontmost gussets
CLAMP_EAR_EDGE_R = 7.0  # mm, bolt axis to the outer edge of the ear (6.5 - 7.5): radius of the round head of the teardrop
CLAMP_EAR_WALL_MIN = 3.0 # mm, wall around the nut pocket and the bolt counterbore (>= 3.0 = 6-7 perimeters)
CLAMP_EAR_TAPER_ANGLE = 45.0   # deg from horizontal of the teardrop's taper (>= 45 prints without support)
CLAMP_EAR_APERTURE_MARGIN = 1.0   # mm, the ear's taper never comes closer than this to the ring's inner aperture (radius of the bore)
CLAMP_HEAD_CLEAR = 0.5  # bolt counterbore sits at least this far above the ring's outer surface
CLAMP_SIDE_X = 8.0      # the pair of side gussets on the mirror side of the ring sits at x = +/- this
CLAMP_SIDE_L = 9.0      # their length toward the mirror (limited by the pedestal edge)
CLAMP_SIDE_T = 4.0
CLAMP_SIDE_TOP = -11.0  # their top (local y): stays clear of the collimated beam
CLAMP_UNDER_HEAD = 3.0  # mm, ear material under the bolt head (counterbore floor to the slit); the M3x12 bolt then ends about 2.5 mm beyond the nut ear
CLAMP_NUT = M3_NUT_POCKET     # M3 hex nut trap in the right ear: (across flats incl. clearance, depth).  The clamp bolt (M3x12) and nut replace the former M3x3 insert + M3x6 screw: metal threads carry the clamp load, the nut bears flat on the ear (no insert pull-out in creeping plastic), both ears are symmetric
# LLG (TL LLG03-4H) mount
LLG_SLEEVE_DIA   = 5.0
LLG_COLLAR_DIA   = 9.0
LLG_BORE_CLEAR   = 0.15
LLG_COLLAR_LEN   = 10.0
LLG_SHROUD_EXT   = 8.0    # mount extends this far (6-10 mm) behind the collar along the shroud
LLG_BODY_W       = 16.0
LLG_GUSSET_TO_LLG_TOP = True   # the six LLG gussets rise to the top of the LLG (collar radius above its axis); False = the old fixed height
LLG_GUSSET_H0    = 14.0   # mm, old gusset height (the proportion reference)
LLG_GUSSET_L0    = 10.0   # mm, old gusset base length (grows in proportion to the height)
LLG_GUSSET_T     = 4.0    # mm, gusset thickness
LLG_GUSSET_FOOT_MARGIN = 1.0   # mm, a gusset foot stays this far inside the pedestal top edge (the slope steepens instead of overhanging)
LLG_INSERT       = 'M3x5.7'    # insert of the two LLG set screws: 'M3x3' (set screw M3x6, the screw both source BOMs already use) or
                              #   'M3x5.7' (more secure; needs an M3x10 nylon-tip set screw, see LLG_SETSCREW_L_BY_INSERT; the chimneys grow by 4 mm)
LLG_SETSCREW_L_BY_INSERT = {'M3x3': 6.0, 'M3x5.7': 10.0}   # set-screw length that goes with each insert
LLG_SETSCREW_PRESS = 0.8   # how far the nylon tip presses into the sleeve / cable
LLG_SETSCREW_FRONT_Z = None    # set-screw position along the LLG axis, measured from the collar's tip-side face (+ = toward the tip);
                               #   None = centre of the 5 mm sleeve (LLG_SLEEVE_LEN / 2)
LLG_SETSCREW_REAR_Z = -5.0     # centred on the 9 mm collar (rough CAD: -4.5; moved back to keep >= 3 mm wall to the sleeve step)
LLG_SETSCREW_ALONG = 'min3'    # (info) rear screw is placed at LLG_SETSCREW_REAR_Z or further back so that its pocket wall stays >= INSERT_WALL_MIN
# pedestal and base
PED_TOP_Y  = -44.0         # top of the common pedestal under mirror / condenser / LLG
PED_BOX    = (26.0, 98.0, -66.0, 6.0)    # x0, x1, z0, z1 footprint
PED_GUSSET_X = (28.0, 49.8, 74.8, 96.0)  # between the M6 counterbore columns
OPT_BASE_T  = 13.0         # optics block / trap mount plate thickness (6.5 counterbore + 6.5 under the head: M6x16 everywhere)
OPT_BASE_X  = (24.0, 100.0)            # base plate x span
OPT_BASE_Z_FAR = 26.0                  # base plate +Z edge (toward the plossl side)
OPT_BASE_FILLET = 4.0                  # vertical-edge radius of the optics block and trap mount plates
M6_OPTICS = [(x, z) for x in (37.3, 62.3, 87.3) for z in (-81.8, 18.2)]       # optics block board bolts (x, z)
# ---- BEAM TRAP MOUNT (trap_mount: fixed split-ring flexure clamp on the rear barrel, on a tower left of the stage) -------
TRAP_RING_GAP   = 0.05                         # ring front face sits this far behind the collar's rear flank
TRAP_RING_W     = 28.0
TRAP_BORE_CLEAR = 0.15
TRAP_RING_WALL  = 8.0
TRAP_SLIT_W     = 3.0                           # mm, gap between the trap clamp ears
TRAP_CLAMP_CLEAR, TRAP_CLAMP_CBORE = 6.6, 11.0   # the clamp uses the same M6 x 16 screw as the base plates
TRAP_UNDER_HEAD = 3.5                           # mm, ear material under the M6 head (counterbore floor to the slit)
TRAP_EAR_T = 15.5                                 # mm, thickness of each clamp ear along the bolt (13.7 insert pocket + 1.8 floor); half-width of the ear pair = TRAP_SLIT_W / 2 + this
TRAP_TOWER_X   = (-104.0, -78.0)               # tower stays > 4 mm clear of the stage keep-out (x >= -73.2)
TRAP_TOWER_ZSPAN = 40.0                        # tower depth (Z), centred under the ring
TRAP_CLEARANCE = 3.0                           # tower-to-trap clearance (outside the ring)
TRAP_PLATE_X   = (-124.0, -77.0)
TRAP_PLATE_Z   = (-64.5, 52.0)                 # front edge (toward the DLP) fully encloses the z = -56.8 counterbores
TRAP_GUSSET2_FLUSH = True                        # second -X gusset (+Z of the z = 18.2 counterbore): its +Z face flush with the post's +Z face; False = TRAP_GUSSET2_Z
TRAP_GUSSET2_Z = 29.9                            # mm, z centre of that gusset when not flush
TRAP_PLATE_EDGE = 1.5                          # braces stay at least this far inside the plate perimeter
TRAP_M6 = [(-112.7, z) for z in (-56.8, -31.8, -6.8, 18.2, 43.2)] + [(-87.7, -56.8), (-87.7, 43.2)]

# ---- MEASURED FROM THE CAD (optics block and trap mount; global frame, mm) -----------------------------------------
MIRROR_N       = (0.28761, -0.28761, 0.91355)
MIRROR_CENTER  = (29.523, -28.855, -9.678)
MIRROR_DOWEL2  = (38.608, -28.858, -12.539)
MIRROR_BC_R    = 9.525
MIRROR_4_40_ANGLES = (60.0, 180.0, 300.0)
MIRROR_R, MIRROR_LEN = 12.7, 31.41           # body envelope behind -> in front of the back face
LLG_TIP   = (50.10, -23.40, -35.30)
LLG_DIR   = (-0.95370, 0.0, 0.30070)
LLG_SLEEVE_LEN = 20.0
LENS_COM  = (38.35, -23.37, -31.64)
LENS_DIR  = (-0.95380, 0.0002, 0.30040)
LENS_S_FLAT, LENS_S_VERTEX = -51.37, -37.37
TRAP_AXIS  = (-0.52548, 0.52548, 0.66913)      # entrance (DMD side) -> rear
TRAP_P0    = (-36.78, 36.78, -53.16)           # centre of the entrance end (s = 0); body length 110
TRAP_BARREL_R, TRAP_COLLAR_R = 31.75, 38.5
TRAP_COLLAR_S = (50.0, 60.0)                   # axial span of the central collar (rear flank at s = 60.0)
TRAP_LEN      = 110.0


# IMPORTS (third-party: CadQuery, OCP, numpy)
# ====================================================================================================================
import cadquery as cq
import numpy as np
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse, BRepAlgoAPI_Section
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import (BRepBuilderAPI_Copy, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeSolid, BRepBuilderAPI_MakeVertex, BRepBuilderAPI_Sewing,
    BRepBuilderAPI_Transform)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepGProp import BRepGProp, BRepGProp_Face
from OCP.BRepIntCurveSurface import BRepIntCurveSurface_Inter
from OCP.BRepLib import BRepLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeOffset
from OCP.BRepPrimAPI import (BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism,
    BRepPrimAPI_MakeRevol)
from OCP.BRepTools import BRepTools, BRepTools_WireExplorer
from OCP.Bnd import Bnd_Box
from OCP.GCPnts import GCPnts_AbscissaPoint, GCPnts_QuasiUniformDeflection
from OCP.GProp import GProp_GProps
from OCP.GeomAbs import (GeomAbs_Arc, GeomAbs_BSplineSurface, GeomAbs_BezierSurface, GeomAbs_Circle, GeomAbs_Cone,
    GeomAbs_Cylinder, GeomAbs_Line, GeomAbs_Plane, GeomAbs_Sphere, GeomAbs_SurfaceOfExtrusion,
    GeomAbs_SurfaceOfRevolution, GeomAbs_Torus)
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.ShapeAnalysis import ShapeAnalysis_FreeBounds
from OCP.ShapeFix import ShapeFix_Shape
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.TopAbs import (TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_ON, TopAbs_REVERSED, TopAbs_SHELL, TopAbs_SOLID,
    TopAbs_VERTEX, TopAbs_WIRE)
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopTools import TopTools_HSequenceOfShape, TopTools_IndexedDataMapOfShapeListOfShape, TopTools_ListOfShape
from OCP.TopoDS import TopoDS, TopoDS_Compound, TopoDS_Shape
from OCP.gp import gp_Ax1, gp_Ax2, gp_Ax3, gp_Dir, gp_Lin, gp_Pln, gp_Pnt, gp_Pnt2d, gp_Quaternion, gp_Trsf, gp_Vec

# every project-module alias points at this script (the modules are concatenated below)
fs = fx = measure_achromats = measure_board_stage = measure_condenser_llg = measure_dmd = measure_mirror = measure_trap = part_dmd = part_optics = part_plossl = part_trap = sys.modules[__name__]

# ====================================================================================================================

# MODULE fcstd_scene.py - CAD reader (reads the BRep geometry straight out of the .FCStd)
# ====================================================================================================================
"""fcstd_scene.py - read real-part geometry straight out of a FreeCAD .FCStd (no FreeCAD needed).

An .FCStd is a zip archive:
  Document.xml     objects, labels, placements, links (App::Part containers nest)
  GuiDocument.xml  per-object visibility
  *.brp            one OpenCascade BRep file per shape

Rule (checked per object at load time, see FCDoc.shape): the stored BRep already carries the
object's OWN Placement as its root location; the placements of all enclosing App::Part
containers are not in the BRep and are applied here:
    global shape = P_outermost * ... * P_parent * (stored shape)

Everything returned is in the document's global frame, millimetres.

CLI:  python -I fcstd_scene.py <file.FCStd> --export <cache_dir>     (build the cache, print a table)
"""



# ----------------------------------------------------------------------------------------------
# Which FreeCAD objects make up each real part.  ('container', label[, labels to leave out]) takes
# every effectively visible shape below that App::Part; ('object', label) takes one object.
# ----------------------------------------------------------------------------------------------
SCENE = {
    'breadboard':  ('container', 'MB3030_M'),
    'llg':         ('container', 'TL LLG03-4H003'),
    'condenser':   ('object', 'TL ACL25416U-A'),
    'mirror':      ('object', 'TL MPD139-P01'),
    'lens_a':      ('object', 'EO 35-997 a'),
    'lens_b':      ('object', 'EO 35-997 b'),
    'trap':        ('object', 'Beam Trap EO 13-516'),
    'top_slide':   ('object', 'Top slide assembly'),
    'stage_fixed': ('container', 'Optics Focus MOX-02-30', ['Top slide assembly']),
    'evm':         ('container', 'dlplcr90evm_mech_ptc_Oct19'),
    'spreader':    ('object', 'Heat spreader'),
    'db9':         ('object', 'DB9 Cable'),
}
MOVING_KEYS = ('top_slide', 'lens_a', 'lens_b')   # translate along global Z with the stage's top slide


# ------------------------------------------- placements ---------------------------------------
def _trsf(pl):
    t = gp_Trsf()
    x, y, z, w = pl['Q']
    t.SetRotation(gp_Quaternion(x, y, z, w))
    t.SetTranslationPart(gp_Vec(*pl['P']))
    return t


def _trsf_vals(t):
    return [t.Value(i, j) for i in (1, 2, 3) for j in (1, 2, 3, 4)]


def _same_trsf(a, b, tol_r=1e-7, tol_t=1e-5):
    va, vb = _trsf_vals(a), _trsf_vals(b)
    return all(abs(va[k] - vb[k]) <= (tol_t if k % 4 == 3 else tol_r) for k in range(12))


def _read_brep(data):
    s = TopoDS_Shape()
    head = data[:40]
    if head.lstrip().startswith(b'DBRep') or b'CASCADE' in head:
        BRepTools.Read_s(s, io.BytesIO(data), BRep_Builder())
    else:  # binary BRep (FreeCAD option "save as binary brep")
        from OCP.BinTools import BinTools
        BinTools.Read_s(s, io.BytesIO(data))
    if s.IsNull():
        raise ValueError('BRep could not be read')
    return s


class FCDoc:
    """Object table of a FreeCAD document plus access to its shapes in the global frame."""

    def __init__(self, path):
        self.path = path
        self.zip = zipfile.ZipFile(path)
        doc = ET.fromstring(self.zip.read('Document.xml'))
        self.program_version = doc.attrib.get('ProgramVersion')
        self.order, self.obj = [], {}
        self.stats = {'own_in_brep': 0, 'own_applied': 0, 'mismatch': []}
        for o in doc.find('Objects'):
            if o.tag == 'Object':
                n = o.attrib['name']
                self.order.append(n)
                self.obj[n] = {'name': n, 'type': o.attrib.get('type'), 'label': n, 'placement': None,
                               'brp': None, 'group': [], 'links': {}, 'visible': True}
        for o in doc.find('ObjectData'):
            r = self.obj.get(o.attrib.get('name'))
            if r is None:
                continue
            for p in o.iter('Property'):
                kids = list(p)
                if not kids:
                    continue
                k, pn = kids[0], p.attrib.get('name')
                a = k.attrib
                if pn == 'Label' and k.tag == 'String':
                    r['label'] = a.get('value')
                elif pn == 'Placement' and k.tag == 'PropertyPlacement':
                    r['placement'] = {'P': (float(a['Px']), float(a['Py']), float(a['Pz'])),
                                      'Q': (float(a['Q0']), float(a['Q1']), float(a['Q2']), float(a['Q3']))}
                elif pn == 'Shape' and k.tag == 'Part':
                    r['brp'] = a.get('file') or None
                elif pn == 'Group' and k.tag == 'LinkList':
                    r['group'] = [c.attrib.get('value') for c in k]
                elif k.tag == 'Link' and a.get('value'):
                    r['links'][pn] = [a['value']]
                elif k.tag == 'LinkList':
                    r['links'][pn] = [c.attrib.get('value') for c in k]
        if 'GuiDocument.xml' in self.zip.namelist():
            gui = ET.fromstring(self.zip.read('GuiDocument.xml'))
            for vp in gui.iter('ViewProvider'):
                r = self.obj.get(vp.attrib.get('name'))
                if r is None:
                    continue
                for p in vp.iter('Property'):
                    if p.attrib.get('name') == 'Visibility':
                        kids = list(p)
                        if kids:
                            r['visible'] = kids[0].attrib.get('value') == 'true'
                        break
        self.parent = {}
        for n in self.order:
            for c in self.obj[n]['group']:
                self.parent.setdefault(c, n)

    # ---- tree queries
    def chain(self, name):
        """Enclosing containers, innermost first."""
        out, seen = [], set()
        while name in self.parent and name not in seen:
            seen.add(name)
            name = self.parent[name]
            out.append(name)
        return out

    def effective_visible(self, name):
        return self.obj[name]['visible'] and all(self.obj[a]['visible'] for a in self.chain(name))

    def by_label(self, label):
        hits = [n for n in self.order if self.obj[n]['label'] == label]
        if len(hits) != 1:
            raise KeyError('label %r matches %d objects' % (label, len(hits)))
        return hits[0]

    def descendants(self, name):
        out = []
        for c in self.obj[name]['group']:
            out.append(c)
            out.extend(self.descendants(c))
        return out

    def visible_shapes_under(self, container_label, exclude_labels=()):
        top = self.by_label(container_label)
        return [n for n in self.descendants(top)
                if self.obj[n]['brp'] and self.effective_visible(n) and self.obj[n]['label'] not in exclude_labels]

    # ---- geometry
    def container_trsf(self, name):
        t = gp_Trsf()
        for a in reversed(self.chain(name)):          # outermost first
            pl = self.obj[a]['placement']
            if pl:
                t = t.Multiplied(_trsf(pl))
        return t

    def shape(self, name):
        """Shape of one object in the GLOBAL frame."""
        r = self.obj[name]
        s = _read_brep(self.zip.read(r['brp']))
        own = _trsf(r['placement']) if r['placement'] else gp_Trsf()
        loc = s.Location().Transformation()
        if _same_trsf(loc, own):
            self.stats['own_in_brep'] += 1
        elif _same_trsf(loc, gp_Trsf()):
            s = s.Moved(TopLoc_Location(own))         # stored without its own placement: apply it
            self.stats['own_applied'] += 1
        else:
            self.stats['mismatch'].append(name)       # keep the BRep location, but report it
        return s.Moved(TopLoc_Location(self.container_trsf(name)))


def compound(shapes):
    c = TopoDS_Compound()
    b = BRep_Builder()
    b.MakeCompound(c)
    for s in shapes:
        b.Add(c, s)
    return c


class Scene:
    """Real parts by key (see SCENE), global frame, with an optional on-disk BRep cache."""

    def __init__(self, fcstd, cache_dir=None):
        self.fcstd = fcstd
        self.doc = FCDoc(fcstd)
        self.cache_dir = cache_dir
        self._real = {}
        self.skipped = {}            # key -> object names left out because their geometry is unbounded
        self._cache_ok = False
        if cache_dir:
            st = os.stat(fcstd)
            self._stamp = {'path': os.path.abspath(fcstd), 'size': st.st_size, 'mtime': int(st.st_mtime)}
            sj = os.path.join(cache_dir, '_source.json')
            if os.path.exists(sj):
                with open(sj, 'r', encoding='utf-8') as f:
                    self._cache_ok = json.load(f) == self._stamp

    def names(self, key):
        spec = SCENE[key]
        if spec[0] == 'object':
            return [self.doc.by_label(spec[1])]
        return self.doc.visible_shapes_under(spec[1], spec[2] if len(spec) > 2 else ())

    def get(self, key):
        if key in self._real:
            return self._real[key]
        path = os.path.join(self.cache_dir, key + '.brep') if self.cache_dir else None
        if path and self._cache_ok and os.path.exists(path):
            s = TopoDS_Shape()
            BRepTools.Read_s(s, path, BRep_Builder())
        else:
            shapes = []
            for n in self.names(key):
                sh = self.doc.shape(n)
                if max(abs(v) for v in bbox(sh, optimal=False)) > 1e6:
                    self.skipped.setdefault(key, []).append(n)   # unbounded geometry is not a physical part
                    continue
                shapes.append(sh)
            s = shapes[0] if SCENE[key][0] == 'object' else compound(shapes)
            if path:
                os.makedirs(self.cache_dir, exist_ok=True)
                BRepTools.Write_s(s, path)
        self._real[key] = s
        return s

    __getitem__ = get

    def build_cache(self):
        for k in SCENE:
            self.get(k)
        if self.cache_dir:
            with open(os.path.join(self.cache_dir, '_source.json'), 'w', encoding='utf-8') as f:
                json.dump(self._stamp, f)
            with open(os.path.join(self.cache_dir, '_skipped.json'), 'w', encoding='utf-8') as f:
                json.dump({k: [[n, self.doc.obj[n]['label']] for n in v] for k, v in self.skipped.items()}, f)
            self._cache_ok = True


# ------------------------------------------- geometry helpers ---------------------------------
_SURF = {GeomAbs_Plane: 'plane', GeomAbs_Cylinder: 'cylinder', GeomAbs_Cone: 'cone', GeomAbs_Sphere: 'sphere',
         GeomAbs_Torus: 'torus', GeomAbs_BSplineSurface: 'bspline', GeomAbs_BezierSurface: 'bezier',
         GeomAbs_SurfaceOfRevolution: 'revolution', GeomAbs_SurfaceOfExtrusion: 'extrusion'}


def moved(shape, dx=0.0, dy=0.0, dz=0.0):
    t = gp_Trsf()
    t.SetTranslation(gp_Vec(dx, dy, dz))
    return shape.Moved(TopLoc_Location(t))


def bbox(shape, optimal=True):
    """(xmin, ymin, zmin, xmax, ymax, zmax); optimal=True is exact for analytic geometry."""
    b = Bnd_Box()
    if optimal:
        BRepBndLib.AddOptimal_s(shape, b, False, False)
    else:
        BRepBndLib.Add_s(shape, b)
    return b.Get()


def volume(shape):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    return g.Mass()


def area(shape):
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, g)
    return g.Mass()


def subshapes(shape, kind):
    out = []
    exp = TopExp_Explorer(shape, kind)
    while exp.More():
        out.append(exp.Current())
        exp.Next()
    return out


def solids(shape):
    return [TopoDS.Solid_s(s) for s in subshapes(shape, TopAbs_SOLID)]


def faces(shape):
    return [TopoDS.Face_s(f) for f in subshapes(shape, TopAbs_FACE)]


def _xyz(p):
    return (p.X(), p.Y(), p.Z())


def surface_info(face):
    """Type and defining geometry of a face in the global frame.

    plane:    point, normal (pointing OUT of the material)
    cylinder: point (on axis), dir, radius, is_hole (True = material outside, i.e. a bore)
    cone:     apex, dir, semi_angle_deg, ref_radius ; sphere: center, radius ; torus: center, dir, major, minor
    Always: type, area, uv = (u0, u1, v0, v1).
    """
    s = BRepAdaptor_Surface(face, True)
    t = s.GetType()
    rev = face.Orientation() == TopAbs_REVERSED
    d = {'type': _SURF.get(t, 'other'), 'area': area(face),
         'uv': (s.FirstUParameter(), s.LastUParameter(), s.FirstVParameter(), s.LastVParameter())}
    if t == GeomAbs_Plane:
        pl = s.Plane()
        n = pl.Axis().Direction()
        sign = (1.0 if pl.Position().Direct() else -1.0) * (-1.0 if rev else 1.0)
        d.update(point=_xyz(pl.Location()), normal=(sign * n.X(), sign * n.Y(), sign * n.Z()))
    elif t == GeomAbs_Cylinder:
        c = s.Cylinder()
        ax = c.Axis()
        d.update(point=_xyz(ax.Location()), dir=_xyz(ax.Direction()), radius=c.Radius(),
                 is_hole=(rev != (not c.Position().Direct())))
    elif t == GeomAbs_Cone:
        c = s.Cone()
        ax = c.Axis()
        d.update(apex=_xyz(c.Apex()), dir=_xyz(ax.Direction()), semi_angle_deg=math.degrees(c.SemiAngle()),
                 ref_radius=c.RefRadius(), point=_xyz(ax.Location()))
    elif t == GeomAbs_Sphere:
        c = s.Sphere()
        d.update(center=_xyz(c.Location()), radius=c.Radius())
    elif t == GeomAbs_Torus:
        c = s.Torus()
        d.update(center=_xyz(c.Location()), dir=_xyz(c.Axis().Direction()), major=c.MajorRadius(),
                 minor=c.MinorRadius())
    return d


def min_distance(a, b):
    """(distance, point_on_a, point_on_b).  0.0 can be an artifact: cross-check with overlap volume
    and point sampling before believing it."""
    d = BRepExtrema_DistShapeShape(a, b)
    if not d.IsDone() or d.NbSolution() < 1:
        return None
    return d.Value(), _xyz(d.PointOnShape1(1)), _xyz(d.PointOnShape2(1))


def _boxes_apart(ba, bb, margin=0.0):
    return (ba[3] + margin < bb[0] or bb[3] + margin < ba[0] or ba[4] + margin < bb[1] or
            bb[4] + margin < ba[1] or ba[5] + margin < bb[2] or bb[5] + margin < ba[2])


def common_volume(a, b, fuzzy=0.0):
    """Volume of (a AND b) for two single solids, plus the common shape."""
    op = BRepAlgoAPI_Common()
    la, lb = TopTools_ListOfShape(), TopTools_ListOfShape()
    la.Append(a)
    lb.Append(b)
    op.SetArguments(la)
    op.SetTools(lb)
    op.SetRunParallel(False)
    if fuzzy:
        op.SetFuzzyValue(fuzzy)
    op.Build()
    has_err = getattr(op, 'HasErrors', None)          # not exposed by every OCP build (absent in 7.9.3)
    if not op.IsDone() or (has_err is not None and has_err()):
        raise RuntimeError('boolean common failed')
    sh = op.Shape()
    return (volume(sh) if subshapes(sh, TopAbs_SOLID) else 0.0), sh


def overlap_volume(a, b):
    """Sum of pairwise common volumes over the solids of a and b (safe for compounds whose members
    touch or overlap each other).  Returns (total, [(i, j, vol), ...])."""
    sa, sb = solids(a), solids(b)
    ba = [bbox(s, optimal=False) for s in sa]
    bb = [bbox(s, optimal=False) for s in sb]
    total, hits = 0.0, []
    for i, x in enumerate(sa):
        for j, y in enumerate(sb):
            if _boxes_apart(ba[i], bb[j]):
                continue
            v, _ = common_volume(x, y)
            if v > 0.0:
                total += v
                hits.append((i, j, v))
    return total, hits


def point_in_solid(solid, p, tol=1e-6):
    """'in', 'on' or 'out' for a point (x, y, z) against one solid."""
    c = BRepClass3d_SolidClassifier(solid, gp_Pnt(*p), tol)
    st = c.State()
    return 'in' if st == TopAbs_IN else ('on' if st == TopAbs_ON else 'out')


def section(shape, point, normal):
    """Section edges (a compound) of shape with the plane through point with the given normal."""
    op = BRepAlgoAPI_Section(shape, gp_Pln(gp_Pnt(*point), gp_Dir(*normal)), False)
    op.SetRunParallel(False)
    op.Build()
    if not op.IsDone():
        raise RuntimeError('section failed')
    return op.Shape()


def fmt_box(b):
    return 'x[%.3f, %.3f] y[%.3f, %.3f] z[%.3f, %.3f]' % (b[0], b[3], b[1], b[4], b[2], b[5])


# ------------------------------------------- CLI ----------------------------------------------
def _main(argv):
    fcstd = argv[1]
    cache = argv[argv.index('--export') + 1] if '--export' in argv else None
    sc = Scene(fcstd, cache)
    print('FreeCAD', sc.doc.program_version, ' objects:', len(sc.doc.order))
    print('key | objects | solids | faces | bbox (global, mm) | volume mm^3')
    for k in SCENE:
        s = sc.get(k)
        nsol = len(subshapes(s, TopAbs_SOLID))
        nfac = len(subshapes(s, TopAbs_FACE))
        b = bbox(s, optimal=nfac < 20000)
        vol = volume(s) if nfac < 50000 else float('nan')
        print('%-12s | %3d | %3d | %6d | %s | %.1f' % (k, len(sc.names(k)), nsol, nfac, fmt_box(b), vol))
        sys.stdout.flush()
    if cache:
        sc.build_cache()
    print('own placement already in BRep:', sc.doc.stats['own_in_brep'], ' applied here:',
          sc.doc.stats['own_applied'], ' mismatching:', sc.doc.stats['mismatch'])
    print('left out (unbounded geometry):', {k: [sc.doc.obj[n]['label'] for n in v] for k, v in sc.skipped.items()})
    # sanity check against the two facts given in the spec
    bb = sc.get('breadboard')
    b = bbox(bb)
    print('breadboard top face y = %.4f (spec: -89.30), size %.2f x %.2f x %.2f' %
          (b[4], b[3] - b[0], b[4] - b[1], b[5] - b[2]))
    holes = {}
    for f in faces(bb):
        i = surface_info(f)
        if i['type'] == 'cylinder' and abs(abs(i['dir'][1]) - 1.0) < 1e-6 and i['is_hole']:
            holes.setdefault(round(i['radius'], 3), set()).add((round(i['point'][0], 3), round(i['point'][2], 3)))
    for r in sorted(holes):
        pts = sorted(holes[r])
        rx = sorted({round((p[0] + 62.7) % 25.0, 3) for p in pts})
        rz = sorted({round((p[1] + 106.8) % 25.0, 3) for p in pts})
        print('  Y-axis bores r=%.3f: %d axes, x[%.1f..%.1f] z[%.1f..%.1f], (x+62.7) mod 25 = %s, (z+106.8) mod 25 = %s'
              % (r, len(pts), pts[0][0], pts[-1][0], min(p[1] for p in pts), max(p[1] for p in pts), rx[:6], rz[:6]))

# ====================================================================================================================
# heat spreader helper: the accurate 'Heat spreader' object is a compound of several solids
# ====================================================================================================================
DMD_KEEPOUT_FUSE_FUZZY = 0.02          # mm, fuzzy value when the z bands of the ring opening are fused into one tool
SPREADER_FUSE_FUZZY = 0.02             # mm, fuzzy value of the fuse (the CAD leaves a 0.006 mm gap between the back plate and the body)
SPREADER_MIN_SOLID_VOLUME = 1.0        # mm3, solids of the 'Heat spreader' compound below this are zero-volume pins / slivers and are ignored


def spreader_solids(sp_compound):
    """The real solids of the 'Heat spreader' compound (zero-volume slivers dropped)."""
    return [x for x in solids(sp_compound) if volume(x) >= SPREADER_MIN_SOLID_VOLUME]


def spreader_union(sp_compound):
    """The 'Heat spreader' compound fused into one solid (its parts overlap / touch)."""
    parts = spreader_solids(sp_compound)
    if len(parts) == 1:
        return parts[0]
    f = BRepAlgoAPI_Fuse()
    a, b = TopTools_ListOfShape(), TopTools_ListOfShape()
    a.Append(parts[0])
    for x in parts[1:]:
        b.Append(x)
    f.SetArguments(a)
    f.SetTools(b)
    f.SetFuzzyValue(SPREADER_FUSE_FUZZY)
    f.Build()
    r = BRepBuilderAPI_Copy(f.Shape()).Shape()
    u = ShapeUpgrade_UnifySameDomain(r, True, True, True)
    u.Build()
    out = solids(u.Shape())
    if len(out) != 1:
        raise RuntimeError('heat spreader parts do not fuse into one solid (%d)' % len(out))
    return out[0]


# ====================================================================================================================
# MODULE measure_dmd.py - measurement topic dmd
# ====================================================================================================================
"""measure_dmd.py - DMD topic: the DLPLCR90EVM board (scene key 'evm'), the heat spreader ('spreader') and the
DB9 cable ('db9').  Measurement only: nothing here designs or builds a fixture part.

    measure(sc) -> dict      JSON-serialisable, deterministic (no timings in the result)
    CLI: python -I dev\\measure_dmd.py [--no-plots]   -> measure\\dmd.json (+ PNG plots under measure\\plots\\)

Inside measure(): standard library, OCP and fcstd_scene only.  matplotlib is used by the CLI plot step only.
Every private name starts with _dmd_ so modules can be concatenated.  Global frame of the FreeCAD document, mm.
Board frame (see result['board']['frame']): origin = DMD array centre projected onto the board BACK surface,
n = normal pointing behind the board (away from the optics), u, v in-plane, (u, v, n) right-handed:
    u = (-1, 0, 0), v = (0, 1, 0), n = (0, 0, -1)       x = O.x - u,  y = O.y + v,  z = O.z - d   (d = depth along n)
(u to the right and v up for a viewer standing behind the board and looking toward the optics; it is also the
EVM container's own CAD frame, which is rotated 180 deg about Y.)
"""

_DMD_DEV = os.path.dirname(os.path.abspath(__file__))



# ------------------------------------------------------------------ parameters (measurement, not design)
_DMD_PCB_LABEL = 'dlplcr90evm_mech_ptc'
_DMD_DMD_CONTAINER = '2510425-TA-9-WQXGA-DMD-revB'
_DMD_SOCKET_LABEL = '2505027'
_DMD_MOUNT_HOLE_D = 3.5          # SPEC: "four EVM 3.5 mm mounting holes"
_DMD_LAYER_STEP = 0.5            # section / slab spacing along n
_DMD_LAYER_MAX = 10.0            # sections from the back surface to 10 mm behind it
_DMD_PIX = 0.025                 # raster pitch for silhouettes (mm)
_DMD_DP_TOL = 0.05               # polygon decimation tolerance (mm)
_DMD_RING_TOP = 3.2              # SPEC: ring top 3.2 mm behind the board
_DMD_RING_MAX = 9.0              # SPEC: mount at most 9 mm behind the board
_DMD_LAT_CLR = 3.0               # CLI default only: the generator passes SPREADER_LATERAL_MIN (lateral clearance around the spreader)
_DMD_AX_GAP = 1.0                # CLI default only: the generator passes SPREADER_AXIAL_MIN (axial gap)
_DMD_HS_MARGIN = 10.0            # SPEC: heat-sink zone = spreader footprint + 10 mm
_DMD_ANNULUS_OUT = 15.0          # task: ring annulus from outline + 3 out to about + 15
_DMD_HOLE_NEAR = 6.0             # task: what stands within 6 mm of each mounting-hole axis
_DMD_DB9_CLR = 5.0               # SPEC: left arm / post >= 5 mm from the DB9 cable
_DMD_NEAR = 60.0                 # task: real parts within 60 mm of the board
_DMD_SHIFTS = (-5.0, 0.0, 25.0)  # slide shifts s
_DMD_BB_TOP = -89.30             # SPEC: breadboard top face y
_DMD_BB_PITCH = 25.0
_DMD_BB_X0, _DMD_BB_Z0 = -62.7, -106.8
_DMD_CBORE_R = 5.5               # column radius used to call a breadboard hole "free" (M6 SHCS head 10 mm + margin)
_DMD_EPS = 1e-6
_DMD_COL_H = 30.0               # height of that column above the breadboard top


def _dmd_log(msg):
    print(msg)
    sys.stdout.flush()


def _dmd_r(v, nd=3):
    if isinstance(v, (list, tuple)):
        return [_dmd_r(x, nd) for x in v]
    if v is None:
        return None
    r = round(float(v), nd)
    return 0.0 if r == 0 else r


def _dmd_box(b, nd=3):
    return {'x': _dmd_r([b[0], b[3]], nd), 'y': _dmd_r([b[1], b[4]], nd), 'z': _dmd_r([b[2], b[5]], nd)}


def _dmd_box_gap(a, b):
    """Euclidean gap between two axis-aligned boxes (0 if they overlap)."""
    dx = max(0.0, a[0] - b[3], b[0] - a[3])
    dy = max(0.0, a[1] - b[4], b[1] - a[4])
    dz = max(0.0, a[2] - b[5], b[2] - a[5])
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _dmd_common(a, b):
    """Volume of a AND b (own version: fcstd_scene.common_volume calls HasErrors(), missing in this OCP build)."""
    op = BRepAlgoAPI_Common()
    la, lb = TopTools_ListOfShape(), TopTools_ListOfShape()
    la.Append(a)
    lb.Append(b)
    op.SetArguments(la)
    op.SetTools(lb)
    op.SetRunParallel(False)
    op.Build()
    if not op.IsDone():
        raise RuntimeError('boolean common failed')
    sh = op.Shape()
    return (volume(sh) if solids(sh) else 0.0), sh


_DMD_DIST_ARTIFACTS = []


def _dmd_dist_raw(a, b):
    d = BRepExtrema_DistShapeShape(a, b)
    if not d.IsDone() or d.NbSolution() < 1:
        return None
    p, q = d.PointOnShape1(1), d.PointOnShape2(1)
    return d.Value(), (p.X(), p.Y(), p.Z()), (q.X(), q.Y(), q.Z())


def _dmd_dist_ok(r, a, b):
    """A BRepExtrema answer is accepted only if each point lies in (the bbox of) its own shape and the value is
    not below the box-gap lower bound.  This catches the 0.0 artefact seen with stage_fixed solid 10."""
    if r is None:
        return False
    ba, bb = bbox(a, optimal=False), bbox(b, optimal=False)
    tol = 1e-3
    inside = lambda p, b: all(b[k] - tol <= p[k] <= b[k + 3] + tol for k in range(3))
    return inside(r[1], ba) and inside(r[2], bb) and r[0] >= _dmd_box_gap(ba, bb) - tol


def _dmd_dist(a, b):
    """BRepExtrema distance (value, point on a, point on b), validated; arguments swapped once if needed."""
    r = _dmd_dist_raw(a, b)
    if _dmd_dist_ok(r, a, b):
        return r
    r2 = _dmd_dist_raw(b, a)
    if r2 is not None:
        r2 = (r2[0], r2[2], r2[1])
        if _dmd_dist_ok(r2, a, b):
            _DMD_DIST_ARTIFACTS.append('first answer %.4f rejected, swapped call gave %.4f' % (r[0] if r else -1, r2[0]))
            return r2
    _DMD_DIST_ARTIFACTS.append('BRepExtrema answer %.4f rejected in both argument orders (points outside their shapes or below the box-gap bound)' % (r[0] if r else -1))
    return None


def _dmd_vertex(p):
    return BRepBuilderAPI_MakeVertex(gp_Pnt(*p)).Vertex()


def _dmd_zline(x, y, z0, z1):
    return BRepBuilderAPI_MakeEdge(gp_Pnt(x, y, z0), gp_Pnt(x, y, z1)).Edge()


def _dmd_edge_ends(e):
    e = TopoDS.Edge_s(e)
    p = BRep_Tool.Pnt_s(TopExp.FirstVertex_s(e))
    q = BRep_Tool.Pnt_s(TopExp.LastVertex_s(e))
    return (p.X(), p.Y(), p.Z()), (q.X(), q.Y(), q.Z())


# ------------------------------------------------------------------ 2D polygon helpers (pure Python)
def _dmd_area2(loop):
    s = 0.0
    n = len(loop)
    for i in range(n):
        x1, y1 = loop[i]
        x2, y2 = loop[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return 0.5 * s


def _dmd_bbox2(pts):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return [min(xs), min(ys), max(xs), max(ys)]


def _dmd_pip(pt, loop):
    x, y = pt
    inside = False
    n = len(loop)
    for i in range(n):
        x1, y1 = loop[i]
        x2, y2 = loop[(i + 1) % n]
        if (y1 <= y) != (y2 <= y):
            if x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
    return inside


def _dmd_seg_pt(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
    ex, ey = ax + t * dx - p[0], ay + t * dy - p[1]
    return math.sqrt(ex * ex + ey * ey)


def _dmd_pt_loops(p, loops):
    """Signed distance of a point to a region bounded by loops (even-odd): negative inside."""
    best = 1e30
    for L in loops:
        n = len(L)
        for i in range(n):
            d = _dmd_seg_pt(p, L[i], L[(i + 1) % n])
            if d < best:
                best = d
    inside = sum(1 for L in loops if _dmd_pip(p, L)) % 2 == 1
    return -best if inside else best


def _dmd_seg_seg(a, b, c, d):
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    if (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0) and o1 != 0 and o2 != 0 and o3 != 0 and o4 != 0:
        return 0.0
    return min(_dmd_seg_pt(a, c, d), _dmd_seg_pt(b, c, d), _dmd_seg_pt(c, a, b), _dmd_seg_pt(d, a, b))


def _dmd_rect_loops_dist(rect, loops):
    """(min signed distance, max corner distance) between an axis-aligned rectangle [x0,y0,x1,y1] and a region."""
    x0, y0, x1, y1 = rect
    rc = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    cd = [_dmd_pt_loops(p, loops) for p in rc]
    if min(cd) < 0:
        return min(cd), max(cd)
    for L in loops:                      # region vertex inside the rectangle
        for (x, y) in L:
            if x0 <= x <= x1 and y0 <= y <= y1:
                return 0.0, max(cd)
    best = 1e30
    for L in loops:
        n = len(L)
        for i in range(n):
            a, b = L[i], L[(i + 1) % n]
            if max(a[0], b[0]) < x0 - best or min(a[0], b[0]) > x1 + best or \
               max(a[1], b[1]) < y0 - best or min(a[1], b[1]) > y1 + best:
                continue
            for j in range(4):
                d = _dmd_seg_seg(a, b, rc[j], rc[(j + 1) % 4])
                if d < best:
                    best = d
    return best, max(cd)


def _dmd_rect_edge_dist(rect, loop):
    """Distance between the boundary of an axis-aligned rectangle and the boundary of a polygon."""
    x0, y0, x1, y1 = rect
    rc = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    n = len(loop)
    return min(_dmd_seg_seg(loop[i], loop[(i + 1) % n], rc[j], rc[(j + 1) % 4]) for i in range(n) for j in range(4))


def _dmd_dp_open(pts, tol):
    n = len(pts)
    if n < 3:
        return list(pts)
    keep = [False] * n
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = pts[i], pts[j]
        dmax, k = -1.0, -1
        for m in range(i + 1, j):
            d = _dmd_seg_pt(pts[m], a, b)
            if d > dmax:
                dmax, k = d, m
        if dmax > tol:
            keep[k] = True
            stack.append((i, k))
            stack.append((k, j))
    return [p for p, f in zip(pts, keep) if f]


def _dmd_dp_closed(loop, tol):
    """Douglas-Peucker for a closed polygon (no repeated end point)."""
    n = len(loop)
    if n <= 4:
        return list(loop)
    p0 = loop[0]
    k = max(range(n), key=lambda i: (loop[i][0] - p0[0]) ** 2 + (loop[i][1] - p0[1]) ** 2)
    a = _dmd_dp_open(loop[:k + 1], tol)
    b = _dmd_dp_open(loop[k:] + [loop[0]], tol)
    out = a[:-1] + b[:-1]
    clean = []
    for p in out:
        if not clean or abs(p[0] - clean[-1][0]) > 1e-9 or abs(p[1] - clean[-1][1]) > 1e-9:
            clean.append(p)
    return clean


def _dmd_chain(segs, nd=7):
    """Chain 2D segments ((x1,y1),(x2,y2)) into closed loops by exact (rounded) end-point matching."""
    adj = {}
    for i, (p, q) in enumerate(segs):
        kp = (round(p[0], nd), round(p[1], nd))
        kq = (round(q[0], nd), round(q[1], nd))
        if kp == kq:
            continue
        adj.setdefault(kp, []).append((i, kq))
        adj.setdefault(kq, []).append((i, kp))
    used = set()
    loops, open_chains = [], 0
    for i0, (p, q) in enumerate(segs):
        if i0 in used:
            continue
        kp = (round(p[0], nd), round(p[1], nd))
        kq = (round(q[0], nd), round(q[1], nd))
        if kp == kq:
            used.add(i0)
            continue
        used.add(i0)
        loop = [kp]
        cur = kq
        closed = False
        while True:
            if cur == kp:
                closed = True
                break
            loop.append(cur)
            nxt = None
            for (j, k) in adj.get(cur, ()):
                if j not in used:
                    nxt = (j, k)
                    break
            if nxt is None:
                break
            used.add(nxt[0])
            cur = nxt[1]
        if closed and len(loop) >= 3:
            loops.append(loop)
        else:
            open_chains += 1
    return loops, open_chains


def _dmd_region(loops):
    """Even-odd region description of loops: list of dicts with outer/hole flag, area, bbox."""
    out = []
    for i, L in enumerate(loops):
        a = _dmd_area2(L)
        depth = sum(1 for j, M in enumerate(loops) if j != i and _dmd_pip(L[0], M))
        out.append({'hole': depth % 2 == 1, 'area': abs(a), 'bbox': _dmd_bbox2(L), 'n': len(L)})
    return out


# ------------------------------------------------------------------ raster (pure Python, rows are ints)
class _DmdRaster:
    def __init__(self, x0, y0, h, W, H):
        self.x0, self.y0, self.h, self.W, self.H = x0, y0, h, W, H
        self.rows = [0] * H

    def copy_empty(self):
        return _DmdRaster(self.x0, self.y0, self.h, self.W, self.H)

    def fill(self, edges):
        """Even-odd fill of a closed 2D edge set [(x1,y1,x2,y2), ...]; pixel centres, half-open rule."""
        x0, y0, h, W, H = self.x0, self.y0, self.h, self.W, self.H
        buckets = {}
        rmax = -1
        for (x1, y1, x2, y2) in edges:
            if y1 == y2:
                continue
            if y1 > y2:
                x1, y1, x2, y2 = x2, y2, x1, y1
            ra = math.ceil((y1 - y0) / h - 0.5)
            rb = math.ceil((y2 - y0) / h - 0.5) - 1
            if ra < 0:
                ra = 0
            if rb > H - 1:
                rb = H - 1
            if ra > rb:
                continue
            buckets.setdefault(ra, []).append((rb, x1, y1, (x2 - x1) / (y2 - y1)))
            if rb > rmax:
                rmax = rb
        if not buckets:
            return
        rows = self.rows
        active = []
        for r in range(min(buckets), rmax + 1):
            if r in buckets:
                active.extend(buckets[r])
            active = [e for e in active if e[0] >= r]
            if len(active) < 2:
                continue
            yc = y0 + (r + 0.5) * h
            xs = sorted(e[1] + (yc - e[2]) * e[3] for e in active)
            m = 0
            for i in range(0, len(xs) - 1, 2):
                ca = math.ceil((xs[i] - x0) / h - 0.5)
                cb = math.ceil((xs[i + 1] - x0) / h - 0.5) - 1
                if ca < 0:
                    ca = 0
                if cb > W - 1:
                    cb = W - 1
                if cb >= ca:
                    m |= ((1 << (cb - ca + 1)) - 1) << ca
            if m:
                rows[r] |= m

    def count(self):
        return sum(r.bit_count() for r in self.rows)

    def ored(self, others):
        out = self.copy_empty()
        rows = list(self.rows)
        for o in others:
            rows = [a | b for a, b in zip(rows, o.rows)]
        out.rows = rows
        return out

    def xor_count(self, other):
        return sum((a ^ b).bit_count() for a, b in zip(self.rows, other.rows))

    def loops(self, min_area=None):
        """Boundary loops along pixel edges (outer CCW, holes CW) in world coordinates, corners only."""
        H, rows = self.H, self.rows
        out = {}

        def add(a, b):
            out.setdefault(a, []).append(b)

        for r in range(H + 1):
            below = rows[r - 1] if r >= 1 else 0
            cur = rows[r] if r < H else 0
            b = cur & ~below
            while b:
                low = b & -b
                c = low.bit_length() - 1
                b ^= low
                add((c, r), (c + 1, r))
            t = below & ~cur
            while t:
                low = t & -t
                c = low.bit_length() - 1
                t ^= low
                add((c + 1, r), (c, r))
        for r in range(H):
            cur = rows[r]
            lft = cur & ~(cur << 1)
            while lft:
                low = lft & -lft
                c = low.bit_length() - 1
                lft ^= low
                add((c, r + 1), (c, r))
            rgt = cur & ~(cur >> 1)
            while rgt:
                low = rgt & -rgt
                c = low.bit_length() - 1
                rgt ^= low
                add((c + 1, r), (c + 1, r + 1))
        loops = []
        while out:
            start = next(iter(out))
            lst = out[start]
            nxt = lst.pop()
            if not lst:
                del out[start]
            pts = [start]
            prev, cur = start, nxt
            while cur != start:
                pts.append(cur)
                cands = out.get(cur)
                dx, dy = cur[0] - prev[0], cur[1] - prev[1]
                if len(cands) == 1:
                    n2 = cands[0]
                else:                          # checkerboard vertex: prefer the right turn (keeps 4-connected regions apart)
                    pref = [(cur[0] + dy, cur[1] - dx), (cur[0] + dx, cur[1] + dy), (cur[0] - dy, cur[1] + dx)]
                    n2 = next(p for p in pref if p in cands)
                cands.remove(n2)
                if not cands:
                    del out[cur]
                prev, cur = cur, n2
            # keep corners only
            n = len(pts)
            corners = []
            for i in range(n):
                a, b, c = pts[i - 1], pts[i], pts[(i + 1) % n]
                if (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]) != 0:
                    corners.append(b)
            x0, y0, h = self.x0, self.y0, self.h
            loop = [(x0 + c * h, y0 + r * h) for (c, r) in corners]
            if min_area is None or abs(_dmd_area2(loop)) >= min_area:
                loops.append(loop)
        return loops


# ------------------------------------------------------------------ mesh (spreader) helpers
def _dmd_mesh_dist(shape, mesh, sbox=None):
    """Exact BRepExtrema distance from shape to a large faceted solid, using only the mesh faces that can matter.
    mesh = (faces, boxes).  Returns (distance, point_on_shape, point_on_mesh, n_faces_used)."""
    mfaces, mboxes = mesh
    sb = sbox or bbox(shape, optimal=False)
    gaps = [_dmd_box_gap(sb, b) for b in mboxes]
    lo = min(gaps)
    margin = 0.5
    while True:
        sel = [f for f, g in zip(mfaces, gaps) if g <= lo + margin]
        r = _dmd_dist(shape, compound(sel))
        if r is None:                       # fall back to validated per-face distances
            best = None
            for f in sel:
                rf = _dmd_dist(shape, f)
                if rf is not None and (best is None or rf[0] < best[0]):
                    best = rf
            r = best
        if r is None:
            _DMD_DIST_ARTIFACTS.append('mesh distance unresolved, box-gap lower bound %.4f reported' % lo)
            return lo, None, None, len(sel)
        if r[0] <= lo + margin or len(sel) == len(mfaces):
            return r[0], r[1], r[2], len(sel)
        margin *= 2.0


def _dmd_mesh_faces(shape):
    """Per face: (zmin, zmax, [((x,y,z),(x,y,z)), ...] edges).  Also counts non-line edges."""
    out, nonline, fl, boxes = [], 0, [], []
    for f in faces(shape):
        segs = []
        for e in subshapes(f, TopAbs_EDGE):
            if BRepAdaptor_Curve(TopoDS.Edge_s(e)).GetType() != GeomAbs_Line:
                nonline += 1
            p, q = _dmd_edge_ends(e)
            if p != q:
                segs.append((p, q))
        pts = [p for s in segs for p in s]
        zs = [p[2] for p in pts]
        out.append((min(zs), max(zs), segs))
        fl.append(f)
        boxes.append((min(p[0] for p in pts), min(p[1] for p in pts), min(zs),
                      max(p[0] for p in pts), max(p[1] for p in pts), max(zs)))
    return out, nonline, (fl, boxes)


def _dmd_cross(p, q, zc):
    """Canonical intersection of segment pq with plane z=zc (same result for pq and qp)."""
    a, b = (p, q) if p <= q else (q, p)
    t = (zc - a[2]) / (b[2] - a[2])
    return (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))


def _dmd_face_cut(segs, zc):
    """Section segments of one planar face with plane z=zc (half-open crossing rule)."""
    pts = [_dmd_cross(p, q, zc) for (p, q) in segs if (p[2] < zc) != (q[2] < zc)]
    if len(pts) < 2:
        return []
    if len(pts) > 2:
        a = pts[0]
        far = max(pts, key=lambda t: (t[0] - a[0]) ** 2 + (t[1] - a[1]) ** 2)
        dx, dy = far[0] - a[0], far[1] - a[1]
        pts.sort(key=lambda t: (t[0] - a[0]) * dx + (t[1] - a[1]) * dy)
    return [(pts[i], pts[i + 1]) for i in range(0, len(pts) - 1, 2)]


def _dmd_mesh_section(mf, zc):
    segs = []
    for (z0, z1, es) in mf:
        if z0 < zc <= z1:
            segs.extend(_dmd_face_cut(es, zc))
    return segs


def _dmd_occ_section_loops(shape, zc):
    sec = section(shape, (0.0, 0.0, zc), (0.0, 0.0, 1.0))
    segs, nonline = [], 0
    for e in subshapes(sec, TopAbs_EDGE):
        if BRepAdaptor_Curve(TopoDS.Edge_s(e)).GetType() != GeomAbs_Line:
            nonline += 1
        p, q = _dmd_edge_ends(e)
        segs.append(((p[0], p[1]), (q[0], q[1])))
    loops, nopen = _dmd_chain(segs, nd=5)
    return loops, nopen, nonline, len(segs)


def _dmd_clip_z(p, q, zl, zh):
    """Part of segment pq with zl <= z <= zh, end points computed canonically; None if empty."""
    za, zb = p[2], q[2]
    lo, hi = min(za, zb), max(za, zb)
    if hi < zl or lo > zh:
        return None
    ends = []
    for (a, other) in ((p, q), (q, p)):
        if a[2] < zl:
            ends.append(_dmd_cross(a, other, zl))
        elif a[2] > zh:
            ends.append(_dmd_cross(a, other, zh))
        else:
            ends.append((a[0], a[1]))
    return ends[0], ends[1]


def _dmd_slab_raster(R, mf, zl, zh, sec_lo, sec_hi):
    """Projection along z of (solid AND zl <= z <= zh): clipped faces + filled sections at both planes."""
    out = R.copy_empty()
    for (z0, z1, es) in mf:
        if z1 <= zl or z0 >= zh:
            continue
        edges = []
        if z0 >= zl and z1 <= zh:
            for (p, q) in es:
                edges.append((p[0], p[1], q[0], q[1]))
        else:
            for (p, q) in es:
                c = _dmd_clip_z(p, q, zl, zh)
                if c is not None:
                    edges.append((c[0][0], c[0][1], c[1][0], c[1][1]))
            for zc in (zl, zh):
                if z0 < zc <= z1:
                    for (a, b) in _dmd_face_cut(es, zc):
                        edges.append((a[0], a[1], b[0], b[1]))
        out.fill(edges)
    for segs in (sec_lo, sec_hi):
        if segs:
            out.fill([(a[0], a[1], b[0], b[1]) for (a, b) in segs])
    return out


def _dmd_full_raster(R, mf):
    out = R.copy_empty()
    for (z0, z1, es) in mf:
        out.fill([(p[0], p[1], q[0], q[1]) for (p, q) in es])
    return out


# ------------------------------------------------------------------ OCC 2D: wires, offsets, prisms
def _dmd_wire_xy(loop, z):
    mp = BRepBuilderAPI_MakePolygon()
    for (x, y) in loop:
        mp.Add(gp_Pnt(x, y, z))
    mp.Close()
    return mp.Wire()


def _dmd_wire_pts(w, defl=0.02):
    pts = []
    ex = BRepTools_WireExplorer(TopoDS.Wire_s(w))
    while ex.More():
        e = ex.Current()
        c = BRepAdaptor_Curve(e)
        if c.GetType() == GeomAbs_Line:
            ps = [c.Value(c.FirstParameter()), c.Value(c.LastParameter())]
        else:
            g = GCPnts_QuasiUniformDeflection(c, defl)
            ps = [g.Value(i) for i in range(1, g.NbPoints() + 1)]
        if e.Orientation() == TopAbs_REVERSED:
            ps.reverse()
        for p in ps[:-1]:
            q = (p.X(), p.Y())
            if not pts or abs(q[0] - pts[-1][0]) > 1e-9 or abs(q[1] - pts[-1][1]) > 1e-9:
                pts.append(q)
        ex.Next()
    if len(pts) > 1 and abs(pts[0][0] - pts[-1][0]) < 1e-9 and abs(pts[0][1] - pts[-1][1]) < 1e-9:
        pts.pop()
    return pts


def _dmd_offset(outer_loops, dist, z):
    """Outward offset (arc joins) of the union of outer loops; returns (list of outer loops, list of faces)."""
    fcs = []
    for L in outer_loops:
        a0 = abs(_dmd_area2(L))
        best = None
        # OCC's 2D offset occasionally fails on a small loop depending only on where the polygon starts
        # (seen on the aligned CAD of 2026-11-29: a 35-point loop of 3.5 mm2).  The same polygon reversed or
        # started elsewhere gives the same offset, so those are tried before giving up.
        n = len(L)
        variants = [L, L[::-1], L[n // 3:] + L[:n // 3], L[2 * n // 3:] + L[:2 * n // 3]]
        for V in variants:
            f = BRepBuilderAPI_MakeFace(_dmd_wire_xy(V, z), True).Face()
            for sgn in (1.0, -1.0):
                mo = BRepOffsetAPI_MakeOffset(f, GeomAbs_Arc, False)
                mo.Perform(sgn * dist, 0.0)
                if not mo.IsDone():
                    continue
                ws = subshapes(mo.Shape(), TopAbs_WIRE)
                if not ws:
                    continue
                w = max(ws, key=lambda x: area(BRepBuilderAPI_MakeFace(TopoDS.Wire_s(x), True).Face()))
                ff = BRepBuilderAPI_MakeFace(TopoDS.Wire_s(w), True).Face()
                if area(ff) > a0:
                    best = ff
                    break
            if best is not None:
                break
        if best is None:
            raise RuntimeError('2D offset failed')
        fcs.append(best)
    sh = fcs[0]
    for f in fcs[1:]:
        op = BRepAlgoAPI_Fuse()
        la, lb = TopTools_ListOfShape(), TopTools_ListOfShape()
        la.Append(sh)
        lb.Append(f)
        op.SetArguments(la)
        op.SetTools(lb)
        op.SetRunParallel(False)
        op.Build()
        if not op.IsDone():
            raise RuntimeError('2D fuse failed')
        sh = op.Shape()
    loops = []
    for f in faces(sh):
        loops.append(_dmd_wire_pts(BRepTools.OuterWire_s(TopoDS.Face_s(f))))
    return loops, faces(sh)


def _dmd_prism(face, vec):
    return BRepPrimAPI_MakePrism(face, gp_Vec(*vec)).Shape()


# ------------------------------------------------------------------ frame helpers
def _dmd_to_uv(loop, O):
    """Global (x, y) loop -> (u, v) with u = O.x - x, v = y - O.y; order reversed so outer loops stay CCW."""
    return [(_dmd_r(O[0] - x), _dmd_r(y - O[1])) for (x, y) in reversed(loop)]


def _dmd_poly_json(loop, O, with_xy=False):
    d = {'uv': _dmd_to_uv(loop, O)}
    if with_xy:
        d['xy'] = [[_dmd_r(x), _dmd_r(y)] for (x, y) in loop]
    return d


# ================================================================== 1-2  board + DMD
def _dmd_dmd_device(sc):
    d = sc.doc
    top = d.by_label(_DMD_DMD_CONTAINER)
    objs = []
    for m in d.descendants(top):
        r = d.obj[m]
        if not r['brp']:
            continue
        s = d.shape(m)
        objs.append({'name': m, 'label': r['label'], 'visible': d.effective_visible(m), 'shape': s,
                     'bbox': bbox(s), 'volume': volume(s)})
    vis = [o for o in objs if o['visible']]
    assert len(vis) >= 1, 'no visible DMD object'
    # array = axis-aligned rectangular planar face, normal along z, area == bbox area, aspect ~16:10, area > 50
    cands = []
    for o in vis:
        for f in faces(o['shape']):
            i = surface_info(f)
            if i['type'] != 'plane' or abs(abs(i['normal'][2]) - 1.0) > 1e-6 or i['area'] < 50:
                continue
            b = bbox(f)
            ra = (b[3] - b[0]) * (b[4] - b[1])
            if abs(ra - i['area']) / i['area'] < 1e-3 and 1.4 < max(b[3] - b[0], b[4] - b[1]) / min(b[3] - b[0], b[4] - b[1]) < 1.8:
                cands.append((i['area'], i, b, o['label']))
    assert len(cands) == 1, 'expected exactly one rectangular 16:10 array face, found %d' % len(cands)
    _, ai, ab, alab = cands[0]
    ctr = ((ab[0] + ab[3]) / 2, (ab[1] + ab[4]) / 2, ab[2])
    long_x = (ab[3] - ab[0]) >= (ab[4] - ab[1])
    # second method: package reference point from the placement chain, window glass and ceramic bbox centres
    from OCP.gp import gp_Pnt as _P
    tr = d.container_trsf(vis[0]['name'])
    p0 = _P(0, 0, 0).Transformed(tr)
    ez = gp_Dir(0, 0, 1).Transformed(tr)
    out = {
        'objects': [{'name': o['name'], 'label': o['label'], 'effectively_visible': o['visible'],
                     'bbox': _dmd_box(o['bbox']), 'volume_mm3': _dmd_r(o['volume'])} for o in objs],
        'array_face': {'object': alab, 'method': 'planar face, normal along z, area == its bbox area (axis-aligned rectangle), aspect 1.4-1.8',
                       'centre': _dmd_r(ctr), 'z': _dmd_r(ab[2], 4), 'normal': _dmd_r(ai['normal'], 6),
                       'size_x': _dmd_r(ab[3] - ab[0]), 'size_y': _dmd_r(ab[4] - ab[1]),
                       'long_side_direction': [1, 0, 0] if long_x else [0, 1, 0],
                       'area': _dmd_r(ai['area']), 'diagonal': _dmd_r(math.hypot(ab[3] - ab[0], ab[4] - ab[1]))},
        'container_origin_global': _dmd_r((p0.X(), p0.Y(), p0.Z())),
        'container_z_axis_global': _dmd_r((ez.X(), ez.Y(), ez.Z()), 6),
    }
    for o in objs:
        b = o['bbox']
        o['centre_xy'] = ((b[0] + b[3]) / 2, (b[1] + b[4]) / 2)
    out['centre_checks'] = {o['label']: _dmd_r(o['centre_xy']) for o in objs}
    # window: top planar face of the (hidden) glass, else the aperture of the ceramic
    glass = [o for o in objs if 'Glass' in o['label']]
    if glass:
        g = glass[0]
        tops = [(surface_info(f), bbox(f)) for f in faces(g['shape'])]
        tops = [t for t in tops if t[0]['type'] == 'plane' and t[0]['normal'][2] > 0.999]
        if tops:
            i, b = max(tops, key=lambda t: t[0]['area'])
            out['window_glass'] = {'object': g['label'], 'effectively_visible': g['visible'], 'top_z': _dmd_r(b[2], 4),
                                   'bbox_xy': _dmd_r([b[0], b[1], b[3], b[4]]), 'area': _dmd_r(i['area']),
                                   'centre': _dmd_r(((b[0] + b[3]) / 2, (b[1] + b[4]) / 2)),
                                   'note': 'pillow-shaped window (arcs R 5.08 / 30.48 / 33.02), bbox given'}
    out['_shapes'] = {o['label']: o['shape'] for o in objs}
    out['_ctr'] = ctr
    out['_normal'] = ai['normal']
    return out


def _dmd_board(sc, dmd_ctr):
    d = sc.doc
    name = d.by_label(_DMD_PCB_LABEL)
    sh = d.shape(name)
    sol = solids(sh)
    assert len(sol) == 1, 'PCB is not one solid'
    pcb = sol[0]
    big = []
    for f in faces(pcb):
        i = surface_info(f)
        if i['type'] == 'plane' and abs(abs(i['normal'][2]) - 1.0) < 1e-9:
            big.append((i['area'], i))
    big.sort(key=lambda t: -t[0])
    fa, fb = big[0][1], big[1][1]
    assert abs(fa['normal'][2] + fb['normal'][2]) < 1e-9, 'big faces not opposite'
    # front = the face whose outward normal points toward the DMD array
    if (dmd_ctr[2] - fa['point'][2]) * fa['normal'][2] > 0:
        front, back = fa, fb
    else:
        front, back = fb, fa
    zf, zb = front['point'][2], back['point'][2]
    pb = bbox(pcb)
    # outline from a mid-plane section
    zm = 0.5 * (zf + zb)
    sec = section(pcb, (0, 0, zm), (0, 0, 1))
    seq = TopTools_HSequenceOfShape()
    for e in subshapes(sec, TopAbs_EDGE):
        seq.Append(e)
    wout = TopTools_HSequenceOfShape()
    ShapeAnalysis_FreeBounds.ConnectEdgesToWires_s(seq, 1e-4, False, wout)
    wires = []
    for k in range(1, wout.Length() + 1):
        w = TopoDS.Wire_s(wout.Value(k))
        es = subshapes(w, TopAbs_EDGE)
        types = [BRepAdaptor_Curve(TopoDS.Edge_s(e)).GetType() for e in es]
        pts = _dmd_wire_pts(w, defl=0.005)
        wires.append({'wire': w, 'edges': es, 'types': types, 'pts': pts, 'area': abs(_dmd_area2(pts))})
    wires.sort(key=lambda t: -t['area'])
    outer = wires[0]
    assert all(t == GeomAbs_Line for t in outer['types']), 'outline has curved edges'
    outline = [(x, y) for (x, y) in outer['pts']]
    if _dmd_area2(outline) < 0:
        outline.reverse()
    # holes and cutouts from the section (method B)
    holes_b, cutouts = [], []
    for w in wires[1:]:
        circ = []
        if all(t == GeomAbs_Circle for t in w['types']):
            for e in w['edges']:
                c = BRepAdaptor_Curve(TopoDS.Edge_s(e)).Circle()
                circ.append((c.Location().X(), c.Location().Y(), c.Radius()))
        if circ and max(abs(c[0] - circ[0][0]) + abs(c[1] - circ[0][1]) + abs(c[2] - circ[0][2]) for c in circ) < 1e-6:
            holes_b.append(circ[0])
        else:
            b = _dmd_bbox2(w['pts'])
            arcs = []
            for e, t in zip(w['edges'], w['types']):
                if t == GeomAbs_Circle:
                    c = BRepAdaptor_Curve(TopoDS.Edge_s(e)).Circle()
                    arcs.append(_dmd_r([c.Location().X(), c.Location().Y(), c.Radius()]))
            cutouts.append({'bbox_xy': _dmd_r(b), 'size': _dmd_r([b[2] - b[0], b[3] - b[1]]),
                            'centre': _dmd_r([(b[0] + b[2]) / 2, (b[1] + b[3]) / 2]),
                            'n_lines': sum(1 for t in w['types'] if t == GeomAbs_Line), 'arcs_cx_cy_r': arcs,
                            'area': _dmd_r(w['area'])})
    # holes from cylinder faces (method A): through check
    groups = {}
    for f in faces(pcb):
        i = surface_info(f)
        if i['type'] == 'cylinder' and abs(abs(i['dir'][2]) - 1.0) < 1e-6 and i['is_hole']:
            k = (round(i['point'][0], 3), round(i['point'][1], 3), round(i['radius'], 4))
            b = bbox(f)
            g = groups.setdefault(k, [1e9, -1e9])
            g[0] = min(g[0], b[2])
            g[1] = max(g[1], b[5])
    through_a = {k: (v[0] <= zb + 1e-3 and v[1] >= zf - 1e-3) for k, v in groups.items()}
    # match B to A
    holes = []
    for (x, y, r) in sorted(holes_b, key=lambda t: (-t[2], t[0], t[1])):
        best = min(groups, key=lambda k: (k[0] - x) ** 2 + (k[1] - y) ** 2 + (k[2] - r) ** 2)
        dev = math.sqrt((best[0] - x) ** 2 + (best[1] - y) ** 2)
        holes.append({'x': x, 'y': y, 'd': 2 * r, 'face_match_dev': dev, 'dr': abs(best[2] - r),
                      'through': through_a[best]})
    by_d = {}
    for h in holes:
        by_d.setdefault('%.3f' % h['d'], []).append([_dmd_r(h['x']), _dmd_r(h['y'])])
    O = (dmd_ctr[0], dmd_ctr[1], zb)
    res = {
        'object': {'name': name, 'label': _DMD_PCB_LABEL, 'volume_mm3': _dmd_r(volume(pcb))},
        'faces_to_optics': [0, 0, 1] if front['normal'][2] > 0 else [0, 0, -1],
        'front_surface': {'z': _dmd_r(zf, 6), 'outward_normal': _dmd_r(front['normal'], 6),
                          'method': 'largest planar face with outward normal toward the DMD array',
                          'area': _dmd_r(front['area'])},
        'back_surface': {'z': _dmd_r(zb, 6), 'outward_normal': _dmd_r(back['normal'], 6),
                         'method': 'largest planar face with outward normal away from the DMD',
                         'area': _dmd_r(back['area'])},
        'thickness': _dmd_r(abs(zf - zb), 6),
        'check_bbox_z': _dmd_r([pb[2], pb[5]], 4),
        'outline': {'is_rectangle': len(outline) == 4, 'n_vertices': len(outline),
                    'vertices_xy_ccw': [_dmd_r(p) for p in outline],
                    'bbox_xy': _dmd_r([pb[0], pb[1], pb[3], pb[4]]),
                    'method': 'section of the PCB solid at mid-thickness; outer wire, all line edges'},
        'cutouts': cutouts,
        'holes_by_diameter': {k: by_d[k] for k in sorted(by_d, key=lambda s: -float(s))},
        'n_holes': len(holes),
        'all_holes_through': all(h['through'] for h in holes),
        'hole_method': 'circles of the mid-thickness section (B) matched to hole cylinder faces (A); '
                       'max centre deviation %.6f, max radius deviation %.6f' % (
                           max(h['face_match_dev'] for h in holes), max(h['dr'] for h in holes)),
        'frame': {'origin': _dmd_r(O, 6), 'u': [-1.0, 0.0, 0.0], 'v': [0.0, 1.0, 0.0], 'n': [0.0, 0.0, -1.0],
                  'right_handed': True,
                  'definition': 'origin = DMD array centre projected onto the back surface; n behind the board; '
                                'x = O.x - u, y = O.y + v, z = O.z - d'},
    }
    simple = _dmd_prism(BRepBuilderAPI_MakeFace(_dmd_wire_xy(outline, zb), True).Face(), (0, 0, zf - zb))
    priv = {'pcb': pcb, 'pcb_simple': simple, 'zf': zf, 'zb': zb, 'outline': outline, 'holes': holes, 'O': O, 'bbox': pb}
    return res, priv


# ================================================================== 3-4  holes and components
def _dmd_components(sc, priv, extra):
    d = sc.doc
    zf, zb = priv['zf'], priv['zb']
    comps = []
    for n in sc.names('evm'):
        lab = d.obj[n]['label']
        if lab == _DMD_PCB_LABEL:
            continue
        s = d.shape(n)
        b0 = bbox(s, optimal=False)
        if max(abs(v) for v in b0) > 1e6:
            continue
        b = bbox(s)
        side = []
        if b[2] < zb - 1e-6:
            side.append('back')
        if b[5] > zf + 1e-6:
            side.append('front')
        comps.append({'name': n, 'label': lab, 'shape': s, 'bbox': b, 'side': side,
                      'h_back': max(0.0, zb - b[2]), 'h_front': max(0.0, b[5] - zf)})
    return comps


def _dmd_mount_holes(priv, comps, dmd, spreader, O, slab_raw=()):
    holes = [h for h in priv['holes'] if abs(h['d'] - _DMD_MOUNT_HOLE_D) < 0.15]
    assert len(holes) == 4, 'expected four ~3.5 mm holes, found %d' % len(holes)
    zf, zb = priv['zf'], priv['zb']
    outline = priv['outline']
    others = [('DMD ceramic', dmd['_shapes'].get('TA-9-Pillow-STEP-Ceramic-wAperture.stp'))]
    out = []
    for h in sorted(holes, key=lambda t: (round(t['y'], 1), t['x'])):
        x, y = h['x'], h['y']
        line = _dmd_zline(x, y, zb - 40.0, zf + 40.0)
        near = {'back': [], 'front': []}
        for c in comps:
            b = c['bbox']
            gap2 = math.hypot(max(0.0, b[0] - x, x - b[3]), max(0.0, b[1] - y, y - b[4]))
            if gap2 > _DMD_HOLE_NEAR:
                continue
            dd = _dmd_dist(line, c['shape'])
            if dd is None or dd[0] > _DMD_HOLE_NEAR:
                continue
            for side in c['side'] or ['inside board']:
                key = side if side in near else 'front'
                near[key].append({'label': c['label'], 'lateral_distance': _dmd_r(dd[0]),
                                  'height': _dmd_r(c['h_back'] if side == 'back' else c['h_front']),
                                  'bbox': _dmd_box(b)})
        sd = _dmd_mesh_dist(line, spreader)          # spreader = mesh (faces, boxes)
        per = []
        for (da, db_, outer) in slab_raw:
            if outer:
                per.append([_dmd_r(da), _dmd_r(db_), _dmd_r(_dmd_pt_loops((x, y), outer))])
        def _mn(lo, hi):
            v = [q[2] for q in per if q[0] >= lo - 1e-9 and q[1] <= hi + 1e-9]
            return min(v) if v else None
        edge = min(_dmd_seg_pt((x, y), outline[i], outline[(i + 1) % len(outline)]) for i in range(len(outline)))
        out.append({'centre': _dmd_r((x, y)), 'd': _dmd_r(h['d']), 'through': h['through'],
                    'offset_from_dmd_centre_xy': _dmd_r((x - O[0], y - O[1])),
                    'uv': _dmd_r((O[0] - x, y - O[1])),
                    'distance_to_board_edge': _dmd_r(edge),
                    'spreader_lateral_distance_from_axis': _dmd_r(sd[0]) if sd else None,
                    'spreader_closest_point': _dmd_r(sd[2]) if sd else None,
                    'spreader_lateral_distance_by_slab_d_from_d_to_dist': per,
                    'spreader_lateral_min_d0_to_3': _mn(0.0, 3.0),
                    'spreader_lateral_min_d3_to_9': _mn(3.0, 9.0),
                    'spreader_lateral_min_d0_to_9': _mn(0.0, 9.0),
                    'spreader_lateral_note': 'signed 2D distance from the hole axis to the slab silhouette (negative = axis inside the spreader silhouette of that slab)',
                    'within_6mm_back': sorted(near['back'], key=lambda t: t['lateral_distance']),
                    'within_6mm_front': sorted(near['front'], key=lambda t: t['lateral_distance'])})
    pts = [tuple(h['centre']) for h in out]
    pair = []
    for i in range(4):
        for j in range(i + 1, 4):
            pair.append({'a': pts[i], 'b': pts[j], 'dx': _dmd_r(pts[j][0] - pts[i][0]),
                         'dy': _dmd_r(pts[j][1] - pts[i][1]),
                         'dist': _dmd_r(math.hypot(pts[j][0] - pts[i][0], pts[j][1] - pts[i][1]))})
    cx = sum(p[0] for p in pts) / 4
    cy = sum(p[1] for p in pts) / 4
    return {'holes': out, 'pairwise': pair, 'pattern_centroid_xy': _dmd_r((cx, cy)),
            'pattern_centroid_minus_dmd_centre': _dmd_r((cx - O[0], cy - O[1]))}


# ================================================================== 5  spreader
def _dmd_spreader(sc, priv, O, lat_clr=_DMD_LAT_CLR, ax_gap=_DMD_AX_GAP):
    t0 = time.time()
    sp_c = sc['spreader']
    sol = solids(sp_c)
    if len(sol) != 1:                      # the accurate 'Heat spreader' is a compound: plate, stud, body, back plate (+ zero-volume pins)
        sol = [spreader_union(sp_c)]
    sp = sol[0]
    zb = priv['zb']
    res = {'object': {'name': sc.names('spreader')[0], 'label': SCENE['spreader'][1]}}
    nf = len(faces(sp))
    types = {}
    for f in faces(sp):
        t = surface_info(f)['type']
        types[t] = types.get(t, 0) + 1
    m = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(sp, TopAbs_EDGE, TopAbs_FACE, m)
    bad_edges = sum(1 for i in range(1, m.Extent() + 1) if m.FindFromIndex(i).Extent() != 2)
    vol = volume(sp)
    valid = BRepCheck_Analyzer(sp, True).IsValid()
    b = bbox(sp)
    cx, cy = (b[0] + b[3]) / 2, (b[1] + b[4]) / 2
    pis = {}
    for lab, p in (('bbox centre', (cx, cy, (b[2] + b[5]) / 2)), ('1 mm above top (toward board)', (cx, cy, b[5] + 1.0)),
                   ('1 mm below bottom', (cx, cy, b[2] - 1.0)), ('far outside', (100.0, 100.0, -110.0))):
        pis[lab] = {'point': _dmd_r(p), 'state': point_in_solid(sp, p)}
    print('  spreader checks %.1fs' % (time.time() - t0)); sys.stdout.flush()
    mf, nonline, mesh = _dmd_mesh_faces(sp)
    zmax_v = max(f[1] for f in mf)
    zmin_v = min(f[0] for f in mf)
    print('  mesh faces %.1fs' % (time.time() - t0)); sys.stdout.flush()
    res['validity'] = {'n_solids': len(sol), 'n_shells': len(subshapes(sp, TopAbs_SHELL)), 'n_faces': nf,
                       'face_types': types, 'non_line_edges': nonline, 'edges_not_shared_by_two_faces': bad_edges,
                       'volume_mm3': _dmd_r(vol), 'brepcheck_valid': valid, 'point_in_solid': pis,
                       'usable_closed_solid': bool(valid and vol > 0 and bad_edges == 0 and pis['bbox centre']['state'] != 'on')}
    res['bbox'] = _dmd_box(b)
    res['extent_along_n'] = {'d_min': _dmd_r(zb - zmax_v), 'd_max': _dmd_r(zb - zmin_v),
                             'depth': _dmd_r(zmax_v - zmin_v),
                             'method': 'max/min z of all mesh vertices; bbox gives %.4f / %.4f' % (b[5], b[2])}
    # sections every 0.5 mm: B = pure-python mesh section (primary), A = OCC BRepAlgoAPI_Section (check)
    R = _DmdRaster(b[0] - 0.5, b[1] - 0.5, _DMD_PIX, int(math.ceil((b[3] - b[0] + 1.0) / _DMD_PIX)),
                   int(math.ceil((b[4] - b[1] + 1.0) / _DMD_PIX)))
    nlay = int(round(_DMD_LAYER_MAX / _DMD_LAYER_STEP))
    nslab = int(math.ceil((zb - zmin_v) / _DMD_LAYER_STEP))
    sec_segs = {}
    for k in range(0, max(nlay, nslab) + 1):
        zc = zb - k * _DMD_LAYER_STEP
        sec_segs[k] = _dmd_mesh_section(mf, zc)
    sections = []
    for k in range(0, nlay + 1):
        dk = k * _DMD_LAYER_STEP
        zc = zb - dk
        loops, nopen = _dmd_chain(sec_segs[k])
        reg = _dmd_region(loops)
        area_b = sum(r['area'] * (-1 if r['hole'] else 1) for r in reg)
        e = {'d': _dmd_r(dk), 'z': _dmd_r(zc, 4), 'n_loops': len(loops), 'open_chains_B': nopen}
        if loops:
            allp = [p for L in loops for p in L]
            bb = _dmd_bbox2(allp)
            e['bbox_xy'] = _dmd_r(bb)
            e['bbox_uv'] = _dmd_r([O[0] - bb[2], bb[1] - O[1], O[0] - bb[0], bb[3] - O[1]])
            e['area'] = _dmd_r(area_b)
            e['loops'] = [{'hole': r['hole'], 'area': _dmd_r(r['area']),
                           **_dmd_poly_json(_dmd_dp_closed(L, _DMD_DP_TOL), O)} for L, r in zip(loops, reg)]
        # OCC check (every 1.0 mm: each OCC section of the 17549-face solid costs ~1.9 s)
        if k % 2:
            sections.append(e)
            continue
        la, nopen_a, nonl_a, nseg_a = _dmd_occ_section_loops(sp, zc)
        ra = _dmd_region(la)
        area_a = sum(r['area'] * (-1 if r['hole'] else 1) for r in ra)
        chk = {'n_loops_A': len(la), 'area_A': _dmd_r(area_a), 'open_chains_A': nopen_a, 'n_edges_A': nseg_a}
        if la:
            bba = _dmd_bbox2([p for L in la for p in L])
            chk['bbox_xy_A'] = _dmd_r(bba)
            if loops:
                chk['max_bbox_dev'] = _dmd_r(max(abs(u - w) for u, w in zip(bba, bb)), 6)
        chk['area_dev'] = _dmd_r(abs(area_a - area_b), 6)
        e['check_occ_section'] = chk
        sections.append(e)
        print('  section d=%.1f %.1fs' % (dk, time.time() - t0)); sys.stdout.flush()
    res['sections'] = {'method': 'B: plane cut of every planar mesh face (pure Python, exact up to float), loops '
                                 'chained by end points; A: OCC BRepAlgoAPI_Section of the solid (check, at d = 0, 1, ..., 10). '
                                 'Polygons decimated by Douglas-Peucker %.3f mm. (u,v) frame of board.frame.' % _DMD_DP_TOL,
                       'layers': sections}
    # slab silhouettes [d, d+0.5] over the whole depth, raster pitch _DMD_PIX
    slabs = []
    for k in range(0, nslab):
        zh, zl = zb - k * _DMD_LAYER_STEP, zb - (k + 1) * _DMD_LAYER_STEP
        slabs.append(_dmd_slab_raster(R, mf, zl, zh, sec_segs[k + 1], sec_segs[k]))
    full = _dmd_full_raster(R, mf)
    union = R.ored(slabs)
    px2 = _DMD_PIX * _DMD_PIX
    print('  rasters %.1fs' % (time.time() - t0)); sys.stdout.flush()
    minA = 4 * px2

    def outline_of(rast):
        L = rast.loops(min_area=minA)
        reg = _dmd_region(L)
        outer = [_dmd_dp_closed(l, _DMD_DP_TOL) for l, r in zip(L, reg) if not r['hole']]
        holes = [_dmd_dp_closed(l, _DMD_DP_TOL) for l, r in zip(L, reg) if r['hole']]
        return outer, holes

    slab_out = []
    slab_raw = []
    prev = None
    for k, s in enumerate(slabs):
        outer, holes = outline_of(s)
        slab_raw.append((k * _DMD_LAYER_STEP, (k + 1) * _DMD_LAYER_STEP, outer))
        e = {'d_from': _dmd_r(k * _DMD_LAYER_STEP), 'd_to': _dmd_r((k + 1) * _DMD_LAYER_STEP),
             'area_px': _dmd_r(s.count() * px2), 'n_outer': len(outer), 'n_holes': len(holes)}
        if outer:
            bb = _dmd_bbox2([p for L in outer for p in L])
            e['bbox_xy'] = _dmd_r(bb)
            e['bbox_uv'] = _dmd_r([O[0] - bb[2], bb[1] - O[1], O[0] - bb[0], bb[3] - O[1]])
            e['outer'] = [_dmd_poly_json(L, O) for L in outer]
            e['holes'] = [_dmd_poly_json(L, O) for L in holes]
        if prev is not None:
            e['xor_area_vs_previous'] = _dmd_r(s.xor_count(prev) * px2)
        prev = s
        slab_out.append(e)
    full_outer, full_holes = outline_of(full)
    fb = _dmd_bbox2([p for L in full_outer for p in L])
    res['projection_full_depth'] = {
        'method': 'union of the xy projections of all mesh faces, raster pitch %.3f mm, boundary traced and '
                  'decimated (%.2f mm); outline error <= ~%.3f mm' % (_DMD_PIX, _DMD_DP_TOL, _DMD_DP_TOL + _DMD_PIX),
        'area_px': _dmd_r(full.count() * px2), 'n_outer': len(full_outer), 'n_holes': len(full_holes),
        'bbox_xy': _dmd_r(fb), 'bbox_xy_exact_occ': _dmd_r([b[0], b[1], b[3], b[4]]),
        'bbox_uv': _dmd_r([O[0] - fb[2], fb[1] - O[1], O[0] - fb[0], fb[3] - O[1]]),
        'check_union_of_slabs_xor_area': _dmd_r(full.xor_count(union) * px2),
        'outer': [_dmd_poly_json(L, O, True) for L in full_outer],
        'holes': [_dmd_poly_json(L, O, True) for L in full_holes]}
    res['slab_silhouettes'] = {'method': 'projection of (spreader AND d_from <= d <= d_to): faces clipped to the '
                                         'slab + filled sections at both planes; raster pitch %.3f mm' % _DMD_PIX,
                               'slabs': slab_out}
    # ring-relevant silhouettes
    ring = {}
    for key, (da, db) in (('ring_slab_3.2_to_9.0', (_DMD_RING_TOP, _DMD_RING_MAX)),
                          ('ring_slab_with_axial_gap_2.2_to_10.0', (_DMD_RING_TOP - ax_gap, _DMD_RING_MAX + ax_gap))):
        zh, zl = zb - da, zb - db
        s = _dmd_slab_raster(R, mf, zl, zh, _dmd_mesh_section(mf, zl), _dmd_mesh_section(mf, zh))
        outer, holes = outline_of(s)
        bb = _dmd_bbox2([p for L in outer for p in L])
        off_loops, _ = _dmd_offset(outer, lat_clr, zb)
        ob = _dmd_bbox2([p for L in off_loops for p in L])
        ring[key] = {'d_from': da, 'd_to': db, 'area_px': _dmd_r(s.count() * px2), 'bbox_xy': _dmd_r(bb),
                     'bbox_uv': _dmd_r([O[0] - bb[2], bb[1] - O[1], O[0] - bb[0], bb[3] - O[1]]),
                     'outer': [_dmd_poly_json(L, O, True) for L in outer],
                     'offset_plus_3': {'bbox_xy': _dmd_r(ob),
                                       'bbox_uv': _dmd_r([O[0] - ob[2], ob[1] - O[1], O[0] - ob[0], ob[3] - O[1]]),
                                       'loops': [_dmd_poly_json(L, O, True) for L in off_loops]}}
        ring[key]['_outer'] = outer
        ring[key]['_off'] = off_loops
        ring[key]['_raster'] = s
        print('  ring slab %s %.1fs' % (key, time.time() - t0)); sys.stdout.flush()
    # footprint offsets
    offs = {}
    priv_off = {}
    for dist in (lat_clr, _DMD_HS_MARGIN, _DMD_ANNULUS_OUT):
        loops, fcs = _dmd_offset(full_outer, dist, zb)
        ob = _dmd_bbox2([p for L in loops for p in L])
        offs['plus_%g' % dist] = {'bbox_xy': _dmd_r(ob),
                                  'bbox_uv': _dmd_r([O[0] - ob[2], ob[1] - O[1], O[0] - ob[0], ob[3] - O[1]]),
                                  'area': _dmd_r(sum(abs(_dmd_area2(L)) for L in loops)),
                                  'loops': [_dmd_poly_json(L, O, True) for L in loops]}
        priv_off[dist] = (loops, fcs)
    res['footprint_offsets'] = offs
    # point sampling check of outlines (independent): vertical lines just inside / just outside
    inter = IntCurvesFace_ShapeIntersector()
    inter.Load(sp, 1e-6)

    def hits(x, y, zl, zh):
        inter.Perform(gp_Lin(gp_Pnt(x, y, 0.0), gp_Dir(0, 0, 1)), zl, zh)
        return inter.NbPnt() if inter.IsDone() else -1

    def sample_check(outer, zl, zh, delta, nmax=80):
        edges = []
        for L in outer:
            n = len(L)
            for i in range(n):
                a, c = L[i], L[(i + 1) % n]
                ln = math.hypot(c[0] - a[0], c[1] - a[1])
                if ln > 0.3:
                    edges.append((ln, a, c))
        edges.sort(key=lambda t: -t[0])
        step = max(1, len(edges) // nmax)
        fin, fout, n_in = 0, 0, 0
        worst = []
        for (ln, a, c) in edges[::step][:nmax]:
            mx, my = (a[0] + c[0]) / 2, (a[1] + c[1]) / 2
            nx, ny = (c[1] - a[1]) / ln, -(c[0] - a[0]) / ln      # outward for CCW loops
            hi = hits(mx - delta * nx, my - delta * ny, zl, zh)
            ho = hits(mx + delta * nx, my + delta * ny, zl, zh)
            n_in += 1
            if hi <= 0:
                st = point_in_solid(sp, (mx - delta * nx, my - delta * ny, 0.5 * (zl + zh)))
                if st != 'in':
                    fin += 1
                    worst.append(_dmd_r((mx, my)))
            if ho > 0:
                fout += 1
                worst.append(_dmd_r((mx, my)))
        return {'n_samples': n_in, 'offset_mm': delta, 'inside_points_missing_solid': fin,
                'outside_points_hitting_solid': fout, 'failures_at_xy': worst[:10]}

    print('  intersector loaded %.1fs' % (time.time() - t0)); sys.stdout.flush()
    res['projection_full_depth']['check_point_sampling'] = sample_check(full_outer, b[2] - 1, b[5] + 1, 0.12)
    rk = ring['ring_slab_3.2_to_9.0']
    rk_check = sample_check(rk['_outer'], zb - _DMD_RING_MAX, zb - _DMD_RING_TOP, 0.12)
    print('  line sampling %.1fs' % (time.time() - t0)); sys.stdout.flush()
    # clearance check: points on the +3 offset outlines, at 3 depths, BRepExtrema to the spreader (3D distance)
    def clearance(off_loops):
        dmins = []
        for L in off_loops:
            n = len(L)
            stp = max(1, n // 32)
            for i in range(0, n, stp):
                for dd in (_DMD_RING_TOP, 0.5 * (_DMD_RING_TOP + _DMD_RING_MAX), _DMD_RING_MAX):
                    p = (L[i][0], L[i][1], zb - dd)
                    r = _dmd_mesh_dist(_dmd_vertex(p), mesh, (p[0], p[1], p[2], p[0], p[1], p[2]))
                    dmins.append((r[0], L[i], dd, r[2]))
        dmins.sort(key=lambda t: t[0])
        return {'n_points': len(dmins), 'min_distance': _dmd_r(dmins[0][0]),
                'at_xy': _dmd_r(dmins[0][1]), 'at_d': dmins[0][2],
                'nearest_spreader_point': _dmd_r(dmins[0][3]),
                'nearest_spreader_point_d': _dmd_r(zb - dmins[0][3][2]) if dmins[0][3] else None,
                'method': 'BRepExtrema vertex-to-spreader 3D distance from points on the +3 mm offset outline at '
                          'd = 3.2 / 6.1 / 9.0'}
    rk_check['clearance_from_offset_plus_3_points'] = clearance(rk['_off'])
    ring['ring_slab_3.2_to_9.0']['check'] = rk_check
    rg = ring['ring_slab_with_axial_gap_2.2_to_10.0']
    rg['check'] = {'clearance_from_offset_plus_3_points': clearance(rg['_off'])}
    offs['plus_%g' % lat_clr]['check_clearance_from_outline_points'] = clearance(priv_off[lat_clr][0])
    for k in ring:
        for kk in ('_outer', '_off', '_raster'):
            ring[k].pop(kk, None)
    res['ring_silhouettes'] = ring
    print('  sampling checks %.1fs' % (time.time() - t0)); sys.stdout.flush()
    priv_sp = {'shape': sp, 'full_outer': full_outer, 'offsets': priv_off, 'mf': mf, 'bbox': b, 'zmax': zmax_v,
               'mesh': mesh, 'slab_raw': slab_raw}
    return res, priv_sp


# ================================================================== 6  DB9
def _dmd_db9(sc, priv, O):
    db = sc['db9']
    pcb, zb, zf = priv['pcb'], priv['zb'], priv['zf']
    out = []
    for i, s in enumerate(solids(db)):
        b = bbox(s)
        ty = {}
        cones = 0
        for f in faces(s):
            t = surface_info(f)['type']
            ty[t] = ty.get(t, 0) + 1
        v = volume(s)
        if v < 10:
            role = 'contact pin'
        elif ty.get('cone', 0) >= 9:
            role = 'contact insert (9 socket cones)'
        elif v > 5000:
            role = 'backshell / hood with cable stub (largest solid)'
        else:
            role = 'D-sub shell / flange part'
        out.append({'index': i, 'role_guess': role, 'bbox': _dmd_box(b), 'volume_mm3': _dmd_r(v), 'face_types': ty})
    bt = bbox(db)
    dpcb = _dmd_dist(db, priv['pcb_simple'])
    # left edge of the board: PCB side faces with outward normal -x component
    left_faces = []
    for f in faces(pcb):
        i = surface_info(f)
        if i['type'] == 'plane' and abs(i['normal'][2]) < 1e-6 and i['normal'][0] < -0.3:
            left_faces.append(f)
    dleft = _dmd_dist(db, compound(left_faces)) if left_faces else None
    devm = None
    for so in solids(sc['evm']):
        bs = bbox(so, optimal=False)
        if _dmd_box_gap(bs, bt) > 30.0 or bs[5] - bs[2] < 2.0 and bs[3] - bs[0] > 100:
            continue
        r = _dmd_dist(db, so)
        if r and (devm is None or r[0] < devm[0]):
            devm = r
    # geometry outside solids (the cable may be faces/shells only)
    n_faces_all = len(faces(db))
    n_faces_sol = sum(len(faces(s)) for s in solids(db))
    shells_all = len(subshapes(db, TopAbs_SHELL))
    # mating with the stage's own DB9 connector (stage_fixed solids)
    mate = []
    sts = solids(sc['stage_fixed'])
    for i, a in enumerate(solids(db)):
        ba = bbox(a, optimal=False)
        for j, s in enumerate(sts):
            if _dmd_box_gap(ba, bbox(s, optimal=False)) > 0:
                continue
            v, c = _dmd_common(a, s)
            if v > 1e-6:
                mate.append({'db9_solid': i, 'stage_fixed_solid': j, 'overlap_mm3': _dmd_r(v),
                             'stage_solid_bbox': _dmd_box(bbox(s)), 'overlap_bbox': _dmd_box(bbox(c))})
    # z-sliced envelope (whole compound, so faces outside solids are included): 2 mm near the board, 5 mm beyond
    env = []
    z = bt[5] - 0.25
    while z > bt[2]:
        sec = section(db, (0, 0, z), (0, 0, 1))
        es = subshapes(sec, TopAbs_EDGE)
        if es:
            bs = bbox(sec)
            env.append({'z': _dmd_r(z), 'x': _dmd_r([bs[0], bs[3]]), 'y': _dmd_r([bs[1], bs[4]])})
        z -= 2.0 if z > zb - 45.0 else 5.0
    # 5 mm keep-out box
    k = _DMD_DB9_CLR
    keep = {'x': _dmd_r([bt[0] - k, bt[3] + k]), 'y': _dmd_r([bt[1] - k, bt[4] + k]),
            'z': _dmd_r([bt[2] - k, bt[5] + k])}
    return {'object': {'name': sc.names('db9')[0], 'label': SCENE['db9'][1], 'n_solids': len(out)},
            'bbox_optimal': _dmd_box(bt),
            'bbox_note': 'optimal (exact) bbox; a non-optimal Bnd_Box of the B-spline faces reaches z=%.3f' %
                         bbox(db, optimal=False)[2],
            'solids': out,
            'faces_total': n_faces_all, 'faces_in_solids': n_faces_sol, 'shells_total': shells_all,
            'note_solid_bboxes': 'per-solid optimal bboxes; geometry not inside any solid (faces_total - '
                                 'faces_in_solids) is the cable run and appears only in the compound bbox and slices',
            'overlap_with_stage_fixed_solids': mate,
            'closest_to_pcb': ({'distance': _dmd_r(dpcb[0]), 'point_on_db9': _dmd_r(dpcb[1]),
                                'point_on_pcb': _dmd_r(dpcb[2]), 'pcb_model': 'outline prism (holes ignored)'}
                               if dpcb else None),
            'closest_to_board_left_edge_faces': ({'distance': _dmd_r(dleft[0]), 'point_on_db9': _dmd_r(dleft[1]),
                                                  'point_on_edge': _dmd_r(dleft[2])} if dleft else None),
            'closest_to_evm_components_within_30mm': ({'distance': _dmd_r(devm[0]), 'point_on_db9': _dmd_r(devm[1]),
                                                       'point_on_evm': _dmd_r(devm[2])} if devm else None),
            'front_end_depth_behind_board_back': _dmd_r(zb - bt[5]),
            'z_slices_every_2mm': env,
            'keepout_box_5mm': keep,
            'keepout_method': 'DB9 optimal bbox grown by 5 mm on every side; the z-slices give a tighter x,y '
                              'envelope per z (add 5 mm)'}


# ================================================================== 7-8  surroundings, breadboard holes, heat-sink zone
def _dmd_surroundings(sc, priv, sp_priv, O):
    pcb, zb, zf = priv['pcb'], priv['zb'], priv['zf']
    pb = priv['bbox']
    sp = sp_priv['shape']
    region = (pb[0] - _DMD_NEAR, _DMD_BB_TOP, pb[2] - _DMD_NEAR, pb[3] + _DMD_NEAR, pb[4] + _DMD_NEAR, pb[5] + _DMD_NEAR)
    near = []
    _t0 = time.time()
    keys = [k for k in SCENE if k not in ('evm', 'spreader')]
    for key in keys:
        _dmd_log('    near: %s %.1fs' % (key, time.time() - _t0))
        shifts = _DMD_SHIFTS if key in MOVING_KEYS else (0.0,)
        for s in shifts:
            shp = sc[key] if s == 0.0 else moved(sc[key], dz=s)
            for i, so in enumerate(solids(shp)):
                b = bbox(so, optimal=False)
                if _dmd_box_gap(b, pb) > _DMD_NEAR:
                    continue
                b = bbox(so)
                g = _dmd_box_gap(b, pb)
                if g > _DMD_NEAR:
                    continue
                dd = _dmd_dist(so, priv['pcb_simple'])
                if dd is None or dd[0] > _DMD_NEAR:
                    continue
                p = dd[1]
                where = []
                if p[0] > pb[3] + 1e-6: where.append('right(+x)')
                if p[0] < pb[0] - 1e-6: where.append('left(-x)')
                if p[1] < pb[1] - 1e-6: where.append('below(-y)')
                if p[1] > pb[4] + 1e-6: where.append('above(+y)')
                if p[2] < zb - 1e-6: where.append('behind(-z)')
                if p[2] > zf + 1e-6: where.append('front(+z)')
                cl = [max(b[0], region[0]), max(b[1], region[1]), max(b[2], region[2]),
                      min(b[3], region[3]), min(b[4], region[4]), min(b[5], region[5])]
                e = {'part': key, 'solid': i, 'shift_s': s, 'distance_to_pcb': _dmd_r(dd[0]),
                     'closest_point_on_part': _dmd_r(p), 'closest_point_on_pcb': _dmd_r(dd[2]),
                     'direction': where, 'bbox': _dmd_box(b), 'bbox_clipped_to_60mm_region': _dmd_box(cl)}
                if key == 'stage_fixed' or key == 'db9':
                    if _dmd_box_gap(b, sp_priv['bbox']) <= 30.0:
                        ds = _dmd_mesh_dist(so, sp_priv['mesh'])
                        e['distance_to_spreader'] = _dmd_r(ds[0])
                        e['closest_point_to_spreader'] = _dmd_r(ds[1])
                near.append(e)
    near.sort(key=lambda t: (t['part'], t['shift_s'], t['distance_to_pcb']))
    _dmd_log('    stage summary')
    # stage_fixed summary relative to board / spreader
    st = sc['stage_fixed']
    sb = bbox(st)
    spb = sp_priv['bbox']
    stage = {'bbox': _dmd_box(sb),
             'gap_below_board_bottom_edge_y': _dmd_r(pb[1] - sb[4]),
             'gap_below_spreader_y': _dmd_r(spb[1] - sb[4]),
             'x_overlap_with_board': _dmd_r([max(sb[0], pb[0]), min(sb[3], pb[3])]),
             'z_behind_board_back': _dmd_r(zb - sb[2]),
             'solids_reaching_behind_board': []}
    for i, so in enumerate(solids(st)):
        b = bbox(so)
        if b[2] < zb:
            stage['solids_reaching_behind_board'].append({'solid': i, 'bbox': _dmd_box(b), 'volume': _dmd_r(volume(so))})
    stage['distance_to_spreader'] = _dmd_r(_dmd_mesh_dist(st, sp_priv['mesh'])[0])
    dsp = _dmd_dist(st, priv['pcb_simple'])
    stage['distance_to_pcb'] = _dmd_r(dsp[0]) if dsp else None
    _dmd_log('    stage done %.1fs' % (time.time() - _t0))
    # breadboard holes
    bb = sc['breadboard']
    bores = []
    for f in faces(bb):
        i = surface_info(f)
        if i['type'] == 'cylinder' and abs(abs(i['dir'][1]) - 1.0) < 1e-6 and i['is_hole'] and abs(i['radius'] - 2.5) < 0.01:
            bores.append((round(i['point'][0], 3), round(i['point'][2], 3)))
    bores = sorted(set(bores))
    obst = []
    for key in SCENE:
        if key == 'breadboard':
            continue
        shifts = _DMD_SHIFTS if key in MOVING_KEYS else (0.0,)
        for s in shifts:
            shp = sc[key] if s == 0.0 else moved(sc[key], dz=s)
            for i, so in enumerate(solids(shp)):
                obst.append((key, s, i, so, bbox(so, optimal=False)))
    holes = []
    xs = [x for x in sorted({p[0] for p in bores}) if pb[0] - _DMD_NEAR - 5 <= x <= pb[3] + _DMD_NEAR + 5]
    zs = [z for z in sorted({p[1] for p in bores}) if zb - 100.0 <= z <= zf + _DMD_NEAR]
    for z in zs:
        _dmd_log('    breadboard row z=%.1f %.1fs' % (z, time.time() - _t0))
        for x in xs:
            if (x, z) not in set(bores):
                holes.append({'x': x, 'z': z, 'exists': False})
                continue
            cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, _DMD_BB_TOP, z), gp_Dir(0, 1, 0)), _DMD_CBORE_R, _DMD_COL_H).Shape()
            cb = (x - _DMD_CBORE_R, _DMD_BB_TOP, z - _DMD_CBORE_R, x + _DMD_CBORE_R, _DMD_BB_TOP + _DMD_COL_H, z + _DMD_CBORE_R)
            blocks = []
            for (key, s, i, so, b) in obst:
                if _dmd_box_gap(b, cb) > 0:
                    continue
                v, c = _dmd_common(cyl, so)
                if v > 1e-6:
                    blocks.append({'part': key, 'shift_s': s, 'solid': i, 'from_y': _dmd_r(bbox(c)[1]),
                                   'overlap_mm3': _dmd_r(v)})
            clear = min([t['from_y'] for t in blocks], default=None)
            holes.append({'x': x, 'z': z, 'exists': True, 'free': not blocks,
                          'clear_height_above_top': _dmd_r(clear - _DMD_BB_TOP) if clear is not None else None,
                          'blocked_by': sorted({'%s(s=%g)' % (t['part'], t['shift_s']) if t['part'] in MOVING_KEYS
                                                else t['part'] for t in blocks})})
    bb_res = {'n_bores_r2.5_found': len(bores), 'column_radius': _DMD_CBORE_R,
              'method': 'vertical cylinder r=%.1f from the breadboard top y=%.2f up %.0f mm, boolean common with '
                        'every real solid (top slide at s=-5/0/+25); free = no overlap' % (_DMD_CBORE_R, _DMD_BB_TOP, _DMD_COL_H),
              'x_values': xs, 'z_values': zs, 'holes': holes}
    return near, stage, bb_res


def _dmd_heatsink_zone(sc, priv, sp_priv, comps, O):
    zb = priv['zb']
    loops, fcs = sp_priv['offsets'][_DMD_HS_MARGIN]
    bbz = bbox(sc['breadboard'])
    L = zb - bbz[2]
    pr = [_dmd_prism(f, (0, 0, -L)) for f in fcs]
    _dmd_log('    heat-sink prism built')
    prb = [bbox(p) for p in pr]
    intr = []
    cands = []
    for c in comps:
        cands.append(('evm', 0.0, c['label'], c['shape']))
    for key in SCENE:
        if key in ('evm', 'spreader'):
            continue
        shifts = _DMD_SHIFTS if key in MOVING_KEYS else (0.0,)
        for s in shifts:
            shp = sc[key] if s == 0.0 else moved(sc[key], dz=s)
            for i, so in enumerate(solids(shp)):
                cands.append((key, s, 'solid %d' % i, so))
    for (key, s, lab, so) in cands:
        b = bbox(so, optimal=False)
        if all(_dmd_box_gap(b, x) > 0 for x in prb):
            continue
        for p in pr:
            for ss in solids(so) or [so]:
                v, c = _dmd_common(p, ss)
                if v > 1e-6:
                    cb = bbox(c)
                    intr.append({'part': key, 'shift_s': s, 'what': lab, 'overlap_mm3': _dmd_r(v),
                                 'depth_d': _dmd_r([zb - cb[5], zb - cb[2]]), 'overlap_bbox': _dmd_box(cb)})
    intr.sort(key=lambda t: (t['depth_d'][0], t['part'], t['what']))
    ob = _dmd_bbox2([p for L2 in loops for p in L2])
    return {'definition': 'spreader full-depth projected outline offset by +%.1f mm (arc joins), extruded along n '
                          'from the board back surface (d=0) to the breadboard rear edge z=%.3f (d=%.3f)' %
                          (_DMD_HS_MARGIN, bbz[2], L),
            'margin': _DMD_HS_MARGIN, 'depth_to': _dmd_r(L),
            'outline': [_dmd_poly_json(L2, O, True) for L2 in loops],
            'bbox_xy': _dmd_r(ob), 'bbox_uv': _dmd_r([O[0] - ob[2], ob[1] - O[1], O[0] - ob[0], ob[3] - O[1]]),
            'intrusions': intr,
            'method': 'OCC prism of the offset face, boolean common with every real solid (bbox prefilter); '
                      'spreader itself excluded'}


# ================================================================== main entry
def measure_topic_dmd(sc, checkpoint=None, lat_clr=None, ax_gap=None):
    """Measure the DMD topic.  checkpoint(res) is called with the partial result after each stage (CLI: crash safety).
    lat_clr / ax_gap: lateral clearance and axial gap of the ring keep-outs around the spreader (the generator passes
    SPREADER_LATERAL_MIN / SPREADER_AXIAL_MIN; None = the CLI defaults _DMD_LAT_CLR / _DMD_AX_GAP)."""
    lat_clr = _DMD_LAT_CLR if lat_clr is None else float(lat_clr)
    ax_gap = _DMD_AX_GAP if ax_gap is None else float(ax_gap)
    t0 = time.time()
    cp = checkpoint or (lambda r: None)
    del _DMD_DIST_ARTIFACTS[:]
    res = {'topic': 'dmd', 'units': 'mm, global frame of the FreeCAD document', 'source': os.path.basename(sc.fcstd)}
    dmd = _dmd_dmd_device(sc)
    board, priv = _dmd_board(sc, dmd['_ctr'])
    O = priv['O']
    zf, zb = priv['zf'], priv['zb']
    res['board'] = board
    cp(res)
    print('board %.1fs' % (time.time() - t0)); sys.stdout.flush()
    # DMD protrusions relative to the PCB surfaces
    for o in dmd['objects']:
        z0, z1 = o['bbox']['z']
        o['protrudes_in_front_of_front_surface'] = _dmd_r(max(0.0, z1 - zf))
        o['protrudes_behind_back_surface'] = _dmd_r(max(0.0, zb - z0))
        o['min_z_above_front_surface'] = _dmd_r(z0 - zf)
    ctr = dmd['_ctr']
    dmd['array_centre_offset_from_global_z_axis'] = {'dx': _dmd_r(ctr[0]), 'dy': _dmd_r(ctr[1]),
                                                     'radial': _dmd_r(math.hypot(ctr[0], ctr[1])),
                                                     'on_axis': math.hypot(ctr[0], ctr[1]) < 1e-3}
    dmd['array_depth_in_front_of_front_surface'] = _dmd_r(ctr[2] - zf)
    lb = {k: _dmd_r([(bbox(sc[k])[0] + bbox(sc[k])[3]) / 2, (bbox(sc[k])[1] + bbox(sc[k])[4]) / 2]) for k in ('lens_a', 'lens_b')}
    dmd['lens_bbox_centres_xy_for_reference'] = lb
    comps = _dmd_components(sc, priv, dmd)
    sock = [c for c in comps if c['label'] == _DMD_SOCKET_LABEL]
    if sock:
        v, _ = _dmd_common(priv['pcb'], solids(sock[0]['shape'])[0])
        dmd['socket_2505027'] = {'bbox': _dmd_box(sock[0]['bbox']), 'height_in_front': _dmd_r(sock[0]['h_front']),
                                 'deepest_z': _dmd_r(sock[0]['bbox'][2]),
                                 'stays_short_of_back_surface_by': _dmd_r(sock[0]['bbox'][2] - zb),
                                 'overlap_with_pcb_mm3': _dmd_r(v)}
    shapes = dmd.pop('_shapes')
    dmd.pop('_ctr')
    dmd.pop('_normal')
    res['dmd'] = dmd
    cp(res)
    print('dmd/components %.1fs' % (time.time() - t0)); sys.stdout.flush()
    sp_res, sp_priv = _dmd_spreader(sc, priv, O, lat_clr, ax_gap)
    sp = sp_priv['shape']
    # spreader relations
    rel = {}
    rel['gap_to_board_back_plane'] = _dmd_r(zb - sp_priv['zmax'], 4)
    dpcb = _dmd_mesh_dist(priv['pcb_simple'], sp_priv['mesh'])
    rel['brepextrema_to_pcb_outline_prism'] = {'distance': _dmd_r(dpcb[0], 4), 'on_spreader': _dmd_r(dpcb[2]), 'on_pcb': _dmd_r(dpcb[1]), 'n_mesh_faces_used': dpcb[3]}
    cer = shapes.get('TA-9-Pillow-STEP-Ceramic-wAperture.stp')
    dc = _dmd_mesh_dist(cer, sp_priv['mesh'])
    rel['distance_to_dmd_ceramic'] = {'distance': _dmd_r(dc[0]), 'on_spreader': _dmd_r(dc[2]), 'on_dmd': _dmd_r(dc[1])}
    if sock:
        ds = _dmd_mesh_dist(sock[0]['shape'], sp_priv['mesh'])
        rel['distance_to_socket_2505027'] = {'distance': _dmd_r(ds[0]), 'on_spreader': _dmd_r(ds[2]),
                                             'on_socket': _dmd_r(ds[1])}
    rel['touches_dmd_package'] = dc[0] < 1e-3
    # back components vs spreader (lateral)
    full_outer = sp_priv['full_outer']
    sp_res['relations'] = rel
    res['spreader'] = sp_res
    cp(res)
    print('spreader %.1fs' % (time.time() - t0)); sys.stdout.flush()
    # mounting holes
    res['mounting_holes'] = _dmd_mount_holes(priv, comps, {'_shapes': shapes}, sp_priv['mesh'], O, sp_priv['slab_raw'])
    # back-side components
    back, front_tall = [], []
    ann_max = (None, 0.0)
    for c in comps:
        b = c['bbox']
        rect = (b[0], b[1], b[3], b[4])
        if 'back' in c['side']:
            dmin, dmax = _dmd_rect_loops_dist(rect, full_outer)
            in_ann = dmin <= _DMD_ANNULUS_OUT and dmax >= lat_clr
            e = {'label': c['label'], 'name': c['name'], 'footprint_xy': _dmd_r(rect),
                 'height_behind_back': _dmd_r(c['h_back']), 'dist_to_spreader_outline': _dmd_r(dmin),
                 'in_ring_annulus_3_to_15': in_ann, 'under_spreader_footprint': dmin <= 0}
            back.append(e)
            if in_ann and c['h_back'] > ann_max[1]:
                ann_max = (c['label'], c['h_back'])
        if 'front' in c['side'] and c['h_front'] > 3.0:
            dh = [_dmd_r(math.hypot(max(0.0, b[0] - h['centre'][0], h['centre'][0] - b[3]),
                                    max(0.0, b[1] - h['centre'][1], h['centre'][1] - b[4])))
                  for h in res['mounting_holes']['holes']]
            de = _dmd_rect_edge_dist(rect, priv['outline'])
            front_tall.append({'label': c['label'], 'footprint_xy': _dmd_r(rect), 'height_in_front': _dmd_r(c['h_front']),
                               'bbox_distance_to_mounting_holes': dh, 'distance_to_board_outline': _dmd_r(de)})
    comp_labels = {c['label'] for c in comps}
    for lab, shp in shapes.items():
        if lab in comp_labels:
            continue
        bb_ = bbox(shp)
        if bb_[5] - zf > 3.0:
            rect = (bb_[0], bb_[1], bb_[3], bb_[4])
            dh = [_dmd_r(math.hypot(max(0.0, rect[0] - h['centre'][0], h['centre'][0] - rect[2]),
                                    max(0.0, rect[1] - h['centre'][1], h['centre'][1] - rect[3])))
                  for h in res['mounting_holes']['holes']]
            front_tall.append({'label': lab, 'footprint_xy': _dmd_r(rect), 'height_in_front': _dmd_r(bb_[5] - zf),
                               'bbox_distance_to_mounting_holes': dh,
                               'distance_to_board_outline': _dmd_r(_dmd_rect_edge_dist(rect, priv['outline'])),
                               'note': 'DMD object, effectively visible: %s (not in the evm scene key if False)' % _dmd_vis(sc, lab)})
    back.sort(key=lambda t: -t['height_behind_back'])
    hmax = max(back, key=lambda t: t['height_behind_back'])
    # independent check: OCC section of all back-side components at 3.2 mm and at (max height - 0.01)
    bcomp = compound([c['shape'] for c in comps if 'back' in c['side']])
    s32 = section(bcomp, (0, 0, zb - _DMD_RING_TOP), (0, 0, 1))
    sh = section(bcomp, (0, 0, zb - (hmax['height_behind_back'] - 0.01)), (0, 0, 1))
    res['back_components'] = {
        'definition': 'objects of the EVM container (except the PCB) whose min z lies behind the back surface; height = '
                      'back z - min z (optimal bbox, the parts are 6-face boxes)',
        'count': len(back), 'max_height': hmax['height_behind_back'], 'max_height_label': hmax['label'],
        'max_height_in_annulus': _dmd_r(ann_max[1]), 'max_height_in_annulus_label': ann_max[0],
        'annulus_definition': 'footprint rectangle has points between %.0f and %.0f mm outside the spreader full-depth '
                              'projected outline (min distance <= %.0f and max corner distance >= %.0f)' % (
                                  lat_clr, _DMD_ANNULUS_OUT, _DMD_ANNULUS_OUT, lat_clr),
        'ring_top_d': _DMD_RING_TOP,
        'margin_ring_top_vs_max_height_in_annulus': _dmd_r(_DMD_RING_TOP - ann_max[1]),
        'margin_ring_top_vs_max_height_overall': _dmd_r(_DMD_RING_TOP - hmax['height_behind_back']),
        'check_section_at_ring_top_n_edges': len(subshapes(s32, TopAbs_EDGE)),
        'check_section_just_below_max_height_n_edges': len(subshapes(sh, TopAbs_EDGE)),
        'components_under_spreader_footprint': [e for e in back if e['under_spreader_footprint']],
        'components': back}
    res['front_components_taller_than_3mm'] = front_tall
    cp(res)
    print('components %.1fs' % (time.time() - t0)); sys.stdout.flush()
    res['db9'] = _dmd_db9(sc, priv, O)
    cp(res)
    print('db9 %.1fs' % (time.time() - t0)); sys.stdout.flush()
    near, stage, bbh = _dmd_surroundings(sc, priv, sp_priv, O)
    res['surroundings_within_60mm_of_pcb'] = near
    res['stage_fixed_vs_board'] = stage
    res['breadboard_holes'] = bbh
    cp(res)
    print('surroundings %.1fs' % (time.time() - t0)); sys.stdout.flush()
    res['heat_sink_zone'] = _dmd_heatsink_zone(sc, priv, sp_priv, comps, O)
    print('heat sink %.1fs' % (time.time() - t0)); sys.stdout.flush()
    res['brepextrema_answers_rejected'] = list(_DMD_DIST_ARTIFACTS)
    sp_ = res['spreader']
    mh = res['mounting_holes']['holes']
    res['summary'] = {
        'board_front_z': board['front_surface']['z'], 'board_back_z': board['back_surface']['z'],
        'board_thickness': board['thickness'], 'dmd_faces': board['faces_to_optics'],
        'frame_origin': board['frame']['origin'], 'frame_u_v_n': [board['frame']['u'], board['frame']['v'], board['frame']['n']],
        'dmd_array_centre': res['dmd']['array_face']['centre'], 'dmd_array_size_xy': [res['dmd']['array_face']['size_x'],
                                                                                    res['dmd']['array_face']['size_y']],
        'mounting_holes_xy_d': [[h['centre'][0], h['centre'][1], h['d']] for h in mh],
        'spreader_d_range': [sp_['extent_along_n']['d_min'], sp_['extent_along_n']['d_max']],
        'spreader_full_projection_bbox_xy': sp_['projection_full_depth']['bbox_xy'],
        'back_component_max_height': res['back_components']['max_height'],
        'back_component_max_height_in_annulus': res['back_components']['max_height_in_annulus'],
        'db9_bbox': res['db9']['bbox_optimal'],
        'heat_sink_zone_bbox_xy': res['heat_sink_zone']['bbox_xy'],
        'stage_fixed_top_y': res['stage_fixed_vs_board']['bbox']['y'][1]}
    return res


def _dmd_vis(sc, label):
    try:
        return sc.doc.effective_visible(sc.doc.by_label(label))
    except KeyError:
        return None


# ------------------------------------------------------------------ CLI
def _dmd_main(argv):
    root = os.path.dirname(_DMD_DEV)
    fcstd = r'C:\Users\Ryan\Downloads\DLP Scope - Minmal layout for Flexture design - DLP heat spreader - DB9.FCStd'
    cache = os.path.join(root, 'cache', 'real')
    import faulthandler
    faulthandler.enable()
    if '--plots-only' in argv:
        with open(os.path.join(root, 'measure', 'dmd.json'), 'r', encoding='utf-8') as f:
            _dmd_plots(json.load(f), os.path.join(root, 'measure', 'plots'))
        return
    t0 = time.time()
    sc = Scene(fcstd, cache)
    outp = os.path.join(root, 'measure', 'dmd.json')
    part = os.path.join(root, 'measure', 'dmd.partial.json')
    os.makedirs(os.path.dirname(outp), exist_ok=True)

    def _cp(r):
        with open(part, 'w', encoding='utf-8') as f:
            json.dump(r, f, indent=1)

    res = measure_topic_dmd(sc, _cp)
    with open(outp, 'w', encoding='utf-8') as f:
        json.dump(res, f, indent=1, sort_keys=False)
    if os.path.exists(part):
        os.remove(part)
    print('wrote', outp, '%.1fs' % (time.time() - t0))
    if '--no-plots' not in argv:
        _dmd_plots(res, os.path.join(root, 'measure', 'plots'))
        print('plots done %.1fs' % (time.time() - t0))


def _dmd_plots(res, outdir):
    """PNG plots from the result dict only (matplotlib, Agg)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle
    os.makedirs(outdir, exist_ok=True)
    O = res['board']['frame']['origin']

    def uv2xy(uv):
        return [(O[0] - u, O[1] + v) for (u, v) in uv]

    def poly(ax, pts, **kw):
        pts = list(pts) + [pts[0]]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], **kw)

    # 1: board, back components, spreader footprint and offsets (global x-y, seen from the optics side)
    fig, ax = plt.subplots(figsize=(13, 14))
    b = res['board']
    poly(ax, b['outline']['vertices_xy_ccw'], color='k', lw=1.5, label='PCB outline')
    for c in b['cutouts']:
        x0, y0, x1, y1 = c['bbox_xy']
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec='k', ls='--'))
    for dkey, pts in b['holes_by_diameter'].items():
        if float(dkey) >= 1.0:
            for (x, y) in pts:
                ax.add_patch(Circle((x, y), float(dkey) / 2, fill=False, ec='gray', lw=0.8))
    for h in res['mounting_holes']['holes']:
        x, y = h['centre']
        ax.add_patch(Circle((x, y), h['d'] / 2, color='red'))
        ax.add_patch(Circle((x, y), 6.0, fill=False, ec='red', ls=':'))
        ax.annotate('(%.1f, %.1f)' % (x, y), (x, y), xytext=(5, 5), textcoords='offset points', color='red', fontsize=8)
    cm = plt.get_cmap('viridis')
    for c in res['back_components']['components']:
        x0, y0, x1, y1 = c['footprint_xy']
        h = c['height_behind_back']
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color=cm(min(1.0, h / 3.0)), alpha=0.8))
        if h >= 2.0:
            ax.annotate('%.2f' % h, ((x0 + x1) / 2, (y0 + y1) / 2), fontsize=6, ha='center')
    sp = res['spreader']
    for L in sp['projection_full_depth']['outer']:
        poly(ax, L['xy'], color='tab:orange', lw=1.5, label='spreader full projection')
    for k, col in (('plus_3', 'tab:red'), ('plus_10', 'tab:purple'), ('plus_15', 'tab:gray')):
        for L in sp['footprint_offsets'][k]['loops']:
            poly(ax, L['xy'], color=col, lw=1, ls='--', label='footprint ' + k)
    for L in sp['ring_silhouettes']['ring_slab_3.2_to_9.0']['outer']:
        poly(ax, L['xy'], color='tab:green', lw=1, label='spreader slab d 3.2-9.0')
    db = res['db9']['bbox_optimal']
    ax.add_patch(Rectangle((db['x'][0], db['y'][0]), db['x'][1] - db['x'][0], db['y'][1] - db['y'][0], fill=False,
                           ec='tab:brown', lw=1.5, label='DB9 bbox'))
    st = res['stage_fixed_vs_board']['bbox']
    ax.add_patch(Rectangle((st['x'][0], st['y'][0]), st['x'][1] - st['x'][0], st['y'][1] - st['y'][0], fill=False,
                           ec='tab:blue', lw=1, ls='-.', label='stage_fixed bbox'))
    a = res['dmd']['array_face']
    cx, cy = a['centre'][0], a['centre'][1]
    ax.add_patch(Rectangle((cx - a['size_x'] / 2, cy - a['size_y'] / 2), a['size_x'], a['size_y'], fill=False, ec='m',
                           label='DMD array'))
    ax.plot([0], [0], 'k+', ms=12)
    ax.axhline(-89.3, color='k', lw=0.5)
    h, l = ax.get_legend_handles_labels()
    seen = {}
    for hh, ll in zip(h, l):
        seen.setdefault(ll, hh)
    ax.legend(seen.values(), seen.keys(), loc='upper right', fontsize=8)
    ax.set_aspect('equal')
    ax.set_xlim(-75, 70)
    ax.set_ylim(-92, 88)
    ax.grid(True, lw=0.3)
    ax.set_title('DMD board, global x-y (viewed from the optics side, +Z); back components coloured by height (0-3 mm)')
    fig.savefig(os.path.join(outdir, 'dmd_board_xy.png'), dpi=110)
    plt.close(fig)

    # 2: spreader sections and slab silhouettes in (u, v)
    fig, axs = plt.subplots(1, 2, figsize=(18, 8))
    lay = sp['sections']['layers']
    cmap = plt.get_cmap('plasma')
    for e in lay:
        for L in e.get('loops', []):
            poly(axs[0], L['uv'], color=cmap(e['d'] / 10.0), lw=0.7)
    axs[0].set_title('spreader sections every 0.5 mm, d = 0.5 (dark purple) ... 10 (yellow); black = full projection; (u, v)')
    for L in sp['projection_full_depth']['outer']:
        poly(axs[0], L['uv'], color='k', lw=1.2)
    for e in sp['slab_silhouettes']['slabs']:
        for L in e.get('outer', []):
            poly(axs[1], L['uv'], color=cmap(min(1.0, e['d_from'] / 15.0)), lw=0.7)
    for L in sp['ring_silhouettes']['ring_slab_3.2_to_9.0']['offset_plus_3']['loops']:
        poly(axs[1], L['uv'], color='g', lw=1.2, ls='--')
    axs[1].set_title('slab silhouettes [d, d+0.5], dark = near the board, yellow = d 15; green dashed = slab d 3.2-9 +3 mm')
    for ax in axs:
        ax.set_aspect('equal')
        ax.grid(True, lw=0.3)
        ax.set_xlabel('u (= -x) mm')
        ax.set_ylabel('v (= y) mm')
    fig.savefig(os.path.join(outdir, 'dmd_spreader_layers.png'), dpi=110)
    plt.close(fig)

    # 2b: small multiples of the slab silhouettes
    sl = sp['slab_silhouettes']['slabs']
    n = len(sl)
    cols = 6
    rows = (n + cols - 1) // cols
    fig, axs = plt.subplots(rows, cols, figsize=(3.2 * cols, 2.8 * rows))
    full = sp['projection_full_depth']['outer']
    for i, ax in enumerate(axs.flat):
        if i >= n:
            ax.axis('off')
            continue
        e = sl[i]
        for L in full:
            poly(ax, L['uv'], color='0.8', lw=0.8)
        for L in e.get('outer', []):
            poly(ax, L['uv'], color='b', lw=0.8)
        for L in e.get('holes', []):
            poly(ax, L['uv'], color='r', lw=0.8)
        ax.set_title('d %.1f-%.1f  A=%.0f' % (e['d_from'], e['d_to'], e['area_px']), fontsize=8)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, 'dmd_spreader_slabs.png'), dpi=90)
    plt.close(fig)

    # 3: side views (x-z from above, y-z from the left)
    fig, axs = plt.subplots(1, 2, figsize=(18, 8))
    for ax, (i, j, li, lj) in zip(axs, ((0, 2, 'x', 'z'), (2, 1, 'z', 'y'))):
        def rect(bx, **kw):
            ax.add_patch(Rectangle((bx[li][0], bx[lj][0]), bx[li][1] - bx[li][0], bx[lj][1] - bx[lj][0], **kw))
        for e in res['surroundings_within_60mm_of_pcb']:
            if e['part'] == 'breadboard':
                continue
            col = {'stage_fixed': 'tab:blue', 'db9': 'tab:brown', 'top_slide': 'tab:cyan', 'trap': 'tab:olive'}.get(e['part'], 'tab:gray')
            rect(e['bbox_clipped_to_60mm_region'], fill=False, ec=col, lw=0.6)
        bb = {'x': b['outline']['bbox_xy'][0::2], 'y': b['outline']['bbox_xy'][1::2],
              'z': [b['back_surface']['z'], b['front_surface']['z']]}
        rect(bb, color='g', alpha=0.6)
        rect(sp['bbox'], color='tab:orange', alpha=0.6)
        hz = res['heat_sink_zone']
        hzb = {'x': hz['bbox_xy'][0::2], 'y': hz['bbox_xy'][1::2],
               'z': [b['back_surface']['z'] - hz['depth_to'], b['back_surface']['z']]}
        rect(hzb, fill=False, ec='tab:purple', ls='--')
        for s_ in res['db9']['z_slices_every_2mm']:
            v = {'x': s_['x'], 'y': s_['y'], 'z': [s_['z'], s_['z']]}
            ax.plot(v[li], v[lj] if lj != 'z' else [s_['z'], s_['z']], color='tab:brown', lw=1)
        for hh in res['breadboard_holes']['holes']:
            if li == 'x' and lj == 'z' and hh['exists']:
                ax.plot(hh['x'], hh['z'], 'o', ms=5, color='g' if hh['free'] else 'r')
        ax.set_xlabel(li)
        ax.set_ylabel(lj)
        ax.set_aspect('equal')
        ax.grid(True, lw=0.3)
    axs[0].set_xlim(-125, 125)
    axs[0].set_ylim(-290, -40)
    axs[1].set_xlim(-290, -40)
    axs[1].set_ylim(-95, 90)
    axs[1].axvline(b['back_surface']['z'], color='g', lw=0.5)
    axs[0].set_title('top view x-z (green dots = free breadboard holes, red = blocked); boxes = parts within 60 mm')
    axs[1].set_title('side view z-y; green = PCB, orange = spreader bbox')
    axs[1].axhline(-89.3, color='k', lw=0.8)
    fig.savefig(os.path.join(outdir, 'dmd_side_views.png'), dpi=100)
    plt.close(fig)

# ====================================================================================================================
# MODULE measure_board_stage.py - measurement topic board_stage
# ====================================================================================================================
"""measure_board_stage.py - breadboard MB3030_M, Optics Focus MOX-02-30 fixed body, top slide (Fusion003).

measure(sc) -> dict  (global frame, mm).  CLI:  python -I dev\\measure_board_stage.py
writes measure\\board_stage.json (+ plots under measure\\plots\\ with --plots).

Private helpers are prefixed _board_stage_ so this module can be concatenated with the others.
"""






def _board_stage_common_volume(a, b):
    """Local replacement of fcstd_scene.common_volume (renamed by the integrator so that it cannot shadow the
    loader's function in the single-file merge).  Same algorithm, single-threaded."""
    op = BRepAlgoAPI_Common()
    la, lb = TopTools_ListOfShape(), TopTools_ListOfShape()
    la.Append(a)
    lb.Append(b)
    op.SetArguments(la)
    op.SetTools(lb)
    op.SetRunParallel(False)
    op.Build()
    if not op.IsDone():
        raise RuntimeError('boolean common failed')
    sh = op.Shape()
    return (volume(sh) if subshapes(sh, TopAbs_SOLID) else 0.0), sh


class _board_stage_Classifier:
    """point-in-solid with the solid loaded once (much faster than a fresh classifier per point)"""

    def __init__(self, solid):
        self.c = BRepClass3d_SolidClassifier(solid)

    def __call__(self, p, tol=1e-6):
        self.c.Perform(gp_Pnt(*p), tol)
        st = self.c.State()
        return 'in' if st == TopAbs_IN else ('on' if st == TopAbs_ON else 'out')


class _board_stage_Parity:
    """independent inside test: parity of face crossings along two skew rays (no BRepClass3d involved)"""
    _D = ((0.6, 0.64, 0.48), (-0.48, 0.6, -0.64))

    def __init__(self, solid):
        self.it = IntCurvesFace_ShapeIntersector()
        self.it.Load(solid, 1e-7)

    def __call__(self, p):
        par = []
        for d in self._D:
            self.it.Perform(gp_Lin(gp_Pnt(*p), gp_Dir(*d)), 0.0, 1e4)
            par.append(self.it.NbPnt() % 2)
        return 'in' if par == [1, 1] else ('out' if par == [0, 0] else 'ambiguous')


def _board_stage_point_in_solid(solid, p, tol=1e-6):
    return _board_stage_Classifier(solid)(p, tol)


def _board_stage_ray_hits(shape, x, y0, z, length):
    """parameters (distance below y0) where the downward vertical line through (x, z) crosses faces of shape"""
    it = IntCurvesFace_ShapeIntersector()
    it.Load(shape, 1e-7)
    it.Perform(gp_Lin(gp_Pnt(x, y0, z), gp_Dir(0, -1, 0)), 0.0, length)
    return sorted(it.WParameter(i) for i in range(1, it.NbPnt() + 1))

_board_stage_SHIFTS = (-5.0, 0.0, 25.0)
_board_stage_S_MIN, _board_stage_S_MAX = -5.0, 25.0
_board_stage_FIXED_OBSTACLES = ('mirror', 'condenser', 'llg', 'trap', 'evm', 'db9', 'stage_fixed')
_board_stage_COLUMN_TOP_Y = 60.0
_board_stage_COLUMN_R = 6.0          # 12 mm access column (task definition)
_board_stage_RADIAL_MARGIN = 3.0
_board_stage_AXIAL_MARGIN = 10.0
_board_stage_NEAR = 60.0

# functional grouping of the 47 'stage_fixed' solids by FreeCAD label (interpretation from geometry, see notes)
_board_stage_UNITS = {
    'base (fixed body, counterbored M6 to board)': ['Part 67'],
    'motor end plate (stands on the board, carries motor + connector)': ['Part 57'],
    'fixed crossed-roller rails': ['Part 31', 'Part 34'],
    'fixed-rail screws (M3, vertical)': ['Part 17', 'Part 18', 'Part 19', 'Part 20', 'Part 26', 'Part 28'],
    'lead screw (axis along Z)': ['Part 65'],
    'lead-screw bearing block = fixed stop at the -Z end': ['Part 64'],
    'bearing, shim, retaining plate, lock nut': ['Part 63', 'Part 59', 'Part 2', 'Part 1'],
    'bearing-block screws/washers/pins': ['Part 35', 'Part 36', 'Part 37', 'Part 38', 'Part 39', 'Part 40',
                                          'Part 41', 'Part 42'],
    'shaft coupling': ['Part 60'],
    'stepper motor NEMA17 (42.3 sq, double shaft)': ['Part 58'],
    'rear hand knob + set screw': ['Part 56', 'Part 47'],
    'motor screws (M3 along Z)': ['Part 43', 'Part 44'],
    'end-plate to base screws (along Z)': ['Part 45', 'Part 46'],
    'connector in end-plate slot (DB9 receptacle, mates with DB9 Cable)': ['Part 53', 'Part 54', 'Part 55'],
    'limit-switch boards, PCB, small screws, cable clip': ['Part 5', 'Part 6', 'Part 7', 'Part 8', 'Part 9',
                                                           'Part 11', 'Part 12', 'Part 48', 'Part 49', 'Part 50',
                                                           'Part 51', 'Part 61'],
}

# expected bboxes of the key solids (assert loudly if the CAD changes)
_board_stage_EXPECT = {
    'Part 67': (-70.2, -89.3, -101.8, 19.8, -70.3, 48.2),
    'Part 57': (-70.2, -89.3, -116.8, 19.8, -45.3, -101.8),
    'Part 58': (-37.35, -88.45, -166.8, 4.95, -46.15, -92.8),
    'Part 56': (-31.2, -82.3, -174.8, -1.2, -52.3, -158.8),
    'Part 64': (-38.2, -78.3, -74.8, 5.8, -55.3, -53.8),
    'Part 65': (-21.2, -72.3, -82.8, -11.2, -62.3, 12.2),
    'Part 31': (-2.2, -78.3, -36.8, 6.1, -70.3, 43.2),
    'Part 34': (-56.5, -78.3, -36.8, -48.2, -70.3, 43.2),
}


def _board_stage_r3(v):
    if v is None:
        return None
    if isinstance(v, (list, tuple)):
        return [_board_stage_r3(a) for a in v]
    return round(float(v), 3)


def _board_stage_box(x0, y0, z0, x1, y1, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()


def _board_stage_ycyl(x, z, r, y0, y1):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y0, z), gp_Dir(0, 1, 0)), r, y1 - y0).Shape()


def _board_stage_swept_ycyl(x, z0, z1, r, y0, y1):
    """vertical cylinder swept along Z from z0 to z1 (z0<z1): exact union as a compound of 3 solids"""
    parts = [_board_stage_ycyl(x, z0, r, y0, y1), _board_stage_ycyl(x, z1, r, y0, y1)]
    if z1 - z0 > 1e-9:
        parts.append(_board_stage_box(x - r, y0, z0, x + r, y1, z1))
    return compound(parts)


def _board_stage_apart(a, b, margin=0.0):
    return (a[3] + margin < b[0] or b[3] + margin < a[0] or a[4] + margin < b[1] or b[4] + margin < a[1] or
            a[5] + margin < b[2] or b[5] + margin < a[2])


def _board_stage_shift_box(b, dz):
    return (b[0], b[1], b[2] + dz, b[3], b[4], b[5] + dz)


def _board_stage_shells(shape):
    """compound of the shells of a shape: BRepExtrema on shells has no inside-solid test, which avoids the
    false 0.000 distances caused by mis-classifying solids (seen on the mirror)"""
    return compound(subshapes(shape, TopAbs_SHELL))


def _board_stage_obstacle_solids(sc, key, cache):
    if key not in cache:
        sol = solids(sc[key])
        cache[key] = [(s, bbox(s, optimal=False)) for s in sol]
        cache[key + '#shells'] = [_board_stage_shells(s) for s in sol]
    return cache[key]


def _board_stage_shell_of(sc, key, cache, i):
    _board_stage_obstacle_solids(sc, key, cache)
    return cache[key + '#shells'][i]


def _board_stage_box_gap(a, b):
    d = [max(b[k] - a[k + 3], a[k] - b[k + 3], 0.0) for k in range(3)]
    return math.sqrt(sum(v * v for v in d))


def _board_stage_clearance(tool, tool_box, sc, key, cache, dz=0.0, want_overlap=True, margin=20.0):
    """Min distance between a tool shape and obstacle `key` moved by dz (bbox pre-check per solid).
    Returns dict: distance (None when every solid's bbox is farther than `margin`; then bbox_gap_lower_bound),
    closest points, and the overlap volume (sum of pairwise booleans) when the distance is 0."""
    best = None
    near = []
    gap = None
    contained = False
    for i, (s, b) in enumerate(_board_stage_obstacle_solids(sc, key, cache)):
        bs = _board_stage_shift_box(b, dz)
        if _board_stage_apart(tool_box, bs, margin):
            g = _board_stage_box_gap(tool_box, bs)
            gap = g if gap is None else min(gap, g)
            continue
        near.append((i, s, bs))
    if not near:
        return {'distance': None, 'bbox_gap_lower_bound': _board_stage_r3(gap)}
    tsh = _board_stage_shells(tool)
    for i, s, bs in near:
        sh = _board_stage_shell_of(sc, key, cache, i)
        d = min_distance(tsh, moved(sh, dz=dz) if dz else sh)
        if d is None:
            continue
        if best is None or d[0] < best[0]:
            best = (d[0], d[1], d[2])
        if all(tool_box[k] <= bs[k] for k in range(3)) and all(bs[k] <= tool_box[k] for k in range(3, 6)):
            contained = True          # obstacle solid could sit wholly inside the tool: decide by boolean
    out = {'distance': _board_stage_r3(best[0]), 'p_tool': _board_stage_r3(best[1]),
           'p_obstacle': _board_stage_r3(best[2]), 'method': 'BRepExtrema between shells (no inside test)'}
    if (best[0] < 1e-6 or contained) and want_overlap:
        near = [s for i, s, bs in near]
        tot = 0.0
        ob = None
        for s in near:
            sm = moved(s, dz=dz) if dz else s
            for t in solids(tool):
                if _board_stage_apart(bbox(t, optimal=False), bbox(sm, optimal=False)):
                    continue
                v, sh = _board_stage_common_volume(t, sm)
                if v > 0.0:
                    tot += v
                    cb = bbox(sh, optimal=True)       # optimal: a loose bspline bbox overstated lens overlaps
                    ob = cb if ob is None else [min(ob[k], cb[k]) for k in range(3)] + \
                        [max(ob[k], cb[k]) for k in range(3, 6)]
        out['overlap_volume_mm3'] = _board_stage_r3(tot)
        if ob is not None:
            out['overlap_bbox'] = _board_stage_r3(list(ob))
    return out


def _board_stage_pair_clearance(sc, key_a, dz_a, key_b, dz_b, cache, margin=20.0, only_a=None, skip_b=()):
    """min distance between two scene parts (each moved along Z), shells of solid pairs pre-checked by bbox;
    only_a = indices of key_a solids to use, skip_b = indices of key_b solids to leave out"""
    best, gap, npairs, bestpair = None, None, 0, None
    for ia, (sa, ba) in enumerate(_board_stage_obstacle_solids(sc, key_a, cache)):
        if only_a is not None and ia not in only_a:
            continue
        ba = _board_stage_shift_box(ba, dz_a)
        sha = _board_stage_shell_of(sc, key_a, cache, ia)
        for ib, (sb, bb) in enumerate(_board_stage_obstacle_solids(sc, key_b, cache)):
            if ib in skip_b:
                continue
            bb = _board_stage_shift_box(bb, dz_b)
            if _board_stage_apart(ba, bb, margin):
                g = _board_stage_box_gap(ba, bb)
                gap = g if gap is None else min(gap, g)
                continue
            npairs += 1
            shb = _board_stage_shell_of(sc, key_b, cache, ib)
            d = min_distance(moved(sha, dz=dz_a) if dz_a else sha, moved(shb, dz=dz_b) if dz_b else shb)
            if d is not None and (best is None or d[0] < best[0]):
                best, bestpair = d, (ia, ib)
    if best is None:
        return {'distance': None, 'bbox_gap_lower_bound': _board_stage_r3(gap)}
    return {'distance': _board_stage_r3(best[0]), 'p_a': _board_stage_r3(best[1]), 'p_b': _board_stage_r3(best[2]),
            'solid_pairs_checked': npairs, 'closest_solid_indices': list(bestpair),
            'method': 'BRepExtrema between shells (no inside test)'}


def _board_stage_rrect_dist(x, z, x0, x1, z0, z1, rc):
    """signed distance from (x,z) to a rounded rectangle boundary (+ inside)"""
    cx = min(max(x, x0 + rc), x1 - rc)
    cz = min(max(z, z0 + rc), z1 - rc)
    if (x < x0 + rc or x > x1 - rc) and (z < z0 + rc or z > z1 - rc):
        return rc - math.hypot(x - cx, z - cz)
    return min(x - x0, x1 - x, z - z0, z1 - z)


def _board_stage_rect_dist(x, z, r):
    """distance from point to an axis-aligned rectangle (0 inside); r = (x0, x1, z0, z1)"""
    dx = max(r[0] - x, 0.0, x - r[1])
    dz = max(r[2] - z, 0.0, z - r[3])
    return math.hypot(dx, dz), dx, dz


def _board_stage_probe_depth(solid, cls, x, z, y_top, y_floor):
    """first material below y_top on the vertical line (x, z): ray-cast face crossings, each candidate confirmed
    by the point classifier 0.02 below it ('in'); None if no material before y_floor"""
    hits = _board_stage_ray_hits(solid, x, y_top + 0.5, z, y_top + 0.5 - y_floor)
    for w in hits:
        y = y_top + 0.5 - w
        if y > y_top - 0.005:
            continue
        if cls((x, y - 0.02, z)) == 'in':
            return y
    return None


def _board_stage_probe_radius(cls, x, y, z, r0, rmax):
    """walk outward along +X from the axis at height y: radius where material starts (classifier bisection)"""
    rr = r0
    prev = r0
    while rr < rmax:
        if cls((x + rr, y, z)) == 'in':
            lo, hi = prev, rr
            while hi - lo > 0.0005:
                m = 0.5 * (lo + hi)
                if cls((x + m, y, z)) == 'in':
                    hi = m
                else:
                    lo = m
            return 0.5 * (lo + hi)
        prev = rr
        rr += 0.1
    return None


# ------------------------------------------------------------------------------------------------
def _board_stage_breadboard(sc):
    bb = sc['breadboard']
    sol = solids(bb)
    assert len(sol) == 1, 'breadboard should be one solid'
    b = bbox(bb)
    top = bot = None
    holes, cb, corners, top_cones = {}, {}, [], {}
    for f in faces(bb):
        i = surface_info(f)
        if i['type'] == 'plane' and abs(abs(i['normal'][1]) - 1) < 1e-9:
            if i['normal'][1] > 0 and (top is None or i['area'] > top[1]):
                top = (i['point'][1], i['area'], bbox(f))
            if i['normal'][1] < 0 and (bot is None or i['area'] > bot[1]):
                bot = (i['point'][1], i['area'], bbox(f))
        elif i['type'] == 'cylinder' and abs(abs(i['dir'][1]) - 1) < 1e-9:
            fb = bbox(f)
            key = (round(i['point'][0], 3), round(i['point'][2], 3))
            if not i['is_hole']:
                corners.append((key, i['radius']))
            elif abs(i['radius'] - 2.5) < 1e-6:
                holes.setdefault(key, []).append((fb[1], fb[4]))
            else:
                cb.setdefault(key, {}).setdefault(round(i['radius'], 3), (fb[1], fb[4]))
        elif i['type'] == 'cone' and abs(abs(i['dir'][1]) - 1) < 1e-9:
            fb = bbox(f)
            top_cones.setdefault((round(i['point'][0], 3), round(i['point'][2], 3)), []).append(
                (fb[1], fb[4], fb[3] - fb[0], fb[5] - fb[2]))
    top_y, bot_y = top[0], bot[0]
    assert abs(top_y + 89.3) < 1e-6, 'breadboard top face y=%.4f, expected -89.3' % top_y
    # M6 tapped holes
    hl = sorted(holes)
    assert len(hl) == 144, 'expected 144 M6 holes, found %d' % len(hl)
    yspan = sorted({(round(min(a[0] for a in v), 3), round(max(a[1] for a in v), 3)) for v in holes.values()})
    devx = max(abs(((x + 62.7) / 25.0) - round((x + 62.7) / 25.0)) * 25.0 for x, z in hl)
    devz = max(abs(((z + 106.8) / 25.0) - round((z + 106.8) / 25.0)) * 25.0 for x, z in hl)
    xs = sorted({x for x, z in hl})
    zs = sorted({z for x, z in hl})
    kx = [int(round((x + 62.7) / 25.0)) for x in xs]
    kz = [int(round((z + 106.8) / 25.0)) for z in zs]
    # chamfer at the top of an M6 hole (cone faces spanning y[-90.3,-89.3])
    ex = top_cones.get(hl[0], [])
    top_ch = [c for c in ex if abs(c[1] - top_y) < 1e-6]
    # second method: point sampling - centre of every hole is empty at 3 depths, wall radius by bisection on 4 holes
    solid = sol[0]
    cls = _board_stage_Classifier(solid)
    empty_ok = all(cls((x, y, z)) == 'out'
                   for x, z in hl for y in (top_y - 0.2, 0.5 * (top_y + bot_y), bot_y + 0.2))
    rad = []
    for x, z in (hl[0], hl[11], hl[-12], hl[-1]):
        rad.append(_board_stage_probe_radius(cls, x, 0.5 * (top_y + bot_y), z, 2.0, 4.0))
    # ray cast along the axis of every hole: no face crossing between top and bottom = through
    ray_through = all(len([w for w in _board_stage_ray_hits(solid, x, top_y + 1.0, z, 20.0)
                           if 1.0 + 1e-6 < w < 1.0 + (top_y - bot_y) - 1e-6]) == 0 for x, z in hl)
    # counterbored mounting holes
    cbl = []
    for (x, z), d in sorted(cb.items()):
        rs = sorted(d)
        cbl.append({'x': x, 'z': z,
                    'bores': [{'diameter': _board_stage_r3(2 * r), 'y_from': _board_stage_r3(d[r][0]),
                               'y_to': _board_stage_r3(d[r][1])} for r in rs],
                    'counterbore_depth_from_top': _board_stage_r3(top_y - d[max(rs)][0]),
                    'top_chamfer_outer_diameter': _board_stage_r3(
                        max([c[2] * 2 for c in top_cones.get((x, z), []) if abs(c[1] - top_y) < 1e-6] or [0]))})
    assert len(cbl) == 4, 'expected 4 counterbored holes'
    cbs = sorted({(round(x, 3), round(z, 3)) for (x, z), r in corners})
    return {
        'object': 'Part__Feature588 (label MB3030_M - Aluminium Breadboard 300 x 300 x 12.7mm_MB3030_M-1)',
        'top_plane_y': _board_stage_r3(top_y), 'bottom_plane_y': _board_stage_r3(bot_y),
        'thickness': _board_stage_r3(top_y - bot_y),
        'bbox': _board_stage_r3(b),
        'outline_x': _board_stage_r3([b[0], b[3]]), 'outline_z': _board_stage_r3([b[2], b[5]]),
        'size_x_z': _board_stage_r3([b[3] - b[0], b[5] - b[2]]),
        'top_face_flat_bbox_xz': _board_stage_r3([top[2][0], top[2][3], top[2][2], top[2][5]]),
        'edge_chamfer_note': 'top flat face is 0.300 smaller on each side than the outline: 0.3 mm x 45 deg chamfers '
                             'on the top and bottom edges (planes with normals (+-0.7071, +-0.7071, 0) etc.)',
        'vertical_corner_radius': _board_stage_r3(corners[0][1]) if corners else None,
        'corner_radius_centres_xz': cbs,
        'm6_holes': {
            'count': len(hl), 'modelled_bore_diameter': 5.0,
            'classification': 'M6 tapped: modelled as plain Ø5.000 bore (M6 tap-drill size), thread not modelled',
            'bore_y_span': [list(a) for a in yspan],
            'top_chamfer': {'y_from': _board_stage_r3(top_ch[0][0]) if top_ch else None,
                            'outer_diameter_at_top': _board_stage_r3(top_ch[0][2] * 2) if top_ch else None,
                            'semi_angle_deg': 45.0},
            'bottom_chamfer': 'same 1.0 mm x 45 deg chamfer at y=-102.0..-101.0',
            'through': True,
            'grid_x': _board_stage_r3(xs), 'grid_z': _board_stage_r3(zs), 'k_x': kx, 'k_z': kz,
            'max_deviation_from_formula_x': _board_stage_r3(devx), 'max_deviation_from_formula_z': _board_stage_r3(devz),
            'formula_check': 'x = -62.7 + 25 k (k=%d..%d), z = -106.8 + 25 k (k=%d..%d)' % (kx[0], kx[-1], kz[0], kz[-1]),
            'second_method': {'all_centres_empty_at_3_depths': empty_ok,
                              'ray_cast_no_face_on_any_axis_between_top_and_bottom': ray_through,
                              'wall_radius_by_point_bisection_on_4_holes': _board_stage_r3(rad)},
            'list_xz': [[x, z] for x, z in hl],
        },
        'counterbored_mounting_holes': cbl,
        'counterbore_note': 'opens on the TOP face: Ø11.0 counterbore (+0.25x45 deg chamfer, Ø11.5 at the surface) '
                            'down to y=-95.5, Ø6.6 clearance from y=-95.5 to the bottom y=-102.0',
        'engraving_note': 'many small faces at y -97.5..-93.7 on the side faces x=+-150, z=80.6/80.7 are engraved '
                          'lettering; not relevant for fixtures',
    }


# ------------------------------------------------------------------------------------------------
def _board_stage_stage_table(sc):
    rows = []
    lab2name = {}
    for n in sc.names('stage_fixed'):
        lab = sc.doc.obj[n]['label']
        assert lab not in lab2name, 'duplicate label %s' % lab
        lab2name[lab] = n
    assert len(lab2name) == 47, 'stage_fixed should have 47 objects, has %d' % len(lab2name)
    unit_of = {}
    for u, labs in _board_stage_UNITS.items():
        for l in labs:
            unit_of[l] = u
    assert set(unit_of) == set(lab2name), 'unit map does not match labels: %s' % (set(unit_of) ^ set(lab2name))
    shapes = {}
    for lab in sorted(lab2name, key=lambda s: int(s.split()[-1])):
        s = sc.doc.shape(lab2name[lab])
        assert len(solids(s)) == 1
        shapes[lab] = s
        b = bbox(s)
        if lab in _board_stage_EXPECT:
            e = _board_stage_EXPECT[lab]
            assert max(abs(b[k] - e[k]) for k in range(6)) < 0.01, 'unexpected bbox for %s: %s' % (lab, b)
        rows.append({'label': lab, 'object': lab2name[lab], 'unit': unit_of[lab], 'bbox': _board_stage_r3(b),
                     'volume_mm3': round(volume(s), 1)})
    return rows, shapes


def _board_stage_stage(sc, shapes, rows):
    out = {}
    units = {}
    for r in rows:
        u = units.setdefault(r['unit'], {'labels': [], 'bbox': None, 'volume_mm3': 0.0})
        u['labels'].append(r['label'])
        u['volume_mm3'] = round(u['volume_mm3'] + r['volume_mm3'], 1)
        b = r['bbox']
        u['bbox'] = b if u['bbox'] is None else [min(u['bbox'][k], b[k]) for k in range(3)] + \
            [max(u['bbox'][k], b[k]) for k in range(3, 6)]
    out['units'] = units
    allb = bbox(sc['stage_fixed'])
    out['bbox'] = _board_stage_r3(allb)
    # what touches the board (bottom face at y=-89.3), plus point-sampling check just above the board
    on_board = [r['label'] for r in rows if abs(r['bbox'][1] + 89.3) < 1e-6]
    contact_check = {}
    for lab in on_board:
        b = r_b = [r for r in rows if r['label'] == lab][0]['bbox']
        pts = [(0.5 * (b[0] + b[3]), -89.29, 0.5 * (b[2] + b[5]))]
        contact_check[lab] = _board_stage_point_in_solid(solids(shapes[lab])[0], pts[0])
    out['standing_on_board'] = on_board
    out['standing_on_board_point_check_y_minus_89_29'] = contact_check
    out['footprint_on_board'] = {
        'base Part 67': {'x': [-70.2, 19.8], 'z': [-101.8, 48.2], 'vertical_corner_radius_at_+Z_end': 5.0,
                         'note': 'full 90 x 150 rectangle on the board (bottom plane y=-89.3 area 13213.5)'},
        'end plate Part 57': {'x': [-70.2, 19.8], 'z': [-116.8, -101.8],
                              'note': '90 x 15; r=1 rounds on its -Z face vertical edges'},
        'combined': {'x': [-70.2, 19.8], 'z': [-116.8, 48.2]},
        'not touching but low over the board': [
            {'what': 'NEMA17 motor Part 58', 'x': [-37.35, 4.95], 'z': [-156.8, -116.8], 'bottom_y': -88.45,
             'gap_to_board': 0.85},
            {'what': 'knob Part 56 (Ø30)', 'x': [-31.2, -1.2], 'z': [-174.8, -158.8], 'bottom_y': -82.3,
             'gap_to_board': 7.0},
            {'what': 'connector Parts 53/55', 'x': [-64.45, -51.95], 'z': [-123.8, -106.8], 'bottom_y': -79.8,
             'gap_to_board': 9.5}],
    }
    # base mounting holes (counterbored, Y axis) in Part 67
    mh = {}
    for f in faces(shapes['Part 67']):
        i = surface_info(f)
        if i['type'] == 'cylinder' and abs(abs(i['dir'][1]) - 1) < 1e-9 and i['is_hole']:
            fb = bbox(f)
            key = (round(i['point'][0], 3), round(i['point'][2], 3))
            mh.setdefault(key, {})[round(2 * i['radius'], 3)] = (round(fb[1], 3), round(fb[4], 3))
    cbm = []
    other = []
    for (x, z), d in sorted(mh.items()):
        on_grid = abs(((x + 62.7) / 25) - round((x + 62.7) / 25)) < 1e-4 and \
            abs(((z + 106.8) / 25) - round((z + 106.8) / 25)) < 1e-4
        e = {'x': x, 'z': z, 'bores': {str(k): list(v) for k, v in sorted(d.items())}, 'on_board_grid': on_grid}
        (cbm if 11.0 in d else other).append(e)
    out['base_mounting_holes_counterbored'] = cbm
    out['base_other_vertical_holes'] = other
    # height profile from solid bboxes (z slabs) + section check
    zs = sorted({r['bbox'][2] for r in rows} | {r['bbox'][5] for r in rows})
    prof = []
    for z0, z1 in zip(zs[:-1], zs[1:]):
        zm = 0.5 * (z0 + z1)
        act = [r for r in rows if r['bbox'][2] <= zm <= r['bbox'][5]]
        if not act:
            continue
        top = max(act, key=lambda r: r['bbox'][4])
        prof.append({'z': [z0, z1], 'top_y': top['bbox'][4], 'by': top['label'],
                     'x': [min(r['bbox'][0] for r in act), max(r['bbox'][3] for r in act)]})
    merged = []
    for p in prof:
        if merged and merged[-1]['top_y'] == p['top_y'] and merged[-1]['by'] == p['by'] and merged[-1]['x'] == p['x']:
            merged[-1]['z'][1] = p['z'][1]
        else:
            merged.append({'z': list(p['z']), 'top_y': p['top_y'], 'by': p['by'], 'x': p['x']})
    # second method: section of the whole compound at the slab mid-planes
    comp = sc['stage_fixed']
    for p in merged:
        zm = 0.5 * (p['z'][0] + p['z'][1])
        try:
            sb = bbox(section(comp, (0, 0, zm), (0, 0, 1)))
            p['section_check_at_z'] = _board_stage_r3(zm)
            p['section_top_y'] = _board_stage_r3(sb[4])
            p['section_x'] = _board_stage_r3([sb[0], sb[3]])
        except Exception as ex:  # empty section
            p['section_check_at_z'] = _board_stage_r3(zm)
            p['section_top_y'] = None
    out['height_profile_bbox_conservative'] = merged
    # primary profile: exact sections of the individual solids at sampled z (1 mm step + just inside every solid end)
    solb = sorted([(lab, s, bbox(s)) for lab, s in shapes.items()], key=lambda t: -t[2][4])
    zmin, zmax = allb[2], allb[5]
    zsam = sorted({round(zmin + 0.5 + k, 3) for k in range(int(zmax - zmin))} |
                  {round(b[2] + 0.02, 3) for _, _, b in solb} | {round(b[5] - 0.02, 3) for _, _, b in solb})
    samples = []
    for z in zsam:
        best = None
        for lab, s, b in solb:
            if not (b[2] < z < b[5]):
                continue
            if best is not None and b[4] <= best[0] + 1e-9:
                break                              # sorted by bbox top: nothing below can be higher
            try:
                sb = bbox(section(s, (0, 0, z), (0, 0, 1)), optimal=False)
            except Exception:
                continue
            if best is None or sb[4] > best[0]:
                best = (sb[4], lab)
        if best is not None:
            samples.append((z, round(best[0], 3), best[1]))
    prof2 = []
    for z, y, lab in samples:
        if prof2 and prof2[-1]['top_y'] == y and prof2[-1]['by'] == lab:
            prof2[-1]['z_sampled'][1] = z
        else:
            prof2.append({'z_sampled': [z, z], 'top_y': y, 'by': lab})
    out['height_profile_sections'] = prof2
    out['height_profile_note'] = ('sections of each solid by planes z=const (1 mm sampling plus 0.02 inside every '
                                  'solid end); top_y = highest section point; bbox profile above is conservative '
                                  '(a solid counts with its full bbox height over its whole z range)')
    out['protrusions'] = {
        'z_min': {'value': _board_stage_r3(allb[2]), 'by': 'Part 56: Ø30.000 hand knob on the NEMA17 rear shaft, '
                  'axis (-16.2, -67.3), z[-174.8,-158.8] (cylinder r=15 face + 1 mm chamfers); set screw Part 47 '
                  'at z -163.8'},
        'y_max': {'value': _board_stage_r3(allb[4]), 'by': 'Part 57 motor end plate top face (plane y=-45.300, '
                  'x[-65.2,14.8] flat, r=5 rounds to x=-70.2/19.8), z[-116.8,-101.8]; next: motor Part 58 top '
                  'y=-46.15 over z[-156.8,-116.8], connector Parts 53/55 top y=-48.8 at z[-123.8,-106.8]'},
        'above_slide_top': 'Part 64 bearing block top y=-55.300 (x[-28.2,-4.2] boss, flat top x[-23.2,-9.2]) at '
                           'z[-74.8,-53.8]: 4.000 above the slide top plane y=-59.3',
    }
    # travel direction evidence
    ev = []
    for lab in ('Part 31', 'Part 34'):
        for f in faces(shapes[lab]):
            i = surface_info(f)
            if i['type'] == 'plane' and abs(abs(i['normal'][0]) - 0.70710678) < 1e-4:
                ev.append({'what': '%s V-groove plane' % lab, 'normal': _board_stage_r3(i['normal']),
                           'z_component': i['normal'][2], 'z_extent': _board_stage_r3([bbox(f)[2], bbox(f)[5]])})
    for lab in ('Part 65', 'Part 58'):
        for f in faces(shapes[lab]):
            i = surface_info(f)
            if i['type'] == 'cylinder' and i['radius'] > 2.4:
                ev.append({'what': '%s cylinder r=%.3f' % (lab, i['radius']), 'axis_dir': list(i['dir']),
                           'axis_point_xy': _board_stage_r3([i['point'][0], i['point'][1]]),
                           'angle_to_Z_deg': math.degrees(math.acos(min(1.0, abs(i['dir'][2]))))})
                break
    ts0 = solids(sc['top_slide'])[0]
    for f in faces(ts0):
        i = surface_info(f)
        if i['type'] == 'plane' and abs(abs(i['normal'][0]) - 0.70710678) < 1e-4 and abs(i['normal'][2]) < 1e-3:
            ev.append({'what': 'top-slide rail V-groove plane', 'normal': _board_stage_r3(i['normal']),
                       'z_component': i['normal'][2], 'z_extent': _board_stage_r3([bbox(f)[2], bbox(f)[5]])})
    out['travel_axis_evidence'] = ev
    out['travel_axis_max_angle_to_Z_deg'] = max(
        [math.degrees(math.asin(min(1.0, abs(e['z_component'])))) for e in ev if 'z_component' in e] +
        [e['angle_to_Z_deg'] for e in ev if 'angle_to_Z_deg' in e])
    out['lead_screw_axis'] = {'point_xy': [-16.2, -67.3], 'dir': [0, 0, 1],
                              'thread_cylinder_r4_z': [-52.3, 11.2],
                              'note': 'same axis: motor shaft, coupling Part 60, bearing bore in Part 64, end-plate '
                                      'Ø24 bore, nut bore Ø6.8 in the slide'}
    return out


# ------------------------------------------------------------------------------------------------
def _board_stage_slide(sc):
    ts = sc['top_slide']
    sol = solids(ts)
    assert len(sol) == 3, 'top_slide should be 3 solids'
    sol = sorted(sol, key=lambda s: -volume(s))
    s0 = sol[0]
    cls0 = _board_stage_Classifier(s0)
    b0 = bbox(s0)
    desc = []
    for k, s in enumerate(sol):
        bs = bbox(s)
        desc.append({'index_by_volume': k, 'bbox': _board_stage_r3(bs), 'volume_mm3': round(volume(s), 1),
                     'faces': len(faces(s))})
    desc[0]['what'] = ('slide body: 90 x 90 plate (top y=-59.3, underside y=-69.3/-70.3) with side skirts down to '
                       'y=-78.3, the two slide-side crossed-roller rails (V-grooves at x=-58.5 and 8.1), six fused '
                       'M4 rail screws in Ø8 counterbores, the lead-screw nut block (Ø6.8 bore on the screw axis) '
                       'with its two M3 screws, rail end caps; all fused into one solid by FreeCAD (Fusion003)')
    desc[1]['what'] = 'crossed-roller cage, 10 rollers Ø3 x 3 alternating +-45 deg, x=-56.143, y=-74.3, z[-26.8,23.2]'
    desc[2]['what'] = 'crossed-roller cage, 10 rollers Ø3 x 3 alternating +-45 deg, x=5.743, y=-74.3, z[-26.8,23.2]'
    top = None
    ends = {}
    corner_r = []
    for f in faces(s0):
        i = surface_info(f)
        if i['type'] == 'plane':
            n = i['normal']
            if n[1] > 0.999999 and (top is None or i['area'] > top[1]):
                top = (i['point'][1], i['area'], bbox(f))
            if abs(abs(n[2]) - 1) < 1e-9:
                k = 'plus' if n[2] > 0 else 'minus'
                if k not in ends or i['area'] > ends[k][1]:
                    ends[k] = (i['point'][2], i['area'], bbox(f))
        elif i['type'] == 'cylinder' and not i['is_hole'] and abs(abs(i['dir'][1]) - 1) < 1e-9 and \
                abs(i['radius'] - 5.0) < 1e-6:
            corner_r.append((round(i['point'][0], 3), round(i['point'][2], 3)))
    top_y = top[0]
    assert abs(top_y + 59.3) < 1e-6, 'slide top y=%.4f' % top_y
    # holes along Y in the body
    stacks = {}
    for f in faces(s0):
        i = surface_info(f)
        if i['type'] == 'cylinder' and abs(abs(i['dir'][1]) - 1) < 1e-9:
            fb = bbox(f)
            key = (round(i['point'][0], 3), round(i['point'][2], 3))
            e = (round(i['radius'], 3), bool(i['is_hole']), round(fb[1], 3), round(fb[4], 3))
            stacks.setdefault(key, set()).add(e)
    holes = []
    for key in sorted(stacks):
        st = sorted(stacks[key], key=lambda e: -e[3])
        tops = [e for e in st if e[1] and abs(e[3] - top_y) < 1e-6]
        if not tops:
            continue
        r = tops[0][0]
        x, z = key
        h = {'x': x, 'z': z, 'diameter_at_top': _board_stage_r3(2 * r),
             'cylinder_stack': [{'d': _board_stage_r3(2 * e[0]), 'hole': e[1], 'y': [e[2], e[3]]} for e in st]}
        # face-query depth: contiguous hole faces on this axis from the top
        yb = top_y
        for e in st:
            if e[1] and e[3] >= yb - 1e-6 and e[2] < yb:
                yb = e[2]
        h['depth_face_query'] = _board_stage_r3(top_y - yb)
        h['bottom_y_face_query'] = _board_stage_r3(yb)
        # point-probe depth (second method): axis and 4 points at half radius
        pr = {}
        for nm, dx, dz in (('axis', 0, 0), ('+x', 0.5 * r, 0), ('-x', -0.5 * r, 0), ('+z', 0, 0.5 * r),
                           ('-z', 0, -0.5 * r)):
            y = _board_stage_probe_depth(s0, cls0, x + dx, z + dz, top_y, b0[1] - 1.0)
            pr[nm] = None if y is None else _board_stage_r3(top_y - y)
        h['depth_point_probe'] = pr
        rr = _board_stage_probe_radius(cls0, x, z=z, y=top_y - 1.0, r0=0.2, rmax=8.0)
        h['radius_point_probe_at_1mm'] = _board_stage_r3(rr)
        if abs(r - 2.5) < 1e-6:
            h['class'] = 'M6 tapped (modelled Ø5.000 = M6 tap drill; thread not modelled)'
            h['family'] = 'M6'
            # anything of the slide itself inside the bore (r=2.45 test cylinder, 16 mm down): boolean
            v, sh = _board_stage_common_volume(_board_stage_ycyl(x, z, 2.45, top_y - 16.0, top_y - 0.001), s0)
            if v > 1e-9:
                cbx = bbox(sh)
                h['slide_material_inside_bore'] = {'volume_mm3': _board_stage_r3(v), 'bbox': _board_stage_r3(cbx),
                                                   'free_depth_from_top': _board_stage_r3(top_y - cbx[4])}
            else:
                h['slide_material_inside_bore'] = None
        elif abs(r - 1.65) < 1e-6:
            h['class'] = 'M4 tapped (modelled Ø3.300 = M4 tap drill)'
            h['family'] = 'M4'
        elif abs(r - 4.0) < 1e-6:
            h['class'] = ('Ø8.0 x 5.0 counterbore holding a fused M4 socket-head screw (head Ø7.0, head top y=-60.3 '
                          '= 1.0 below the slide top, hex socket) that clamps the slide-side rail: OCCUPIED, '
                          'not a mounting hole')
            h['family'] = 'rail screw counterbore'
        elif abs(r - 2.0) < 1e-6:
            h['class'] = 'Ø4.0 blind, not a tap-drill size; probably a pin/flag seat (pin solid below the plate)'
            h['family'] = 'other'
        else:
            h['class'] = 'unclassified'
            h['family'] = 'other'
        # depth through? what is directly below the bottom on the axis inside the slide
        h['through_plate'] = (pr['axis'] is None)
        # margins to the footprint (rounded rectangle r=5)
        dd = _board_stage_rrect_dist(x, z, b0[0], b0[3], b0[2], b0[5], 5.0)
        h['margin_centre_to_outline'] = _board_stage_r3(dd)
        h['wall_hole_edge_to_outline'] = _board_stage_r3(dd - r)
        h['margins_to_edges'] = {'-x': _board_stage_r3(x - b0[0]), '+x': _board_stage_r3(b0[3] - x),
                                 '-z': _board_stage_r3(z - b0[2]), '+z': _board_stage_r3(b0[5] - z)}
        holes.append(h)
    m6 = [h for h in holes if h['family'] == 'M6']
    grid = [h for h in m6 if h['x'] in (-50.2, -25.2, -0.2) and h['z'] in (-26.8, -1.8, 23.2)]
    edge = [h for h in m6 if h not in grid]
    out = {
        'object': 'Fusion003 (label "Top slide assembly"), MultiFuse',
        'solids': desc,
        'top_plane_y': _board_stage_r3(top_y),
        'top_flat_face_bbox_xz': _board_stage_r3([top[2][0], top[2][3], top[2][2], top[2][5]]),
        'outline_xz': {'x': _board_stage_r3([b0[0], b0[3]]), 'z': _board_stage_r3([b0[2], b0[5]]),
                       'vertical_corner_radius': 5.0, 'corner_centres': sorted(corner_r),
                       'top_edge_fillet_radius': 1.0},
        'footprint_polygon_note': 'rounded rectangle x[-70.2,19.8] z[-46.8,43.2], corner radius 5.0 (vertical '
                                  'cylinder faces r=5 centred at x=-65.2/14.8, z=-41.8/38.2); the flat top is '
                                  'x[-69.2,18.8] z[-45.8,42.2] (1 mm edge rounds)',
        'centre_xz': _board_stage_r3([0.5 * (b0[0] + b0[3]), 0.5 * (b0[2] + b0[5])]),
        'end_faces_z_at_s0': {'minus_z': _board_stage_r3(ends['minus'][0]), 'plus_z': _board_stage_r3(ends['plus'][0])},
        'bottom_y': _board_stage_r3(b0[1]),
        'holes_on_top_face': holes,
        'm6': {
            'count': len(m6),
            'grid_3x3': [[h['x'], h['z']] for h in grid],
            'grid_pitch_x': 25.0, 'grid_pitch_z': 25.0,
            'grid_centre_xz': [-25.2, -1.8],
            'edge_holes': [[h['x'], h['z']] for h in edge],
            'edge_pattern_note': 'x in {-62.7, -37.7, 12.3} (half-pitch outside / between grid columns; '
                                 'x=-12.7 is missing), z in {-39.3, 35.7} (12.5 beyond the grid rows); '
                                 'they sit over the slide-rail ends, 11.0 deep to y=-70.3',
        },
        'other_families': sorted({h['family'] for h in holes if h['family'] != 'M6'}),
    }
    return out, s0


# ------------------------------------------------------------------------------------------------
def _board_stage_shadow(sc, slide, cache):
    top_y = slide['top_plane_y']
    res = []
    for h in slide['holes_on_top_face']:
        if h['family'] != 'M6':
            continue
        x, z = h['x'], h['z']
        r = {'x': x, 'z': z}
        col = _board_stage_ycyl(x, z, _board_stage_COLUMN_R, top_y + 0.001, _board_stage_COLUMN_TOP_Y)
        cb = bbox(col, optimal=False)
        moving = {}
        for key in ('lens_a', 'lens_b'):
            moving[key] = _board_stage_clearance(col, cb, sc, key, cache)
        r['moving_with_slide'] = moving
        fixed = {}
        for key in _board_stage_FIXED_OBSTACLES:
            per = {}
            for s in _board_stage_SHIFTS:
                cs = moved(col, dz=s)
                per['s=%+g' % s] = _board_stage_clearance(cs, _board_stage_shift_box(cb, s), sc, key, cache)
            sw = _board_stage_swept_ycyl(x, z + _board_stage_S_MIN, z + _board_stage_S_MAX, _board_stage_COLUMN_R,
                                         top_y + 0.001, _board_stage_COLUMN_TOP_Y)
            per['swept_-5..+25'] = _board_stage_clearance(sw, bbox(sw, optimal=False), sc, key, cache)
            fixed[key] = per
        r['fixed'] = fixed
        blockers = []
        lows = []
        for k, v in moving.items():
            if v['distance'] is not None and v['distance'] < 1e-6 and v.get('overlap_volume_mm3', 0) > 0:
                blockers.append('%s (moves with slide, all shifts)' % k)
                lows.append(v['overlap_bbox'][1])
        for k, per in fixed.items():
            for sk, v in per.items():
                if v['distance'] is not None and v['distance'] < 1e-6 and v.get('overlap_volume_mm3', 0) > 0:
                    blockers.append('%s at %s (overlap %.3f mm3 from y=%.3f)' % (k, sk, v['overlap_volume_mm3'],
                                                                                v['overlap_bbox'][1]))
                    lows.append(v['overlap_bbox'][1])      # includes the continuous sweep -5..+25
                elif v['distance'] is not None and v['distance'] < 1e-6:
                    blockers.append('%s at %s (touching, zero overlap volume)' % (k, sk))
        r['lowest_obstruction_y'] = _board_stage_r3(min(lows)) if lows else None
        r['free_column_height_above_slide_top'] = _board_stage_r3(min(lows) - top_y) if lows else None
        dmin = [v['distance'] for v in moving.values() if v['distance'] is not None] + \
               [v['distance'] for per in fixed.values() for v in per.values() if v['distance'] is not None]
        r['free'] = not blockers
        r['shadowed_by'] = blockers
        r['min_clearance_all'] = min(dmin) if dmin else None
        res.append(r)
    return res


def _board_stage_shadow_points(sc, res, top_y, cache):
    """independent check by point sampling: count sample points of each column inside each blocking obstacle"""
    out = []
    import itertools
    for r in res:
        x, z = r['x'], r['z']
        pts = []
        for rr, k in itertools.product((0.0, 5.9), range(8)):
            if rr == 0.0 and k > 0:
                continue
            a = 2 * math.pi * k / 8
            for y in [top_y + 0.5 + 3.0 * j for j in range(int((_board_stage_COLUMN_TOP_Y - top_y) / 3.0))]:
                pts.append((x + rr * math.cos(a), y, z + rr * math.sin(a)))
        checks = {}
        targets = [('lens_a', 0.0), ('lens_b', 0.0)] + [(k, s) for k in _board_stage_FIXED_OBSTACLES
                                                         for s in _board_stage_SHIFTS]
        for key, s in targets:
            if key in ('lens_a', 'lens_b'):
                d = r['moving_with_slide'][key]['distance']
            else:
                d = r['fixed'][key]['s=%+g' % s]['distance']
            if d is None or d > 1.0:
                continue
            n_in, n_amb, ymin_in = 0, 0, None
            for so, b in _board_stage_obstacle_solids(sc, key, cache):
                c = None
                for p in pts:            # the column (and its sample points) is moved by +s, obstacles are fixed
                    q = (p[0], p[1], p[2] + s)
                    if b[0] <= q[0] <= b[3] and b[1] <= q[1] <= b[4] and b[2] <= q[2] <= b[5]:
                        if c is None:
                            c = _board_stage_Parity(so)
                        st = c(q)
                        if st == 'in':
                            n_in += 1
                            ymin_in = q[1] if ymin_in is None else min(ymin_in, q[1])
                        elif st == 'ambiguous':
                            n_amb += 1
            checks['%s%s' % (key, '' if key.startswith('lens') else ' s=%+g' % s)] = {
                'exact_distance': d, 'sample_points': len(pts), 'points_inside_obstacle': n_in,
                'ambiguous_points': n_amb, 'lowest_inside_point_y': _board_stage_r3(ymin_in)}
        out.append({'x': x, 'z': z, 'point_sampling': checks})
    return out


def _board_stage_screw_room(sc, slide, cache):
    """For each M6 slide hole: highest fixed-stage material under the hole over the whole travel (M6 major
    diameter column r=3.0 swept s=-5..+25), by boolean common (method 1) and by solid bboxes (method 2)."""
    top_y = slide['top_plane_y']
    out = []
    for h in slide['holes_on_top_face']:
        if h['family'] != 'M6':
            continue
        x, z = h['x'], h['z']
        sw = _board_stage_swept_ycyl(x, z + _board_stage_S_MIN, z + _board_stage_S_MAX, 3.0, -89.29, top_y)
        swb = bbox(sw, optimal=False)
        ytop, by, ytop_bb, by_bb = None, None, None, None
        for so, b in _board_stage_obstacle_solids(sc, 'stage_fixed', cache):
            if _board_stage_apart(swb, b):
                continue
            if ytop_bb is None or b[4] > ytop_bb:
                ytop_bb, by_bb = b[4], b
            for t in solids(sw):
                if _board_stage_apart(bbox(t, optimal=False), b):
                    continue
                v, sh = _board_stage_common_volume(t, so)
                if v > 1e-9:
                    cb = bbox(sh)
                    if ytop is None or cb[4] > ytop:
                        ytop, by = cb[4], _board_stage_r3(b)
        e = {'x': x, 'z': z, 'hole_bottom_y_face_query': h['bottom_y_face_query'],
             'first_fixed_material_y_boolean': _board_stage_r3(ytop), 'that_solid_bbox': by,
             'first_fixed_material_y_bbox_method': _board_stage_r3(ytop_bb)}
        if ytop is not None:
            e['max_screw_length_below_slide_top'] = _board_stage_r3(top_y - ytop)
            e['max_protrusion_below_hole_bottom'] = _board_stage_r3(h['bottom_y_face_query'] - ytop)
        out.append(e)
    return out


# ------------------------------------------------------------------------------------------------
def _board_stage_board_holes(sc, bbres, stage_rows, cache, stage_res):
    """status of every breadboard M6 hole w.r.t. the stage (fixed body + slide swept -5..+25)"""
    mount_cb = {(h['x'], h['z']) for h in stage_res['base_mounting_holes_counterbored']}
    mount_other = {(h['x'], h['z']): '/'.join(sorted(h['bores'])) for h in stage_res['base_other_vertical_holes']
                   if h['on_board_grid']}
    rects = [(r['bbox'][0], r['bbox'][3], r['bbox'][2], r['bbox'][5]) for r in stage_rows]
    ts = sc['top_slide']
    tsb = bbox(ts)
    slide_rect = (tsb[0], tsb[3], tsb[2] + _board_stage_S_MIN, tsb[5] + _board_stage_S_MAX)
    allrects = rects + [slide_rect]
    top_y = bbres['top_plane_y']
    xs = [min(r[0] for r in allrects), max(r[1] for r in allrects)]
    zs = [min(r[2] for r in allrects), max(r[3] for r in allrects)]
    out = []
    others = ('mirror', 'condenser', 'llg', 'trap', 'evm', 'db9')
    for x, z in bbres['m6_holes']['list_xz']:
        d_all = min(_board_stage_rect_dist(x, z, r)[0] for r in allrects)
        d_fixed = min(_board_stage_rect_dist(x, z, r)[0] for r in rects)
        if d_all > _board_stage_NEAR + 6.0:
            continue
        e = {'x': x, 'z': z, 'plan_dist_centre_to_stage_or_swept_slide_bbox_silhouette': _board_stage_r3(d_all),
             'plan_dist_to_fixed_body_silhouette': _board_stage_r3(d_fixed)}
        # side relative to the overall stage bbox
        side = []
        if x < xs[0]:
            side.append('-X (left)')
        if x > xs[1]:
            side.append('+X (right)')
        if z < zs[0]:
            side.append('-Z (DLP side)')
        if z > zs[1]:
            side.append('+Z')
        if not side:
            side.append('inside stage bbox x[%.1f,%.1f] z[%.1f,%.1f]' % (xs[0], xs[1], zs[0], zs[1]))
        e['side'] = side
        # covered: Ø5 bore column from just above the board
        c5 = _board_stage_ycyl(x, z, 2.5, top_y + 0.01, -40.0)
        c5b = bbox(c5, optimal=False)
        cov = _board_stage_clearance(c5, c5b, sc, 'stage_fixed', cache)
        e['bore_column_to_stage_fixed'] = cov
        covered = cov['distance'] is not None and cov['distance'] < 1e-6 and cov.get('overlap_volume_mm3', 0) > 0
        # bolt access: Ø12 column from just above the board to y=+60
        c12 = _board_stage_ycyl(x, z, _board_stage_COLUMN_R, top_y + 0.01, _board_stage_COLUMN_TOP_Y)
        c12b = bbox(c12, optimal=False)
        acc_fixed = _board_stage_clearance(c12, c12b, sc, 'stage_fixed', cache)
        sw = _board_stage_swept_ycyl(x, z - _board_stage_S_MAX, z - _board_stage_S_MIN, _board_stage_COLUMN_R,
                                     top_y + 0.01, _board_stage_COLUMN_TOP_Y)
        acc_slide = _board_stage_clearance(sw, bbox(sw, optimal=False), sc, 'top_slide', cache)
        e['access_column_to_stage_fixed'] = acc_fixed
        e['access_column_to_slide_swept'] = acc_slide
        blocked = any(v['distance'] is not None and v['distance'] < 1e-6 and v.get('overlap_volume_mm3', 0) > 0
                      for v in (acc_fixed, acc_slide))
        lows = [v['overlap_bbox'][1] for v in (acc_fixed, acc_slide) if v.get('overlap_bbox')]
        if lows:
            e['access_free_height_above_board'] = _board_stage_r3(min(lows) - top_y)
        dist_stage = min([v['distance'] for v in (acc_fixed, acc_slide) if v['distance'] is not None] or [999.0])
        if (x, z) in mount_cb:
            st = 'stage mounting bolt position (Ø11/Ø6.5 counterbore in the base; occupied)'
            smin = (z + 5.5) - (slide_rect[2] - _board_stage_S_MIN)     # slide -Z end must pass the counterbore
            e['note'] = ('counterbore floor y=-85.3 (4.0 above the board); ' +
                         ('open from above at every shift' if z + 5.5 < slide_rect[2] else
                          'covered by the top slide unless s > %+.1f' % smin))
        elif covered:
            st = 'covered'
        elif blocked:
            st = 'blocked (no bolt-head access from above)'
        else:
            st = 'free of the stage'
        if (x, z) in mount_other:
            e['note'] = 'under a Ø%s through-hole of the stage base (not a bolt position in the CAD)' % mount_other[(x, z)]
        e['status'] = st
        e['access_clearance_to_stage'] = _board_stage_r3(dist_stage) if dist_stage < 999 else None
        e['inside_keepout_radial3'] = (not covered and not blocked and dist_stage < _board_stage_RADIAL_MARGIN)
        # other fixed parts in the access column (exact, bbox pre-checked; spreader by bbox only)
        if not covered and not blocked:
            obs = {}
            for k in others:
                v = _board_stage_clearance(c12, c12b, sc, k, cache)
                if v['distance'] is not None and v['distance'] < 20.0:
                    if v.get('overlap_bbox'):
                        v['free_height_above_board'] = _board_stage_r3(v['overlap_bbox'][1] - top_y)
                    obs[k] = v
            spb = bbox(sc['spreader'], optimal=False)
            if not _board_stage_apart(c12b, spb, 0.0):
                obs['spreader'] = {'bbox_overlap': True, 'note': 'bbox only (no exact test against the spreader)'}
            e['other_parts_near_access_column'] = obs
        out.append(e)
    return out, {'stage_plan_bbox_x': _board_stage_r3(xs), 'stage_plan_bbox_z': _board_stage_r3(zs),
                 'slide_swept_rect': _board_stage_r3(list(slide_rect))}


# ------------------------------------------------------------------------------------------------
def _board_stage_ends(sc, shapes, cache):
    ts = sc['top_slide']
    out = {}
    tsb = bbox(ts)
    s0 = sorted(solids(ts), key=lambda s: -volume(s))[0]
    # contact at the -Z end: distance slide <-> Part 64 / Part 65 at several shifts
    for lab in ('Part 64', 'Part 65'):
        per = {}
        for s in (-5.0, -6.9, -7.0, -7.1):
            d = min_distance(_board_stage_shells(moved(s0, dz=s)), _board_stage_shells(shapes[lab]))
            e = {'distance': _board_stage_r3(d[0]), 'p_slide': _board_stage_r3(d[1]), 'p_part': _board_stage_r3(d[2])}
            if d[0] < 1e-6:
                v, _ = _board_stage_common_volume(moved(s0, dz=s), shapes[lab])
                e['overlap_volume_mm3'] = _board_stage_r3(v)
            per['s=%+.1f' % s] = e
        out['minus_end_vs_%s' % lab.replace(' ', '_')] = per
    # point sampling (independent of BRepExtrema): 1 mm grid over the Part 64 cross-section; a pair counts when
    # the block has material 0.05 below its face plane z=-53.8 and the shifted slide has material 0.05 above it
    c64 = _board_stage_Classifier(solids(shapes['Part 64'])[0])
    cs0 = _board_stage_Classifier(s0)
    blk = [(x, y) for x in [-38.0 + 1.0 * i for i in range(44)] for y in [-78.0 + 1.0 * j for j in range(23)]
           if c64((x, y, -53.85)) == 'in']
    ps = {}
    for s in (-6.9, -7.0):
        cnt = sum(1 for x, y in blk if cs0((x, y, -53.75 - s)) == 'in')
        ps['s=%+.1f' % s] = {'block_grid_points': len(blk), 'pairs_with_slide_material_within_0.05_above': cnt}
    out['minus_end_point_sampling'] = ps
    out['stop_block'] = {
        'what': 'Part 64 lead-screw bearing block, x[-38.2,5.8] y[-78.3,-55.3] z[-74.8,-53.8]; its +Z face '
                'z=-53.800 faces the slide -Z end face z=-46.800 (s=0) across 7.000 mm',
        'contact_shift': -7.0, 'gap_at_s_minus5': 2.0,
        'matches_spec': 'SPEC "fixed stop block 2 mm beyond the -5 mm travel" = this block (already in the CAD)',
        'sticks_up_above_slide_top_by': 4.0,
        'consequence': 'anything on the slide that overhangs the slide -Z end face below y=-55.3 and within '
                       'x[-38.2,5.8] meets Part 64 before s=-5 unless it stays >= 2 mm (at s=-5) clear; holder parts '
                       'must stay inside the slide footprint at the -Z end',
    }
    out['slide_end_faces_z_at_s'] = {('s=%+g' % s): _board_stage_r3([tsb[2] + s, tsb[5] + s]) for s in _board_stage_SHIFTS}
    out['base_ends_z'] = [-101.8, 48.2]
    out['fixed_rail_ends_z'] = [-36.8, 43.2]
    out['overhang_beyond_base_plus_z_end'] = {('s=%+g' % s): _board_stage_r3(max(0.0, tsb[5] + s - 48.2)) for s in _board_stage_SHIFTS}
    out['overhang_beyond_fixed_rail_plus_z_end'] = {('s=%+g' % s): _board_stage_r3(max(0.0, tsb[5] + s - 43.2)) for s in _board_stage_SHIFTS}
    out['cage_limited_travel'] = {
        'range': [-15.0, 25.0],
        'how': 'ideal crossed-roller kinematics: cage (z[-26.8,23.2] at s=0, moves s/2) must stay between the fixed-'
               'rail end caps (z -34.3/40.7) and the slide-rail end caps (z -39.3+s/35.7+s): s>=-15 and s<=+25. '
               'The loader moves the cages with the full s (modelling simplification).'}
    # what the slide meets at the shifts (all fixed parts, exact distances with bbox prefilter)
    meets = {}
    tsl = _board_stage_obstacle_solids(sc, 'top_slide', cache)
    body_i = max(range(len(tsl)), key=lambda i: volume(tsl[i][0]))
    cages = [i for i in range(len(tsl)) if i != body_i]
    e65 = _board_stage_EXPECT['Part 65']
    p65 = [i for i, (so, b) in enumerate(_board_stage_obstacle_solids(sc, 'stage_fixed', cache))
           if max(abs(bbox(so)[k] - e65[k]) for k in range(6)) < 0.01]
    for s in _board_stage_SHIFTS:
        per = {}
        per['stage_fixed: slide body vs stage (lead screw excluded)'] = _board_stage_pair_clearance(
            sc, 'top_slide', s, 'stage_fixed', 0.0, cache, margin=3.0, only_a=[body_i], skip_b=p65)
        per['stage_fixed: roller cages vs stage (loader moves cages by s, real cages move s/2)'] = \
            _board_stage_pair_clearance(sc, 'top_slide', s, 'stage_fixed', 0.0, cache, margin=3.0, only_a=cages)
        for key in ('mirror', 'condenser', 'llg', 'trap', 'evm', 'db9'):
            per[key] = _board_stage_pair_clearance(sc, 'top_slide', s, key, 0.0, cache, margin=20.0)
        meets['s=%+g' % s] = per
    # limit-switch flag (slide pin/blade at x -36.45..-34.95, z -19.705..-13.895 at s=0) vs the two switch boards
    lim = {}
    for lab in ('Part 48', 'Part 49'):
        per = {}
        for s in (-5.0, 0.0, 25.0):
            d = min_distance(_board_stage_shells(moved(s0, dz=s)), _board_stage_shells(shapes[lab]))
            per['s=%+g' % s] = {'distance': _board_stage_r3(d[0]), 'p_slide': _board_stage_r3(d[1]),
                                'p_part': _board_stage_r3(d[2])}
        lim[lab] = per
    out['limit_switch_boards_vs_slide'] = lim
    out['limit_switch_note'] = ('Part 48 (z[-42.0,-24.8]) and Part 49 (z[11.2,28.4]) sit under the slide at x[-42.4,-22.2]; '
                                'the slide carries a pin with a 1.5 mm blade (x -36.45..-34.95, z -19.705..-13.895, '
                                'down to y=-77.8) that reaches them near s=-5 and s=+25: the CAD travel limits match '
                                'SPEC -5..+25 (interpretation: these are the limit switches)')
    out['lead_screw_vs_nut_note'] = ('slide nut bore Ø6.8 vs modelled lead-screw thread Ø8.0: 130.4 mm3 nominal '
                                     'interference at every shift (modelled threads), excluded from the contact list')
    out['slide_min_distance_to_fixed_parts'] = meets
    out['slide_min_distance_note'] = ('distance None = every solid pair farther apart than the bbox margin (3 mm for '
                                      'the stage body, 20 mm for other parts); slide-to-stage contacts of the '
                                      'rolling guides themselves are internal to the stage and expected')
    return out


# ------------------------------------------------------------------------------------------------
def _board_stage_keepout(sc, rows, cache):
    ts = sc['top_slide']
    tsb = bbox(ts)
    slide_sw = (tsb[0], tsb[1], tsb[2] + _board_stage_S_MIN, tsb[3], tsb[4], tsb[5] + _board_stage_S_MAX)
    # tight description: one box per functional unit (+ swept slide), dilated 3 radial / 10 axial
    units = {}
    for r in rows:
        b = r['bbox']
        u = units.get(r['unit'])
        units[r['unit']] = b if u is None else [min(u[k], b[k]) for k in range(3)] + [max(u[k], b[k]) for k in range(3, 6)]
    units['top slide swept s=-5..+25'] = list(slide_sw)
    m, a = _board_stage_RADIAL_MARGIN, _board_stage_AXIAL_MARGIN
    dil = {k: [b[0] - m, max(b[1] - m, -89.3), b[2] - a, b[3] + m, b[4] + m, b[5] + a] for k, b in units.items()}
    allb = [min(b[k] for b in units.values()) for k in range(3)] + [max(b[k] for b in units.values()) for k in range(3, 6)]
    box = [allb[0] - m, -89.3, allb[2] - a, allb[3] + m, allb[4] + m, allb[5] + a]
    # z-slab profile (conservative per slab) from the dilated unit boxes
    zs = sorted({b[2] for b in dil.values()} | {b[5] for b in dil.values()})
    slabs = []
    for z0, z1 in zip(zs[:-1], zs[1:]):
        zm = 0.5 * (z0 + z1)
        act = [b for b in dil.values() if b[2] <= zm <= b[5]]
        if not act:
            continue
        rect = [min(b[0] for b in act), max(b[3] for b in act), max(b[4] for b in act)]
        if slabs and slabs[-1]['x'] == rect[:2] and slabs[-1]['y_top'] == rect[2]:
            slabs[-1]['z'][1] = z1
        else:
            slabs.append({'z': [z0, z1], 'x': rect[:2], 'y_top': rect[2]})
    for s in slabs:
        s['z'] = _board_stage_r3(s['z'])
        s['x'] = _board_stage_r3(s['x'])
        s['y_top'] = _board_stage_r3(s['y_top'])
    # which real parts lie inside (exact distance to each dilated box; overlap volume when 0)
    inside = {}
    for key in ('mirror', 'condenser', 'llg', 'trap', 'evm', 'db9', 'lens_a', 'lens_b', 'spreader'):
        hits = {}
        pb = bbox(sc[key], optimal=False)
        for uk, b in dil.items():
            if _board_stage_apart(pb, b, 0.0):
                continue
            if key == 'spreader':
                hits[uk] = {'bbox_overlap': True, 'note': 'bbox only; no exact test against the spreader'}
                continue
            bx = _board_stage_box(*b)
            v = _board_stage_clearance(bx, b, sc, key, cache)
            if v['distance'] is not None and v['distance'] < 1e-6:
                hits[uk] = {'overlap_volume_mm3': v.get('overlap_volume_mm3')}
        # distance to the real geometry (stage_fixed, and slide at the three shifts)
        real = {}
        if key != 'spreader':
            real['stage_fixed'] = _board_stage_pair_clearance(sc, key, 0.0, 'stage_fixed', 0.0, cache, margin=10.0)
            if real['stage_fixed'].get('distance') is not None and real['stage_fixed']['distance'] < 1e-6:
                tot, pairs = 0.0, []
                for ia, (sa, ba) in enumerate(_board_stage_obstacle_solids(sc, key, cache)):
                    for ib, (sb, bb) in enumerate(_board_stage_obstacle_solids(sc, 'stage_fixed', cache)):
                        if _board_stage_apart(ba, bb):
                            continue
                        v, _ = _board_stage_common_volume(sa, sb)
                        if v > 0:
                            tot += v
                            pairs.append([ia, ib, _board_stage_r3(v), _board_stage_r3(bbox(sb))])
                real['stage_fixed']['overlap_volume_mm3'] = _board_stage_r3(tot)
                real['stage_fixed']['overlapping_pairs_[part_solid, stage_solid, vol, stage_solid_bbox]'] = pairs
        if key not in ('lens_a', 'lens_b', 'spreader'):
            for s in _board_stage_SHIFTS:
                real['top_slide s=%+g' % s] = _board_stage_pair_clearance(sc, key, 0.0, 'top_slide', s, cache,
                                                                          margin=10.0)
        if key == 'spreader':
            sb = bbox(sc['spreader'], optimal=False)
            real['note'] = 'bbox only: spreader bbox y_min %.3f vs keep-out top %.3f' % (sb[1], max(b[4] for b in dil.values()))
        inside[key] = {'inside_dilated_boxes': hits, 'distance_to_real_geometry': real}
    return {
        'definition': 'union over s in [-5,+25] of (top slide moved by s) and the fixed stage body, dilated by '
                      '3 mm in x and y (radial) and 10 mm in z (axial); breadboard (y<-89.3) excluded',
        'box': _board_stage_r3(box),
        'undilated_union_bbox': _board_stage_r3(allb),
        'unit_boxes_undilated': {k: _board_stage_r3(v) for k, v in units.items()},
        'unit_boxes_dilated': {k: _board_stage_r3(v) for k, v in dil.items()},
        'z_slab_profile_dilated': slabs,
        'parts_vs_keepout': inside,
    }


# ------------------------------------------------------------------------------------------------
def _board_stage_lens_room(sc, slide):
    out = {}
    for key in ('lens_a', 'lens_b'):
        sh = sc[key]
        b = bbox(sh)
        sph = []
        for f in faces(sh):
            i = surface_info(f)
            if i['type'] == 'sphere':
                sph.append({'center': _board_stage_r3(i['center']), 'radius': _board_stage_r3(i['radius'])})
        # second method: vertical rays upward at x = axis, over the lens z range -> lowest glass point
        it = IntCurvesFace_ShapeIntersector()
        it.Load(sh, 1e-7)
        low = None
        for k in range(41):
            z = b[2] + (b[5] - b[2]) * k / 40.0
            it.Perform(gp_Lin(gp_Pnt(0.0, -60.0, z), gp_Dir(0, 1, 0)), 0.0, 200.0)
            for j in range(1, it.NbPnt() + 1):
                y = -60.0 + it.WParameter(j)
                low = (y, z) if low is None or y < low[0] else low
        out[key] = {'bbox': _board_stage_r3(b), 'sphere_faces': sph, 'bottom_y_bbox': _board_stage_r3(b[1]),
                    'bottom_y_ray_cast_x0': _board_stage_r3(low[0]) if low else None,
                    'bottom_ray_z': _board_stage_r3(low[1]) if low else None,
                    'axis_xy_from_sphere_centres': _board_stage_r3(
                        [sum(s['center'][0] for s in sph) / len(sph), sum(s['center'][1] for s in sph) / len(sph)])
                    if sph else None}
    lb = min(out['lens_a']['bottom_y_bbox'], out['lens_b']['bottom_y_bbox'])
    out['slide_top_y'] = slide['top_plane_y']
    out['height_slide_top_to_lens_bottom'] = _board_stage_r3(lb - slide['top_plane_y'])
    lr = [out[k]['bottom_y_ray_cast_x0'] for k in ('lens_a', 'lens_b') if out[k]['bottom_y_ray_cast_x0'] is not None]
    out['height_slide_top_to_lens_bottom_ray_cast'] = _board_stage_r3(min(lr) - slide['top_plane_y']) if lr else None
    ax = out['lens_b']['axis_xy_from_sphere_centres'] or [0.0, 0.0]
    ax = list(ax) + [0.0]
    out['lens_axis_xy'] = _board_stage_r3(ax[:2])
    out['slide_centre_x'] = slide['centre_xz'][0]
    out['lens_axis_minus_slide_centre_x'] = _board_stage_r3(ax[0] - slide['centre_xz'][0])
    out['lens_axis_minus_lead_screw_x'] = _board_stage_r3(ax[0] - (-16.2))
    out['note'] = ('cross-check item: lens geometry belongs to the achromats topic; here only bbox, sphere-face '
                   'centres and vertical ray casts at x=0 are used (lens rims are bspline faces, not cylinders)')
    return out


# ------------------------------------------------------------------------------------------------
def measure_topic_board_stage(sc, checkpoint=None, log=None):
    t0 = time.time()
    cache = {}
    res = {'topic': 'board_stage', 'units': 'mm, global frame of the FreeCAD document (+Y up, +Z image axis)'}

    def step(name, val):
        res[name] = val
        if log:
            log('%-28s %.1f s' % (name, time.time() - t0))
        if checkpoint:
            checkpoint(res)

    fz = sc.doc.obj[sc.doc.by_label('Top slide assembly')]
    srcs = fz['links'].get('Shapes', [])
    step('fusion003_sources', {'name': fz['name'], 'type': fz['type'], 'n_source_links': len(srcs),
                               'sources_visible': sum(1 for n in srcs if n in sc.doc.obj and
                                                      sc.doc.effective_visible(n))})
    bbres = _board_stage_breadboard(sc)
    step('breadboard', bbres)
    rows, shapes = _board_stage_stage_table(sc)
    step('stage_solids', rows)
    stage_res = _board_stage_stage(sc, shapes, rows)
    step('stage', stage_res)
    slide, _s0 = _board_stage_slide(sc)
    step('slide', slide)
    sh = _board_stage_shadow(sc, slide, cache)
    step('shadow', sh)
    step('shadow_point_sampling', _board_stage_shadow_points(sc, sh, slide['top_plane_y'], cache))
    step('slide_m6_screw_room_below', _board_stage_screw_room(sc, slide, cache))
    holes, meta = _board_stage_board_holes(sc, bbres, rows, cache, stage_res)
    step('board_holes_near_stage', {'meta': meta, 'holes': holes})
    step('slide_ends', _board_stage_ends(sc, shapes, cache))
    step('keepout', _board_stage_keepout(sc, rows, cache))
    step('vertical_room', _board_stage_lens_room(sc, slide))
    return res


# ------------------------------------------------------------------------------------------------
def _board_stage_plots(res, outdir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, FancyBboxPatch, Rectangle
    os.makedirs(outdir, exist_ok=True)
    # 1) plan view of breadboard + stage + hole status
    fig, ax = plt.subplots(figsize=(10, 10))
    bb = res['breadboard']
    ax.add_patch(Rectangle((bb['outline_x'][0], bb['outline_z'][0]), bb['size_x_z'][0], bb['size_x_z'][1],
                           fill=False, ec='k'))
    for r in res['stage_solids']:
        b = r['bbox']
        ax.add_patch(Rectangle((b[0], b[2]), b[3] - b[0], b[5] - b[2], fill=True, alpha=0.15, fc='tab:blue',
                               ec='tab:blue', lw=0.4))
    sl = res['slide']['outline_xz']
    for s, c in ((-5, 'tab:green'), (0, 'k'), (25, 'tab:red')):
        ax.add_patch(Rectangle((sl['x'][0], sl['z'][0] + s), sl['x'][1] - sl['x'][0], sl['z'][1] - sl['z'][0],
                               fill=False, ec=c, ls='--', lw=1))
    ko = res['keepout']['box']
    ax.add_patch(Rectangle((ko[0], ko[2]), ko[3] - ko[0], ko[5] - ko[2], fill=False, ec='m', lw=1.2))
    st = {(h['x'], h['z']): h for h in res['board_holes_near_stage']['holes']}
    for x, z in bb['m6_holes']['list_xz']:
        h = st.get((x, z))
        s = None if h is None else h['status']
        other = h is not None and any(v.get('overlap_volume_mm3', 0) > 0 or v.get('bbox_overlap')
                                      for v in (h.get('other_parts_near_access_column') or {}).values())
        c = 'lightgray' if s is None else ('red' if s.startswith('covered') else
                                           ('orange' if s.startswith('blocked') else
                                            ('blue' if s.startswith('stage mounting') else
                                             ('gold' if other else 'green'))))
        ax.add_patch(Circle((x, z), 2.5, color=c))
    for h in bb['counterbored_mounting_holes']:
        ax.add_patch(Circle((h['x'], h['z']), 5.5, fill=False, ec='k'))
    for h in res['stage']['base_mounting_holes_counterbored']:
        ax.add_patch(Circle((h['x'], h['z']), 5.5, fill=False, ec='b', lw=1.5))
    ax.set_xlim(-155, 155)
    ax.set_ylim(-225, 85)
    ax.set_aspect('equal')
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('z (mm)')
    ax.set_title('Plan (x,z): holes red=covered, orange=no bolt access, blue=stage bolt, gold=other part in the 12 mm '
                 'column, green=free; gray=not analysed (>66 mm); dashed slide s=-5/0/+25; magenta keep-out box',
                 fontsize=7)
    ax.grid(alpha=0.3)
    fig.savefig(os.path.join(outdir, 'board_stage_plan.png'), dpi=110)
    plt.close(fig)
    # 2) slide top with holes and shadow result
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.add_patch(FancyBboxPatch((sl['x'][0] + 5, sl['z'][0] + 5), 80, 80, boxstyle='round,pad=5', fill=False, ec='k'))
    shad = {(r['x'], r['z']): r['free'] for r in res['shadow']}
    for h in res['slide']['holes_on_top_face']:
        f = h['family']
        c = {'M6': 'green' if shad.get((h['x'], h['z'])) else 'red', 'M4': 'tab:blue',
             'rail screw counterbore': 'gray', 'other': 'purple'}[f]
        ax.add_patch(Circle((h['x'], h['z']), h['diameter_at_top'] / 2, color=c))
        if f == 'M6':
            ax.add_patch(Circle((h['x'], h['z']), 6.0, fill=False, ec=c, ls=':'))
            ax.text(h['x'] + 3, h['z'] + 3, '(%.1f,%.1f)' % (h['x'], h['z']), fontsize=6)
    for key, c in (('lens_a', 'c'), ('lens_b', 'y')):
        b = res['vertical_room'][key]['bbox']
        ax.add_patch(Rectangle((b[0], b[2]), b[3] - b[0], b[5] - b[2], fill=False, ec=c))
    ax.add_patch(Rectangle((-38.2, -74.8), 44.0, 21.0, fill=True, alpha=0.2, fc='tab:orange'))
    ax.text(-36, -64, 'Part 64 (top y=-55.3)', fontsize=7)
    ax.set_xlim(-80, 30)
    ax.set_ylim(-80, 50)
    ax.set_aspect('equal')
    ax.set_title('Slide top s=0: M6 green=free red=shadowed (dotted 12 mm column); M4 blue; rail screws gray; '
                 'lens bboxes', fontsize=8)
    ax.grid(alpha=0.3)
    fig.savefig(os.path.join(outdir, 'board_stage_slide_top.png'), dpi=110)
    plt.close(fig)
    # 3) side view (z, y)
    fig, ax = plt.subplots(figsize=(12, 5))
    for r in res['stage_solids']:
        b = r['bbox']
        ax.add_patch(Rectangle((b[2], b[1]), b[5] - b[2], b[4] - b[1], fill=True, alpha=0.15, fc='tab:blue',
                               ec='tab:blue', lw=0.4))
    tb = res['slide']['solids'][0]['bbox']
    for s, c in ((-5, 'tab:green'), (0, 'k'), (25, 'tab:red')):
        ax.add_patch(Rectangle((tb[2] + s, tb[1]), tb[5] - tb[2], tb[4] - tb[1], fill=False, ec=c, ls='--'))
    for key in ('lens_a', 'lens_b'):
        b = res['vertical_room'][key]['bbox']
        ax.add_patch(Rectangle((b[2], b[1]), b[5] - b[2], b[4] - b[1], fill=False, ec='c'))
    for p in res['stage']['height_profile_sections']:
        ax.plot(p['z_sampled'], [p['top_y']] * 2, 'b.-', lw=1.5, ms=2)
    ax.axhline(-89.3, color='k', lw=0.8)
    ax.set_xlim(-190, 90)
    ax.set_ylim(-95, 30)
    ax.set_aspect('equal')
    ax.set_xlabel('z (mm)')
    ax.set_ylabel('y (mm)')
    ax.set_title('Side view: stage solids (blue), height profile (blue line), slide at s=-5/0/+25, lens bboxes', fontsize=8)
    ax.grid(alpha=0.3)
    fig.savefig(os.path.join(outdir, 'board_stage_side.png'), dpi=110)
    plt.close(fig)


def _board_stage_main(argv):
    fcstd = r'C:\Users\Ryan\Downloads\DLP Scope - Minmal layout for Flexture design - DLP heat spreader - DB9.FCStd'
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    cache = os.path.join(root, 'cache', 'real')
    outdir = os.path.join(root, 'measure')
    os.makedirs(outdir, exist_ok=True)
    sc = Scene(fcstd, cache)
    part = os.path.join(outdir, 'board_stage.partial.json')

    def ck(res):
        with open(part, 'w', encoding='utf-8') as f:
            json.dump(res, f, indent=1)

    def log(msg):
        sys.stderr.write(msg + '\n')
        sys.stderr.flush()

    res = measure_topic_board_stage(sc, checkpoint=ck, log=log)
    out = os.path.join(outdir, 'board_stage.json')
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(res, f, indent=1)
    if os.path.exists(part):
        os.remove(part)
    if '--plots' in argv:
        _board_stage_plots(res, os.path.join(outdir, 'plots'))
    print('wrote', out)

# ====================================================================================================================
# MODULE measure_achromats.py - measurement topic achromats
# ====================================================================================================================
"""measure_achromats.py - geometry of the plossl pair (lens_a 'EO 35-997 a', lens_b 'EO 35-997 b') and its
neighbourhood, measured from the real CAD (global frame, mm).

measure(sc) -> dict  (JSON-serialisable, deterministic).
CLI:  python -I dev\\measure_achromats.py      writes measure\\achromats.json

Methods (see measure\\achromats.md for the discussion):
  * lens faces: surface_info() on the B-rep faces; B-spline rim faces checked by evaluating the surface on a
    uv grid; rim circles from the circular edges.
  * rim profiles: analytic from sphere centre + radius, confirmed by intersecting lines parallel to the axis
    with the solid (IntCurvesFace_ShapeIntersector), at four azimuths.
  * distances: BRepExtrema (exact) cross-checked by dense point sampling of the other part (its tessellation,
    subdivided to a fixed spacing) against the analytic lens cross-section (a solid of revolution, so the 3D
    distance equals the 2D distance in the meridian half-plane), plus boolean overlap volumes.
  * clear aperture: a geometric ray model (stated in the output) from the mirror's reflective face over the
    DMD array to the lens planes.
All private helpers are prefixed _achromats_.
"""



_ACHROMATS_FCSTD = r'C:\Users\Ryan\Downloads\DLP Scope - Minmal layout for Flexture design - DLP heat spreader - DB9.FCStd'
_ACHROMATS_CACHE = r'C:\Users\Ryan\Downloads\DLP Scope Fixtures\cache\real'
_ACHROMATS_OUT = r'C:\Users\Ryan\Downloads\DLP Scope Fixtures\measure\achromats.json'

_ACHROMATS_SHIFTS = (-5.0, 0.0, 25.0)
_ACHROMATS_SHIFT_RANGE = (-5.0, 25.0)
_ACHROMATS_ANNULUS = (24.5, 34.0)          # holder-ring envelope for the intrusion map (radius)
_ACHROMATS_APPROACH = 2.0                  # "approaches within" distance for the intrusion map
_ACHROMATS_ENV_Z = (-5.0, 35.0)            # axial envelope of the holder ring in z' (from lens B front vertex)
_ACHROMATS_BANDS = ((-5.0, 13.0), (13.0, 35.0))   # front band (opening allowed) / rear band (full 360 deg)
_ACHROMATS_SCREEN_R = 40.0                 # neighbours screened against r <= 40 ...
_ACHROMATS_SCREEN_D = 10.0                 # ... within 10 mm
_ACHROMATS_SECTOR_RMAX = 80.0              # free radial space searched out to this radius
_ACHROMATS_R_PROFILE = [20.0 + 0.25 * i for i in range(19)]   # 20.0 ... 24.5


# ============================================ small math ======================================
def _achromats_log(what, t0):
    sys.stderr.write('[achromats] %s %.1f s\n' % (what, time.time() - t0))
    sys.stderr.flush()


def _achromats_r(v, n=3):
    if isinstance(v, float):
        return round(v, n)
    if isinstance(v, (list, tuple)):
        return [_achromats_r(x, n) for x in v]
    if isinstance(v, dict):
        return {k: _achromats_r(x, n) for k, x in v.items()}
    return v


def _achromats_unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def _achromats_dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _achromats_az(x, y):
    """azimuth in degrees, 0 = +X, 90 = +Y, range [0, 360)"""
    a = math.degrees(math.atan2(y, x))
    return a + 360.0 if a < 0 else a


# ============================================ lens analysis ===================================
def _achromats_circles(shape):
    out = []
    for e in subshapes(shape, TopAbs_EDGE):
        c = BRepAdaptor_Curve(TopoDS.Edge_s(e))
        if c.GetType() == GeomAbs_Circle:
            ci = c.Circle()
            p, d = ci.Location(), ci.Axis().Direction()
            out.append({'radius': ci.Radius(), 'center': (p.X(), p.Y(), p.Z()), 'dir': (d.X(), d.Y(), d.Z())})
    return out


def _achromats_sample_face_grid(face, nu=36, nv=9):
    s = BRepAdaptor_Surface(face, True)
    u0, u1, v0, v1 = s.FirstUParameter(), s.LastUParameter(), s.FirstVParameter(), s.LastVParameter()
    pts = []
    for i in range(nu + 1):
        for j in range(nv + 1):
            p = s.Value(u0 + (u1 - u0) * i / nu, v0 + (v1 - v0) * j / nv)
            pts.append((p.X(), p.Y(), p.Z()))
    return pts


def _achromats_lens(shape, key):
    sol = solids(shape)
    assert len(sol) == 1, '%s: expected one solid, got %d' % (key, len(sol))
    fl = faces(shape)
    assert len(fl) == 4, '%s: expected 4 faces (2 spheres + 2 rim faces), got %d' % (key, len(fl))
    spheres, rims = [], []
    for f in fl:
        d = surface_info(f)
        b = bbox(f)
        if d['type'] == 'sphere':
            cz, R = d['center'][2], d['radius']
            zmid = 0.5 * (b[2] + b[5])
            vz = cz - R if zmid < cz else cz + R        # the pole on the face's side
            spheres.append({'center': d['center'], 'radius': R, 'vertex_z': vz, 'face_z': (b[2], b[5]),
                            'area': d['area'], 'sigma': 1.0 if vz < cz else -1.0})
        else:
            pts = _achromats_sample_face_grid(f)
            rr = [math.hypot(p[0], p[1]) for p in pts]
            rims.append({'type': d['type'], 'area': d['area'], 'z': (min(p[2] for p in pts), max(p[2] for p in pts)),
                         'r_min': min(rr), 'r_max': max(rr), 'n_samples': len(pts)})
    assert len(spheres) == 2 and len(rims) == 2, '%s: unexpected face types' % key
    spheres.sort(key=lambda s: s['vertex_z'])
    front, back = spheres
    assert front['sigma'] > 0 and back['sigma'] < 0, '%s: faces are not both convex' % key
    rims.sort(key=lambda r: r['z'][0])
    circ = _achromats_circles(shape)
    rimc = [c for c in circ if abs(c['radius'] - 24.5) < 0.5]
    rim_r = sum(c['radius'] for c in rimc) / len(rimc)
    rim_z = sorted({round(c['center'][2], 7) for c in rimc})
    # axis: sphere centres + rim circle centres and directions
    xy_dev = max([math.hypot(s['center'][0], s['center'][1]) for s in spheres] +
                 [math.hypot(c['center'][0], c['center'][1]) for c in rimc])
    dir_dev = max(math.degrees(math.acos(min(1.0, abs(c['dir'][2])))) for c in rimc)
    zc_front = _achromats_zsurf(front, rim_r)
    zc_back = _achromats_zsurf(back, rim_r)
    return {
        'key': key, 'volume_mm3': volume(shape), 'bbox': bbox(shape),
        'front': front, 'back': back, 'rim_faces': rims, 'rim_radius': rim_r, 'rim_circle_z': rim_z,
        'corner_front_z': zc_front, 'corner_back_z': zc_back,
        'axis_xy_dev': xy_dev, 'axis_dir_dev_deg': dir_dev,
    }


def _achromats_zsurf(surf, r):
    R = surf['radius']
    return surf['vertex_z'] + surf['sigma'] * (R - math.sqrt(R * R - r * r))


def _achromats_line_z(shape, x, y):
    """z of all intersections of the line (x, y, t) with the solid's faces, sorted."""
    it = BRepIntCurveSurface_Inter()
    it.Init(shape, gp_Lin(gp_Pnt(x, y, 0.0), gp_Dir(0.0, 0.0, 1.0)), 1e-7)
    z = []
    while it.More():
        z.append(it.Pnt().Z())
        it.Next()
    return sorted(z)


# 2D cross-section of a lens (solid of revolution about global Z) for exact point distances
def _achromats_prof(L, dz=0.0):
    f, b = L['front'], L['back']
    return {'rr': L['rim_radius'],
            'f': (f['center'][2] + dz, f['radius'], f['vertex_z'] + dz),
            'b': (b['center'][2] + dz, b['radius'], b['vertex_z'] + dz),
            'zcf': L['corner_front_z'] + dz, 'zcb': L['corner_back_z'] + dz}


def _achromats_arc_dist(r0, z0, arc, rr):
    cz, R, vz = arc
    dr, dzz = r0, z0 - cz
    d = math.hypot(dr, dzz)
    best = math.hypot(r0, z0 - vz)                      # vertex
    if d > 1e-12:
        pr, pz = R * dr / d, cz + R * dzz / d
        if pr <= rr and (pz - cz) * (vz - cz) > 0:
            best = min(best, abs(d - R))
    return best


def _achromats_dist2d(P, r0, z0):
    """exact distance from a point (r0, z0) in the meridian half-plane to the lens cross-section (0 inside)."""
    rr = P['rr']
    fz = P['f'][2] + (P['f'][1] - math.sqrt(P['f'][1] ** 2 - min(r0, rr) ** 2))
    bz = P['b'][2] - (P['b'][1] - math.sqrt(P['b'][1] ** 2 - min(r0, rr) ** 2))
    if r0 <= rr and fz <= z0 <= bz:
        return 0.0
    d = math.hypot(r0 - rr, max(0.0, P['zcf'] - z0, z0 - P['zcb']))
    d = min(d, _achromats_arc_dist(r0, z0, P['f'], rr), _achromats_arc_dist(r0, z0, P['b'], rr))
    return d


# ============================================ point sampling ===================================
def _achromats_sample(shape, h, keep_box=None, defl=0.01, mesh=True):
    """Points on the faces of shape (tessellation subdivided so that sub-triangle edges <= h).
    keep_box = (rmax, zlo, zhi): skip faces whose bbox lies outside the cylinder r <= rmax, zlo <= z <= zhi,
    and drop points outside it.  Returns list of (x, y, z).
    mesh=True: every solid that reaches the box is cleaned (BRepTools.Clean) and meshed WHOLE.  Do not mesh
    single faces: re-meshing faces one by one corrupts the heap in this OCP build (reproduced: access
    violations / garbage Python objects on the second pass, see measure\\achromats.md)."""
    def _out(b):
        if keep_box is None:
            return False
        rmax, zlo, zhi = keep_box
        dx = max(0.0, b[0], -b[3])
        dy = max(0.0, b[1], -b[4])
        return math.hypot(dx, dy) > rmax or b[5] < zlo or b[2] > zhi
    if mesh:
        for u in (solids(shape) or [shape]):
            if _out(bbox(u, optimal=False)):
                continue
            BRepTools.Clean_s(u)
            BRepMesh_IncrementalMesh(u, defl, False, 0.2, False)
    pts = []
    for f in faces(shape):
        if _out(bbox(f, optimal=False)):
            continue
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None:
            continue
        tr = loc.Transformation()
        nodes = []
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(tr)
            nodes.append((p.X(), p.Y(), p.Z()))
        for i in range(1, tri.NbTriangles() + 1):
            a, b2, c = tri.Triangle(i).Get()
            V = [nodes[a - 1], nodes[b2 - 1], nodes[c - 1]]
            # put the longest edge opposite vertex A, so AB and AC are the two shorter edges
            ed = [math.dist(V[1], V[2]), math.dist(V[2], V[0]), math.dist(V[0], V[1])]
            ia = ed.index(max(ed))
            A, B, C = V[ia], V[(ia + 1) % 3], V[(ia + 2) % 3]
            nu = max(1, int(math.ceil(math.dist(A, B) / h)))
            nv = max(1, int(math.ceil(math.dist(A, C) / h)))
            nw = max(1, int(math.ceil(ed[ia] / h)))
            cand = []
            for ii in range(nu + 1):
                u = ii / nu
                for jj in range(nv + 1):
                    v = jj / nv
                    if u + v > 1.0 + 1e-12:
                        break
                    cand.append((u, v))
            for kk in range(nw + 1):                 # points on the longest edge BC
                cand.append((1.0 - kk / nw, kk / nw))
            for u, v in cand:
                p = (A[0] + u * (B[0] - A[0]) + v * (C[0] - A[0]),
                     A[1] + u * (B[1] - A[1]) + v * (C[1] - A[1]),
                     A[2] + u * (B[2] - A[2]) + v * (C[2] - A[2]))
                if keep_box is not None:
                    if math.hypot(p[0], p[1]) > keep_box[0] or not (keep_box[1] <= p[2] <= keep_box[2]):
                        continue
                pts.append(p)
    return pts      # points on shared triangle edges appear more than once; harmless for minima


def _achromats_bbox_lowdist(b, rmax, zlo, zhi):
    """lower bound of the distance between a bbox and the cylinder r <= rmax, zlo <= z <= zhi."""
    dx = max(0.0, b[0], -b[3])
    dy = max(0.0, b[1], -b[4])
    dr = max(0.0, math.hypot(dx, dy) - rmax)
    dz = max(0.0, zlo - b[5], b[2] - zhi)
    return math.hypot(dr, dz)


def _achromats_cyl_dist(r0, z0, rmax, zlo, zhi):
    return math.hypot(max(0.0, r0 - rmax), max(0.0, zlo - z0, z0 - zhi))


# ============================================ overlap volume (loader workaround) ===============
def _achromats_overlap(a, b):
    """Sum of pairwise boolean-common volumes of the solids of a and b (bbox-pruned), single-threaded.
    Own copy because fcstd_scene.common_volume calls op.HasErrors(), which this OCP build (7.9.3) does not
    expose on BRepAlgoAPI_Common (AttributeError)."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.TopTools import TopTools_ListOfShape
    from OCP.TopAbs import TopAbs_SOLID
    sa, sb = solids(a), solids(b)
    bb = [bbox(s, optimal=False) for s in sb]
    total = 0.0
    for x in sa:
        bx = bbox(x, optimal=False)
        for j, y in enumerate(sb):
            if any(bx[k + 3] < bb[j][k] or bb[j][k + 3] < bx[k] for k in range(3)):
                continue
            op = BRepAlgoAPI_Common()
            la, lb = TopTools_ListOfShape(), TopTools_ListOfShape()
            la.Append(x)
            lb.Append(y)
            op.SetArguments(la)
            op.SetTools(lb)
            op.SetRunParallel(False)
            op.Build()
            if not op.IsDone():
                raise RuntimeError('boolean common failed')
            sh = op.Shape()
            if subshapes(sh, TopAbs_SOLID):
                total += volume(sh)
    return total


# ============================================ exact distance with pruning =====================
def _achromats_exact_dist(obst, target, tb, upper=None):
    """BRepExtrema between the solids of obst (pruned by bbox) and target (bbox tb).  upper = a known upper
    bound of the distance (a sampled distance): solids whose bbox is farther cannot hold the minimum, and the
    remaining ones are measured in one call on their compound."""
    cand = []
    for i, s in enumerate(solids(obst)):
        b = bbox(s, optimal=False)
        lo = math.sqrt(sum(max(0.0, b[k] - tb[k + 3], tb[k] - b[k + 3]) ** 2 for k in range(3)))
        cand.append((lo, i, s))
    cand.sort(key=lambda t: t[0])
    if upper is not None:
        keep = [c for c in cand if c[0] <= upper + 0.05]   # 0.05 covers the tessellation chord error
        d = min_distance(compound([c[2] for c in keep]) if len(keep) > 1 else keep[0][2], target)
        return (d[0], d[1], d[2], [c[1] for c in keep])
    best = None
    for lo, i, s in cand:
        if best is not None and lo > best[0]:
            break
        d = min_distance(s, target)
        if d is not None and (best is None or d[0] < best[0]):
            best = (d[0], d[1], d[2], i)
    return best


# ============================================ the measurement =================================
def measure_topic_achromats(sc):
    t0 = time.time()
    res = {'topic': 'achromats', 'units': 'mm, degrees', 'frame': 'global FreeCAD frame (+Y up, +Z image axis)'}
    la_s, lb_s = sc['lens_a'], sc['lens_b']
    LA, LB = _achromats_lens(la_s, 'lens_a'), _achromats_lens(lb_s, 'lens_b')
    names = {k: [(n, sc.doc.obj[n]['label'], sc.doc.obj[n]['type']) for n in sc.names(k)] for k in ('lens_a', 'lens_b')}

    # ---------------- 1. lenses
    lens_out = {}
    for L, key in ((LB, 'lens_b'), (LA, 'lens_a')):
        f, b = L['front'], L['back']
        lens_out[key] = {
            'freecad_object': names[key],
            'solids': 1, 'volume_mm3': L['volume_mm3'], 'bbox': L['bbox'],
            'axis': {'point': (0.0, 0.0, f['vertex_z']), 'dir': (0.0, 0.0, 1.0),
                     'max_xy_offset_of_sphere_and_rim_centres': L['axis_xy_dev'],
                     'max_tilt_of_rim_circles_deg': L['axis_dir_dev_deg'],
                     'method': 'sphere centres (surface_info) and rim circle edges (BRepAdaptor_Curve)'},
            'outer_diameter': 2.0 * L['rim_radius'],
            'outer_radius_from_rim_face_sampling_min_max': [min(q['r_min'] for q in L['rim_faces']),
                                                             max(q['r_max'] for q in L['rim_faces'])],
            'faces': [
                {'role': 'front (toward DMD, -Z)', 'type': 'sphere', 'radius_of_curvature': f['radius'],
                 'center_z': f['center'][2], 'vertex_z': f['vertex_z'], 'convex_toward': '-Z',
                 'rim_corner_z': L['corner_front_z']},
                {'role': 'rim (element 1)', 'type': L['rim_faces'][0]['type'] + ' (evaluates as cylinder)',
                 'z': L['rim_faces'][0]['z'], 'r_min': L['rim_faces'][0]['r_min'], 'r_max': L['rim_faces'][0]['r_max']},
                {'role': 'rim (element 2)', 'type': L['rim_faces'][1]['type'] + ' (evaluates as cylinder)',
                 'z': L['rim_faces'][1]['z'], 'r_min': L['rim_faces'][1]['r_min'], 'r_max': L['rim_faces'][1]['r_max']},
                {'role': 'back (away from DMD, +Z)', 'type': 'sphere', 'radius_of_curvature': b['radius'],
                 'center_z': b['center'][2], 'vertex_z': b['vertex_z'], 'convex_toward': '+Z',
                 'rim_corner_z': L['corner_back_z']},
            ],
            'rim_circle_z': L['rim_circle_z'],
            'element_seam_z': L['rim_circle_z'][1] if len(L['rim_circle_z']) == 3 else None,
            'center_thickness': b['vertex_z'] - f['vertex_z'],
            'edge_thickness': L['corner_back_z'] - L['corner_front_z'],
            'edge_cylinder_z': (L['corner_front_z'], L['corner_back_z']),
            'chamfers_or_flats': 'none: the only faces are the 2 spheres and the 2 rim faces',
            'cemented_interface': 'not in the CAD (MultiFuse removed it); only its rim seam remains',
            'local_frame': {'origin': (0.0, 0.0, f['vertex_z']), 'e1': (1.0, 0.0, 0.0), 'e2': (0.0, 1.0, 0.0),
                            'e3': (0.0, 0.0, 1.0), 'note': 'origin = front vertex at s = 0; add (0, 0, s)'},
        }
    assert LB['back']['vertex_z'] < LA['front']['vertex_z'], 'lens_b is expected in front of lens_a'
    zB0 = LB['front']['vertex_z']
    res['lenses'] = lens_out
    res['lens_frame'] = {'origin': (0.0, 0.0, zB0), 'e1': (1.0, 0.0, 0.0), 'e2': (0.0, 1.0, 0.0), 'e3': (0.0, 0.0, 1.0),
                         'definition': "z' = z - (zB_front_vertex + s); azimuth 0 = +X, 90 = +Y, counter-clockwise "
                                       "as seen from +Z looking toward the DMD (-Z); +X right, +Y up"}

    # ---------------- 2. rim profiles
    surfs = [('B_front', LB, 'front', LB['corner_front_z']), ('B_back', LB, 'back', LB['corner_back_z']),
             ('A_front', LA, 'front', LA['corner_front_z']), ('A_back', LA, 'back', LA['corner_back_z'])]
    prof = {}
    for name, L, side, zc in surfs:
        S = L[side]
        shape = lb_s if L is LB else la_s
        rows, maxdev = [], 0.0
        for r in _ACHROMATS_R_PROFILE:
            z = _achromats_zsurf(S, r)
            rq = min(r, L['rim_radius'] - 1e-5)
            zl = []
            for az in (0.0, 90.0, 180.0, 270.0):
                hits = _achromats_line_z(shape, rq * math.cos(math.radians(az)), rq * math.sin(math.radians(az)))
                assert len(hits) >= 2, 'line did not hit both faces'
                zl.append(hits[0] if side == 'front' else hits[-1])
            zan = _achromats_zsurf(S, rq)
            dev = max(abs(v - zan) for v in zl)
            maxdev = max(maxdev, dev)
            rows.append({'r': r, 'z': z, 'sag': abs(z - S['vertex_z']),
                         'slope_deg': math.degrees(math.asin(r / S['radius'])),
                         'z_line_check': sum(zl) / len(zl), 'line_check_dev': dev})
        prof[name] = {'radius_of_curvature': S['radius'], 'sphere_center_z': S['center'][2],
                      'vertex_z': S['vertex_z'], 'convex_toward': '-Z' if side == 'front' else '+Z',
                      'corner_z_analytic': _achromats_zsurf(S, L['rim_radius']),
                      'corner_z_from_edge_circle': min(L['rim_circle_z'], key=lambda q: abs(q - zc)),
                      'corner_r': L['rim_radius'],
                      'rows': rows, 'line_check_max_dev': maxdev,
                      'slope_note': 'slope_deg = angle of the surface tangent from the radial plane = asin(r/R); '
                                    'z rises toward the rim for front faces and falls for back faces'}
    res['rim_profiles'] = prof

    # ---------------- 3. stack and gaps; cone fits
    gaps = {'order_from_front': ['lens_b', 'lens_a'],
            'vertex_gap': LA['front']['vertex_z'] - LB['back']['vertex_z'],
            'rim_gap': []}
    for r in (22.0, 23.0, 24.0, 24.5):
        za = _achromats_zsurf(LA['front'], r)
        zb = _achromats_zsurf(LB['back'], r)
        rq = min(r, 24.5 - 1e-5)
        hb = _achromats_line_z(lb_s, rq, 0.0)
        ha = _achromats_line_z(la_s, rq, 0.0)
        gaps['rim_gap'].append({'r': r, 'B_back_z': zb, 'A_front_z': za, 'gap_analytic': za - zb,
                                'gap_line_intersection': ha[0] - hb[-1], 'r_used_for_line': rq})
    gaps['spacer_spec_range'] = [5.8, 6.8]
    for r in (22.4, 22.5, 23.5):   # where the rim gap equals the spacer range of SPEC (5.8 ... 6.8)
        gaps['rim_gap'].append({'r': r, 'B_back_z': _achromats_zsurf(LB['back'], r),
                                'A_front_z': _achromats_zsurf(LA['front'], r),
                                'gap_analytic': _achromats_zsurf(LA['front'], r) - _achromats_zsurf(LB['back'], r)})
    gaps['seat_cones'] = _achromats_cones(surfs, 23.0, 24.0)
    gaps['seat_cones_band_23.5_24.5'] = _achromats_cones(surfs, 23.5, 24.5)
    res['stack'] = gaps
    _achromats_log('t_lenses_s', t0)
    return _achromats_measure_rest(sc, res, t0, LA, LB, la_s, lb_s, zB0)


def _achromats_cones(surfs, r_lo, r_hi):
    cones = {}
    for name, L, side, zc in surfs:
        S = L[side]
        n = 201
        rs = [r_lo + (r_hi - r_lo) * i / (n - 1) for i in range(n)]
        zs = [_achromats_zsurf(S, r) for r in rs]
        mr, mz = sum(rs) / n, sum(zs) / n
        bsl = sum((r - mr) * (z - mz) for r, z in zip(rs, zs)) / sum((r - mr) ** 2 for r in rs)
        a = mz - bsl * mr
        dev = [z - (a + bsl * r) for r, z in zip(rs, zs)]
        cosang = 1.0 / math.sqrt(1.0 + bsl * bsl)
        cones[name] = {'band_r': [r_lo, r_hi], 'fit': 'least squares z = apex_z + k*r on 201 points',
                       'k_dz_dr': bsl, 'apex': (0.0, 0.0, a),
                       'half_angle_deg_from_axis': math.degrees(math.atan2(1.0, abs(bsl))),
                       'surface_angle_deg_from_radial_plane': math.degrees(math.atan(abs(bsl))),
                       'apex_side': ('air side (outside the glass, beyond the vertex plane)'
                                     if (a - S['vertex_z']) * S['sigma'] < 0 else 'glass side'),
                       'apex_minus_vertex_z': a - S['vertex_z'],
                       'max_axial_dev': max(abs(d) for d in dev), 'max_normal_dev': max(abs(d) for d in dev) * cosang,
                       'cone_z_at_band_ends': [a + bsl * r_lo, a + bsl * r_hi],
                       'surface_z_at_band_ends': [_achromats_zsurf(S, r_lo), _achromats_zsurf(S, r_hi)]}
    return cones


def _achromats_measure_rest(sc, res, t0, LA, LB, la_s, lb_s, zB0):

    # ---------------- sampling of the neighbourhood (all fixed parts + top_slide)
    zlo = zB0 + _ACHROMATS_ENV_Z[0] + _ACHROMATS_SHIFT_RANGE[0] - 15.0
    zhi = zB0 + _ACHROMATS_ENV_Z[1] + _ACHROMATS_SHIFT_RANGE[1] + 15.0
    keep = (_ACHROMATS_SECTOR_RMAX, zlo, zhi)
    others = ['mirror', 'condenser', 'llg', 'trap', 'top_slide', 'stage_fixed', 'evm', 'breadboard', 'spreader', 'db9']
    samples, culled = {}, {}
    for k in others:
        shp = sc[k]
        b = bbox(shp, optimal=False)
        lowd = _achromats_bbox_lowdist(b, keep[0], keep[1], keep[2])
        if lowd > 0.0:
            culled[k] = {'bbox_lower_bound_to_search_cylinder': lowd}
            samples[k] = []
            continue
        samples[k] = _achromats_sample(shp, 0.2 if k == 'mirror' else 0.5, keep)
    res['sampling'] = {'search_cylinder': {'r_max': keep[0], 'z': [zlo, zhi]},
                       'spacing': {'mirror': 0.2, 'others': 0.5},
                       'tessellation_linear_deflection': 0.01,
                       'n_points': {k: len(v) for k, v in samples.items()},
                       'parts_outside_search_cylinder': culled,
                       'error_bound_note': 'a sampled minimum distance overestimates the true one by at most the '
                                           'spacing plus the tessellation deflection'}
    _achromats_log('t_sampling_s', t0)

    # ---------------- 5. mirror proximity (and other parts that come near)
    def _prox(key, shp, pts, exact_a=False):
        out = {}
        for s in _ACHROMATS_SHIFTS:
            PB, PA = _achromats_prof(LB, s), _achromats_prof(LA, s)
            best_b, best_a = (1e9, None), (1e9, None)
            bzb = (PB['f'][2], PB['b'][2])
            bza = (PA['f'][2], PA['b'][2])
            for p in pts:
                r0 = math.hypot(p[0], p[1])
                dr = max(0.0, r0 - 24.5)
                if math.hypot(dr, max(0.0, bzb[0] - p[2], p[2] - bzb[1])) < best_b[0]:
                    db = _achromats_dist2d(PB, r0, p[2])
                    if db < best_b[0]:
                        best_b = (db, p)
                if math.hypot(dr, max(0.0, bza[0] - p[2], p[2] - bza[1])) < best_a[0]:
                    da = _achromats_dist2d(PA, r0, p[2])
                    if da < best_a[0]:
                        best_a = (da, p)
            ex_b = min_distance(shp, moved(lb_s, dz=s))
            # BRepExtrema to lens_a only where it is cheap (condenser <-> lens_a takes ~60 s per call)
            ex_a = min_distance(shp, moved(la_s, dz=s)) if exact_a else (None, None, None)
            ov_b = _achromats_overlap(shp, moved(lb_s, dz=s)) if ex_b[0] < 1e-3 else None
            out['s=%+g' % s] = {
                'lens_b': {'brepextrema': ex_b[0], 'point_on_part': ex_b[1], 'point_on_lens': ex_b[2],
                           'point_on_lens_azimuth_deg': _achromats_az(ex_b[2][0], ex_b[2][1]),
                           'point_on_lens_zprime': ex_b[2][2] - (zB0 + s),
                           'sampled': best_b[0], 'sampled_point_on_part': best_b[1],
                           'overlap_volume_if_touching': ov_b},
                'lens_a': {'brepextrema': ex_a[0], 'point_on_part': ex_a[1], 'point_on_lens': ex_a[2],
                           'sampled': best_a[0], 'sampled_point_on_part': best_a[1]}}
        return out

    def _intrusion(pts, s, moving=False):
        r1, r2 = _ACHROMATS_ANNULUS
        A = _ACHROMATS_APPROACH
        zo = zB0 + (0.0 if moving else s)
        cells = {}          # (az bin 2 deg) -> [zmin', zmax', rmin_material, min 3D dist to annulus]
        zbins = {}          # (z' bin 1 mm) -> [azmin, azmax]
        mat_env = None
        app_env = None
        rz = {}             # (z' bin 1 mm) -> [r_min of the part (any radius <= 40), azimuth there]
        for p in pts:
            r0 = math.hypot(p[0], p[1])
            if r0 <= _ACHROMATS_SCREEN_R:
                zb0 = int(math.floor(p[2] - zo))
                q = rz.get(zb0)
                if q is None or r0 < q[0]:
                    rz[zb0] = [r0, _achromats_az(p[0], p[1])]
            dr = max(0.0, r1 - r0, r0 - r2)
            if dr >= A:
                continue
            zp = p[2] - zo
            az = _achromats_az(p[0], p[1])
            ext = math.sqrt(A * A - dr * dr)
            rref = min(max(r0, r1), r2)
            daz = math.degrees(math.asin(min(1.0, ext / rref)))
            e = (az - daz, az + daz, zp - ext, zp + ext)
            app_env = e if app_env is None else (min(app_env[0], e[0]), max(app_env[1], e[1]),
                                                 min(app_env[2], e[2]), max(app_env[3], e[3]))
            if dr == 0.0:
                mat_env = (az, az, zp, zp) if mat_env is None else (min(mat_env[0], az), max(mat_env[1], az),
                                                                    min(mat_env[2], zp), max(mat_env[3], zp))
            kb = int(math.floor(az / 2.0))
            c = cells.get(kb)
            if c is None:
                cells[kb] = [zp - ext, zp + ext, r0, dr]
            else:
                c[0], c[1], c[2], c[3] = min(c[0], zp - ext), max(c[1], zp + ext), min(c[2], r0), min(c[3], dr)
            for zb in range(int(math.floor(zp - ext)), int(math.floor(zp + ext)) + 1):
                q = zbins.get(zb)
                if q is None:
                    zbins[zb] = [az - daz, az + daz]
                else:
                    q[0], q[1] = min(q[0], az - daz), max(q[1], az + daz)
        if app_env is None:
            return None
        return {'approach_envelope': {'azimuth_deg': [app_env[0], app_env[1]], 'z_prime': [app_env[2], app_env[3]]},
                'material_in_annulus': (None if mat_env is None else
                                        {'azimuth_deg': [mat_env[0], mat_env[1]], 'z_prime': [mat_env[2], mat_env[3]]}),
                'by_azimuth_2deg': [[2.0 * k, 2.0 * k + 2.0, c[0], c[1], c[2], c[3]] for k, c in sorted(cells.items())],
                'by_azimuth_columns': ['az_from', 'az_to', 'zprime_min_approach', 'zprime_max_approach',
                                       'r_min_of_points_within_2mm_of_annulus (>= 22.5 by construction)',
                                       'min_radial_gap_to_annulus'],
                'by_zprime_1mm': [[k, k + 1, q[0], q[1]] for k, q in sorted(zbins.items())],
                'by_zprime_columns': ['zprime_from', 'zprime_to', 'az_min', 'az_max'],
                'r_min_by_zprime_1mm': [[k, k + 1, q[0], q[1]] for k, q in sorted(rz.items())],
                'r_min_by_zprime_columns': ['zprime_from', 'zprime_to', 'r_min_of_part (any radius <= 40)',
                                            'azimuth_at_r_min']}

    mir = sc['mirror']
    res['mirror'] = {'proximity': _prox('mirror', mir, samples['mirror'], exact_a=True),
                     'intrusion': {'s=%+g' % s: _intrusion(samples['mirror'], s) for s in _ACHROMATS_SHIFTS},
                     'intrusion_definition': 'annulus r = %.1f ... %.1f around the lens axis, unbounded in z; a cell is '
                                             'counted when a mirror surface point is within %.1f mm of it (outer '
                                             'approximation: azimuth half-width asin(sqrt(4-dr^2)/r))'
                                             % (_ACHROMATS_ANNULUS[0], _ACHROMATS_ANNULUS[1], _ACHROMATS_APPROACH)}
    for s in _ACHROMATS_SHIFTS:
        ov = _achromats_overlap(mir, moved(lb_s, dz=s))
        res['mirror']['proximity']['s=%+g' % s]['lens_b']['overlap_volume'] = ov
    _achromats_log('t_mirror_s', t0)

    # mirror maximum z' at s=-5 per datum (item 6)
    iv = res['mirror']['intrusion']['s=-5']
    zmat = iv['material_in_annulus']['z_prime'][1] if iv['material_in_annulus'] else None
    zapp = iv['approach_envelope']['z_prime'][1]
    datums = {
        'lens_B_front_vertex_plane': 0.0,
        'front_face_of_lip_2mm_ahead': -2.0,
        'front_face_of_lip_3mm_ahead': -3.0,
        'lens_B_front_edge_corner': LB['corner_front_z'] - zB0,
    }
    res['opening_datum'] = {
        'mirror_material_in_annulus_max_zprime_s-5_Bvertex_datum': zmat,
        'mirror_2mm_approach_max_zprime_s-5_Bvertex_datum': zapp,
        'per_datum': {k: {'datum_zprime_from_B_vertex': v, 'mirror_material_max': zmat - v,
                          'approach_2mm_max': zapp - v, 'clearance_to_13_material': 13.0 - (zmat - v),
                          'consistent_with_2mm_clearance': (zapp - v) <= 13.0}
                      for k, v in datums.items()},
        'opening_azimuth_span_2mm_s-5': iv['approach_envelope']['azimuth_deg'],
    }

    # ---------------- screening of the other parts against r <= 40, z' in the ring envelope
    screen = {}
    for k in others:
        pts = samples[k]
        moving = k == 'top_slide'
        row = {}
        for s in _ACHROMATS_SHIFTS:
            zo = zB0 + (0.0 if moving else s)
            lo, hi = zo + _ACHROMATS_ENV_Z[0], zo + _ACHROMATS_ENV_Z[1]
            d = min([_achromats_cyl_dist(math.hypot(p[0], p[1]), p[2], _ACHROMATS_SCREEN_R, lo, hi) for p in pts],
                    default=None)
            row['s=%+g' % s] = d
        lo = zB0 + _ACHROMATS_ENV_Z[0] + (0.0 if moving else _ACHROMATS_SHIFT_RANGE[0])
        hi = zB0 + _ACHROMATS_ENV_Z[1] + (0.0 if moving else _ACHROMATS_SHIFT_RANGE[1])
        row['any_shift'] = min([_achromats_cyl_dist(math.hypot(p[0], p[1]), p[2], _ACHROMATS_SCREEN_R, lo, hi)
                                for p in pts], default=None)
        if k in culled:
            row['note'] = 'bbox lies outside the search cylinder; distance >= %.3f' % culled[k]['bbox_lower_bound_to_search_cylinder']
        screen[k] = row
    res['screen_r40'] = {'definition': "sampled distance to the cylinder r <= %.0f, z' in %s (moving with the slide); "
                                       "'any_shift' = to the region swept over s = -5 ... +25"
                                       % (_ACHROMATS_SCREEN_R, list(_ACHROMATS_ENV_Z)), 'parts': screen}
    near = {}
    for k in ('condenser', 'llg', 'evm', 'trap'):
        a = screen[k]['any_shift']
        if a is not None and a < _ACHROMATS_SCREEN_D:
            near[k] = {'proximity': _prox(k, sc[k], samples[k]),
                       'intrusion': {'s=%+g' % s: _intrusion(samples[k], s) for s in _ACHROMATS_SHIFTS}}
        else:
            near[k] = {'not_within_10mm': True, 'screen_any_shift': a}
    res['near_parts'] = near
    _achromats_log('t_near_s', t0)

    # ---------------- 7. other neighbours: exact distance to the pair at each shift
    nb = {}
    for k in ('trap', 'evm', 'top_slide', 'stage_fixed'):
        row = {}
        for s in (_ACHROMATS_SHIFTS if k != 'top_slide' else (0.0,)):
            sm = {}
            for lk, L in (('lens_b', LB), ('lens_a', LA)):
                P = _achromats_prof(L, s)
                zlo_p, zhi_p = P['f'][2], P['b'][2]
                best = None
                for p in samples[k]:
                    r0 = math.hypot(p[0], p[1])
                    if best is not None and math.hypot(max(0.0, r0 - 24.5),
                                                       max(0.0, zlo_p - p[2], p[2] - zhi_p)) >= best:
                        continue
                    d = _achromats_dist2d(P, r0, p[2])
                    if best is None or d < best:
                        best = d
                sm[lk] = best
            # exact distance to the nearer lens by sampling (both when the part was not sampled)
            if sm['lens_b'] is None or sm['lens_a'] is None:
                todo = ['lens_b', 'lens_a']
            else:
                todo = ['lens_b' if sm['lens_b'] <= sm['lens_a'] else 'lens_a']
            ex = {}
            for lk in todo:
                tgt = moved(lb_s if lk == 'lens_b' else la_s, dz=s)
                e = _achromats_exact_dist(sc[k], tgt, bbox(tgt, optimal=False), upper=sm[lk])
                ex[lk] = {'brepextrema': e[0], 'point_on_part': e[1], 'point_on_lens': e[2],
                          'solid_indices_measured': e[3]}
            row['s=%+g' % s if k != 'top_slide' else 'any_s (moves with the pair)'] = {
                'sampled_to_lens': sm, 'exact': ex,
                'min_to_pair': min(v['brepextrema'] for v in ex.values())}
        nb[k] = row
    # height of the lens bottom above the slide top
    ts = sc['top_slide']
    tops = []
    for f in faces(ts):
        d = surface_info(f)
        if d['type'] == 'plane' and d['normal'][1] > 0.999999:
            fb = bbox(f)
            tops.append((d['point'][1], fb, d['area']))
    tops.sort(key=lambda t: -t[0])
    ytop = tops[0][0]
    under = [t for t in tops if t[1][0] <= 0.0 <= t[1][3] and t[1][2] <= zB0 + 15 <= t[1][5]]
    nb['top_slide_height'] = {'slide_top_face_y': ytop, 'slide_top_face_bbox': tops[0][1], 'area': tops[0][2],
                              'highest_up_facing_plane_under_lens_centre_y': under[0][0] if under else None,
                              'lens_bottom_y': -LB['rim_radius'],
                              'height_lens_bottom_above_slide_top': -LB['rim_radius'] - ytop,
                              'axis_height_above_slide_top': -ytop,
                              'method': 'top_slide planar faces with outward normal +Y (surface_info); lens rim '
                                        'radius from the rim circle edges'}
    res['neighbours'] = nb
    _achromats_log('t_neighbours_s', t0)

    # ---------------- 7b. free radial space per 30 deg sector
    sect = {}
    pre = {k: sorted((math.hypot(p[0], p[1]), int(_achromats_az(p[0], p[1]) // 30.0) % 12, p[2] - zB0)
                     for p in samples[k]) for k in others}
    for bi, (blo, bhi) in enumerate(_ACHROMATS_BANDS):
        band = {}
        for label, shifts in (('s=-5', (-5.0,)), ('s=+0', (0.0,)), ('s=+25', (25.0,)), ('any_shift', None)):
            mins = [[1e9, None] for _ in range(12)]
            for k in others:
                moving = k == 'top_slide'
                for r0, sec, zr in pre[k]:
                    if r0 >= mins[sec][0]:
                        continue
                    if moving:
                        ok = blo <= zr <= bhi
                    elif shifts is None:
                        ok = (zr - _ACHROMATS_SHIFT_RANGE[1] <= bhi) and (zr - _ACHROMATS_SHIFT_RANGE[0] >= blo)
                    else:
                        ok = blo <= zr - shifts[0] <= bhi
                    if ok:
                        mins[sec][0], mins[sec][1] = r0, k
            band[label] = [{'az_from': 30.0 * i, 'az_to': 30.0 * i + 30.0,
                            'r_min_obstacle': (mins[i][0] if mins[i][1] else None), 'part': mins[i][1],
                            'max_wall_from_r24.5': (mins[i][0] - 24.5 if mins[i][1] else None)} for i in range(12)]
        sect["band_zprime_%g_to_%g" % (blo, bhi)] = band
    res['free_radial_space'] = {'definition': "per 30 deg azimuth sector: smallest radius (from the lens axis) of "
                                              "any part's surface sample whose z' lies in the band (fixed parts at "
                                              "the given shift / anywhere over the travel; top_slide moves with the "
                                              "lens); None = nothing within r <= %.0f. Wall thickness = r_min - 24.5 "
                                              "with zero clearance." % _ACHROMATS_SECTOR_RMAX, 'bands': sect}
    _achromats_log('t_sectors_s', t0)

    # ---------------- 4. clear aperture (ray model)
    res['clear_aperture'] = _achromats_clear_aperture(sc, LA, LB, mir, samples['mirror'])
    _achromats_log('t_total_s', t0)
    return res


def _achromats_clear_aperture(sc, LA, LB, mir, mir_pts):
    """Geometric bundle from the mirror's reflective face over the DMD array through the lens planes."""
    evm = sc['evm']
    arr = None
    for so in solids(evm):
        b = bbox(so, optimal=False)
        if not (b[0] < 0 < b[3] and b[1] < 0 < b[4]):
            continue
        for f in faces(so):
            d = surface_info(f)
            if d['type'] == 'plane' and d['normal'][2] > 0.999999 and 200.0 < d['area'] < 260.0:
                fb = bbox(f)
                if 18.0 < fb[3] - fb[0] < 21.0 and 11.0 < fb[4] - fb[1] < 13.0:
                    arr = (fb, d['area'])
    assert arr is not None, 'DMD array face not found'
    fb = arr[0]
    zd = fb[2]
    cx, cy = 0.5 * (fb[0] + fb[3]), 0.5 * (fb[1] + fb[4])
    # reflective face: the large B-spline faces of the mirror
    refl = [f for f in faces(mir) if surface_info(f)['type'] == 'bspline' and surface_info(f)['area'] > 100.0]
    assert len(refl) >= 1, 'mirror reflective face not found'
    BRepTools.Clean_s(mir)                                  # whole-solid mesh, then read only the two faces
    BRepMesh_IncrementalMesh(mir, 0.01, False, 0.2, False)
    pup = _achromats_sample(compound(refl), 4.0, mesh=False)
    pup = pup[::max(1, len(pup) // 400)]                   # the fine mesh gives thousands of nodes; ~400 suffice
    cyl = max((surface_info(f) for f in faces(mir) if surface_info(f)['type'] == 'cylinder'),
              key=lambda d: d['area'])
    u = _achromats_unit(cyl['dir'])
    P0 = cyl['point']
    Rm = cyl['radius']
    ts = [_achromats_dot([p[i] - P0[i] for i in range(3)], u) for p in mir_pts]
    tmin, tmax = min(ts), max(ts)
    gc = tuple(sum(p[i] for p in pup) / len(pup) for i in range(3))
    din_c = _achromats_unit((cx - gc[0], cy - gc[1], zd - gc[2]))
    nm = _achromats_unit((0.0 - din_c[0], 0.0 - din_c[1], 1.0 - din_c[2]))
    tilt = math.degrees(math.acos(nm[2]))
    inc = math.degrees(math.acos(-din_c[2]))
    pupil_half_angle = max(math.degrees(math.acos(max(-1.0, min(1.0, _achromats_dot(
        _achromats_unit((cx - p[0], cy - p[1], zd - p[2])), din_c))))) for p in pup)

    nx, ny = 10, 6
    field = [(fb[0] + (fb[3] - fb[0]) * i / nx, fb[1] + (fb[4] - fb[1]) * j / ny) for i in range(nx + 1)
             for j in range(ny + 1)]
    zB, zA = LB['front']['vertex_z'], LA['front']['vertex_z']
    mid_B = 0.5 * (LB['front']['vertex_z'] + LB['back']['vertex_z'])
    mid_A = 0.5 * (LA['front']['vertex_z'] + LA['back']['vertex_z'])
    f_thin = 200.0
    r_in_list = [21.0, 21.5, 22.0, 22.5, 23.0, 23.5, 24.0, 24.5]
    out = {'assumptions': [
        'DMD array = evm plane face (normal +Z, %.3f x %.3f mm, area %.1f) at z = %.3f, centre (%.3f, %.3f); '
        'every array point is lit (worst case, full array)' % (fb[3] - fb[0], fb[4] - fb[1], arr[1], zd, cx, cy),
        'array sampled on a %d x %d grid including the corners' % (nx + 1, ny + 1),
        'illumination cone = every point of the mirror reflective face (B-spline faces, %d points: tessellation nodes, every n-th kept) '
        'to every array point (filled mirror, worst case)' % len(pup),
        'on-state micromirrors: one plane-mirror normal for the whole array, chosen so that the ray mirror-face '
        'centroid -> array centre leaves along +Z (gives tilt %.2f deg, incidence %.2f deg)' % (tilt, inc),
        'rays that cross the mirror body (cylinder r %.2f around its axis, axial extent of its surface samples) '
        'are dropped as blocked' % Rm,
        'two lens models: (a) no refraction (conservative upper bound for heights behind lens B), '
        '(b) each doublet a thin lens f = %.0f mm at its mid-thickness (f taken from the FreeCAD container label '
        '"2x EO nUV 200 mm achromat", not verified)' % f_thin,
        'a ray counts as passed by the glass when its height is <= rim radius at all four rim-corner planes',
        'ring elements: lip = from z(B front vertex) - 3 to the B front surface at r_in; spacer = B back rim corner '
        'to A front rim corner; retainer = A back surface at r_in to A back vertex + 3'],
        'dmd_array': {'z': zd, 'centre': (cx, cy), 'size': (fb[3] - fb[0], fb[4] - fb[1]),
                      'offset_from_lens_axis': math.hypot(cx, cy)},
        'illumination': {'incidence_deg_from_Z': inc, 'micromirror_tilt_deg': tilt,
                         'pupil_half_angle_deg_at_array_centre': pupil_half_angle,
                         'mirror_face_centroid': gc},
        'per_shift': {}}
    for s in _ACHROMATS_SHIFTS:
        planes = {
            'lip_front': zB - 3.0 + s,
            'B_front_corner': LB['corner_front_z'] + s, 'B_back_corner': LB['corner_back_z'] + s,
            'A_front_corner': LA['corner_front_z'] + s, 'A_back_corner': LA['corner_back_z'] + s,
            'retainer_back': LA['back']['vertex_z'] + 3.0 + s,
            'lip_seat_23': _achromats_zsurf(LB['front'], 23.0) + s,
            'ret_seat_23': _achromats_zsurf(LA['back'], 23.0) + s,
        }
        res_s = {}
        for model in ('no_refraction', 'thin_lens_f200'):
            lenses = [] if model == 'no_refraction' else [(mid_B + s, f_thin), (mid_A + s, f_thin)]
            nrays = nblock = npass = 0
            hmax = {k: 0.0 for k in planes}
            clip = {r: {'lip': 0, 'spacer': 0, 'retainer': 0, 'any': 0} for r in r_in_list}
            events = sorted([(zz, 'p', name) for name, zz in planes.items()] +
                            [(zz, 'l', ff) for zz, ff in lenses], key=lambda t: (t[0], t[1], str(t[2])))
            for (px, py) in field:
                for q in pup:
                    d = (px - q[0], py - q[1], zd - q[2])
                    dn = _achromats_unit(d)
                    k2 = 2.0 * _achromats_dot(dn, nm)
                    o = (dn[0] - k2 * nm[0], dn[1] - k2 * nm[1], dn[2] - k2 * nm[2])
                    if o[2] <= 0:
                        continue
                    nrays += 1
                    # blocked by the mirror body?
                    w = (px - P0[0], py - P0[1], zd - P0[2])
                    wu, ou = _achromats_dot(w, u), _achromats_dot(o, u)
                    a_ = [o[i] - ou * u[i] for i in range(3)]
                    b_ = [w[i] - wu * u[i] for i in range(3)]
                    A2 = _achromats_dot(a_, a_)
                    B2 = 2.0 * _achromats_dot(a_, b_)
                    C2 = _achromats_dot(b_, b_) - Rm * Rm
                    disc = B2 * B2 - 4 * A2 * C2
                    blocked = False
                    if disc > 0 and A2 > 1e-15:
                        t1 = (-B2 - math.sqrt(disc)) / (2 * A2)
                        t2 = (-B2 + math.sqrt(disc)) / (2 * A2)
                        tz = (planes['B_front_corner'] - zd) / o[2]
                        lo, hi = max(t1, 0.0), min(t2, tz)
                        if abs(ou) > 1e-15:
                            ta, tb2 = (tmin - wu) / ou, (tmax - wu) / ou
                            lo, hi = max(lo, min(ta, tb2)), min(hi, max(ta, tb2))
                        elif not (tmin <= wu <= tmax):
                            lo, hi = 1.0, 0.0
                        blocked = lo < hi
                    if blocked:
                        nblock += 1
                        continue
                    # propagate
                    x, y, z = px, py, zd
                    ux, uy = o[0] / o[2], o[1] / o[2]
                    H = {}
                    for zz, kind, val in events:
                        x += ux * (zz - z)
                        y += uy * (zz - z)
                        z = zz
                        if kind == 'l':
                            ux -= x / val
                            uy -= y / val
                        else:
                            H[val] = math.hypot(x, y)
                    rr = LB['rim_radius']
                    if max(H['B_front_corner'], H['B_back_corner'], H['A_front_corner'], H['A_back_corner']) > rr:
                        continue
                    npass += 1
                    for k in planes:
                        hmax[k] = max(hmax[k], H[k])
                    hl = max(H['lip_front'], H['B_front_corner'])
                    hs = max(H['B_back_corner'], H['A_front_corner'])
                    hr = max(H['A_back_corner'], H['retainer_back'])
                    for r in r_in_list:
                        c = clip[r]
                        a1, a2, a3 = hl > r, hs > r, hr > r
                        c['lip'] += a1
                        c['spacer'] += a2
                        c['retainer'] += a3
                        c['any'] += (a1 or a2 or a3)
            res_s[model] = {'rays_total': nrays, 'rays_blocked_by_mirror_body': nblock,
                            'rays_passed_by_glass': npass,
                            'max_height_of_passed_rays': hmax,
                            'clipped_fraction_of_passed_rays': [
                                {'r_in': r, 'lip': clip[r]['lip'] / max(1, npass),
                                 'spacer': clip[r]['spacer'] / max(1, npass),
                                 'retainer': clip[r]['retainer'] / max(1, npass),
                                 'any': clip[r]['any'] / max(1, npass)} for r in r_in_list]}
        out['per_shift']['s=%+g' % s] = {'planes_z': planes, 'models': res_s}
    return out


def _achromats_main():
    sc = Scene(_ACHROMATS_FCSTD, _ACHROMATS_CACHE)
    res = measure_topic_achromats(sc)
    out = _achromats_r(res, 6)
    with open(_ACHROMATS_OUT, 'w', encoding='utf-8') as f:
        json.dump(out, f, indent=1, sort_keys=True)
    print('wrote', _ACHROMATS_OUT)

# ====================================================================================================================
# MODULE measure_mirror.py - measurement topic mirror
# ====================================================================================================================
"""measure_mirror.py - measurements of the off-axis parabolic mirror 'mirror' (FreeCAD label 'TL MPD139-P01').

measure(sc) -> dict (JSON-serialisable, deterministic).  CLI:
    python -I dev\\measure_mirror.py            -> writes measure\\mirror.json (+ plots under measure\\plots\\)

Frames
  global : FreeCAD document frame, mm, +Y up, +Z image axis.
  mount  : origin O = centre dowel-hole axis on the back mounting plane; n = outward normal of the back plane
           (away from the mirror body); u = unit vector from O toward the outer dowel hole (in the plane);
           v = n x u.  Local coordinates (a, b, c) of a point p: a = (p-O).u, b = (p-O).v, c = (p-O).n.
           Angles in the back plane: atan2(b, a), i.e. counter-clockwise as seen from BEHIND the mirror
           (viewer on the +n side looking along -n), 0 deg = toward the outer dowel.

All private helpers carry the prefix _mirror_ so this module can be concatenated with the other measure_* modules.
"""




_MIRROR_FCSTD = r'C:\Users\Ryan\Downloads\DLP Scope - Minmal layout for Flexture design - DLP heat spreader - DB9.FCStd'
_MIRROR_ROOT = r'C:\Users\Ryan\Downloads\DLP Scope Fixtures'
_MIRROR_CACHE = os.path.join(_MIRROR_ROOT, 'cache', 'real')

_MIRROR_BOARD_TOP_Y = -89.30            # SPEC.md
_MIRROR_SHIFTS = (-5.0, 0.0, 25.0)      # slide shifts to test
_MIRROR_SHIFT_SWEEP = tuple(-5.0 + 2.5 * k for k in range(13))     # -5 ... +25 in 2.5 mm steps
_MIRROR_MOVING = ('top_slide', 'lens_a', 'lens_b')
_MIRROR_OBSTACLES = ('condenser', 'llg', 'lens_b', 'lens_a', 'top_slide', 'stage_fixed', 'evm', 'trap',
                     'breadboard', 'spreader', 'db9')
_MIRROR_SPEC = {'bolt_circle_R': 9.525, 'tapped_angles_deg': (60.0, 180.0, 300.0), 'dowel_d': 3.2,
                'outer_dowel_angle_deg': 0.0}
_MIRROR_STAGE_FOOT = (-70.2, 19.8, -174.8, 48.2)      # lead's stage_fixed footprint x0, x1, z0, z1
_MIRROR_RAY_LMAX = 400.0


# ----------------------------------------------------------------------------------- small helpers
def _mirror_r(x, nd=4):
    if isinstance(x, (list, tuple, np.ndarray)):
        return [_mirror_r(y, nd) for y in x]
    if isinstance(x, (float, np.floating)):
        x = float(x)
        v = round(x, nd) if abs(x) >= 0.01 else float('%.4g' % x)     # keep 4 significant digits when small
        if abs(v) < 1e-9:
            return 0.0
        return v
    if isinstance(x, np.integer):
        return int(x)
    return x


def _mirror_unit(a):
    a = np.asarray(a, float)
    return a / np.linalg.norm(a)


def _mirror_vertices(shape):
    return [np.array(BRep_Tool.Pnt_s(TopoDS.Vertex_s(x)).Coord()) for x in subshapes(shape, TopAbs_VERTEX)]


def _mirror_mesh_points(shape, defl=0.05):
    """Triangulation nodes (global) of every face of shape."""
    BRepMesh_IncrementalMesh(shape, defl, False, 0.2, False)
    pts = []
    for f in faces(shape):
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None:
            continue
        tr = loc.Transformation()
        for i in range(1, tri.NbNodes() + 1):
            pts.append(tri.Node(i).Transformed(tr).Coord())
    return np.array(pts)


class _MirrorFrame:
    def __init__(self, O, n, u):
        self.O, self.n, self.u = np.asarray(O, float), _mirror_unit(n), _mirror_unit(u)
        self.v = np.cross(self.n, self.u)
        ax = gp_Ax3(gp_Pnt(*self.O), gp_Dir(*self.n), gp_Dir(*self.u))
        self.T = gp_Trsf()
        self.T.SetTransformation(ax)            # global -> local
        self.Tinv = self.T.Inverted()           # local -> global

    def loc(self, p):
        q = np.asarray(p, float) - self.O
        return np.array([q @ self.u, q @ self.v, q @ self.n])

    def glob(self, a):
        a = np.asarray(a, float)
        return self.O + a[0] * self.u + a[1] * self.v + a[2] * self.n

    def gdir(self, d):
        return d[0] * self.u + d[1] * self.v + d[2] * self.n

    def to_local(self, shape):
        return shape.Moved(TopLoc_Location(self.T))

    def to_global(self, shape):
        return shape.Moved(TopLoc_Location(self.Tinv))

    def angle(self, p):
        a = self.loc(p)
        return math.degrees(math.atan2(a[1], a[0])) % 360.0


def _mirror_common_volume(a, b):
    """Work-around for fcstd_scene.common_volume, which calls op.HasErrors(): that method does not exist on
    BRepAlgoAPI_Common in cadquery-ocp 7.9.3 (AttributeError as soon as IsDone() is True).  Same algorithm
    otherwise: BRepAlgoAPI_Common, SetRunParallel(False), volume of the solids of the result."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.TopTools import TopTools_ListOfShape
    from OCP.TopAbs import TopAbs_SOLID
    op = BRepAlgoAPI_Common()
    la, lb = TopTools_ListOfShape(), TopTools_ListOfShape()
    la.Append(a)
    lb.Append(b)
    op.SetArguments(la)
    op.SetTools(lb)
    op.SetRunParallel(False)
    op.Build()
    if not op.IsDone():
        raise RuntimeError('boolean common failed')
    sh = op.Shape()
    return (volume(sh) if subshapes(sh, TopAbs_SOLID) else 0.0), sh


def _mirror_box(lo, hi):
    return BRepPrimAPI_MakeBox(gp_Pnt(*lo), gp_Pnt(*hi)).Shape()


def _mirror_cyl_local(cx, cy, r, c0, c1):
    """Cylinder in LOCAL coordinates, axis parallel to local Z (= n), from c0 to c1."""
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(cx, cy, c0), gp_Dir(0, 0, 1)), r, c1 - c0).Shape()


def _mirror_apart(a, b, m=0.0):
    return (a[3] + m < b[0] or b[3] + m < a[0] or a[4] + m < b[1] or b[4] + m < a[1] or
            a[5] + m < b[2] or b[5] + m < a[2])


def _mirror_common_parts(tool, shape):
    """[(solid index, volume, common shape)] for every solid of shape that overlaps tool (positive volume)."""
    bt = bbox(tool, optimal=False)
    out = []
    for i, s in enumerate(solids(shape)):
        if _mirror_apart(bt, bbox(s, optimal=False)):
            continue
        v, sh = _mirror_common_volume(tool, s)
        if v > 1e-9:
            out.append((i, v, sh))
    return out


def _mirror_ray_hits(shape, p, d, lmax=_MIRROR_RAY_LMAX):
    """Sorted parameters t >= 0 where the ray p + t d crosses faces of shape (exact surface intersection)."""
    it = BRepIntCurveSurface_Inter()
    it.Init(shape, gp_Lin(gp_Pnt(*p), gp_Dir(*d)), 1e-7)
    ts = []
    while it.More():
        w = it.W()
        if -1e-9 <= w <= lmax:
            ts.append(max(0.0, w))
        it.Next()
    return sorted(ts)


class _MirrorRayCaster:
    """First entry of a ray into any solid of a shape (IntCurvesFace + classification of the start point)."""

    def __init__(self, shape):
        self.items = []
        for s in solids(shape):
            ic = IntCurvesFace_ShapeIntersector()
            ic.Load(s, 1e-7)
            self.items.append((s, bbox(s, optimal=False), ic))

    def first(self, p, d, lmax=_MIRROR_RAY_LMAX):
        p = np.asarray(p, float)
        d = _mirror_unit(d)
        best = None
        for s, bb, ic in self.items:
            if not _mirror_ray_aabb(p, d, bb, lmax):
                continue
            if bb[0] <= p[0] <= bb[3] and bb[1] <= p[1] <= bb[4] and bb[2] <= p[2] <= bb[5]:
                if _mirror_in_solid(s, p, bb):
                    return 0.0
            ic.Perform(gp_Lin(gp_Pnt(*p), gp_Dir(*d)), 0.0, lmax)
            if ic.IsDone():
                for k in range(1, ic.NbPnt() + 1):
                    w = ic.WParameter(k)
                    if best is None or w < best:
                        best = w
        return best


# ----------------------------------------------------------------------------------- part 1: body
def _mirror_classify(m):
    F = faces(m)
    info = [surface_info(f) for f in F]
    planes = [i for i, d in enumerate(info) if d['type'] == 'plane']
    cyl = [i for i, d in enumerate(info) if d['type'] == 'cylinder']
    body = [i for i in cyl if not info[i]['is_hole'] and abs(info[i]['radius'] - 12.7) < 0.05]
    assert body, 'mirror: no r=12.7 body cylinder found'
    back = max(planes, key=lambda i: info[i]['area'])
    return F, info, planes, cyl, body, back


def _mirror_body(sc):
    m = sc['mirror']
    sol = solids(m)
    assert len(sol) == 1, 'mirror: expected 1 solid, got %d' % len(sol)
    F, info, planes, cyl, body, back = _mirror_classify(m)
    assert len(F) == 90, 'mirror: expected 90 faces, got %d' % len(F)
    n = _mirror_unit(info[back]['normal'])
    axis_d = _mirror_unit(info[body[0]]['dir'])
    if axis_d @ n < 0:
        axis_d = -axis_d
    for i in body:
        dd = _mirror_unit(info[i]['dir'])
        assert abs(abs(dd @ axis_d) - 1) < 1e-9, 'mirror: body fragments not coaxial'
    # holes: bores with r < 7 whose axis is parallel to n
    bores = [i for i in cyl if info[i]['is_hole'] and info[i]['radius'] < 7.0]
    for i in bores:
        assert abs(abs(_mirror_unit(info[i]['dir']) @ n) - 1) < 1e-9, 'mirror: bore not parallel to n'
    dowels = sorted({round(info[i]['radius'], 4) for i in bores})
    rd = [r for r in dowels if 1.4 < r < 1.8]
    assert len(rd) == 1, 'mirror: dowel radius not unique %s' % dowels
    dow = [i for i in bores if abs(info[i]['radius'] - rd[0]) < 1e-4]
    P0 = np.array(info[back]['point'])
    # group the dowel bore fragments by axis
    axes = []
    for i in dow:
        p = np.array(info[i]['point'])
        p = p - ((p - P0) @ n) * n
        if not any(np.linalg.norm(p - q) < 1e-6 for q in axes):
            axes.append(p)
    assert len(axes) == 2, 'mirror: expected 2 dowel axes, got %d' % len(axes)
    # centre dowel = the one on the body axis
    ap = np.array(info[body[0]]['point'])

    def off_axis(p):
        w = p - ap
        return np.linalg.norm(w - (w @ axis_d) * axis_d)
    axes.sort(key=off_axis)
    centre, outer = axes
    assert off_axis(centre) < 1e-3, 'mirror: no dowel on the body axis'
    fr = _MirrorFrame(centre, n, outer - centre)
    return m, F, info, back, body, bores, fr, axis_d, off_axis(centre)


def _mirror_edges_local(face, fr):
    out = []
    for e in subshapes(face, TopAbs_EDGE):
        c = BRepAdaptor_Curve(TopoDS.Edge_s(e))
        t = str(c.GetType()).split('_')[-1]
        d = {'type': t}
        if t == 'Circle':
            ci = c.Circle()
            d['centre_local'] = fr.loc(ci.Location().Coord())
            d['radius'] = ci.Radius()
        out.append(d)
    return out


# --------------------------------------------------------------------------- part 1b: reflective surface
def _mirror_reflective(m, F, info, fr, body_axis_pt):
    bs = [i for i, d in enumerate(info) if d['type'] == 'bspline']
    big = sorted([i for i in bs if info[i]['area'] > 100.0])
    bevel = sorted([i for i in bs if info[i]['area'] <= 100.0])
    assert len(big) == 2 and len(bevel) == 2, 'mirror: unexpected B-spline face set %s' % bs
    # method 1: least-squares paraboloid through mesh nodes of the two reflective faces (local frame)
    pts = []
    for i in big:
        pts.append(_mirror_mesh_points(F[i], 0.02))
    P = np.vstack(pts)
    L = np.array([fr.loc(p) for p in P])
    a, b, c = L[:, 0], L[:, 1], L[:, 2]
    # general quadric height field c = k1 a^2 + k2 b^2 + k3 ab + k4 a + k5 b + k6  (tests axis // n)
    Ag = np.column_stack([a * a, b * b, a * b, a, b, np.ones_like(a)])
    kg, *_ = np.linalg.lstsq(Ag, c, rcond=None)
    rg = c - Ag @ kg
    # paraboloid of revolution with axis // n:  c = q (a^2 + b^2) + p1 a + p2 b + p0
    A = np.column_stack([a * a + b * b, a, b, np.ones_like(a)])
    k, *_ = np.linalg.lstsq(A, c, rcond=None)
    res = c - A @ k
    q, p1, p2, p0 = k
    assert q < 0, 'mirror: paraboloid does not open toward -n'
    f = -1.0 / (4.0 * q)
    a0, b0 = -p1 / (2 * q), -p2 / (2 * q)
    c_vertex = p0 + p1 * a0 + p2 * b0 + q * (a0 * a0 + b0 * b0)
    focus_l = np.array([a0, b0, c_vertex - f])
    # aperture centre = body axis meets the reflective surface (exact surface intersection, method 2 base)
    it = BRepIntCurveSurface_Inter()
    it.Init(m, gp_Lin(gp_Pnt(*fr.O), gp_Dir(*(-fr.n))), 1e-7)
    hits = []
    while it.More():
        fi = next(j for j in big + bevel + list(range(len(F))) if F[j].IsSame(it.Face()))
        hits.append((it.W(), fi, it.U(), it.V(), np.array(it.Pnt().Coord())))
        it.Next()
    hits = [h for h in hits if h[1] in big and h[0] > 0]
    assert hits, 'mirror: axis does not meet the reflective surface'
    w, fi, uu, vv, A_pt = min(hits, key=lambda h: h[0])
    gp = BRepGProp_Face(F[fi])
    pp, vec = gp_Pnt(), gp_Vec()
    gp.Normal(uu, vv, pp, vec)
    N = _mirror_unit(vec.Coord())
    if N @ fr.n > 0:
        N = -N                                  # outward of the material = toward the incoming light (-n side)
    # reflection law at the aperture centre: collimated light travelling +n is sent along r
    din = fr.n
    r_dir = din - 2 * (din @ N) * N
    A_l = fr.loc(A_pt)
    to_focus_fit = _mirror_unit(focus_l - A_l)
    rfl_fit = float(np.linalg.norm(focus_l - A_l))
    r_l = np.array([r_dir @ fr.u, r_dir @ fr.v, r_dir @ fr.n])
    ang_fit_vs_law = math.degrees(math.acos(max(-1, min(1, float(to_focus_fit @ r_l)))))
    defl = math.degrees(math.acos(max(-1, min(1, float(r_dir @ fr.n)))))
    # local normal predicted by the fit at the aperture centre
    ga = 2 * q * A_l[0] + p1
    gb = 2 * q * A_l[1] + p2
    Nfit_l = _mirror_unit([ga, gb, -1.0])
    Nfit = fr.gdir(Nfit_l)
    ang_N = math.degrees(math.acos(max(-1, min(1, float(Nfit @ N)))))
    # the rim of the reflective surface: extreme c of the face vertices
    vl = np.array([fr.loc(p) for i in big for p in _mirror_vertices(F[i])])
    out = {
        'faces': {'reflective_bspline': big, 'rim_bevel_bspline': bevel},
        'reflective_area_mm2': sum(info[i]['area'] for i in big),
        'bevel_area_mm2': sum(info[i]['area'] for i in bevel),
        'fit_points': int(len(L)),
        'fit_paraboloid_axis_parallel_n': {
            'model': 'c = q (a^2+b^2) + p1 a + p2 b + p0  (mount-frame coordinates a, b, c)',
            'q': q, 'p1': p1, 'p2': p2, 'p0': p0, 'rms_residual_mm': float(np.sqrt(np.mean(res ** 2))),
            'max_abs_residual_mm': float(np.max(np.abs(res))),
            'parent_focal_length_mm': f,
            'vertex_local': [a0, b0, c_vertex], 'vertex_global': fr.glob([a0, b0, c_vertex]),
            'focus_local': focus_l, 'focus_global': fr.glob(focus_l),
            'off_axis_distance_mm': math.hypot(a0, b0),
        },
        'fit_general_quadric': {
            'coeffs_a2_b2_ab_a_b_1': kg, 'rms_residual_mm': float(np.sqrt(np.mean(rg ** 2))),
            'note': 'a2 = b2 and ab = 0 would mean a paraboloid of revolution with axis parallel to n',
        },
        'aperture_centre': {
            'how': 'body-cylinder axis (through O along -n) intersected with the reflective B-spline face (BRepIntCurveSurface)',
            'global': A_pt, 'local': A_l, 'depth_below_back_plane_mm': -A_l[2], 'face': fi,
            'surface_normal_global_cad': N, 'surface_normal_global_fit': Nfit,
            'normal_angle_cad_vs_fit_deg': ang_N,
        },
        'optical_axes': {
            'collimated_side_dir_global': -fr.n,
            'collimated_side_note': 'collimated beam axis = body axis; light on this side travels along -n away '
                                    'from the mirror (or +n toward it). Parent paraboloid axis is parallel to n.',
            'focus_side_dir_global_reflection_law': r_dir,
            'focus_side_dir_global_fit': fr.gdir(to_focus_fit),
            'angle_reflection_law_vs_fit_deg': ang_fit_vs_law,
            'deflection_angle_deg': defl,
            'reflected_focal_length_mm': rfl_fit,
            'focus_side_dir_local': r_l,
        },
        'rim_local_c_range': [float(vl[:, 2].min()), float(vl[:, 2].max())],
        'rim_thin_side_local': vl[np.argmax(vl[:, 2])], 'rim_thick_side_local': vl[np.argmin(vl[:, 2])],
    }
    return out, L, k


# ----------------------------------------------------------------------------------- part 2: holes
def _mirror_holes(m, F, info, fr, bores):
    groups = {}
    for i in bores:
        d = info[i]
        p = np.array(d['point'])
        a = fr.loc(p)
        key = (round(a[0], 3), round(a[1], 3), round(d['radius'], 4))
        groups.setdefault(key, []).append(i)
    holes = []
    for (_a, _b, _r), idx in sorted(groups.items()):
        # exact (unrounded) axis position and radius: mean over the fragments of the bore
        a0 = float(np.mean([fr.loc(info[i]['point'])[0] for i in idx]))
        b0 = float(np.mean([fr.loc(info[i]['point'])[1] for i in idx]))
        r = float(np.mean([info[i]['radius'] for i in idx]))
        vl = np.array([fr.loc(p) for i in idx for p in _mirror_vertices(F[i])])
        top, bot = vl[:, 2].max(), vl[:, 2].min()
        # what closes the bottom: a plane (flat) or a cone (drill point)?
        bottom, tip = None, None
        for j, d in enumerate(info):
            if d['type'] == 'plane' and j not in idx:
                pl = fr.loc(d['point'])
                if abs(pl[0] - a0) < 1e-3 and abs(pl[1] - b0) < 1e-3 and abs(pl[2] - bot) < 1e-3 and \
                        abs(abs(np.dot(d['normal'], fr.n)) - 1) < 1e-9:
                    bottom = 'flat'
            if d['type'] == 'cone':
                ap = fr.loc(d['apex'])
                if abs(ap[0] - a0) < 1e-3 and abs(ap[1] - b0) < 1e-3 and abs(d['ref_radius'] - r) < 1e-3:
                    bottom = 'drill point %.1f deg included' % (2 * d['semi_angle_deg'])
                    tip = ap[2]
        # material under the hole: exact ray from the hole axis on the back plane along -n
        pg = fr.glob([a0, b0, 0.0])
        ts = _mirror_ray_hits(m, pg, -fr.n, 60.0)
        exit_c = -ts[-1] if ts else None
        deepest = tip if tip is not None else bot
        ang = math.degrees(math.atan2(b0, a0)) % 360.0
        if ang > 359.9995:
            ang = 0.0
        if math.hypot(a0, b0) < 1e-3:
            ang = None                                  # on the origin: no angle
        holes.append({
            'faces': idx, 'centre_on_back_plane_global': pg, 'centre_local_ab': [a0, b0],
            'axis_dir_global': fr.n, 'modelled_diameter_mm': 2 * r,
            'mouth_c_mm': top, 'full_diameter_depth_mm': top - bot, 'deepest_point_depth_mm': -deepest,
            'bottom': bottom or 'open', 'blind': exit_c is not None and exit_c < deepest - 1e-6,
            'material_exit_along_axis_c_mm': exit_c,
            'material_below_deepest_point_mm': (deepest - exit_c) if exit_c is not None else None,
            'chamfer_at_mouth': 'none (no cone/torus coaxial with the bore at the mouth)',
            'bolt_circle_radius_mm': math.hypot(a0, b0), 'angle_deg': ang,
        })
    # classify
    for h in holes:
        dmm = h['modelled_diameter_mm']
        if abs(dmm - 2.2606) < 0.01:
            h['class'] = '#4-40 tapped (modelled at tap-drill diameter, thread not modelled)'
        elif 3.0 < dmm < 3.4:
            h['class'] = 'dowel (centre)' if h['bolt_circle_radius_mm'] < 1e-3 else 'dowel (outer)'
        elif abs(dmm - 12.7) < 0.01:
            h['class'] = 'central recess (counterbore-like pocket, not a hole)'
        else:
            h['class'] = 'other'
    # small conical dimples (cones not belonging to a bore)
    dimples = {}
    for j, d in enumerate(info):
        if d['type'] == 'cone':
            ap = fr.loc(d['apex'])
            if not any(abs(ap[0] - h['centre_local_ab'][0]) < 1e-3 and abs(ap[1] - h['centre_local_ab'][1]) < 1e-3
                       for h in holes):
                key = (round(ap[0], 3), round(ap[1], 3))
                vl = np.array([fr.loc(p) for p in _mirror_vertices(F[j])])
                e = dimples.setdefault(key, {'faces': [], 'semi_angle_deg': d['semi_angle_deg'],
                                             'mouth_diameter_mm': 2 * d['ref_radius'] + 0.0,
                                             'depth_mm': float(-vl[:, 2].min()), '_ap': []})
                e['faces'].append(j)
                e['_ap'].append(ap[:2])
    dim = []
    for _k, d in sorted(dimples.items()):
        a0, b0 = (float(x) for x in np.mean(d.pop('_ap'), axis=0))
        d.update(centre_local_ab=[a0, b0], centre_global=fr.glob([a0, b0, 0.0]),
                 radius_from_O_mm=math.hypot(a0, b0), angle_deg=math.degrees(math.atan2(b0, a0)) % 360.0)
        dim.append(d)
    return holes, dim


# ----------------------------------------------------------------------------- robust distance / classification
_MIRROR_VOTE_DIRS = ((0.5395, 0.6122, 0.5780), (-0.6013, 0.3148, 0.7344), (0.2107, -0.8291, 0.5178))


def _mirror_shells(shape):
    """Compound of the shells of shape (BRepExtrema between shells does no inside-solid test, so it cannot
    return the false 0 caused by the classifier artefact).  Shapes without shells are returned unchanged."""
    from OCP.TopAbs import TopAbs_SHELL
    sh = subshapes(shape, TopAbs_SHELL)
    return compound(sh) if sh else shape


def _mirror_box_gap(a, b):
    dx = max(0.0, b[0] - a[3], a[0] - b[3])
    dy = max(0.0, b[1] - a[4], a[1] - b[4])
    dz = max(0.0, b[2] - a[5], a[2] - b[5])
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _mirror_min_dist(a, b):
    """(d, point_on_a, point_on_b, solid index in b): exact boundary-to-boundary distance, per solid of b with
    bbox-gap pruning.  0 means the boundaries touch or cross; overlap must be checked by a boolean."""
    A = _mirror_shells(a)
    ba = bbox(a, optimal=False)
    sols = solids(b) or [b]
    cand = sorted(((_mirror_box_gap(ba, bbox(s, optimal=False)), i) for i, s in enumerate(sols)))
    best = None
    for g, i in cand:
        if best is not None and g > best[0]:
            break
        r = min_distance(A, _mirror_shells(sols[i]))
        if r is not None and (best is None or r[0] < best[0]):
            best = (r[0], r[1], r[2], i)
    return best


def _mirror_ray_aabb(p, d, bb, lmax):
    t0, t1 = 0.0, lmax
    for k in range(3):
        if abs(d[k]) < 1e-12:
            if p[k] < bb[k] or p[k] > bb[k + 3]:
                return False
        else:
            ta, tb = (bb[k] - p[k]) / d[k], (bb[k + 3] - p[k]) / d[k]
            if ta > tb:
                ta, tb = tb, ta
            t0, t1 = max(t0, ta), min(t1, tb)
            if t0 > t1:
                return False
    return True


def _mirror_in_solid(solid, p, bb=None):
    """Inside test by a 3-way vote: BRepClass3d + ray parity along two fixed oblique directions (exact
    BRepIntCurveSurface crossings).  Points outside the bbox are out."""
    bb = bb or bbox(solid, optimal=False)
    if not (bb[0] <= p[0] <= bb[3] and bb[1] <= p[1] <= bb[4] and bb[2] <= p[2] <= bb[5]):
        return False
    votes = [point_in_solid(solid, tuple(p)) == 'in']
    for d in _MIRROR_VOTE_DIRS[:2]:
        votes.append(len(_mirror_ray_hits(solid, p, _mirror_unit(d), 1e4)) % 2 == 1)
    return sum(votes) >= 2


class _MirrorAnalytic:
    """Independent analytic model of the mirror in the mount frame: inside = r < 12.7, c < 0, c above the fitted
    paraboloid, minus the bores (recess, dowel holes, tapped holes with 118 deg points, dimples ignored)."""

    def __init__(self, fr, k, holes, R=12.7):
        self.fr, self.k, self.R = fr, k, R
        self.bores = []
        for h in holes:
            a0, b0 = h['centre_local_ab']
            r = h['modelled_diameter_mm'] / 2
            self.bores.append((a0, b0, r, -h['mouth_c_mm'], h['full_diameter_depth_mm'] - h['mouth_c_mm'],
                               h['deepest_point_depth_mm']))

    def classify(self, P, tol=0.01):
        """P: (N, 3) global points -> array of 1 (in), 0 (out), -1 (within tol of a boundary)."""
        P = np.atleast_2d(P)
        Q = P - self.fr.O
        a, b, c = Q @ self.fr.u, Q @ self.fr.v, Q @ self.fr.n
        q, p1, p2, p0 = self.k
        cs = q * (a * a + b * b) + p1 * a + p2 * b + p0
        r = np.hypot(a, b)
        dist = np.minimum.reduce([self.R - r, -c, c - cs])          # >0 inside the body envelope
        res = np.where(dist > tol, 1, np.where(dist < -tol, 0, -1))
        for a0, b0, hr, top, full, tip in self.bores:
            rh = np.hypot(a - a0, b - b0)
            depth = -c                                              # depth below the back plane
            # radius of the bore at this depth (cylinder to 'full', then a cone to 'tip')
            rad = np.where(depth <= full, hr, hr * np.clip((tip - depth) / max(tip - full, 1e-9), 0, 1))
            inb = (depth >= top - tol) & (depth <= tip + tol) & (rh <= rad + tol)
            core = (depth > top + tol) & (depth < tip - tol) & (rh < rad - tol)
            res = np.where(core & (res == 1), 0, res)
            res = np.where(inb & ~core & (res == 1), -1, res)
        return res


# ----------------------------------------------------------------------------- part 4: room around
def _mirror_shifted_local(fr, sc, key, s):
    return fr.to_local(moved(sc[key], dz=s)) if s else fr.to_local(sc[key])


def _mirror_keys_shifts(keys, sweep=False):
    for k in keys:
        if k in _MIRROR_MOVING:
            for s in (_MIRROR_SHIFT_SWEEP if sweep else _MIRROR_SHIFTS):
                yield k, s, '%s@s=%+g' % (k, s)
        else:
            yield k, 0.0, k


def _mirror_cut(a, b):
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.TopTools import TopTools_ListOfShape
    op = BRepAlgoAPI_Cut()
    la, lb = TopTools_ListOfShape(), TopTools_ListOfShape()
    la.Append(a)
    lb.Append(b)
    op.SetArguments(la)
    op.SetTools(lb)
    op.SetRunParallel(False)
    op.Build()
    if not op.IsDone():
        raise RuntimeError('boolean cut failed')
    return op.Shape()


def _mirror_room_behind(sc, fr):
    """First contact along +n of corridors (cylinders on the body axis, radius R, c = 0 ... 300)."""
    L = 300.0
    out = {}
    for R in (12.7, 20.0, 30.0):
        corridor = _mirror_cyl_local(0.0, 0.0, R, 0.0, L)
        row = {}
        for k, s, name in _mirror_keys_shifts(_MIRROR_OBSTACLES):
            hits = _mirror_common_parts(corridor, _mirror_shifted_local(fr, sc, k, s))
            if not hits:
                continue
            cmin = min(bbox(sh, optimal=True)[2] for _, _, sh in hits)
            row[name] = {'first_contact_c_mm': cmin, 'overlap_volume_in_corridor_mm3': sum(v for _, v, _ in hits)}
        sweep = {}
        for k in _MIRROR_MOVING:
            best = None
            for s in _MIRROR_SHIFT_SWEEP:
                hits = _mirror_common_parts(corridor, _mirror_shifted_local(fr, sc, k, s))
                if hits:
                    cmin = min(bbox(sh, optimal=True)[2] for _, _, sh in hits)
                    if best is None or cmin < best[0]:
                        best = (cmin, s)
            sweep[k] = {'min_first_contact_c_mm': best[0] if best else None, 'at_s': best[1] if best else None}
        out['R=%.1f' % R] = {'parts_met_within_300mm': dict(sorted(row.items(), key=lambda kv: kv[1]['first_contact_c_mm'])),
                             'moving_parts_over_travel_2p5mm_steps': sweep}
    return out


def _mirror_room_behind_rays(sc, fr, casters, R=12.7, L=300.0):
    """Second method for the R = 12.7 corridor: 61 rays (centre + rings r = 4, 8, 12.6) along +n from c = 0."""
    starts = [(0.0, 0.0)]
    for rr, nang in ((4.0, 12), (8.0, 18), (12.6, 30)):
        for j in range(nang):
            t = 2 * math.pi * j / nang
            starts.append((rr * math.cos(t), rr * math.sin(t)))
    out = {}
    for s in _MIRROR_SHIFTS:
        best = None
        for a, b in starts:
            p = fr.glob([a, b, 0.0])
            for k, rc in casters.items():
                pk = p - np.array([0.0, 0.0, s]) if k in _MIRROR_MOVING else p
                t = rc.first(pk, fr.n, L)
                if t is not None and (best is None or t < best[0]):
                    best = (t, k, (a, b))
        out['s=%+g' % s] = {'min_free_c_mm': best[0] if best else None, 'part': best[1] if best else None,
                            'ray_start_ab': best[2] if best else None}
    return {'rays': len(starts), 'by_shift': out}


def _mirror_room_sideways(sc, fr, slabs, R=12.7, L=300.0):
    """Translate the D 25.4 body footprint (as a prism over a c slab) along +u / -u / +v / -v: distance it can
    travel before touching each part.  Tool = slab box on that side of the axis minus the body cylinder; for every
    mesh node of (tool AND part): travel = along - sqrt(R^2 - across^2); minimum over nodes (mesh 0.01 mm)."""
    out = {}
    dirs = {'+u': (0, +1), '-u': (0, -1), '+v': (1, +1), '-v': (1, -1)}
    for sname, (c0, c1) in slabs.items():
        cyl = _mirror_cyl_local(0.0, 0.0, R, c0 - 1.0, c1 + 1.0)
        res = {}
        for dname, (ax, sg) in dirs.items():
            lo, hi = [-R, -R, c0], [R, R, c1]
            if sg > 0:
                lo[ax], hi[ax] = 0.0, L
            else:
                lo[ax], hi[ax] = -L, 0.0
            tool = _mirror_cut(_mirror_box(lo, hi), cyl)
            row = {}
            for k, s, name in _mirror_keys_shifts(_MIRROR_OBSTACLES, sweep=True):
                hits = _mirror_common_parts(tool, _mirror_shifted_local(fr, sc, k, s))
                if not hits:
                    continue
                best = None
                for _, _, sh in hits:
                    P = _mirror_mesh_points(sh, 0.01)
                    if not len(P):
                        continue
                    along, across = sg * P[:, ax], P[:, 1 - ax]
                    t = along - np.sqrt(np.clip(R * R - across * across, 0, None))
                    j = int(np.argmin(t))
                    if best is None or t[j] < best[0]:
                        best = (float(t[j]), P[j])
                if best is not None:
                    row[name] = {'travel_until_contact_mm': max(0.0, best[0]), 'contact_point_local': best[1],
                                 'contact_point_global': fr.glob(best[1])}
            # moving parts: keep s = -5 / 0 / +25 and the minimum over the sampled travel
            keep = {}
            for name, e in row.items():
                if '@s=' not in name:
                    keep[name] = e
                    continue
                k, s = name.split('@s=')
                if float(s) in _MIRROR_SHIFTS:
                    keep[name] = e
                mk = k + '@min_over_travel'
                if mk not in keep or e['travel_until_contact_mm'] < keep[mk]['travel_until_contact_mm']:
                    keep[mk] = dict(e, at_s=float(s))
            res[dname] = dict(sorted(keep.items(), key=lambda kv: (kv[1]['travel_until_contact_mm'], kv[0])))
        out[sname] = res
    return out


def _mirror_below(sc, fr, m, casters):
    """Downward room (global -Y): lowest mirror point per vertical ray on a 1 mm XZ grid, then the first other
    part below it; the top slide is tested over the whole travel (ray shifted by -s)."""
    bb = bbox(m)
    xs = np.arange(math.floor(bb[0]), bb[3] + 1e-9, 1.0)
    zs = np.arange(math.floor(bb[2]), bb[5] + 1e-9, 1.0)
    worst, parts, nray = None, {}, 0
    for x in xs:
        for z in zs:
            ts = _mirror_ray_hits(m, (x, 200.0, z), (0, -1, 0), 400.0)
            if not ts:
                continue
            nray += 1
            ybot = 200.0 - ts[-1]
            p = np.array([x, ybot - 1e-6, z])
            best = (ybot - _MIRROR_BOARD_TOP_Y, 'breadboard top plane y=-89.30')
            for k, rc in casters.items():
                for s in (_MIRROR_SHIFT_SWEEP if k in _MIRROR_MOVING else (0.0,)):
                    t = rc.first(p - np.array([0.0, 0.0, s]), (0, -1, 0), 400.0)
                    if t is not None and t < best[0]:
                        best = (t, k if k not in _MIRROR_MOVING else '%s@s=%+g' % (k, s))
            nm = best[1].split('@')[0]
            parts[nm] = parts.get(nm, 0) + 1
            if worst is None or best[0] < worst[0]:
                worst = (best[0], best[1], (x, ybot, z))
    return {'how': 'vertical rays on a 1 mm XZ grid over the mirror bbox (%d rays meet the mirror): lowest mirror '
                   'point per ray, then the first other part below (IntCurvesFace; moving parts over s = -5..+25 in '
                   '2.5 mm steps; the board top plane as floor because rays can pass down an M6 bore)' % nray,
            'mirror_lowest_y': bb[1], 'mirror_lowest_height_above_board_top_mm': bb[1] - _MIRROR_BOARD_TOP_Y,
            'min_vertical_gap_mm': worst[0], 'min_gap_part': worst[1], 'min_gap_at_mirror_point': worst[2],
            'first_part_below_ray_counts': dict(sorted(parts.items()))}


def _mirror_quad(x, z0, z1, y0, y1):
    """Planar face x = const spanning z0..z1, y0..y1 (a vertical line swept along Z)."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
    poly = BRepBuilderAPI_MakePolygon(gp_Pnt(x, y0, z0), gp_Pnt(x, y1, z0), gp_Pnt(x, y1, z1), gp_Pnt(x, y0, z1), True)
    return BRepBuilderAPI_MakeFace(poly.Wire(), True).Face()


def _mirror_board_holes(sc, fr, m, foot_pts):
    from scipy.spatial import ConvexHull
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    bbd = sc['breadboard']
    pts = set()
    for f in faces(bbd):
        d = surface_info(f)
        if d['type'] == 'cylinder' and d['is_hole'] and abs(abs(d['dir'][1]) - 1) < 1e-6 and abs(d['radius'] - 2.5) < 1e-3:
            pts.add((round(d['point'][0], 3), round(d['point'][2], 3)))
    pts = sorted(pts)
    hull = ConvexHull(foot_pts)
    poly = foot_pts[hull.vertices]

    def cross2(a, b):
        return a[0] * b[1] - a[1] * b[0]

    def dist_poly(p):
        inside = all(cross2(poly[(i + 1) % len(poly)] - poly[i], p - poly[i]) >= 0 for i in range(len(poly)))
        if inside:
            return 0.0
        return min(_mirror_seg_dist(p, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))

    def rect_clear(p, r):   # distance from p to rectangle (x0,x1,z0,z1): > 0 outside, < 0 inside (depth)
        x0, x1, z0, z1 = r
        dx = max(x0 - p[0], 0, p[0] - x1)
        dz = max(z0 - p[1], 0, p[1] - z1)
        if dx == 0 and dz == 0:
            return -min(p[0] - x0, x1 - p[0], p[1] - z0, z1 - p[1])
        return math.hypot(dx, dz)
    ts = bbox(sc['top_slide'])
    slide_swept = (ts[0], ts[3], ts[2] + min(_MIRROR_SHIFTS), ts[5] + max(_MIRROR_SHIFTS))
    O_xz = np.array([fr.O[0], fr.O[2]])
    out = []
    y0, y1 = _MIRROR_BOARD_TOP_Y + 1e-3, 300.0
    for (x, z) in pts:
        p = np.array([x, z])
        dfoot = dist_poly(p)
        if dfoot > 60.0:
            continue
        e = BRepBuilderAPI_MakeEdge(gp_Pnt(x, y0, z), gp_Pnt(x, y1, z)).Edge()
        clr = {}
        for k in ('stage_fixed', 'mirror', 'condenser', 'llg', 'trap', 'evm', 'db9'):
            clr[k] = _mirror_min_dist(e, sc[k])[0]
        # moving parts: the slide moves by +s along Z, i.e. the line moves by -s: sweep the line into a face
        vf = _mirror_quad(x, z - max(_MIRROR_SHIFTS), z - min(_MIRROR_SHIFTS), y0, y1)
        for k in _MIRROR_MOVING:
            clr[k + '_over_travel'] = _mirror_min_dist(vf, sc[k])[0]
        # SPEC keep-out: 10 mm axial beyond the travel ends -> sweep the line 10 mm further each way
        vk = _mirror_quad(x, z - max(_MIRROR_SHIFTS) - 10.0, z - min(_MIRROR_SHIFTS) + 10.0, y0, y1)
        clr['top_slide_over_travel_plus_10_axial'] = _mirror_min_dist(vk, sc['top_slide'])[0]
        cb = 5.5      # assumed M6 counterbore radius (D 11 for a D 10 socket head)
        flags = {
            'axis_clear_of_stage_and_slide': min(clr['stage_fixed'], clr['top_slide_over_travel']) > 0.01,
            'counterbore_D11_clear_of_stage_and_slide': min(clr['stage_fixed'], clr['top_slide_over_travel']) >= cb,
            'counterbore_D11_clear_with_SPEC_keepout': (clr['stage_fixed'] >= cb + 3.0 and
                                                       clr['top_slide_over_travel_plus_10_axial'] >= cb + 3.0),
            'nothing_overhead_within_5.5': min(v for v in clr.values()) >= cb,
        }
        out.append({'x': x, 'z': z, 'kx': round((x + 62.7) / 25.0), 'kz': round((z + 106.8) / 25.0),
                    'dist_to_mirror_footprint_mm': dfoot, 'dist_to_origin_projection_mm': float(np.linalg.norm(p - O_xz)),
                    'under_mirror': dfoot == 0.0,
                    'stage_bbox_footprint_clearance_mm': rect_clear(p, _MIRROR_STAGE_FOOT),
                    'slide_swept_bbox_clearance_mm': rect_clear(p, slide_swept),
                    'vertical_axis_clearance_to_real_parts_mm': clr, 'flags': flags})
    out.sort(key=lambda h: (h['dist_to_mirror_footprint_mm'], h['x'], h['z']))
    return {'n_board_bores_found': len(pts), 'slide_swept_bbox_xz': slide_swept, 'footprint_hull_xz': poly,
            'how': 'bores = breadboard cylinder faces r 2.5 along Y; footprint = convex hull of the mirror mesh '
                   'nodes projected on XZ; clearances = exact distance from the vertical line through the bore '
                   '(board top to y = 300) to each part (moving parts: the line swept over the travel). Flags assume '
                   'an M6 counterbore of D 11 (radius 5.5); SPEC keep-out = 3 mm radial on stage/slide and 10 mm '
                   'axial beyond the slide travel. nothing_overhead: no part (incl. mirror, condenser, LLG) within '
                   '5.5 mm of the vertical axis anywhere above the board, i.e. a bolt and key can come from above.',
            'holes_within_60mm_of_footprint': out}


def _mirror_seg_dist(p, a, b):
    ab = b - a
    t = max(0.0, min(1.0, float((p - a) @ ab / (ab @ ab))))
    return float(np.linalg.norm(p - (a + t * ab)))


# ----------------------------------------------------------------------------------- part 5: proximity
def _mirror_condenser_axis(sc):
    """Minimal cross-topic number: condenser axis = normal of its flat face (all 3 faces are B-splines: the
    flattest face with area > 100 mm^2 by an SVD plane fit of its mesh nodes), through that face's centroid.
    Direction oriented from the flat face toward the dome."""
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    c = sc['condenser']
    best = None
    for i, f in enumerate(faces(c)):
        if area(f) < 100.0:
            continue
        P = _mirror_mesh_points(f, 0.02)
        ctr = P.mean(axis=0)
        _, sv, vt = np.linalg.svd(P - ctr, full_matrices=False)
        rms = sv[2] / math.sqrt(len(P))
        if best is None or rms < best[0]:
            best = (rms, i, f, vt[2], P)
    rms, i, f, nrm, P = best
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(f, g)
    p = np.array(g.CentreOfMass().Coord())
    allp = _mirror_mesh_points(c, 0.05)
    nrm = _mirror_unit(nrm)
    if ((allp - p) @ nrm).mean() < 0:
        nrm = -nrm
    tt = (allp - p) @ nrm
    rad = float(np.max(np.linalg.norm((P - p) - np.outer((P - p) @ nrm, nrm), axis=1)))
    face_t = {}
    for j, fj in enumerate(faces(c)):
        Pj = _mirror_mesh_points(fj, 0.05)
        tj = (Pj - p) @ nrm
        rj = np.linalg.norm((Pj - p) - np.outer(tj, nrm), axis=1)
        face_t[j] = {'t_range': [float(tj.min()), float(tj.max())], 'r_range': [float(rj.min()), float(rj.max())],
                     'area_mm2': area(fj)}
    return {'point': p, 'dir': nrm, 'radius': rad, 't_range': [float(tt.min()), float(tt.max())],
            'flat_face': i, 'flat_face_plane_rms_mm': float(rms), 'faces': face_t}


def _mirror_contact(m, other, fr, model, label):
    d, pa, pb, si = _mirror_min_dist(m, other)
    # method 2: nearest mesh-node pair (KD-tree), deflection 0.005 mm
    from scipy.spatial import cKDTree
    Pm = _mirror_mesh_points(m, 0.005)
    Po = _mirror_mesh_points(other, 0.005)
    dd, jj = cKDTree(Po).query(Pm)
    i0 = int(np.argmin(dd))
    vol = 0.0
    msol = solids(m)[0]
    for s in solids(other):
        if not _mirror_apart(bbox(m, optimal=False), bbox(s, optimal=False)):
            v, _ = _mirror_common_volume(msol, s)
            vol += v
    # point sampling: 9x9x9 grid (0.1 mm) round the midpoint + 41 points on the segment between the closest points
    mid = (np.array(pa) + np.array(pb)) / 2
    g = np.array([[i, j, k] for i in range(-4, 5) for j in range(-4, 5) for k in range(-4, 5)]) * 0.1 + mid
    seg = np.array(pa) + np.outer(np.linspace(0.0125, 0.9875, 41), np.array(pb) - np.array(pa))   # endpoints excluded
    G = np.vstack([g, seg])
    cm = model.classify(G)
    osol = solids(other)
    obb = [bbox(s, optimal=False) for s in osol]
    co = np.array([any(_mirror_in_solid(s, p, b) for s, b in zip(osol, obb)) for p in G])
    return {'with': label,
            'min_distance_mm': d, 'closest_point_on_mirror': pa, 'closest_point_on_other': pb,
            'closest_point_on_mirror_local': fr.loc(pa),
            'how': 'BRepExtrema between the shells (no inside test), per solid with bbox pruning',
            'method2_mesh_node_pairs': {'min_mm': float(dd[i0]), 'mirror_node': Pm[i0], 'other_node': Po[jj[i0]],
                                        'nodes': [int(len(Pm)), int(len(Po))], 'deflection_mm': 0.005},
            'method3_analytic_samples_projected': _mirror_sampled_distance(model, other),
            'overlap_volume_mm3': vol,
            'point_sampling': {'points': int(len(G)), 'grid': '9x9x9 at 0.1 mm round the midpoint + 41 on the '
                               'closest-point segment; mirror by the analytic model, other part by the 3-way vote',
                               'in_mirror': int((cm == 1).sum()), 'near_mirror_boundary': int((cm == -1).sum()),
                               'in_other': int(co.sum()), 'in_both': int(((cm == 1) & co).sum())}}


def _mirror_node_projection(Pm, dd, other, k=40):
    """Point sampling: the k sample points nearest to the other part's mesh, each projected exactly onto the
    other part's shells (BRepExtrema vertex-to-shell).  Minimum distance found."""
    sh = _mirror_shells(other)
    best = None
    for i in np.argsort(dd)[:k]:
        r = min_distance(_mirror_vertex(Pm[i]), sh)
        if r is not None and (best is None or r[0] < best):
            best = r[0]
    return best


def _mirror_surface_samples(model, dphi_deg=0.5, dc=0.2, dg=0.2):
    """Dense points on the mirror surface from the ANALYTIC model (cylinder r 12.7 between the paraboloid and the
    back plane, paraboloid inside r 12.7, back plane annulus), in global coordinates."""
    fr, (q, p1, p2, p0), R = model.fr, model.k, model.R
    pts = []
    for ph in np.radians(np.arange(0.0, 360.0, dphi_deg)):
        a, b = R * math.cos(ph), R * math.sin(ph)
        cs = q * R * R + p1 * a + p2 * b + p0
        for c in np.arange(cs, 0.0 + 1e-9, dc):
            pts.append((a, b, c))
    g = np.arange(-R, R + 1e-9, dg)
    A, B = np.meshgrid(g, g)
    A, B = A.ravel(), B.ravel()
    sel = np.hypot(A, B) <= R
    A, B = A[sel], B[sel]
    C = q * (A * A + B * B) + p1 * A + p2 * B + p0
    L = np.vstack([np.array(pts), np.column_stack([A, B, C]), np.column_stack([A, B, np.zeros_like(A)])])
    return fr.O + np.outer(L[:, 0], fr.u) + np.outer(L[:, 1], fr.v) + np.outer(L[:, 2], fr.n)


def _mirror_sampled_distance(model, other, k=60):
    """Second method for a mirror-to-part distance: analytic surface samples of the mirror, preselected by a
    KD-tree against the part's mesh nodes, then projected exactly onto the part's shells."""
    from scipy.spatial import cKDTree
    S = _mirror_surface_samples(model)
    Po = _mirror_mesh_points(other, 0.005)
    dd, _ = cKDTree(Po).query(S)
    return {'samples': int(len(S)), 'min_mm': _mirror_node_projection(S, dd, other, k)}


def _mirror_condenser_interface(sc, fr, m, model, ca):
    """Where the mirror sits relative to the condenser: envelope cylinder r 12.7 and a clamp annulus 12.7..15.7
    around the condenser axis over its length; boolean volumes + analytic Monte-Carlo check."""
    p, ax = ca['point'], ca['dir']
    t0, t1 = ca['t_range']
    out = {}
    for name, (r0, r1) in {'envelope_r0_to_12.7': (0.0, 12.7), 'annulus_r12.7_to_15.7': (12.7, 15.7),
                           'annulus_r12.7_to_20': (12.7, 20.0)}.items():
        ax2 = gp_Ax2(gp_Pnt(*(p + t0 * ax)), gp_Dir(*ax))
        outer = BRepPrimAPI_MakeCylinder(ax2, r1, t1 - t0).Shape()
        tool = outer if r0 == 0 else _mirror_cut(outer, BRepPrimAPI_MakeCylinder(ax2, r0, t1 - t0).Shape())
        v, sh = _mirror_common_volume(solids(m)[0], tool)
        info = {'boolean_volume_mm3': v}
        if v > 0:
            P = _mirror_mesh_points(sh, 0.02)
            tt = (P - p) @ ax
            info['mirror_t_range_mm'] = [float(tt.min()), float(tt.max())]
            w = (P - p) - np.outer(tt, ax)
            # azimuth of the intrusion about the condenser axis, measured from +Y-ish reference (global up projected)
            up = np.array([0.0, 1.0, 0.0]) - (np.array([0.0, 1.0, 0.0]) @ ax) * ax
            up = _mirror_unit(up)
            side = np.cross(ax, up)
            az = np.degrees(np.arctan2(w @ side, w @ up))
            info['azimuth_range_deg_from_up_about_axis'] = [float(az.min()), float(az.max())]
        # Monte-Carlo with the analytic model (independent of OCC booleans)
        rng = np.random.default_rng(7)
        N = 60000
        tt = t0 + (t1 - t0) * rng.random(N)
        rr = np.sqrt(r0 * r0 + (r1 * r1 - r0 * r0) * rng.random(N))
        ph = 2 * math.pi * rng.random(N)
        e1 = _mirror_unit(np.cross(ax, [0.0, 1.0, 0.0]))
        e2 = np.cross(ax, e1)
        P = p + np.outer(tt, ax) + np.outer(rr * np.cos(ph), e1) + np.outer(rr * np.sin(ph), e2)
        cl = model.classify(P, tol=0.0)
        vol_tool = math.pi * (r1 * r1 - r0 * r0) * (t1 - t0)
        frac = float((cl == 1).sum()) / N
        info['montecarlo_volume_mm3'] = frac * vol_tool
        info['montecarlo_points'] = N
        if (cl == 1).any():
            ti = tt[cl == 1]
            info['montecarlo_t_range_mm'] = [float(ti.min()), float(ti.max())]
        out[name] = info
    return out


def _mirror_line_line(p1, d1, p2, d2):
    w = p1 - p2
    a, b, c, d, e = d1 @ d1, d1 @ d2, d2 @ d2, d1 @ w, d2 @ w
    den = a * c - b * b
    t1 = (b * e - c * d) / den
    t2 = (a * e - b * d) / den
    q1, q2 = p1 + t1 * d1, p2 + t2 * d2
    return float(np.linalg.norm(q1 - q2)), q1, q2, t1, t2


# ----------------------------------------------------------------------------------- part 6: hex key
def _mirror_hexkey(sc, fr, holes, casters, R=3.0, L=80.0):
    out = []
    for h in holes:
        if not h['class'].startswith('#4-40'):
            continue
        a0, b0 = h['centre_local_ab']
        col = fr.to_global(_mirror_cyl_local(a0, b0, R, 0.0, L))
        blockers = []
        for k, s, name in _mirror_keys_shifts(_MIRROR_OBSTACLES, sweep=True):
            sh = moved(sc[k], dz=s) if s else sc[k]
            hits = _mirror_common_parts(col, sh)
            if hits:
                lo = min(bbox(fr.to_local(x), optimal=True)[2] for _, _, x in hits)
                blockers.append({'part': name, 'volume_mm3': sum(v for _, v, _ in hits), 'c_from_mm': lo})
        # method 2: 9 rays (axis + 8 on r = 3) over the travel
        rays_min = None
        for j in range(9):
            da = (0.0, 0.0) if j == 0 else (R * math.cos(j * math.pi / 4), R * math.sin(j * math.pi / 4))
            pg = fr.glob([a0 + da[0], b0 + da[1], 0.0])
            for k, rc in casters.items():
                for s in (_MIRROR_SHIFT_SWEEP if k in _MIRROR_MOVING else (0.0,)):
                    t = rc.first(pg - np.array([0.0, 0.0, s]), fr.n, 300.0)
                    if t is not None and (rays_min is None or t < rays_min[0]):
                        rays_min = (t, k if k not in _MIRROR_MOVING else '%s@s=%+g' % (k, s))
        out.append({'hole_angle_deg': h['angle_deg'], 'axis_point_global': h['centre_on_back_plane_global'],
                    'axis_dir_global': fr.n,
                    'column': 'D 6.0 (r 3.0), c 0..%.0f along n, moving parts at s = -5..+25 (2.5 mm steps)' % L,
                    'free_to_80mm': not blockers, 'boolean_blockers': blockers,
                    'rays_first_hit_c_mm': rays_min[0] if rays_min else None,
                    'rays_first_hit_part': rays_min[1] if rays_min else None})
    return out


# ----------------------------------------------------------------------------------- main
def measure_topic_mirror(sc, timing=None):
    """timing: optional dict that receives per-section run times (kept out of the result for determinism)."""
    tim = {}
    t0 = time.time()
    m, F, info, back, body, bores, fr, axis_d, off = _mirror_body(sc)
    name = sc.names('mirror')[0]
    res = {'topic': 'mirror', 'label': sc.doc.obj[name]['label'], 'object': name,
           'frame_convention': 'mount frame: origin O = centre dowel axis on the back plane; n = outward normal of the '
                               'back plane (away from the body); u = toward the outer dowel; v = n x u; local '
                               'coordinates (a, b, c) = ((p-O).u, (p-O).v, (p-O).n); angles atan2(b, a) = CCW as '
                               'seen from behind (viewer on +n looking along -n)'}
    mesh = _mirror_mesh_points(m, 0.05)
    ml = np.array([fr.loc(p) for p in mesh])
    bb = bbox(m)
    counts = {}
    for d in info:
        counts[d['type']] = counts.get(d['type'], 0) + 1
    back_edges = _mirror_edges_local(F[back], fr)
    uniq = []
    for e in back_edges:
        key = (e['type'], tuple(np.round(e.get('centre_local', (0, 0, 0)), 4)), round(e.get('radius', 0), 4))
        if key not in [u_[0] for u_ in uniq]:
            uniq.append((key, e))
    res['body'] = {
        'n_solids': 1, 'n_faces': len(F), 'face_types': counts, 'volume_mm3': volume(m), 'area_mm2': area(m),
        'bbox_global': {'x': [bb[0], bb[3]], 'y': [bb[1], bb[4]], 'z': [bb[2], bb[5]]},
        'bbox_local_abc': {'a': [float(ml[:, 0].min()), float(ml[:, 0].max())],
                           'b': [float(ml[:, 1].min()), float(ml[:, 1].max())],
                           'c': [float(ml[:, 2].min()), float(ml[:, 2].max())]},
        'composition': {
            'cylinder_body': '%d coaxial fragments of one cylinder r 12.700 (faces %s...)' % (len(body), body[:4]),
            'back_flat': 'face %d (plane)' % back,
            'reflective_surface': 'B-spline faces 1 and 72 (paraboloid, see reflective_surface)',
            'rim_bevel': 'B-spline ruled faces 0 and 73: a 0.05-0.25 mm bevel between paraboloid and cylinder',
            'other_flats': 'only the bottoms of the recess and of the two dowel holes (no side flats)',
            'chamfers': 'none on the back edge or on bore mouths; only the front rim bevel',
            'side_holes': 'none (no bore except the 6 axial ones in the back)'},
        'cylinder': {'how': 'cylinder faces r = 12.7, is_hole False, all coaxial',
                     'diameter_mm': 2 * info[body[0]]['radius'], 'axis_dir_global': axis_d,
                     'axis_point_global': fr.O, 'centre_dowel_offset_from_axis_mm': off,
                     'axis_angle_to_back_normal_deg': math.degrees(math.acos(min(1.0, float(axis_d @ fr.n))))},
        'back_plane': {'face': back, 'how': 'largest planar face, surface_info normal (out of material)',
                       'point_global': fr.O, 'outward_normal_global': fr.n, 'area_mm2': info[back]['area'],
                       'outline': 'outer circle D 25.400 centred on the body axis (= O); inner boundaries: the recess '
                                  'D 12.700, the outer dowel D 3.188, three tapped holes D 2.261, three dimples D 0.800',
                       'boundary_circles_local': [e for _, e in uniq]},
        'other_planar_faces': [{'face': i, 'c_local': fr.loc(info[i]['point'])[2], 'area_mm2': info[i]['area']}
                               for i, d in enumerate(info) if d['type'] == 'plane' and i != back],
    }
    lens_ = {}
    for nm, (a, b) in {'+u (thin side, toward the outer dowel)': (12.7, 0), '-u (thick side)': (-12.7, 0),
                       '+v': (0, 12.7), '-v': (0, -12.7)}.items():
        sel = ml[(np.abs(ml[:, 0] - a) < 0.15) & (np.abs(ml[:, 1] - b) < 0.15)]
        lens_[nm] = float(-sel[:, 2].min()) if len(sel) else None
    res['body']['cylinder']['side_length_below_back_plane_mm'] = lens_
    refl, fitpts, fitk = _mirror_reflective(m, F, info, fr, fr.O)
    res['reflective_surface'] = refl
    holes, dimples = _mirror_holes(m, F, info, fr, bores)
    res['holes'] = holes
    res['dimples'] = dimples
    model = _MirrorAnalytic(fr, fitk, [h for h in holes])
    tapped = sorted([h for h in holes if h['class'].startswith('#4-40')], key=lambda h: h['angle_deg'])
    dowel = [h for h in holes if h['class'].startswith('dowel')]
    res['bolt_circle'] = {
        'tapped_radii_mm': [h['bolt_circle_radius_mm'] for h in tapped],
        'tapped_angles_deg': [h['angle_deg'] for h in tapped],
        'outer_dowel_radius_mm': [h['bolt_circle_radius_mm'] for h in dowel if h['class'] == 'dowel (outer)'],
        'convention': 'origin = centre dowel axis on the back plane; 0 deg = toward the outer dowel; positive = '
                      'counter-clockwise as seen from behind (viewer on +n looking along -n), i.e. right-handed about n',
        'pairwise_spacing_mm': [float(np.linalg.norm(np.array(tapped[i]['centre_local_ab']) -
                                                     np.array(tapped[(i + 1) % 3]['centre_local_ab']))) for i in range(3)],
        'dimple_angles_deg': [d['angle_deg'] for d in dimples],
    }
    res['mount_frame'] = {
        'origin_global': fr.O, 'n': fr.n, 'u': fr.u, 'v': fr.v,
        'n_angles_to_global_axes_deg': [math.degrees(math.acos(max(-1, min(1, x)))) for x in fr.n],
        'u_angles_to_global_axes_deg': [math.degrees(math.acos(max(-1, min(1, x)))) for x in fr.u],
        'v_angles_to_global_axes_deg': [math.degrees(math.acos(max(-1, min(1, x)))) for x in fr.v],
        'n_elevation_above_horizontal_deg': math.degrees(math.asin(fr.n[1])),
        'n_azimuth_in_XZ_from_+Z_toward_+X_deg': math.degrees(math.atan2(fr.n[0], fr.n[2])),
        'u_elevation_above_horizontal_deg': math.degrees(math.asin(fr.u[1])),
        'origin_height_above_board_top_mm': fr.O[1] - _MIRROR_BOARD_TOP_Y,
        'board_top_y_from_cad': bbox(sc['breadboard'])[4],
    }
    tim['body'] = time.time() - t0
    # ---- optics cross-check (minimal, cross-topic)
    ca = _mirror_condenser_axis(sc)
    A = np.array(refl['aperture_centre']['global'])
    rdir = np.array(refl['optical_axes']['focus_side_dir_global_reflection_law'])
    dl, q1, q2, t1_, t2_ = _mirror_line_line(A, rdir, ca['point'], ca['dir'])
    Fg = np.array(refl['fit_paraboloid_axis_parallel_n']['focus_global'])
    wF = Fg - ca['point']
    dz, qz1, qz2, tz1, tz2 = _mirror_line_line(A, -fr.n, np.zeros(3), np.array([0.0, 0.0, 1.0]))
    res['optics_crosscheck'] = {
        'condenser_axis_minimal': {'point_flat_face_centroid': ca['point'], 'dir_flat_to_dome': ca['dir'],
                                   'outer_radius': ca['radius'], 't_range_mm': ca['t_range'],
                                   'flat_face_plane_fit_rms_mm': ca['flat_face_plane_rms_mm'],
                                   'faces_t_r_ranges': ca['faces'],
                                   'how': 'SVD plane fit of the flattest condenser face; cross-check only (topic condenser_llg)'},
        'angle_focus_side_ray_vs_condenser_axis_deg': math.degrees(math.acos(min(1.0, abs(float(rdir @ ca['dir']))))),
        'focus_side_ray_to_condenser_axis_min_distance_mm': dl,
        'fit_focus_t_on_condenser_axis_mm': float(wF @ ca['dir']),
        'fit_focus_distance_from_condenser_axis_mm': float(np.linalg.norm(wF - (wF @ ca['dir']) * ca['dir'])),
        'aperture_centre_t_on_condenser_axis_mm': float((A - ca['point']) @ ca['dir']),
        'collimated_axis_closest_approach_to_global_Z_axis_mm': dz,
        'collimated_axis_point_nearest_Z_axis_global': qz1,
        'collimated_axis_angle_to_global_Z_deg': math.degrees(math.acos(abs(float(fr.n[2])))),
    }
    # ---- proximity
    t1 = time.time()
    prox = {'condenser': _mirror_contact(m, sc['condenser'], fr, model, 'condenser')}
    cp = np.array(prox['condenser']['closest_point_on_other'])
    w = cp - ca['point']
    tcp = float(w @ ca['dir'])
    prox['condenser']['closest_point_on_condenser_cyl_coords'] = {
        't_mm_from_flat_face_toward_dome': tcp,
        'r_mm_from_axis': float(np.linalg.norm(w - tcp * ca['dir'])),
        'condenser_t_range_mm': ca['t_range']}
    prox['condenser']['condenser_face_of_closest_point'] = min(
        ((min_distance(_mirror_vertex(cp), f)[0], j) for j, f in enumerate(faces(sc['condenser']))))[1]
    prox['condenser']['mirror_region_of_closest_point'] = _mirror_region(model, fr, prox['condenser']['closest_point_on_mirror'])
    prox['condenser_interface'] = _mirror_condenser_interface(sc, fr, m, model, ca)
    for k in ('lens_b', 'lens_a'):
        for s in _MIRROR_SHIFTS:
            sh = moved(sc[k], dz=s) if s else sc[k]
            d, pa, pb, si = _mirror_min_dist(m, sh)
            e = {'min_distance_mm': d, 'closest_point_on_mirror': pa, 'closest_point_on_lens': pb,
                 'closest_point_on_mirror_local': fr.loc(pa),
                 'mirror_region': _mirror_region(model, fr, pa)}
            if k == 'lens_b' and s == min(_MIRROR_SHIFTS):
                e['overlap_volume_mm3'] = _mirror_common_volume(solids(m)[0], solids(sh)[0])[0]
            prox['%s@s=%+g' % (k, s)] = e
    # lens_b over the whole travel (1 mm steps near -5)
    best = None
    for s in [-5.0 + 0.5 * j for j in range(11)]:
        d = _mirror_min_dist(m, moved(sc['lens_b'], dz=s))[0]
        if best is None or d < best[0]:
            best = (d, s)
    prox['lens_b_min_over_s_-5_to_0'] = {'min_distance_mm': best[0], 'at_s': best[1]}
    for k in ('llg', 'top_slide', 'stage_fixed', 'trap', 'evm', 'spreader', 'db9', 'breadboard'):
        d, pa, pb, si = _mirror_min_dist(m, sc[k])
        prox[k] = {'min_distance_mm': d, 'closest_point_on_mirror': pa, 'closest_point_on_other': pb, 'solid_index': si}
    prox['note'] = ('distances are shell-to-shell (BRepExtrema), per solid with bbox pruning; the solid-to-solid call '
                    'gave false 0.000 for top_slide and stage_fixed (classifier artefact, see mirror.md)')
    res['proximity'] = prox
    tim['proximity'] = time.time() - t1
    # ---- room
    t1 = time.time()
    casters = {k: _MirrorRayCaster(sc[k]) for k in ('condenser', 'llg', 'lens_b', 'lens_a', 'top_slide',
                                                    'stage_fixed', 'evm', 'trap', 'breadboard', 'db9')}
    tim['casters'] = time.time() - t1
    room = {'behind_boolean': _mirror_room_behind(sc, fr)}
    tim['behind'] = time.time() - t1
    room['behind_rays_R12.7'] = _mirror_room_behind_rays(sc, fr, casters)
    tim['behind_rays'] = time.time() - t1
    cmin = float(ml[:, 2].min())
    room['sideways_swept_footprint'] = _mirror_room_sideways(
        sc, fr, {'behind_back_plane_c0_to_20': (0.0, 20.0), 'beside_body_c%.3f_to_0' % cmin: (cmin, 0.0)})
    room['notes'] = [
        'behind_boolean: corridor = cylinder of radius R on the body axis from c = 0 (back plane) to c = 300 along n; '
        'first_contact_c = smallest c of (corridor AND part), exact bbox of the boolean result. Parts not listed '
        'are not met within 300 mm.',
        'sideways_swept_footprint: travel of the D 25.4 body footprint (prism over the c slab) along the direction '
        'until it touches the part; mesh-node minimum (0.01 mm deflection) of (slab box minus body cylinder) AND part.',
        'the plossl holder (not yet designed) rides with the slide on the -u side; it is not in these numbers.']
    res['room'] = room
    tim['sideways'] = time.time() - t1
    t1 = time.time()
    res['below'] = _mirror_below(sc, fr, m, {k: casters[k] for k in ('breadboard', 'stage_fixed', 'top_slide',
                                                                     'condenser', 'llg', 'evm', 'trap', 'db9')})
    tim['below'] = time.time() - t1
    t1 = time.time()
    res['breadboard_holes'] = _mirror_board_holes(sc, fr, m, mesh[:, [0, 2]])
    tim['board'] = time.time() - t1
    t1 = time.time()
    res['hex_key_access'] = _mirror_hexkey(sc, fr, holes, casters)
    tim['hexkey'] = time.time() - t1
    # ---- second, independent derivations of the numbers the design hinges on
    sec = {}
    Pb = _mirror_mesh_points(F[back], 0.01)
    ctr = Pb.mean(axis=0)
    _, sv, vt = np.linalg.svd(Pb - ctr, full_matrices=False)
    nsvd = _mirror_unit(vt[2]) * (1 if vt[2] @ fr.n > 0 else -1)
    sec['back_normal_svd_of_mesh_nodes'] = {
        'normal': nsvd, 'angle_to_face_normal_deg': math.degrees(math.acos(min(1.0, float(nsvd @ fr.n)))),
        'plane_rms_mm': float(sv[2] / math.sqrt(len(Pb))), 'origin_offset_from_svd_plane_mm': float((fr.O - ctr) @ nsvd),
        'angle_body_axis_to_face_normal_deg': res['body']['cylinder']['axis_angle_to_back_normal_deg']}
    devs = []
    for h in holes:
        if abs(h['mouth_c_mm']) > 1e-3:
            continue
        r = h['modelled_diameter_mm'] / 2
        cands = [e for e in res['body']['back_plane']['boundary_circles_local'] if abs(e['radius'] - r) < 1e-3]
        dmin = min(float(np.linalg.norm(np.array(e['centre_local'][:2]) - np.array(h['centre_local_ab']))) for e in cands)
        devs.append(dmin)
    sec['hole_centres_from_back_face_edge_circles_vs_bore_axes_max_dev_mm'] = max(devs)
    from scipy.spatial import cKDTree
    lb = moved(sc['lens_b'], dz=-5.0)
    Pm = _mirror_mesh_points(m, 0.005)
    Pl = _mirror_mesh_points(lb, 0.005)
    dd, jj = cKDTree(Pl).query(Pm)
    sec['lens_b@s=-5_mesh_node_pairs_min_mm'] = float(dd.min())
    sec['lens_b@s=-5_analytic_samples_projected'] = _mirror_sampled_distance(model, lb)
    sec['note'] = ('mesh-node pairs overestimate where the contact is on the mirror cylinder (few nodes along it); '
                   'the analytic-sample projection (0.5 deg x 0.2 mm on the cylinder, 0.2 mm grid on paraboloid and '
                   'back plane) is the independent check of the exact BRepExtrema value')
    sec['origin_height_using_cad_board_top_mm'] = fr.O[1] - res['mount_frame']['board_top_y_from_cad']
    res['second_method_checks'] = sec
    # ---- SPEC checks
    sp = []
    sp.append({'claim': 'three #4-40 holes on bolt circle R = 9.525', 'cad': [h['bolt_circle_radius_mm'] for h in tapped],
               'agrees': all(abs(h['bolt_circle_radius_mm'] - 9.525) < 1e-3 for h in tapped)})
    sp.append({'claim': 'equilateral', 'cad': res['bolt_circle']['pairwise_spacing_mm'],
               'agrees': max(res['bolt_circle']['pairwise_spacing_mm']) - min(res['bolt_circle']['pairwise_spacing_mm']) < 1e-3})
    sp.append({'claim': 'tapped holes at 60/180/300 deg (outer dowel 0 deg)', 'cad': res['bolt_circle']['tapped_angles_deg'],
               'agrees': all(abs(a - b) < 0.01 for a, b in zip(res['bolt_circle']['tapped_angles_deg'], (60, 180, 300)))})
    sp.append({'claim': 'dowel holes 3.2 mm', 'cad': [h['modelled_diameter_mm'] for h in dowel],
               'agrees': all(abs(h['modelled_diameter_mm'] - 3.2) < 1e-3 for h in dowel),
               'note': 'modelled 3.188 mm (0.1255 in); a 1/8 in pin is 3.175 mm; SPEC 3.2 mm'})
    sp.append({'claim': 'two dowels: centre + outer, outer at 0 deg',
               'cad': [[h['class'], h['angle_deg'], h['bolt_circle_radius_mm']] for h in dowel],
               'agrees': len(dowel) == 2 and any(h['class'] == 'dowel (outer)' and abs(h['bolt_circle_radius_mm'] - 9.525) < 1e-3
                                                 for h in dowel)})
    sp.append({'claim': 'mirror body touches the condenser barrel on the downstream half',
               'cad': prox['condenser']['min_distance_mm'], 'agrees': prox['condenser']['min_distance_mm'] < 0.01,
               'note': 'closest points: mirror reflective surface near its thin rim <-> condenser dome face'})
    sp.append({'claim': 'mirror body within 1.2 mm of the lens glass at s = -5',
               'cad': prox['lens_b@s=-5']['min_distance_mm'], 'agrees': prox['lens_b@s=-5']['min_distance_mm'] <= 1.2})
    sp.append({'claim': 'parabolic mirror MPD139-P01 (75 mm)', 'cad': refl['optical_axes']['reflected_focal_length_mm'],
               'agrees': abs(refl['optical_axes']['reflected_focal_length_mm'] - 75.0) < 0.05,
               'note': 'CAD reflected focal length 76.200 mm = 3.000 in; parent focal length 38.100 mm'})
    res['spec_checks'] = sp
    tim['total'] = time.time() - t0
    if timing is not None:
        timing.update(tim)
    return res


def _mirror_vertex(p):
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    return BRepBuilderAPI_MakeVertex(gp_Pnt(*p)).Vertex()


def _mirror_region(model, fr, p):
    a, b, c = fr.loc(p)
    q, p1, p2, p0 = model.k
    cs = q * (a * a + b * b) + p1 * a + p2 * b + p0
    r = math.hypot(a, b)
    if abs(c - cs) < 2e-3 and r <= 12.7 + 1e-3:
        return 'reflective surface (a %.3f, b %.3f, r %.3f from the body axis)' % (a, b, r)
    if abs(r - 12.7) < 2e-3:
        return 'cylindrical body (a %.3f, b %.3f, c %.3f)' % (a, b, c)
    if abs(c) < 2e-3:
        return 'back plane'
    return 'other (a %.3f, b %.3f, c %.3f, r %.3f, paraboloid c %.3f)' % (a, b, c, r, cs)


def _mirror_polylines(shape, n=40):
    out = []
    for e in subshapes(shape, TopAbs_EDGE):
        c = BRepAdaptor_Curve(TopoDS.Edge_s(e))
        t0, t1 = c.FirstParameter(), c.LastParameter()
        out.append(np.array([c.Value(t0 + (t1 - t0) * i / n).Coord() for i in range(n + 1)]))
    return out


def _mirror_section_local(shape_local, c):
    b = bbox(shape_local, optimal=False)
    if not (b[2] <= c <= b[5]):
        return []
    try:
        return _mirror_polylines(section(shape_local, (0.0, 0.0, c), (0.0, 0.0, 1.0)))
    except RuntimeError:
        return []


def _mirror_plots(sc, res, outdir):
    """PNG sanity plots (CLI only)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    os.makedirs(outdir, exist_ok=True)
    m, F, info, back, body, bores, fr, axis_d, off = _mirror_body(sc)
    th = np.linspace(0, 2 * np.pi, 361)
    files = []
    # 1 back plane seen from behind
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(12.7 * np.cos(th), 12.7 * np.sin(th), 'k-', lw=1.5)
    for h in res['holes']:
        a0, b0 = h['centre_local_ab']
        r = h['modelled_diameter_mm'] / 2
        col = 'tab:red' if h['class'].startswith('#4-40') else ('tab:blue' if h['class'].startswith('dowel') else 'tab:gray')
        ax.plot(a0 + r * np.cos(th), b0 + r * np.sin(th), '-', color=col)
        if not h['class'].startswith('central'):
            angs = 'origin' if h['angle_deg'] is None else '%.2f deg' % h['angle_deg']
            ax.annotate('%s\n%s, R %.3f\nD %.3f, %.3f deep' % (h['class'].split(' (')[0], angs,
                        h['bolt_circle_radius_mm'], h['modelled_diameter_mm'], h['deepest_point_depth_mm']),
                        (a0, b0), xytext=(a0 * 1.35 + 0.5, b0 * 1.35 + (2.5 if b0 >= 0 else -3.5)), fontsize=7,
                        arrowprops=dict(arrowstyle='-', lw=0.5))
    for d in res['dimples']:
        a0, b0 = d['centre_local_ab']
        ax.plot(a0 + 0.4 * np.cos(th), b0 + 0.4 * np.sin(th), 'g-')
        ax.annotate('dimple %.2f deg' % d['angle_deg'], (a0, b0), xytext=(a0 - 9, b0 + (1.5 if b0 > 0 else -2)), fontsize=6, color='g')
    ax.plot(9.525 * np.cos(th), 9.525 * np.sin(th), ':', color='0.6', lw=0.8)
    ax.annotate('', (16, 0), (0, 0), arrowprops=dict(arrowstyle='->', color='m'))
    ax.text(16.2, 0.3, '+u (0 deg)', color='m', fontsize=8)
    ax.annotate('', (0, 16), (0, 0), arrowprops=dict(arrowstyle='->', color='m'))
    ax.text(0.3, 16.2, '+v', color='m', fontsize=8)
    ax.set_aspect('equal')
    ax.set_xlim(-22, 24)
    ax.set_ylim(-22, 22)
    ax.grid(alpha=0.3)
    ax.set_xlabel('a = (p-O).u  [mm]')
    ax.set_ylabel('b = (p-O).v  [mm]')
    ax.set_title('Mirror back plane seen from BEHIND (n toward the viewer)\nO = centre dowel; angles CCW from +u', fontsize=9)
    p = os.path.join(outdir, 'mirror_back_plane.png')
    fig.savefig(p, dpi=130, bbox_inches='tight')
    plt.close(fig)
    files.append(p)
    # 2 profile in the plane b = 0 (normal v through O), local (a, c)
    fig, ax = plt.subplots(figsize=(9, 7))

    def sec_b0(shape, **kw):
        loc = fr.to_local(shape)
        bb_ = bbox(loc, optimal=False)
        if not (bb_[1] <= 0 <= bb_[4]):
            return
        for pl in _mirror_polylines(section(loc, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0))):
            ax.plot(pl[:, 0], pl[:, 2], **kw)
    sec_b0(m, color='k', lw=1.2)
    sec_b0(sc['condenser'], color='tab:orange', lw=1)
    sec_b0(sc['llg'], color='tab:brown', lw=1)
    for s, ls in ((-5.0, '--'), (0.0, '-'), (25.0, ':')):
        sec_b0(moved(sc['lens_b'], dz=s), color='tab:blue', lw=0.8, ls=ls)
        sec_b0(moved(sc['lens_a'], dz=s), color='tab:cyan', lw=0.8, ls=ls)
    A = res['reflective_surface']['aperture_centre']['local']
    ax.plot([A[0], A[0]], [A[2], A[2] - 40], 'r-', lw=0.8)
    ax.plot([A[0], A[0] + 60], [A[2], A[2]], 'r-', lw=0.8)
    ax.text(A[0] + 1, A[2] - 38, 'collimated axis (-n)', color='r', fontsize=7)
    ax.text(A[0] + 30, A[2] + 1, 'to focus (+u), RFL 76.2', color='r', fontsize=7)
    ax.axhline(0, color='0.5', lw=0.5)
    ax.set_aspect('equal')
    ax.set_xlim(-45, 65)
    ax.set_ylim(-55, 45)
    ax.grid(alpha=0.3)
    ax.set_xlabel('a (along u) [mm]')
    ax.set_ylabel('c (along n, + = behind the back plane) [mm]')
    ax.set_title('Section b = 0 (plane through O, normal v). black mirror, orange condenser, brown LLG,\n'
                 'blue lens_b / cyan lens_a at s = -5 (dashed), 0 (solid), +25 (dotted)', fontsize=9)
    p = os.path.join(outdir, 'mirror_profile_b0.png')
    fig.savefig(p, dpi=130, bbox_inches='tight')
    plt.close(fig)
    files.append(p)
    # 3 top view XZ with board holes
    fig, ax = plt.subplots(figsize=(9, 8))
    hull = np.array(res['breadboard_holes']['footprint_hull_xz'])
    ax.fill(hull[:, 0], hull[:, 1], color='0.7', alpha=0.6, label='mirror footprint')
    for key, col in (('condenser', 'tab:orange'), ('lens_b', 'tab:blue')):
        P = _mirror_mesh_points(sc[key], 0.2)[:, [0, 2]]
        from scipy.spatial import ConvexHull
        hh = P[ConvexHull(P).vertices]
        ax.fill(hh[:, 0], hh[:, 1], color=col, alpha=0.3, label=key + ' (s = 0)')
    llg = _mirror_mesh_points(sc['llg'], 0.2)
    llg = llg[llg[:, 0] < 130]
    ax.plot(llg[:, 0], llg[:, 2], '.', ms=1, color='tab:brown', label='llg')
    x0, x1, z0, z1 = _MIRROR_STAGE_FOOT
    ax.plot([x0, x1, x1, x0, x0], [z0, z0, z1, z1, z0], 'k--', lw=0.8, label='stage_fixed bbox')
    x0, x1, z0, z1 = res['breadboard_holes']['slide_swept_bbox_xz']
    ax.plot([x0, x1, x1, x0, x0], [z0, z0, z1, z1, z0], 'm--', lw=0.8, label='top_slide bbox swept')
    for h in res['breadboard_holes']['holes_within_60mm_of_footprint']:
        f = h['flags']
        col = 'tab:green' if f['counterbore_D11_clear_with_SPEC_keepout'] else ('gold' if f['axis_clear_of_stage_and_slide'] else 'tab:red')
        ax.plot(h['x'], h['z'], 'o', color=col, ms=7, mfc='none' if not f['nothing_overhead_within_5.5'] else col)
        ax.text(h['x'] + 1.2, h['z'] + 1.2, '(%d,%d)' % (h['kx'], h['kz']), fontsize=6)
    O = res['mount_frame']['origin_global']
    ax.plot(O[0], O[2], 'k+', ms=10)
    ax.set_aspect('equal')
    ax.set_xlim(-60, 110)
    ax.set_ylim(-110, 70)
    ax.grid(alpha=0.3)
    ax.set_xlabel('x [mm]')
    ax.set_ylabel('z [mm]')
    ax.legend(fontsize=7, loc='lower left')
    ax.set_title('Top view (XZ). Board M6 holes within 60 mm of the mirror footprint: green = D11 counterbore clear '
                 'with SPEC keep-out,\ngold = axis clear only, red = blocked by stage/slide; filled = nothing overhead '
                 'within 5.5 mm. + = origin O', fontsize=8)
    p = os.path.join(outdir, 'mirror_board_holes_xz.png')
    fig.savefig(p, dpi=130, bbox_inches='tight')
    plt.close(fig)
    files.append(p)
    # 4 slices behind the back plane
    keys = [('condenser', 0.0, 'tab:orange', '-'), ('llg', 0.0, 'tab:brown', '-'), ('stage_fixed', 0.0, 'k', '-'),
            ('breadboard', 0.0, '0.5', '-')]
    for s, ls in ((-5.0, '--'), (0.0, '-'), (25.0, ':')):
        keys += [('lens_b', s, 'tab:blue', ls), ('lens_a', s, 'tab:cyan', ls), ('top_slide', s, 'm', ls)]
    loc = {(k, s): _mirror_shifted_local(fr, sc, k, s) for k, s, _, _ in keys}
    fig, axs = plt.subplots(2, 2, figsize=(11, 11))
    for axx, c in zip(axs.flat, (0.0, 10.0, 20.0, 40.0)):
        axx.plot(12.7 * np.cos(th), 12.7 * np.sin(th), 'k-', lw=1.5)
        for h in res['holes']:
            if h['class'].startswith('#4-40'):
                a0, b0 = h['centre_local_ab']
                axx.plot(a0 + 3 * np.cos(th), b0 + 3 * np.sin(th), 'r-', lw=0.6)
        for k, s, col, ls in keys:
            for pl in _mirror_section_local(loc[(k, s)], c):
                axx.plot(pl[:, 0], pl[:, 1], color=col, ls=ls, lw=0.8)
        axx.set_aspect('equal')
        axx.set_xlim(-60, 60)
        axx.set_ylim(-70, 50)
        axx.grid(alpha=0.3)
        axx.set_title('slice c = %.0f mm behind the back plane' % c, fontsize=9)
        axx.set_xlabel('a (u) [mm]')
        axx.set_ylabel('b (v) [mm]')
    fig.suptitle('Obstacles behind the mirror, seen from behind. black circle = mirror outline, red = D6 hex-key '
                 'columns;\nblue lens_b, cyan lens_a, magenta top_slide at s = -5 (dashed) / 0 (solid) / +25 (dotted); '
                 'black stage, grey board, orange condenser, brown LLG', fontsize=9)
    p = os.path.join(outdir, 'mirror_slices_behind.png')
    fig.savefig(p, dpi=120, bbox_inches='tight')
    plt.close(fig)
    files.append(p)
    return files


def _mirror_jsonable(x):
    if isinstance(x, dict):
        return {str(k): _mirror_jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_mirror_jsonable(v) for v in x]
    if isinstance(x, np.ndarray):
        return [_mirror_jsonable(v) for v in x.tolist()]
    if isinstance(x, (bool, np.bool_)):
        return bool(x)
    if isinstance(x, (int, np.integer)):
        return int(x)
    if isinstance(x, (float, np.floating)):
        if math.isinf(x) or math.isnan(x):
            return None
        return _mirror_r(float(x))
    return x


def _mirror_main(argv):
    sc = Scene(_MIRROR_FCSTD, _MIRROR_CACHE)
    timing = {}
    res = measure_topic_mirror(sc, timing)
    print('timing', {k: round(v, 1) for k, v in timing.items()})
    sys.stdout.flush()
    out = _mirror_jsonable(res)
    os.makedirs(os.path.join(_MIRROR_ROOT, 'measure'), exist_ok=True)
    path = os.path.join(_MIRROR_ROOT, 'measure', 'mirror.json')
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(out, f, indent=1)
    print('wrote', path)
    sys.stdout.flush()
    if '--no-plots' not in argv:
        t = time.time()
        for p in _mirror_plots(sc, out, os.path.join(_MIRROR_ROOT, 'measure', 'plots')):
            print('plot', p)
        print('plots %.1f s' % (time.time() - t))

# ====================================================================================================================
# MODULE measure_condenser_llg.py - measurement topic condenser_llg
# ====================================================================================================================
"""measure_condenser_llg.py - measure the aspheric condenser (TL ACL25416U-A) and the liquid light guide
(TL LLG03-4H003) and the room around them, for the optics block (condenser clamp + LLG mount).

measure(sc) -> dict (JSON-serialisable, deterministic); CLI:
    python -I dev\\measure_condenser_llg.py      -> measure\\condenser_llg.json (+ plots under measure\\plots)

Conventions used in the output (all global frame, mm):
  a   condenser optical axis, unit, pointing DOWNSTREAM (from the LLG toward the mirror)
  t   axial coordinate along a, t = 0 at the RIM PLANE of the LLG-side face (= upstream end of the edge cylinder)
  b   unit vector perpendicular to a, closest to global +Y ;  c = a x b
  phi azimuth around a: 0 deg = +b (up), 90 deg = +c, 180 deg = down, 270 deg = -c
  d   LLG axis, unit, pointing from the LLG tip REARWARD (away from the condenser)
  s   axial coordinate along d, s = 0 at the LLG tip (emitting end face)
Only standard library, OCP and fcstd_scene are used (no numpy), so the function can go into the final script.
Private helpers carry the prefix _condenser_llg_.
"""



_condenser_llg_FCSTD = r'C:\Users\Ryan\Downloads\DLP Scope - Minmal layout for Flexture design - DLP heat spreader - DB9.FCStd'
_condenser_llg_CACHE = r'C:\Users\Ryan\Downloads\DLP Scope Fixtures\cache\real'
_condenser_llg_OUT = r'C:\Users\Ryan\Downloads\DLP Scope Fixtures\measure'

_condenser_llg_BOARD_TOP_SPEC = -89.30
_condenser_llg_STAGE_FOOT = (-70.2, 19.8, -174.8, 48.2)      # x0, x1, z0, z1 of 'stage_fixed' (lead's bbox)
_condenser_llg_SHIFTS = (-5.0, 0.0, 25.0)
_condenser_llg_OBSTACLES = ('mirror', 'lens_a', 'lens_b', 'top_slide', 'stage_fixed', 'evm', 'trap',
                            'breadboard', 'db9', 'spreader')
_condenser_llg_MOVING = ('top_slide', 'lens_a', 'lens_b')


# ------------------------------------------------------------------ small vector / linear algebra
def _condenser_llg_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _condenser_llg_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _condenser_llg_mul(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def _condenser_llg_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _condenser_llg_cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _condenser_llg_norm(a):
    return math.sqrt(_condenser_llg_dot(a, a))


def _condenser_llg_unit(a):
    n = _condenser_llg_norm(a)
    return (a[0] / n, a[1] / n, a[2] / n)


def _condenser_llg_angle_deg(u, v):
    c = max(-1.0, min(1.0, _condenser_llg_dot(_condenser_llg_unit(u), _condenser_llg_unit(v))))
    # robust for tiny angles
    s = _condenser_llg_norm(_condenser_llg_cross(_condenser_llg_unit(u), _condenser_llg_unit(v)))
    return math.degrees(math.atan2(s, c))


def _condenser_llg_line_dist(p, o, u):
    """distance of point p from the line (o, unit u)"""
    w = _condenser_llg_sub(p, o)
    return _condenser_llg_norm(_condenser_llg_sub(w, _condenser_llg_mul(u, _condenser_llg_dot(w, u))))


def _condenser_llg_solve(A, y):
    """Gaussian elimination with partial pivoting, small dense systems."""
    n = len(y)
    M = [list(A[i]) + [y[i]] for i in range(n)]
    for k in range(n):
        piv = max(range(k, n), key=lambda i: abs(M[i][k]))
        M[k], M[piv] = M[piv], M[k]
        for i in range(k + 1, n):
            f = M[i][k] / M[k][k]
            for j in range(k, n + 1):
                M[i][j] -= f * M[k][j]
    x = [0.0] * n
    for i in reversed(range(n)):
        x[i] = (M[i][n] - sum(M[i][j] * x[j] for j in range(i + 1, n))) / M[i][i]
    return x


def _condenser_llg_lstsq(rows, y):
    n = len(rows[0])
    A = [[sum(r[i] * r[j] for r in rows) for j in range(n)] for i in range(n)]
    b = [sum(r[i] * yy for r, yy in zip(rows, y)) for i in range(n)]
    return _condenser_llg_solve(A, b)


def _condenser_llg_eigh3(S):
    """Jacobi eigen-decomposition of a symmetric 3x3; returns (values, vectors as columns list)."""
    A = [list(r) for r in S]
    V = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    for _ in range(100):
        off = max(abs(A[0][1]), abs(A[0][2]), abs(A[1][2]))
        if off < 1e-15 * max(1.0, abs(A[0][0]) + abs(A[1][1]) + abs(A[2][2])):
            break
        for p, q in ((0, 1), (0, 2), (1, 2)):
            if abs(A[p][q]) < 1e-300:
                continue
            th = 0.5 * math.atan2(2 * A[p][q], A[q][q] - A[p][p])
            cth, sth = math.cos(th), math.sin(th)
            for k in range(3):
                akp, akq = A[k][p], A[k][q]
                A[k][p], A[k][q] = cth * akp - sth * akq, sth * akp + cth * akq
            for k in range(3):
                apk, aqk = A[p][k], A[q][k]
                A[p][k], A[q][k] = cth * apk - sth * aqk, sth * apk + cth * aqk
            for k in range(3):
                vkp, vkq = V[k][p], V[k][q]
                V[k][p], V[k][q] = cth * vkp - sth * vkq, sth * vkp + cth * vkq
    vals = [A[i][i] for i in range(3)]
    vecs = [(V[0][i], V[1][i], V[2][i]) for i in range(3)]
    order = sorted(range(3), key=lambda i: vals[i])
    return [vals[i] for i in order], [vecs[i] for i in order]


def _condenser_llg_plane_fit(P):
    n = len(P)
    c = (sum(p[0] for p in P) / n, sum(p[1] for p in P) / n, sum(p[2] for p in P) / n)
    S = [[0.0] * 3 for _ in range(3)]
    for p in P:
        d = _condenser_llg_sub(p, c)
        for i in range(3):
            for j in range(3):
                S[i][j] += d[i] * d[j]
    vals, vecs = _condenser_llg_eigh3(S)
    nrm = vecs[0]
    res = [_condenser_llg_dot(_condenser_llg_sub(p, c), nrm) for p in P]
    return c, nrm, min(res), max(res)


def _condenser_llg_r6(x):
    if isinstance(x, float):
        return round(x, 6) if math.isfinite(x) else str(x)
    if isinstance(x, (list, tuple)):
        return [_condenser_llg_r6(v) for v in x]
    if isinstance(x, dict):
        return {k: _condenser_llg_r6(v) for k, v in x.items()}
    return x


# ------------------------------------------------------------------ OCC helpers
def _condenser_llg_common_volume(a, b):
    """own boolean common (fcstd_scene.common_volume calls op.HasErrors(), missing in this OCP build)."""
    op = BRepAlgoAPI_Common()
    la, lb = TopTools_ListOfShape(), TopTools_ListOfShape()
    la.Append(a)
    lb.Append(b)
    op.SetArguments(la)
    op.SetTools(lb)
    op.SetRunParallel(False)
    op.Build()
    if not op.IsDone():
        raise RuntimeError('boolean common failed')
    sh = op.Shape()
    return volume(sh) if subshapes(sh, TopAbs_SOLID) else 0.0


def _condenser_llg_overlap(a, b):
    sa, sb = solids(a), solids(b)
    ba = [bbox(s, optimal=False) for s in sa]
    bb = [bbox(s, optimal=False) for s in sb]
    tot = 0.0
    for i, x in enumerate(sa):
        for j, y in enumerate(sb):
            if (ba[i][3] < bb[j][0] or bb[j][3] < ba[i][0] or ba[i][4] < bb[j][1] or bb[j][4] < ba[i][1]
                    or ba[i][5] < bb[j][2] or bb[j][5] < ba[i][2]):
                continue
            tot += _condenser_llg_common_volume(x, y)
    return tot


def _condenser_llg_box_dist(A, B):
    """lower bound of the distance between two axis-aligned boxes (xmin, ymin, zmin, xmax, ymax, zmax)"""
    d = 0.0
    for i in range(3):
        g = max(A[i] - B[i + 3], B[i] - A[i + 3], 0.0)
        d += g * g
    return math.sqrt(d)


def _condenser_llg_face_samples(f, n):
    s = BRepAdaptor_Surface(f, True)
    u0, u1, v0, v1 = s.FirstUParameter(), s.LastUParameter(), s.FirstVParameter(), s.LastVParameter()
    pts = []
    for i in range(n + 1):
        for j in range(n + 1):
            u = u0 + (u1 - u0) * i / n
            v = v0 + (v1 - v0) * j / n
            st = BRepClass_FaceClassifier(f, gp_Pnt2d(u, v), 1e-7).State()
            if st in (TopAbs_IN, TopAbs_ON):
                p = s.Value(u, v)
                pts.append((p.X(), p.Y(), p.Z()))
    return pts


def _condenser_llg_edge_points(e, n):
    ca = BRepAdaptor_Curve(e)
    u0, u1 = ca.FirstParameter(), ca.LastParameter()
    out = []
    for i in range(n + 1):
        p = ca.Value(u0 + (u1 - u0) * i / n)
        out.append((p.X(), p.Y(), p.Z()))
    return out


def _condenser_llg_edges_centroid(edges):
    g = GProp_GProps()
    BRepGProp.LinearProperties_s(compound(edges), g)
    c = g.CentreOfMass()
    return (c.X(), c.Y(), c.Z()), g.Mass()


def _condenser_llg_mesh_nodes(shape, defl):
    cp = BRepBuilderAPI_Copy(shape).Shape()
    BRepMesh_IncrementalMesh(cp, defl, False, 0.2, False)
    out = []
    for f in faces(cp):
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None:
            continue
        tr = loc.Transformation()
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(tr)
            out.append((p.X(), p.Y(), p.Z()))
    return out


class _condenser_llg_Caster:
    """first material along a ray, for one obstacle shape (compound allowed)."""

    # BRepClass3d_SolidClassifier crashed (access violation) on the mirror solid during the wrap scan, so the
    # in/out state of a ray start is decided by ray parity against that one solid, voting over three
    # skew directions (duplicate hits on shared edges are merged).
    _DIRS = ((0.5773, 0.5774, 0.5775), (-0.3017, 0.8123, 0.4993), (0.7071, -0.1213, -0.6966))

    def __init__(self, shape):
        self.shape = shape
        self.it = IntCurvesFace_ShapeIntersector()
        self.it.Load(shape, 1e-7)
        self.sol = [(s, bbox(s, optimal=False)) for s in solids(shape)]
        self.box = bbox(shape, optimal=False)
        self._sit = {}
        self._icache = {}

    def inside_solid(self, idx, p):
        it = self._sit.get(idx)
        if it is None:
            it = IntCurvesFace_ShapeIntersector()
            it.Load(self.sol[idx][0], 1e-7)
            self._sit[idx] = it
        votes = 0
        for dv in self._DIRS:
            it.Perform(gp_Lin(gp_Pnt(*p), gp_Dir(*dv)), 1e-9, 1e4)
            ws = sorted(it.WParameter(i) for i in range(1, it.NbPnt() + 1))
            n, last = 0, None
            for w in ws:
                if last is None or w - last > 1e-6:
                    n += 1
                last = w
            votes += n % 2
        return votes >= 2

    def inside(self, p):
        key = (round(p[0], 9), round(p[1], 9), round(p[2], 9))
        hit = self._icache.get(key)
        if hit is not None:
            return hit
        res = False
        for idx, (s, b) in enumerate(self.sol):
            if b[0] <= p[0] <= b[3] and b[1] <= p[1] <= b[4] and b[2] <= p[2] <= b[5]:
                if self.inside_solid(idx, p):
                    res = True
                    break
        self._icache[key] = res
        return res

    def first(self, o, u, wmax):
        """parameter w of the first material along o + w*u, 0 <= w <= wmax; 0.0 when o is inside; None = free"""
        if self.inside(o):
            return 0.0
        self.it.Perform(gp_Lin(gp_Pnt(*o), gp_Dir(*u)), 0.0, wmax)
        ws = [self.it.WParameter(i) for i in range(1, self.it.NbPnt() + 1)]
        return min(ws) if ws else None


# ------------------------------------------------------------------ the measurement
def measure_topic_condenser_llg(sc, progress=None):
    T0 = time.time()
    V = _condenser_llg_add
    S_ = _condenser_llg_sub
    M = _condenser_llg_mul
    D = _condenser_llg_dot
    X = _condenser_llg_cross
    U = _condenser_llg_unit
    N = _condenser_llg_norm
    out = {'topic': 'condenser_llg', 'units': 'mm, global frame of the FreeCAD document',
           'conventions': {
               'a': 'condenser optical axis, unit, downstream (LLG -> mirror)',
               't': 'axial coordinate along a; t = 0 at the rim plane of the LLG-side face (upstream end of the edge cylinder)',
               'b': 'unit vector perpendicular to a closest to global +Y', 'c': 'a x b',
               'phi_deg': 'azimuth around a: 0 = +b (up), 90 = +c, 180 = down, 270 = -c',
               'd': 'LLG axis, unit, from the tip rearward', 's': 'axial coordinate along d, 0 at the LLG tip face'}}

    def _done(key):
        if progress:
            progress(_condenser_llg_r6(out), key, time.time() - T0)

    # ============================================================ 1. condenser
    cond = sc['condenser']
    cs = solids(cond)
    assert len(cs) == 1, 'condenser: expected 1 solid'
    cfs = faces(cs[0])
    assert len(cfs) == 3, 'condenser: expected 3 faces, got %d' % len(cfs)
    finfo = []
    for k, f in enumerate(cfs):
        edges = [TopoDS.Edge_s(e) for e in subshapes(f, TopAbs_EDGE)]
        degen = [e for e in edges if BRep_Tool.Degenerated_s(e)]
        finfo.append({'face': f, 'index': k, 'edges': edges, 'degen': degen, 'type': surface_info(f)['type'],
                      'area': area(f)})
    band = [fi for fi in finfo if not fi['degen']]
    caps = [fi for fi in finfo if fi['degen']]
    assert len(band) == 1 and len(caps) == 2, 'condenser: expected one band face and two capped faces'
    band = band[0]
    # apex points: the vertex of the degenerated edge of each cap face
    for fi in caps:
        vx = [TopoDS.Vertex_s(v) for v in subshapes(fi['degen'][0], TopAbs_VERTEX)]
        p = BRep_Tool.Pnt_s(vx[0])
        fi['apex'] = (p.X(), p.Y(), p.Z())
    # rim edges = band edges shared with a cap face; seam edges = the rest
    for fi in caps:
        fi['rim_edges'] = [e for e in band['edges'] if any(e.IsSame(e2) for e2 in fi['edges'])]
        fi['rim_centre'], fi['rim_length'] = _condenser_llg_edges_centroid(fi['rim_edges'])
        pts = []
        for e in fi['rim_edges']:
            pts += _condenser_llg_edge_points(e, 180)
        fi['rim_plane'] = _condenser_llg_plane_fit(pts)
    # samples
    for fi in finfo:
        fi['samples'] = _condenser_llg_face_samples(fi['face'], 60)
    # sag of each cap = distance apex -> rim plane; the shallow one is the LLG-side face (sphere), the deep one the dome
    for fi in caps:
        fi['sag'] = abs(D(S_(fi['apex'], fi['rim_centre']), fi['rim_plane'][1]))
    caps.sort(key=lambda fi: fi['sag'])
    llg_face, dome_face = caps[0], caps[1]
    # axis, method A (primary): line through the two apex vertices; direction llg-side apex -> dome apex
    a = U(S_(dome_face['apex'], llg_face['apex']))
    # axis, method B: line through the two rim-circle centres (GProp centroids) + rim-plane normals
    aB = U(S_(dome_face['rim_centre'], llg_face['rim_centre']))
    nB1, nB2 = llg_face['rim_plane'][1], dome_face['rim_plane'][1]
    if D(nB1, a) < 0:
        nB1 = M(nB1, -1)
    if D(nB2, a) < 0:
        nB2 = M(nB2, -1)
    # origin: projection of the LLG-side rim centre onto axis A
    o_apex = llg_face['apex']
    t_rimc = D(S_(llg_face['rim_centre'], o_apex), a)
    O = V(o_apex, M(a, t_rimc))
    # frame
    Y = (0.0, 1.0, 0.0)
    b = U(S_(Y, M(a, D(Y, a))))
    c = X(a, b)

    def loc(p):
        w = S_(p, O)
        t = D(w, a)
        rv = S_(w, M(a, t))
        phi = math.degrees(math.atan2(D(rv, c), D(rv, b))) % 360.0
        return t, N(rv), phi

    def gpt(t, r=0.0, phi=0.0):
        ph = math.radians(phi)
        return V(V(O, M(a, t)), V(M(b, r * math.cos(ph)), M(c, r * math.sin(ph))))

    def rdir(phi):
        ph = math.radians(phi)
        return V(M(b, math.cos(ph)), M(c, math.sin(ph)))

    # per-face statistics in the frame
    for fi in finfo:
        L = [loc(p) for p in fi['samples']]
        fi['t_range'] = (min(x[0] for x in L), max(x[0] for x in L))
        fi['r_range'] = (min(x[1] for x in L), max(x[1] for x in L))
        fi['L'] = L
    band_r = [x[1] for x in band['L']]
    R_out = sum(band_r) / len(band_r)
    # sphere fit of the LLG-side face, centre constrained to the axis: (t-tc)^2 + r^2 = R^2
    rows, ys = [], []
    for (t, r, _) in llg_face['L']:
        rows.append((2 * t, 1.0))
        ys.append(t * t + r * r)
    tc, K = _condenser_llg_lstsq(rows, ys)
    Rs = math.sqrt(K + tc * tc)
    sph_res = max(abs(math.sqrt((t - tc) ** 2 + r * r) - Rs) for (t, r, _) in llg_face['L'])
    # sphere fit without constraint (4 params, linear): |p|^2 = 2 p.c + k
    rows, ys = [], []
    for p in llg_face['samples']:
        rows.append((2 * p[0], 2 * p[1], 2 * p[2], 1.0))
        ys.append(D(p, p))
    sx = _condenser_llg_lstsq(rows, ys)
    sc4 = (sx[0], sx[1], sx[2])
    R4 = math.sqrt(sx[3] + D(sc4, sc4))
    # even-polynomial fit of the dome: t = c0 + c1 r^2 + c2 r^4 + c3 r^6 + c4 r^8
    rows, ys = [], []
    for (t, r, _) in dome_face['L']:
        r2 = r * r
        rows.append((1.0, r2, r2 * r2, r2 ** 3, r2 ** 4))
        ys.append(t)
    dco = _condenser_llg_lstsq(rows, ys)
    dome_res = max(abs(sum(cf * (r * r) ** i for i, cf in enumerate(dco)) - t) for (t, r, _) in dome_face['L'])
    # rotational symmetry check: spread of t in radius bins
    def sym_spread(L):
        bins = {}
        for (t, r, _) in L:
            k = round(r * 2) / 2.0
            if abs(r - k) < 0.05:
                bins.setdefault(k, []).append(t)
        return max(max(v) - min(v) for v in bins.values())
    # profile tables by ray casting parallel to the axis (independent of the sample fits)
    cc = _condenser_llg_Caster(cs[0])
    prof = []
    for i in range(0, 26):
        r = min(max(0.5 * i, 1e-3), R_out - 1e-4)
        row = {'r': r}
        for nm, fi in (('t_llg_side', llg_face), ('t_dome', dome_face)):
            vals = []
            for phi in (0.0, 90.0, 180.0, 270.0):
                st = gpt(-30.0, r, phi)
                it = cc.it
                it.Perform(gp_Lin(gp_Pnt(*st), gp_Dir(*a)), 0.0, 60.0)
                ws = sorted(it.WParameter(j) for j in range(1, it.NbPnt() + 1))
                if len(ws) >= 2:
                    vals.append(-30.0 + (ws[0] if nm == 't_llg_side' else ws[-1]))
            row[nm] = sum(vals) / len(vals) if vals else None
            row[nm + '_spread'] = (max(vals) - min(vals)) if vals else None
        prof.append(row)
    t_vtx_llg = loc(llg_face['apex'])[0]
    t_vtx_dome = loc(dome_face['apex'])[0]
    band_t = band['t_range']
    # which face looks at the LLG: distance of the LLG tip region; done below once the LLG is known
    # breadboard top
    bb = sc['breadboard']
    tops = []
    for f in faces(bb):
        si = surface_info(f)
        if si['type'] == 'plane' and si['normal'][1] > 0.999999:
            tops.append((si['point'][1], si['area']))
    board_top = max(tops)[0]
    out['condenser'] = {
        'label': sc.doc.obj[sc.names('condenser')[0]]['label'],
        'object': sc.names('condenser')[0],
        'faces': [
            {'index': llg_face['index'], 'role': 'LLG-side face (SPEC: "flat face")', 'cad_type': llg_face['type'],
             'area': llg_face['area'],
             'fitted_shape': 'sphere, convex toward the LLG',
             'sphere_R_axis_constrained': Rs, 'sphere_centre_t': tc, 'sphere_fit_max_residual': sph_res,
             'sphere_R_free_fit': R4, 'sphere_centre_free_fit': sc4,
             'sphere_centre_free_fit_off_axis': _condenser_llg_line_dist(sc4, O, a),
             'vertex': llg_face['apex'], 'vertex_t': t_vtx_llg, 'sag_at_rim': llg_face['sag'],
             'rotational_symmetry_max_t_spread': sym_spread(llg_face['L']),
             'samples_t_range': llg_face['t_range'], 'samples_r_range': llg_face['r_range'],
             'n_samples': len(llg_face['samples'])},
            {'index': band['index'], 'role': 'edge cylinder (edge band)', 'cad_type': band['type'], 'area': band['area'],
             'radius_mean': R_out, 'radius_min': min(band_r), 'radius_max': max(band_r),
             't_range': band_t, 'n_samples': len(band['samples'])},
            {'index': dome_face['index'], 'role': 'aspheric dome, faces the mirror', 'cad_type': dome_face['type'],
             'area': dome_face['area'], 'vertex': dome_face['apex'], 'vertex_t': t_vtx_dome,
             'sag_at_rim': dome_face['sag'],
             'even_poly_t_of_r2': dco, 'even_poly_max_residual': dome_res,
             'paraxial_vertex_radius': -1.0 / (2.0 * dco[1]),
             'rotational_symmetry_max_t_spread': sym_spread(dome_face['L']),
             'samples_t_range': dome_face['t_range'], 'n_samples': len(dome_face['samples'])}],
        'axis': {'point_origin': O, 'dir_downstream': a,
                 'method_A': 'line through the two apex vertices (degenerate-edge vertices of the two cap faces)',
                 'method_B_dir_rim_centres': aB, 'angle_A_B_deg': _condenser_llg_angle_deg(a, aB),
                 'rim_plane_normal_llg_side': nB1, 'angle_A_to_llg_rim_normal_deg': _condenser_llg_angle_deg(a, nB1),
                 'rim_plane_normal_dome_side': nB2, 'angle_A_to_dome_rim_normal_deg': _condenser_llg_angle_deg(a, nB2),
                 'llg_rim_centre': llg_face['rim_centre'], 'llg_rim_centre_off_axis': _condenser_llg_line_dist(llg_face['rim_centre'], O, a),
                 'dome_rim_centre': dome_face['rim_centre'], 'dome_rim_centre_off_axis': _condenser_llg_line_dist(dome_face['rim_centre'], O, a),
                 'rim_circumference_llg_side': llg_face['rim_length'], 'rim_circumference_dome_side': dome_face['rim_length'],
                 'band_radius_spread_about_axis_A': max(band_r) - min(band_r),
                 'llg_rim_plane_fit_residual': (llg_face['rim_plane'][2], llg_face['rim_plane'][3])},
        'outer_diameter': 2 * R_out,
        'rim_plane_llg_side': {'point': O, 'normal_out_of_glass': M(a, -1.0), 't': 0.0},
        'vertex_plane_llg_side': {'point': llg_face['apex'], 'normal_out_of_glass': M(a, -1.0), 't': t_vtx_llg},
        'edge_band': {'t_start': band_t[0], 't_end': band_t[1], 'thickness': band_t[1] - band_t[0],
                      'from_llg_side_vertex_plane': (band_t[0] - t_vtx_llg, band_t[1] - t_vtx_llg),
                      'rim_centre_t_by_GProp': (loc(llg_face['rim_centre'])[0], loc(dome_face['rim_centre'])[0])},
        'dome_vertex': dome_face['apex'], 'dome_vertex_t': t_vtx_dome,
        'centre_thickness': N(S_(dome_face['apex'], llg_face['apex'])),
        'volume': volume(cond),
        'profile_by_rays': prof,
        'breadboard_top_y': board_top,
        'axis_height_above_board_top_at_origin': O[1] - board_top,
        'axis_y_at_origin': O[1], 'axis_y_slope_per_mm': a[1],
    }
    _done('condenser')

    # ============================================================ 3. LLG (before 2: the tip is needed for the frame checks)
    llg = sc['llg']
    ls = solids(llg)
    assert len(ls) == 3, 'llg: expected 3 solids'
    cyl, planes = [], []
    for i, so in enumerate(ls):
        for f in faces(so):
            si = surface_info(f)
            si['solid'] = i
            si['face_obj'] = f
            if si['type'] == 'cylinder':
                cyl.append(si)
            elif si['type'] == 'plane':
                planes.append(si)
            else:
                raise AssertionError('llg: unexpected face type %s' % si['type'])
    d0 = U(cyl[0]['dir'])
    # rearward = away from the condenser: the condenser lies at the -d side of the near tip
    ccen = _condenser_llg_edges_centroid(llg_face['rim_edges'])[0]
    # discs (plane faces whose area == pi r^2 of a full disc of r 2.5): the two end faces
    discs = [p for p in planes if abs(p['area'] - math.pi * 2.5 ** 2) < 1e-6]
    assert len(discs) == 2, 'llg: expected two r2.5 end discs'
    def gcen(f):
        g = GProp_GProps()
        BRepGProp.SurfaceProperties_s(f, g)
        q = g.CentreOfMass()
        return (q.X(), q.Y(), q.Z())
    for p in discs:
        p['centroid'] = gcen(p['face_obj'])
    discs.sort(key=lambda p: N(S_(p['centroid'], ccen)))
    tipd, fard = discs[0], discs[1]
    tip = tipd['centroid']
    d = U(S_(fard['centroid'], tip))           # method B: disc centroid -> disc centroid (1.2 m baseline)
    dA = d0 if D(d0, d) > 0 else M(d0, -1.0)   # method A: cylinder axis direction
    ang_cyl = max(_condenser_llg_angle_deg(U(ci['dir']) if D(ci['dir'], d) > 0 else M(U(ci['dir']), -1.0), d) for ci in cyl)
    off_cyl = max(_condenser_llg_line_dist(ci['point'], tip, d) for ci in cyl)
    def sl(p):
        return D(S_(p, tip), d)
    # analytic profile segments: cylinder faces -> (s0, s1, r, solid)
    segs = {}
    for ci in cyl:
        u = U(ci['dir'])
        s0 = sl(ci['point']) + ci['uv'][2] * D(u, d)
        s1 = sl(ci['point']) + ci['uv'][3] * D(u, d)
        k = (round(min(s0, s1), 6), round(max(s0, s1), 6), round(ci['radius'], 6), ci['solid'])
        segs[k] = True
    segs = sorted(segs)
    solid_desc = []
    for i, so in enumerate(ls):
        bx = bbox(so)
        ss = [x for x in segs if x[3] == i]
        smin = min(x[0] for x in ss)
        smax = max(x[1] for x in ss)
        solid_desc.append({'solid': i, 'object': sc.names('llg')[i], 'label': sc.doc.obj[sc.names('llg')[i]]['label'],
                           'volume': volume(so), 'bbox': bx, 's_range': (smin, smax),
                           'segments_s0_s1_r': [(x[0], x[1], x[2]) for x in ss]})
    near = [x for x in segs if x[3] == 0 or x[0] < 200.0]
    profile = []
    for (s0, s1, r, i) in sorted(segs):
        if s0 < 60.0:
            profile.append({'s_from': s0, 's_to': min(s1, 1200.0), 'radius': r, 'diameter': 2 * r, 'solid': i})
    steps = []
    for p in planes:
        steps.append({'s': sl(p['point']), 'area': p['area'], 'normal_dot_d': D(p['normal'], d), 'solid': p['solid']})
    steps.sort(key=lambda x: (x['s'], x['solid']))
    # method 2 for the radius profile: section planes perpendicular to d
    sec_prof = []
    sk = 0.25
    while sk < 60.0:
        sh = section(llg, V(tip, M(d, sk)), d)
        rmax = 0.0
        for e in subshapes(sh, TopAbs_EDGE):
            for q in _condenser_llg_edge_points(TopoDS.Edge_s(e), 24):
                rmax = max(rmax, _condenser_llg_line_dist(q, tip, d))
        sec_prof.append((sk, rmax))
        sk += 0.5
    def prof_r(s):
        rs = [r for (s0, s1, r, i) in segs if s0 - 1e-9 <= s <= s1 + 1e-9]
        return max(rs) if rs else 0.0
    sec_dev = max(abs(r - prof_r(s)) for s, r in sec_prof)
    # axis relation
    ang_axes = _condenser_llg_angle_deg(M(d, -1.0), a)
    t_tip, r_tip, phi_tip = loc(tip)
    # closest approach of the two lines
    w0 = S_(tip, O)
    nn = X(a, d)
    if N(nn) > 1e-12:
        skew = abs(D(w0, U(nn)))
    else:
        skew = _condenser_llg_line_dist(tip, O, a)
    # gaps
    dd0 = min_distance(ls[0], cond)
    gap_vertex_axial = t_vtx_llg - t_tip
    gap_rim_axial = 0.0 - t_tip
    # where does the LLG axis meet the condenser's LLG-side vertex plane / rim plane
    def llg_axis_at_t(t):
        # point on the LLG axis whose t (condenser frame) equals t
        k = (t - t_tip) / D(M(d, -1.0), a)
        return V(tip, M(d, -k))
    out['llg'] = {
        'objects': [sc.names('llg')[i] for i in range(3)],
        'solids': solid_desc,
        'axis': {'tip_centre': tip, 'dir_rearward': d, 'method_B': 'line through the centroids of the two r2.5 end discs (1.2 m apart)',
                 'dir_from_cylinder_faces': dA, 'max_angle_cylinders_to_B_deg': ang_cyl,
                 'max_cylinder_axis_offset_from_B': off_cyl, 'y_of_axis': tip[1], 'dir_y': d[1]},
        'length_tip_to_tip': N(S_(fard['centroid'], tip)),
        'tip_plane': {'point': tip, 'normal_toward_condenser': M(d, -1.0), 'disc_radius': 2.5, 'disc_area': tipd['area']},
        'profile_first_60mm_analytic': profile,
        'plane_faces_s': [x for x in steps if x['s'] < 200.0],
        'profile_by_sections_s_rmax': sec_prof,
        'profile_sections_max_deviation': sec_dev,
        'vs_condenser_axis': {
            'angle_deg': ang_axes,
            'tip_centre_t': t_tip, 'tip_centre_offset_from_condenser_axis': r_tip, 'tip_centre_offset_phi_deg': phi_tip,
            'lines_closest_approach': skew,
            'llg_axis_point_at_condenser_rim_plane': llg_axis_at_t(0.0),
            'llg_axis_offset_at_condenser_rim_plane': _condenser_llg_line_dist(llg_axis_at_t(0.0), O, a),
            'llg_axis_offset_at_condenser_dome_vertex': _condenser_llg_line_dist(llg_axis_at_t(t_vtx_dome), O, a)},
        'gap_tip_to_condenser': {
            'axial_tip_to_llg_side_vertex': gap_vertex_axial, 'axial_tip_to_rim_plane': gap_rim_axial,
            'brepextrema_tip_solid_to_condenser': dd0[0], 'brepextrema_points': (dd0[1], dd0[2])},
    }
    # which face looks at which part
    out['condenser']['face_toward_llg'] = ('index %d (sphere R%.3f, t_vertex %.3f) is nearer the LLG tip (t_tip %.3f) than the dome '
                                           '(vertex t %.3f)' % (llg_face['index'], Rs, t_vtx_llg, t_tip, t_vtx_dome))
    _done('llg')

    # ============================================================ 4. frame
    axz = (a[0], 0.0, a[2])
    out['frame'] = {
        'origin_rim_centre': O, 'a_downstream': a, 'b_up': b, 'c': c,
        'alt_origin_llg_side_vertex': llg_face['apex'],
        'angle_axis_to_global_minus_X_in_XZ_deg': math.degrees(math.atan2(a[2], -a[0])),
        'sense': 'positive = rotated from -X toward +Z',
        'axis_elevation_deg': math.degrees(math.asin(a[1])),
        'axis_rise_over_edge_band': a[1] * (band_t[1] - band_t[0]),
        'axis_rise_over_lens_ct': a[1] * (t_vtx_dome - t_vtx_llg),
        'y_at_llg_tip_t': O[1] + a[1] * t_tip, 'llg_axis_y': tip[1],
        'llg_dir_y': d[1],
        'a_projected_xz_unit': U(axz),
    }
    _done('frame')

    # ============================================================ 2. mirror vs condenser
    mir = sc['mirror']
    md = min_distance(cond, mir)
    mov = _condenser_llg_overlap(cond, mir)
    # point sampling along the closest-point segment
    p1, p2 = md[1], md[2]
    seg_states = []
    for k in range(1, 20):
        q = V(p1, M(S_(p2, p1), k / 20.0))
        seg_states.append((point_in_solid(cs[0], q), point_in_solid(solids(mir)[0], q)))
    seg_clear = all(s1 == 'out' and s2 == 'out' for s1, s2 in seg_states)
    # independent: section curves in meridian planes (plane containing the axis) around the BRepExtrema azimuth,
    # densely sampled; minimum point-to-point distance between the two section outlines (half-plane only)
    phi_md = loc(p1)[2]
    best = (1e9, None, None, None)
    for dphi in (-6.0, -3.0, -1.0, 0.0, 1.0, 3.0, 6.0):
        ph = phi_md + dphi
        rd = rdir(ph)
        nm = X(a, rd)
        def half(shape):
            pts = []
            for e in subshapes(section(shape, O, nm), TopAbs_EDGE):
                for q in _condenser_llg_edge_points(TopoDS.Edge_s(e), 400):
                    if D(S_(q, O), rd) > 0.0:
                        pts.append(q)
            return pts
        pc = [q for q in half(cond) if D(S_(q, O), a) > 4.0]
        pm = [q for q in half(mir) if D(S_(q, O), a) < 16.0 and D(S_(q, O), rd) < 16.0]
        grid = {}
        for p in pc:
            grid.setdefault((int(math.floor(p[0])), int(math.floor(p[1])), int(math.floor(p[2]))), []).append(p)
        for q in pm:
            kx, ky, kz = int(math.floor(q[0])), int(math.floor(q[1])), int(math.floor(q[2]))
            for ix in range(kx - 3, kx + 4):
                for iy in range(ky - 3, ky + 4):
                    for iz in range(kz - 3, kz + 4):
                        for p in grid.get((ix, iy, iz), ()):
                            dd = N(S_(p, q))
                            if dd < best[0]:
                                best = (dd, p, q, ph)
    # where the axis meets the mirror
    mc = _condenser_llg_Caster(mir)
    w_ax = mc.first(gpt(t_vtx_dome + 1e-3), a, 200.0)
    # clearance map: radial rays from the axis, first mirror material; clearance = r_first - R_out
    CAP = 15.0
    t_list = [round(-10.0 + 0.5 * i, 3) for i in range(0, 53)]          # -10 ... +16
    phi_list = [15.0 * k for k in range(24)]
    cmap = []
    for t in t_list:
        row = []
        for phi in phi_list:
            w = mc.first(gpt(t), rdir(phi), R_out + CAP)
            row.append(CAP if w is None else max(-R_out, min(CAP, w - R_out)))
        cmap.append(row)
    # fine search: largest t (from t = -10 upward, 0.05 mm steps, 1 deg azimuth) with clearance >= wall for all phi
    def ring_ok(t, wall, step_deg):
        k = 0.0
        while k < 360.0 - 1e-9:
            w = mc.first(gpt(t), rdir(k), R_out + wall)
            if w is not None and w - R_out < wall:
                return False
            k += step_deg
        return True

    def wrap_limit(wall, t_from=-10.0, t_to=16.0):
        # coarse: 0.5 mm / 5 deg; then fine: 0.05 mm / 0.5 deg inside the first blocked coarse interval
        t, last = t_from, None
        while t <= t_to + 1e-9 and ring_ok(t, wall, 5.0):
            last = t
            t = round(t + 0.5, 6)
        if t > t_to + 1e-9:
            return last, None
        lo = last if last is not None else t_from
        t = lo
        while t <= lo + 0.5 + 1e-9:
            if not ring_ok(t, wall, 0.5):
                return (round(t - 0.05, 6) if t > lo else None), t
            t = round(t + 0.05, 6)
        return lo + 0.5, None
    wraps = {}
    for wall in (3.0, 4.0, 5.0):
        lo, hi = wrap_limit(wall)
        wraps['wall_%g' % wall] = {'last_full_360_t': lo, 'first_blocked_t': hi}
    # open azimuth ranges for a 4 mm wall downstream of the limit, 1 deg resolution
    blocked = []
    tb = wraps['wall_4']['first_blocked_t']
    if tb is not None:
        t = tb
        while t <= t_vtx_dome + 1e-9:
            bl = []
            for k in range(360):
                w = mc.first(gpt(t), rdir(float(k)), R_out + 4.0)
                if w is not None and w - R_out < 4.0:
                    bl.append(k)
            # contiguous ranges (circular)
            rngs = []
            for k in bl:
                if rngs and k == rngs[-1][1] + 1:
                    rngs[-1][1] = k
                else:
                    rngs.append([k, k])
            if len(rngs) > 1 and rngs[0][0] == 0 and rngs[-1][1] == 359:
                rngs[0][0] = rngs[-1][0] - 360
                rngs.pop()
            blocked.append({'t': t, 'blocked_phi_ranges_deg': rngs, 'n_blocked_deg': len(bl)})
            t = round(t + 1.0, 6)
    # minimum clearance per t row (and its phi) for the md table
    row_min = []
    for t, row in zip(t_list, cmap):
        k = min(range(24), key=lambda j: row[j])
        row_min.append((t, row[k], phi_list[k]))
    # spot check of the map by point sampling (classifier) at the minimum-clearance cell of a few rows
    spot = []
    for t, cl, phi in row_min:
        if cl < CAP and t in (0.0, 1.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0):
            r_hit = R_out + cl
            s_in = mc.inside(gpt(t, r_hit + 0.02, phi))
            s_out = mc.inside(gpt(t, max(0.0, r_hit - 0.02), phi))
            spot.append({'t': t, 'phi': phi, 'r_hit': r_hit, 'inside_at_r_plus_0.02': s_in,
                         'inside_at_r_minus_0.02': s_out, 'method': 'ray parity, 3 directions'})
    out['mirror_vs_condenser'] = {
        'brepextrema_min_distance': md[0], 'point_on_condenser': p1, 'point_on_mirror': p2,
        'condenser_point_t_r_phi': loc(p1), 'mirror_point_t_r_phi': loc(p2),
        'overlap_volume': mov,
        'segment_point_sampling_all_outside_both': seg_clear,
        'meridian_sections_min_distance': best[0], 'meridian_sections_points': (best[1], best[2]),
        'meridian_sections_phi_deg': best[3],
        'meridian_sections_note': 'section curves of condenser and mirror in 7 planes containing the axis '
                                  '(phi_extrema + -6..+6 deg), 400 points per edge, brute-force point distances',
        'axis_meets_mirror_at_t': (t_vtx_dome + 1e-3 + w_ax) if w_ax is not None else None,
        'axis_meets_mirror_point': gpt(t_vtx_dome + 1e-3 + w_ax) if w_ax is not None else None,
        'clearance_map': {'what': 'radial distance from the lens cylinder (r = R_out) to the first mirror material along the ray '
                                  'from the axis at (t, phi); capped at 15; negative = mirror inside the r=R_out envelope',
                          'R_out': R_out, 't': t_list, 'phi_deg': phi_list, 'clearance': cmap},
        'row_minimum_t_clearance_phi': row_min,
        'map_point_sampling_spot_checks': spot,
        'full_360_wrap': wraps,
        'blocked_azimuths_for_4mm_wall_beyond_limit': blocked,
    }
    _done('mirror')

    # ============================================================ 5. room for the block
    # LLG first 40 mm = tip solid (s 0..30) + cylinder r 4.5, s 30..40 (identical to solid 2 there)
    cyl40 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*V(tip, M(d, 30.0))), gp_Dir(*d)), 4.5, 10.0).Shape()
    llg40 = compound([ls[0], cyl40])
    shapes = {}
    for k in _condenser_llg_OBSTACLES:
        if k in _condenser_llg_MOVING:
            for s in _condenser_llg_SHIFTS:
                shapes['%s@s=%+g' % (k, s)] = moved(sc[k], dz=s)
        else:
            shapes[k] = sc[k]
    # BRepExtrema against the B-spline condenser takes 20-60 s per part, so the room is measured from the
    # condenser's cylindrical ENVELOPE (r = R_out, from the LLG-side vertex plane to the dome vertex plane),
    # which contains the glass; the exact glass distance is added only where the envelope is within 5 mm.
    cenv = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*gpt(t_vtx_llg)), gp_Dir(*a)), R_out, t_vtx_dome - t_vtx_llg).Shape()
    bx_c, bx_l = bbox(cenv, optimal=False), bbox(llg40, optimal=False)
    dist = {}
    for k, shp in shapes.items():
        bo = bbox(shp, optimal=False)
        row = {}
        for nm, src, bs in (('condenser_envelope_cyl', cenv, bx_c), ('llg_first_40mm', llg40, bx_l)):
            lb = _condenser_llg_box_dist(bs, bo)
            if lb > 40.0 or k == 'spreader':
                row[nm] = {'min_distance_lower_bound_bbox': lb}
            else:
                r = min_distance(src, shp)
                row[nm] = {'min_distance': r[0], 'point_on_ours': r[1], 'point_on_other': r[2],
                           'point_on_ours_t_r_phi': loc(r[1]), 'point_on_other_t_r_phi': loc(r[2])}
                if r[0] < 1e-3:
                    row[nm]['overlap_volume'] = _condenser_llg_overlap(src, shp)
                if nm == 'condenser_envelope_cyl' and r[0] < 5.0:
                    if k == 'mirror':
                        row['condenser_glass'] = {'min_distance': md[0], 'note': 'see mirror_vs_condenser'}
                    else:
                        rg = min_distance(cond, shp)
                        row['condenser_glass'] = {'min_distance': rg[0], 'point_on_other': rg[2]}
        dist[k] = row
    # free-space map around the axis: t from 60 mm behind the LLG tip to past the dome vertex
    t_s60 = t_tip - 60.0 * D(d, M(a, -1.0))
    FCAP = 60.0
    ft = []
    t = math.floor(t_s60)
    while t <= 16.0 + 1e-9:
        ft.append(float(t))
        t += 2.0
    seg_box = None
    for tt in (ft[0], ft[-1]):
        p = gpt(tt)
        bxp = (p[0] - FCAP, p[1] - FCAP, p[2] - FCAP, p[0] + FCAP, p[1] + FCAP, p[2] + FCAP)
        seg_box = bxp if seg_box is None else tuple(min(seg_box[i], bxp[i]) for i in range(3)) + tuple(max(seg_box[i + 3], bxp[i + 3]) for i in range(3))
    casters = {}
    skipped = {}
    for k, shp in shapes.items():
        bo = bbox(shp, optimal=False)
        if _condenser_llg_box_dist(seg_box, bo) > 0.0 and k != 'spreader':
            skipped[k] = 'bbox outside the 60 mm region'
            continue
        if k == 'spreader':
            lb = _condenser_llg_box_dist(seg_box, bo)
            if lb > 0.0:
                skipped[k] = 'bbox outside the 60 mm region'
                continue
        casters[k] = _condenser_llg_Caster(shp)
    fmap = []
    for t in ft:
        row = []
        for phi in phi_list:
            best_k, best_w = None, FCAP
            for k, cst in casters.items():
                w = cst.first(gpt(t), rdir(phi), FCAP)
                if w is not None and w < best_w:
                    best_k, best_w = k, w
            row.append((best_w, best_k))
        fmap.append(row)
    # breadboard holes
    holes = []
    for f in faces(bb):
        si = surface_info(f)
        if si['type'] == 'cylinder' and abs(abs(si['dir'][1]) - 1.0) < 1e-6 and si['is_hole'] and abs(si['radius'] - 2.5) < 1e-3:
            holes.append((round(si['point'][0], 4), round(si['point'][2], 4)))
    holes = sorted(set(holes))
    au = U(axz)
    lat_u = (-au[2], 0.0, au[0])                      # horizontal, perpendicular to the projected axis
    mv = [BRep_Tool.Pnt_s(TopoDS.Vertex_s(v)) for v in subshapes(mir, TopAbs_VERTEX)]
    mts = [loc((q.X(), q.Y(), q.Z()))[0] for q in mv]
    mb = bbox(mir)
    mts_box = [loc((x, y, z))[0] for x in (mb[0], mb[3]) for y in (mb[1], mb[4]) for z in (mb[2], mb[5])]
    t_mirror_far = max(mts)
    hole_rows = []
    vcast = {k: casters[k] if k in casters else _condenser_llg_Caster(shapes[k]) for k in shapes
             if k not in ('breadboard', 'spreader')}
    for (x, z) in holes:
        w = (x - O[0], 0.0, z - O[2])
        th = D(w, au)
        lat = D(w, lat_u)
        if not (t_s60 - 12.5 <= th <= max(mts_box) + 12.5 and abs(lat) <= 40.0):
            continue
        in_stage = (_condenser_llg_STAGE_FOOT[0] <= x <= _condenser_llg_STAGE_FOOT[1] and
                    _condenser_llg_STAGE_FOOT[2] <= z <= _condenser_llg_STAGE_FOOT[3])
        above = None
        for k, cst in vcast.items():
            ww = cst.first((x, board_top + 0.01, z), (0.0, 1.0, 0.0), 200.0)
            if ww is not None and (above is None or ww < above[1]):
                above = (k, ww)
        hole_rows.append({'x': x, 'z': z, 't_along_axis_xz': th, 'lateral_from_axis_xz': lat,
                          'side': ('+c' if lat * D(lat_u, c) > 0 else '-c') if abs(lat) > 1e-6 else 'on axis',
                          'inside_stage_footprint': in_stage,
                          'first_part_above': None if above is None else above[0],
                          'height_of_that_part_above_top': None if above is None else above[1]})
    hole_rows.sort(key=lambda h: (h['t_along_axis_xz'], h['lateral_from_axis_xz']))
    # hose over the breadboard: exit of the axis (XZ) through the board outline
    bbx = bbox(bb)
    s_exit = None
    for s_ in [0.01 * i for i in range(0, 200001)]:
        p = V(tip, M(d, s_))
        if not (bbx[0] <= p[0] <= bbx[3] and bbx[2] <= p[2] <= bbx[5]):
            s_exit = s_
            break
    p_exit = V(tip, M(d, s_exit)) if s_exit is not None else None
    hose = {'axis_y': tip[1], 'board_top_y': board_top, 'axis_height_above_board_top': tip[1] - board_top,
            'underside_height_by_segment': [{'s_from': x[0], 's_to': x[1], 'radius': x[2],
                                             'underside_above_board_top': tip[1] - x[2] - board_top}
                                            for x in segs if x[3] in (0, 2) and x[0] < (s_exit or 0) + 1],
            'leaves_board_outline_at_s': s_exit, 'leaves_board_at_point': p_exit,
            'board_bbox': bbx}
    out['room'] = {
        'distances_note': 'condenser_envelope_cyl = cylinder r %.3f, t %.3f..%.3f (contains the glass); llg_first_40mm = tip '
                          'solid (s 0..30) + cylinder r 4.5, s 30..40; mirror/lens/slide distances overlap-checked when < 0.001'
                          % (R_out, t_vtx_llg, t_vtx_dome),
        'distances': dist,
        'free_space_map': {'what': 'radial distance from the condenser axis to the first material of any real part '
                                   '(except condenser and LLG) at (t, phi), capped at 60; part = which one',
                           't': ft, 'phi_deg': phi_list, 'cells_r_part': fmap, 'skipped': skipped,
                           't_60mm_behind_tip': t_s60},
        'mirror_t_range_vertices': (min(mts), max(mts)), 'mirror_t_range_bbox_corners': (min(mts_box), max(mts_box)),
        'breadboard_holes': {'what': 'M6 bores (r 2.5) within 40 mm laterally of the axis (XZ projection), t from 60 mm behind '
                                     'the LLG tip to the mirror (+12.5 margin); first real part straight above each',
                             'rows': hole_rows},
        'hose_over_board': hose,
    }
    _done('room')

    # ============================================================ 6. set screws and loading
    allc = dict(casters)
    for k in ('mirror',):
        allc.setdefault(k, _condenser_llg_Caster(shapes[k]))
    allc['condenser'] = cc
    ss_list = [21.0, 23.0, 25.0, 27.0, 29.0, 32.0, 35.0, 38.0]
    ss_rows = []
    for phi in phi_list:
        worst = (None, 34.5, None)
        for sv in ss_list:
            p0 = V(tip, M(d, sv))
            for k, cst in allc.items():
                w = cst.first(p0, rdir(phi), 34.5)
                if w is not None and w < worst[1]:
                    worst = (sv, w, k)
        ss_rows.append({'phi': phi, 'unobstructed_30mm_beyond_collar': worst[2] is None,
                        'first_hit_r_from_axis': None if worst[2] is None else worst[1], 'hit_part': worst[2],
                        'at_s': worst[0]})
    # rear loading: a r 4.5 cylinder along d from the tip to the far end must be free of every other part
    Lfull = N(S_(fard['centroid'], tip))
    env = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*tip), gp_Dir(*d)), 4.5, Lfull).Shape()
    ebox = bbox(env, optimal=False)
    load = {}
    for k, shp in shapes.items():
        lb = _condenser_llg_box_dist(ebox, bbox(shp, optimal=False))
        if lb > 0.0:
            load[k] = {'min_distance_lower_bound_bbox': lb}
            continue
        r = min_distance(env, shp)
        load[k] = {'min_distance': r[0], 'point_on_envelope_s': sl(r[1]), 'point_on_other': r[2]}
        if r[0] < 1e-3:
            load[k]['overlap_volume'] = _condenser_llg_overlap(env, shp)
    out['set_screws_and_loading'] = {
        'set_screw_rays': {'what': 'rays from the LLG axis at s in %s, azimuth phi (same b/c as the condenser frame), '
                                   'checked out to r = 34.5 (= 4.5 collar radius + 30 mm)' % ss_list,
                           'rows': ss_rows},
        'rear_loading_envelope': {'what': 'cylinder r 4.5 (largest LLG radius) from the tip (s=0) to s=%.3f along d' % Lfull,
                                  'distances': load},
    }
    _done('screws')
    return _condenser_llg_r6(out)


# ------------------------------------------------------------------ CLI (plots only here)
def _condenser_llg_plots(sc, res, plot_dir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    os.makedirs(plot_dir, exist_ok=True)
    mv = res['mirror_vs_condenser']['clearance_map']
    fig, ax = plt.subplots(figsize=(9, 5))
    im = ax.imshow([list(r) for r in zip(*mv['clearance'])], origin='lower', aspect='auto', cmap='viridis',
                   extent=[mv['t'][0] - 0.25, mv['t'][-1] + 0.25, -7.5, 352.5], vmin=-3, vmax=15)
    ax.contour(mv['t'], mv['phi_deg'], [list(r) for r in zip(*mv['clearance'])], levels=[0.0, 4.0], colors=['r', 'w'])
    c = res['condenser']
    for tt, lab in ((0.0, 'rim plane'), (c['edge_band']['t_end'], 'band end'), (c['dome_vertex_t'], 'dome vertex')):
        ax.axvline(tt, color='k', lw=0.8, ls='--')
        ax.text(tt, 355, lab, fontsize=7, rotation=90, va='bottom')
    ax.set_xlabel('t along condenser axis from rim plane [mm] (downstream ->)')
    ax.set_ylabel('azimuth phi [deg] (0 = up, 90 = +c)')
    ax.set_title('mirror clearance from the r=%.2f lens cylinder [mm] (white: 4 mm, red: 0)' % mv['R_out'])
    fig.colorbar(im, ax=ax)
    fig.tight_layout()
    fig.savefig(os.path.join(plot_dir, 'condenser_llg_mirror_clearance.png'), dpi=110)
    plt.close(fig)
    # sections through the axis: vertical plane (normal c) and horizontal plane (normal b)
    O = tuple(res['frame']['origin_rim_centre'])
    a, b, cc = (tuple(res['frame'][k]) for k in ('a_downstream', 'b_up', 'c'))
    keys = ['condenser', 'llg', 'mirror', 'lens_a', 'lens_b', 'top_slide', 'stage_fixed', 'breadboard', 'trap', 'evm']
    cols = {'condenser': 'tab:blue', 'llg': 'tab:orange', 'mirror': 'tab:red', 'lens_a': 'tab:green', 'lens_b': 'tab:green',
            'top_slide': 'tab:purple', 'stage_fixed': 'tab:brown', 'breadboard': 'gray', 'trap': 'k', 'evm': 'tab:olive'}
    fig, axs = plt.subplots(2, 1, figsize=(11, 10))
    for axp, nrm, vv, lab in ((axs[0], cc, b, 'b (up)'), (axs[1], b, cc, 'c')):
        for k in keys:
            shp = sc[k]
            try:
                sh = section(shp, O, nrm)
            except Exception:
                continue
            for e in subshapes(sh, TopAbs_EDGE):
                pts = _condenser_llg_edge_points(TopoDS.Edge_s(e), 30)
                xs = [_condenser_llg_dot(_condenser_llg_sub(p, O), a) for p in pts]
                ys = [_condenser_llg_dot(_condenser_llg_sub(p, O), vv) for p in pts]
                if max(xs) < -110 or min(xs) > 60:
                    continue
                axp.plot(xs, ys, color=cols[k], lw=0.7)
        for k in keys:
            axp.plot([], [], color=cols[k], label=k)
        axp.axhline(0, color='k', lw=0.4)
        axp.set_xlim(-110, 60)
        axp.set_ylim(-80, 60)
        axp.set_aspect('equal')
        axp.set_xlabel('t [mm] (downstream ->)')
        axp.set_ylabel(lab + ' [mm]')
        axp.legend(fontsize=6, loc='upper left', ncol=5)
        axp.grid(lw=0.3)
    axs[0].set_title('section through the condenser axis, vertical plane (a, b); s=0 slide position')
    axs[1].set_title('section through the condenser axis, horizontal plane (a, c)')
    fig.tight_layout()
    fig.savefig(os.path.join(plot_dir, 'condenser_llg_sections.png'), dpi=110)
    plt.close(fig)
    # plan view XZ with holes
    fig, ax = plt.subplots(figsize=(10, 8))
    for k in ('condenser', 'llg', 'mirror', 'lens_a', 'lens_b', 'top_slide', 'trap'):
        try:
            sh = section(sc[k], O, (0.0, 1.0, 0.0))
        except Exception:
            continue
        for e in subshapes(sh, TopAbs_EDGE):
            pts = _condenser_llg_edge_points(TopoDS.Edge_s(e), 30)
            ax.plot([p[0] for p in pts], [p[2] for p in pts], color=cols[k], lw=0.7)
        ax.plot([], [], color=cols[k], label=k + ' (section at axis height)')
    sf = _condenser_llg_STAGE_FOOT
    ax.plot([sf[0], sf[1], sf[1], sf[0], sf[0]], [sf[2], sf[2], sf[3], sf[3], sf[2]], color='tab:brown', label='stage footprint')
    hx = [-137.7 + 25 * i for i in range(12)]
    hz = [-206.8 + 25 * i for i in range(12)]
    ax.plot([x for x in hx for z in hz], [z for x in hx for z in hz], 'o', mfc='none', color='0.75', ms=5)
    for h in res['room']['breadboard_holes']['rows']:
        ax.plot(h['x'], h['z'], 'o', color='tab:red' if h['inside_stage_footprint'] else 'tab:green', ms=7)
        ax.text(h['x'] + 1.5, h['z'] + 1.5, '%.0f,%.0f' % (h['x'], h['z']), fontsize=6)
    tip = res['llg']['axis']['tip_centre']
    d = res['llg']['axis']['dir_rearward']
    ax.plot([O[0] + a[0] * 20, tip[0] + d[0] * 150], [O[2] + a[2] * 20, tip[2] + d[2] * 150], 'k--', lw=0.6, label='axis')
    ax.set_xlim(-80, 160)
    ax.set_ylim(-140, 60)
    ax.set_aspect('equal')
    ax.set_xlabel('x [mm]')
    ax.set_ylabel('z [mm]')
    ax.set_title('plan (XZ), board holes: green = outside stage footprint, red = inside')
    ax.legend(fontsize=6)
    ax.grid(lw=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(plot_dir, 'condenser_llg_plan_holes.png'), dpi=110)
    plt.close(fig)


def _condenser_llg_main(argv):
    sc = Scene(_condenser_llg_FCSTD, _condenser_llg_CACHE)
    os.makedirs(_condenser_llg_OUT, exist_ok=True)
    path = os.path.join(_condenser_llg_OUT, 'condenser_llg.json')
    part = os.path.join(_condenser_llg_OUT, 'condenser_llg.partial.json')

    t0 = time.time()

    def prog(d, key, el):
        with open(part, 'w', encoding='utf-8') as f:
            json.dump(d, f, indent=1)
        print('  section %-10s done at %6.1f s (partial saved)' % (key, el))
        sys.stdout.flush()

    res = measure_topic_condenser_llg(sc, progress=prog)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(res, f, indent=1)
    print('wrote', path, 'elapsed %.1f s' % (time.time() - t0))
    if '--no-plots' not in argv:
        _condenser_llg_plots(sc, res, os.path.join(_condenser_llg_OUT, 'plots'))
        print('plots written')

# ====================================================================================================================
# MODULE measure_trap.py - measurement topic trap
# ====================================================================================================================
"""measure_trap.py - beam trap 'Beam Trap EO 13-516' (scene key 'trap') and the DMD off-state beam it catches.

measure(sc) -> dict (JSON-serialisable, deterministic).  CLI: python -I dev\\measure_trap.py  -> measure\\trap.json
(+ PNG plots under measure\\plots\\ when run from the CLI).

Conventions used in the output
  s'  ('s')   axial coordinate along the trap axis, mm, s = 0 at the ENTRANCE (front) face, increasing toward the rear.
  a           trap axis unit vector, pointing from the entrance toward the rear.
  u           unit vector perpendicular to a, as close to global +Y as possible.
  v = a x u   (horizontal for this trap).   Radial direction at angle phi: cos(phi) u + sin(phi) v.
All coordinates global (FreeCAD document frame), mm.
Private helpers are prefixed _trap_.  No top-level side effects.
"""





FCSTD = r'C:\Users\Ryan\Downloads\DLP Scope - Minmal layout for Flexture design - DLP heat spreader - DB9.FCStd'
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CACHE = os.path.join(ROOT, 'cache', 'real')

_TRAP_SHIFTS = (-5.0, 0.0, 25.0)
_TRAP_MOVING = ('top_slide', 'lens_a', 'lens_b')
_TRAP_BOARD_TOP_Y = -89.30
_TRAP_DMD_CONTAINER = '2510425-TA-9-WQXGA-DMD-revB'
_TRAP_CLAMP_WALL = 8.0          # SPEC/lead: clamp ring wall around the rear barrel (used for the height table)
_TRAP_BOSS_REACH = 25.0         # lead: radial reach to keep free for the M5 screw bosses


# ----------------------------------------------------------------------------------------- small utils
def _trap_log(msg):
    sys.stderr.write('[trap] %s\n' % msg)
    sys.stderr.flush()


def _trap_r3(v, nd=3):
    return [round(float(x), nd) for x in v]


def _trap_unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _trap_common(a, b):
    """Volume of (a AND b), own version (fcstd_scene.common_volume calls HasErrors, absent in this OCP build)."""
    op = BRepAlgoAPI_Common()
    la, lb = TopTools_ListOfShape(), TopTools_ListOfShape()
    la.Append(a)
    lb.Append(b)
    op.SetArguments(la)
    op.SetTools(lb)
    op.SetRunParallel(False)
    op.Build()
    if not op.IsDone():
        raise RuntimeError('boolean common failed')
    sh = op.Shape()
    return volume(sh) if subshapes(sh, TopAbs_SOLID) else 0.0


def _trap_box_gap(ba, bb):
    dx = max(ba[0] - bb[3], bb[0] - ba[3], 0.0)
    dy = max(ba[1] - bb[4], bb[1] - ba[4], 0.0)
    dz = max(ba[2] - bb[5], bb[2] - ba[5], 0.0)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _trap_dist(a, parts, max_faces=0, skipped=None):
    """Exact min distance from shape a to a list of (tag, shape); bbox-gap pruning (a box gap is a lower bound).
    Solids with more than max_faces faces (if set) are skipped and listed in `skipped` as (tag, box gap):
    BRepExtrema on the 2493-face EVM PCB does not finish in minutes.  Returns (d, tag, point_on_a, point_on_part)."""
    if skipped is None:
        skipped = []
    ba = bbox(a, optimal=False)
    order = sorted(((_trap_box_gap(ba, bbox(s, optimal=False)), i) for i, (t, s) in enumerate(parts)))
    best = None
    for g, i in order:
        if best is not None and g > best[0]:
            break
        if max_faces and len(faces(parts[i][1])) > max_faces:
            skipped.append((parts[i][0], round(g, 3)))
            continue
        r = min_distance(a, parts[i][1])
        if r is not None and (best is None or r[0] < best[0]):
            best = (r[0], parts[i][0], r[1], r[2])
    return best


def _trap_solid_parts(shape, tag):
    return [('%s#%d' % (tag, i), s) for i, s in enumerate(solids(shape))]


def _trap_overlap(a, b):
    """Sum of pairwise common volumes of the solids of a and b (bbox-pruned)."""
    sa, sb = solids(a), solids(b)
    bb = [bbox(s, optimal=False) for s in sb]
    tot = 0.0
    for x in sa:
        bx = bbox(x, optimal=False)
        for j, y in enumerate(sb):
            if _trap_box_gap(bx, bb[j]) > 0.0:
                continue
            tot += _trap_common(x, y)
    return tot


def _trap_mesh_points(shape, defl=0.3):
    """Triangulation nodes of a shape (global).  Meshing is attached to the shape's faces (harmless)."""
    BRepMesh_IncrementalMesh(shape, defl, False, 0.5, False)
    out = []
    for f in faces(shape):
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None:
            continue
        t = loc.Transformation()
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(t)
            out.append((p.X(), p.Y(), p.Z()))
    return np.array(out) if out else np.zeros((0, 3))


def _trap_edge_points(shape, step=0.05, nmin=8):
    out = []
    for e in subshapes(shape, TopAbs_EDGE):
        c = BRepAdaptor_Curve(TopoDS.Edge_s(e))
        u0, u1 = c.FirstParameter(), c.LastParameter()
        p0, p1 = c.Value(u0), c.Value(u1)
        n = max(nmin, int(p0.Distance(p1) / step) + 1, nmin if c.GetType() == GeomAbs_Line else 64)
        for k in range(n + 1):
            p = c.Value(u0 + (u1 - u0) * k / n)
            out.append((p.X(), p.Y(), p.Z()))
    return np.array(out) if out else np.zeros((0, 3))


# ----------------------------------------------------------------------------------------- 1. trap axis + profile
def _trap_axis_and_faces(trap):
    infos = [surface_info(f) for f in faces(trap)]
    cyl = [d for d in infos if d['type'] == 'cylinder']
    big = max(cyl, key=lambda d: d['radius'] * d['area'])
    a0 = _trap_unit(big['dir'])
    # gather all coaxial revolution faces (cyl/cone/torus parallel to a0, axis within 1e-3 of big's axis)
    p_big = np.array(big['point'])
    pts = []
    for d in infos:
        if d['type'] in ('cylinder', 'cone', 'torus'):
            dr = _trap_unit(d['dir'])
            if abs(abs(dr @ a0) - 1) < 1e-6:
                q = np.array(d.get('point', d.get('center')))
                w = q - p_big
                off = np.linalg.norm(w - (w @ a0) * a0)
                if off < 1e-3:
                    pts.append(q - ((q - p_big) @ a0) * a0)
    pts = np.array(pts)
    axis_spread = float(np.max(np.linalg.norm(pts - pts.mean(0), axis=1)))
    P0 = pts.mean(0)
    return infos, a0, P0, axis_spread, len(pts)


def _trap_frame(a):
    Y = np.array([0.0, 1.0, 0.0])
    u = Y - (Y @ a) * a
    u /= np.linalg.norm(u)
    v = np.cross(a, u)
    return u, v


def _trap_local(pts, O, a, u, v):
    d = np.asarray(pts) - O
    s = d @ a
    x, y = d @ u, d @ v
    return s, np.hypot(x, y), np.degrees(np.arctan2(y, x))


def _trap_face_table(trap, infos, O, a, u, v):
    """Per-face s/r/phi ranges from boundary-edge sample points, coaxial classification."""
    rows = []
    for i, f in enumerate(faces(trap)):
        d = infos[i]
        ps = _trap_edge_points(f, step=0.5, nmin=8)
        s, r, ph = _trap_local(ps, O, a, u, v)
        cls = 'other'
        if d['type'] in ('cylinder', 'cone', 'torus'):
            dr = _trap_unit(d['dir'])
            q = np.array(d.get('point', d.get('center')))
            w = q - O
            off = float(np.linalg.norm(w - (w @ a) * a))
            if abs(abs(dr @ a) - 1) < 1e-6:
                cls = 'coax' if off < 1e-3 else 'parallel'
            elif abs(dr @ a) < 1e-6:
                cls = 'perpendicular'
        elif d['type'] == 'plane':
            n = np.array(d['normal'])
            if abs(abs(n @ a) - 1) < 1e-6:
                cls = 'perp_plane_n%+d' % round(n @ a)
            elif abs(n @ a) < 1e-6:
                cls = 'axial_plane'
        rows.append({'i': i, 'type': d['type'], 'cls': cls, 's': (float(s.min()), float(s.max())),
                     'r': (float(r.min()), float(r.max())), 'phi': (float(ph.min()), float(ph.max())),
                     'area': d['area'], 'radius': d.get('radius'), 'is_hole': d.get('is_hole'),
                     'semi': d.get('semi_angle_deg'), 'dir': d.get('dir'), 'point': d.get('point'),
                     'normal': d.get('normal')})
    return rows


def _trap_meridian(trap, O, a, u, v, phis=(0.0, 45.0, 90.0, 135.0)):
    """Independent profile: section the trap with meridian planes through the axis; return per half-plane
    (phi and phi+180) point lists (s, r)."""
    out = {}
    for ph in phis:
        rd = math.cos(math.radians(ph)) * u + math.sin(math.radians(ph)) * v
        nrm = np.cross(a, rd)
        sec = section(trap, tuple(O), tuple(nrm))
        P = _trap_edge_points(sec, step=0.02, nmin=16)
        d = P - O
        s = d @ a
        x = d @ rd
        out[ph] = (s[x >= 0], x[x >= 0])
        out[(ph + 180.0) % 360.0] = (s[x < 0], -x[x < 0])
    return out


def _trap_profile_from_meridian(mer, s0):
    """Outer radius at stations + collar extent + aperture, per half-plane."""
    stations = [0.5, 25.0, 49.95, 52.0, 55.0, 59.95, 60.05, 61.0, 85.0, 109.5]
    res = {}
    for ph, (s, r) in sorted(mer.items()):
        sp = s - s0
        row = {}
        for st in stations:
            m = np.abs(sp - st) < 0.03
            row['%.2f' % st] = round(float(r[m].max()), 3) if m.any() else None
        big = r > 35.0
        row['collar_s'] = _trap_r3([sp[big].min(), sp[big].max()]) if big.any() else None
        row['collar_r_max'] = round(float(r[big].max()), 3) if big.any() else None
        row['s_min_max'] = _trap_r3([sp.min(), sp.max()])
        ent = (sp > 0.2) & (sp < 1.8)
        row['entrance_inner_r_min'] = round(float(r[ent].min()), 3) if ent.any() else None
        bar = (sp > 61.0) & (sp < 109.0)
        row['barrel_r_max'] = round(float(r[bar].max()), 3) if bar.any() else None
        res['%.0f' % ph] = row
    return res


# ----------------------------------------------------------------------------------------- 3. DMD array
def _trap_dmd_array(sc):
    doc = sc.doc
    top = doc.by_label(_TRAP_DMD_CONTAINER)
    cands = []
    for n in doc.descendants(top):
        r = doc.obj[n]
        if not r['brp'] or not doc.effective_visible(n):
            continue
        sh = doc.shape(n)
        for i, f in enumerate(faces(sh)):
            d = surface_info(f)
            if d['type'] != 'plane':
                continue
            vs = np.array([(lambda p: (p.X(), p.Y(), p.Z()))(BRep_Tool.Pnt_s(TopoDS.Vertex_s(x)))
                           for x in subshapes(f, TopAbs_VERTEX)])
            nrm = np.array(d['normal'])
            e1 = _trap_unit(np.cross(nrm, [1.0, 0, 0]) if abs(nrm[0]) < 0.9 else np.cross(nrm, [0, 1.0, 0]))
            # use the global X/Y axes when the normal is along Z (the case here)
            if abs(abs(nrm[2]) - 1) < 1e-6:
                ex, ey = np.array([1.0, 0, 0]), np.array([0, 1.0, 0])
            else:
                ex, ey = e1, np.cross(nrm, e1)
            px, py = vs @ ex, vs @ ey
            w, h = px.max() - px.min(), py.max() - py.min()
            rect = abs(d['area'] - w * h) < 1e-3 * w * h
            cands.append((abs(w - 19.35) + abs(h - 12.10), n, r['label'], i, d, vs, w, h, rect, ex, ey))
    cands.sort(key=lambda c: c[0])
    best = cands[0]
    err, n, label, i, d, vs, w, h, rect, ex, ey = best
    assert err < 0.2 and rect, 'DMD array face not found as expected (%r)' % ((err, rect),)
    nrm = np.array(d['normal'])
    px, py = vs @ ex, vs @ ey
    zc = float(np.mean(vs @ nrm))
    corners = np.array([cx * ex + cy * ey + zc * nrm for cx, cy in
                        ((px.min(), py.min()), (px.max(), py.min()), (px.max(), py.max()), (px.min(), py.max()))])
    centre = corners.mean(0)
    return {'object': n, 'label': label, 'face_index': i, 'centre': centre, 'normal': nrm, 'width_x': float(w),
            'height_y': float(h), 'area': float(d['area']), 'corners': corners, 'n_vertices': int(len(vs)),
            'second_best_err': float(cands[1][0]) if len(cands) > 1 else None}


# ----------------------------------------------------------------------------------------- 3. off-state hull
def _trap_hull_points(corners, E, a, u, v, r_ap, n=72):
    rc = r_ap / math.cos(math.pi / n)        # circumscribed polygon: hull contains the true hull
    circ = [E + rc * (math.cos(2 * math.pi * k / n) * u + math.sin(2 * math.pi * k / n) * v) for k in range(n)]
    return np.vstack([corners, np.array(circ)])


def _trap_hull_solid(P):
    from scipy.spatial import ConvexHull
    H = ConvexHull(P)
    sew = BRepBuilderAPI_Sewing(1e-6)
    for tri in H.simplices:
        poly = BRepBuilderAPI_MakePolygon()
        for k in tri:
            poly.Add(gp_Pnt(*map(float, P[k])))
        poly.Close()
        sew.Add(BRepBuilderAPI_MakeFace(poly.Wire(), True).Face())
    sew.Perform()
    shell = TopoDS.Shell_s(subshapes(sew.SewedShape(), TopAbs_SHELL)[0])
    ms = BRepBuilderAPI_MakeSolid(shell)
    sol = ms.Solid()
    BRepLib.OrientClosedSolid_s(sol)
    return sol, H


def _trap_convex_section(P, origin, nrm):
    """Section polygon of conv(P) with the plane (origin, nrm): hull of edge-plane crossings."""
    d = (P - origin) @ nrm
    pts = list(P[np.abs(d) < 1e-9])
    pos, neg = np.where(d > 1e-9)[0], np.where(d < -1e-9)[0]
    for i in pos:
        for j in neg:
            t = d[i] / (d[i] - d[j])
            pts.append(P[i] + t * (P[j] - P[i]))
    return np.array(pts)


def _trap_poly2d(pts2):
    from scipy.spatial import ConvexHull
    H = ConvexHull(pts2)
    poly = pts2[H.vertices]
    x, y = poly[:, 0], poly[:, 1]
    x1, y1 = np.roll(x, -1), np.roll(y, -1)
    cr = x * y1 - x1 * y
    A = cr.sum() / 2
    cx = ((x + x1) * cr).sum() / (6 * A)
    cy = ((y + y1) * cr).sum() / (6 * A)
    return poly, abs(A), (cx, cy)


def _trap_in_poly(p, poly):
    """Point in convex polygon (any orientation)."""
    s = None
    for k in range(len(poly)):
        a, b = poly[k], poly[(k + 1) % len(poly)]
        c = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(c) < 1e-12:
            continue
        if s is None:
            s = c > 0
        elif (c > 0) != s:
            return False
    return True


def _trap_poly_dist(p, poly):
    if _trap_in_poly(p, poly):
        return 0.0
    best = 1e18
    for k in range(len(poly)):
        a, b = np.array(poly[k]), np.array(poly[(k + 1) % len(poly)])
        ab = b - a
        t = max(0.0, min(1.0, float((np.array(p) - a) @ ab / (ab @ ab))))
        best = min(best, float(np.linalg.norm(np.array(p) - (a + t * ab))))
    return best


def _trap_pt_tri_dist(Pts, A, B, C):
    """Euclidean distances from points (N,3) to triangles (M,3 each); returns (N,) min over triangles.
    Ericson, Real-Time Collision Detection 5.1.5, vectorised."""
    best = np.full(len(Pts), np.inf)
    for k in range(len(A)):
        a, b, c = A[k], B[k], C[k]
        ab, ac = b - a, c - a
        ap = Pts - a
        d1, d2 = ap @ ab, ap @ ac
        bp = Pts - b
        d3, d4 = bp @ ab, bp @ ac
        cp = Pts - c
        d5, d6 = cp @ ab, cp @ ac
        vc = d1 * d4 - d3 * d2
        vb = d5 * d2 - d1 * d6
        va = d3 * d6 - d5 * d4
        den = va + vb + vc
        den = np.where(np.abs(den) < 1e-300, 1e-300, den)
        v = vb / den
        w = vc / den
        q = a + np.outer(v, ab) + np.outer(w, ac)                       # interior
        # edge AB
        m = (vc <= 0) & (d1 >= 0) & (d3 <= 0)
        t = d1 / np.where(d1 - d3 == 0, 1, d1 - d3)
        q[m] = a + np.outer(t[m], ab)
        # edge AC
        m2 = (vb <= 0) & (d2 >= 0) & (d6 <= 0)
        t = d2 / np.where(d2 - d6 == 0, 1, d2 - d6)
        q[m2] = a + np.outer(t[m2], ac)
        # edge BC
        m3 = (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0)
        t = (d4 - d3) / np.where((d4 - d3) + (d5 - d6) == 0, 1, (d4 - d3) + (d5 - d6))
        q[m3] = b + np.outer(t[m3], c - b)
        # vertices
        q[(d1 <= 0) & (d2 <= 0)] = a
        q[(d3 >= 0) & (d4 <= d3)] = b
        q[(d6 >= 0) & (d5 <= d6)] = c
        best = np.minimum(best, np.linalg.norm(Pts - q, axis=1))
    return best


def _trap_hull_exact_dist(H, P, pts, cap=None):
    """Exact distance from points to the convex hull solid (0 inside).  Points whose facet-plane bound already
    exceeds `cap` keep that bound (a lower bound of their distance, > cap)."""
    pl = _trap_hull_plane_dist(H, pts)
    out = np.where(pl > 0, pl, 0.0)
    m = (pl > 0) if cap is None else ((pl > 0) & (pl <= cap))
    if m.any():
        T = H.simplices
        out[m] = _trap_pt_tri_dist(pts[m], P[T[:, 0]], P[T[:, 1]], P[T[:, 2]])
    return out


def _trap_hull_plane_dist(H, pts):
    """max over hull facets of the signed plane distance: a LOWER bound of the Euclidean distance outside."""
    eq = H.equations
    return (pts @ eq[:, :3].T + eq[:, 3]).max(axis=1)


# ----------------------------------------------------------------------------------------- analytic trap envelope
def _trap_env_dist(pts, O, a, u, v, s0):
    """Distance from points to the trap envelope (tube r 31.75 s' 0..110 + collar r 38.5 s' 50..60).
    Conservative (envelope ignores chamfers/pockets).  Second-method cross-check of BRepExtrema."""
    s, r, _ = _trap_local(pts, O, a, u, v)
    s = s - s0
    best = np.full(len(pts), np.inf)
    for (sa, sb, R) in ((0.0, 110.0, 31.75), (50.0, 60.0, 38.5)):
        ds = np.maximum(np.maximum(sa - s, 0.0), s - sb)
        dr = np.maximum(r - R, 0.0)
        best = np.minimum(best, np.hypot(ds, dr))
    return best


# ----------------------------------------------------------------------------------------- main
def measure_topic_trap(sc):
    """JSON-serialisable result dict (see module docstring)."""
    return _trap_clean(_trap_measure(sc))


def _trap_measure(sc):
    out = {'topic': 'trap', 'units': 'mm, global FreeCAD frame (+Y up, +Z image axis)',
           'conventions': {"s": "axial coordinate, 0 at the trap's entrance (front) face, + toward the rear",
                           'a': 'axis unit vector, entrance -> rear',
                           'u': 'perpendicular to a, closest to global +Y', 'v': 'a x u',
                           'phi': 'radial direction = cos(phi) u + sin(phi) v (degrees)'}}
    trap = sc['trap']
    names = sc.names('trap')
    assert len(names) == 1 and sc.doc.obj[names[0]]['label'] == 'Beam Trap EO 13-516'
    nsol, nfac = len(solids(trap)), len(faces(trap))
    assert nsol == 1 and nfac == 464, (nsol, nfac)
    tb = bbox(trap)
    out['object'] = {'fcstd_name': names[0], 'label': 'Beam Trap EO 13-516', 'solids': nsol, 'faces': nfac,
                     'volume_mm3': round(volume(trap), 3), 'bbox': _trap_r3(tb)}

    # ---------------- axis + frame
    infos, a, P0, spread, ncoax = _trap_axis_and_faces(trap)
    u, v = _trap_frame(a)
    # orientation: a must point entrance -> rear.  The entrance is the end with the big through-opening (r 25.5).
    rows = _trap_face_table(trap, infos, P0, a, u, v)
    ent_cyl = [r for r in rows if r['type'] == 'cylinder' and r['cls'] == 'coax' and r['is_hole']
               and abs(r['radius'] - 25.5) < 0.05]
    assert ent_cyl, 'entrance bore r 25.5 not found'
    if np.mean([r['s'][0] for r in ent_cyl]) > 55.0:
        a = -a
        u, v = _trap_frame(a)
        rows = _trap_face_table(trap, infos, P0, a, u, v)
    s_lo = min(r['s'][0] for r in rows)
    s_hi = max(r['s'][1] for r in rows)
    O = P0 + s_lo * a                       # entrance face centre: s' = 0
    for r in rows:
        r['s'] = (r['s'][0] - s_lo, r['s'][1] - s_lo)
    L = s_hi - s_lo
    Rr = O + L * a
    out['axis'] = {
        'entrance_centre': _trap_r3(O), 'rear_centre': _trap_r3(Rr), 'a': _trap_r3(a, 6), 'u': _trap_r3(u, 6),
        'v': _trap_r3(v, 6), 'total_length': round(L, 3),
        'how': 'a = axis of the largest coaxial cylinder (OD tube face); axis point = mean of %d coaxial '
               'cylinder/cone/torus axis points (max spread %.2e mm); s range from boundary-edge samples of all '
               'faces; entrance = end carrying the r 25.5 through-bore' % (ncoax, spread),
        'angles_deg': {'to_+X': round(math.degrees(math.acos(a[0])), 3), 'to_+Y': round(math.degrees(math.acos(a[1])), 3),
                       'to_+Z': round(math.degrees(math.acos(a[2])), 3),
                       'elevation_above_XZ_plane': round(math.degrees(math.asin(a[1])), 3),
                       'plan_azimuth_atan2(ax,az)': round(math.degrees(math.atan2(a[0], a[2])), 3)},
        'closed_form': 'a = (-sin48/sqrt2, +sin48/sqrt2, cos48) to %.1e' % float(np.linalg.norm(
            a - np.array([-math.sin(math.radians(48)) / math.sqrt(2), math.sin(math.radians(48)) / math.sqrt(2),
                          math.cos(math.radians(48))]))),
    }

    # ---------------- profile from face types
    def ftab(sel):
        return [{'face': r['i'], 'type': r['type'], 's': _trap_r3(r['s']), 'r': _trap_r3(r['r']),
                 'radius': (round(r['radius'], 4) if r['radius'] else None),
                 'hole': r['is_hole'], 'semi_deg': (round(r['semi'], 3) if r['semi'] else None),
                 'phi': _trap_r3(r['phi'], 1), 'area': round(r['area'], 3)} for r in rows if sel(r)]
    coax = ftab(lambda r: r['cls'] == 'coax' and r['area'] > 1.0)
    perp_planes = ftab(lambda r: r['cls'].startswith('perp_plane') and r['area'] > 20.0)
    out['profile_faces'] = {'coaxial_revolution_faces': coax, 'planes_perpendicular_to_axis': perp_planes,
                            'how': 'surface_info per face; s/r/phi ranges from boundary-edge point samples'}
    # outer OD on the rear barrel: any face reaching beyond r 31.76 in s' (60.05, 110)?
    rb = [r for r in rows if r['s'][1] > 60.05 and r['s'][0] < 110.0 and r['r'][1] > 31.76]
    outer_on_barrel = [r for r in rows if r['s'][0] >= 60.05 and r['r'][1] > 31.0 and r['area'] > 0.0]
    barrel_faces = sorted({r['i'] for r in outer_on_barrel})
    assert not rb and barrel_faces == [4, 5, 6, 8, 11, 12, 13, 16], (rb, barrel_faces)
    od_cyl = [r for r in rows if r['type'] == 'cylinder' and r['cls'] == 'coax' and not r['is_hole']]
    collar_cyl = [r for r in od_cyl if abs(r['radius'] - 38.5) < 1e-3]
    tube_cyl = [r for r in od_cyl if abs(r['radius'] - 31.75) < 1e-3]
    groove = [r for r in od_cyl if abs(r['radius'] - 30.5) < 1e-3 and r['s'][1] - r['s'][0] > 9]
    flank = [r for r in rows if r['cls'] == 'perp_plane_n+1' and r['r'][1] > 37.9 and 59 < r['s'][0] < 61]
    front_flank = [r for r in rows if r['cls'] == 'perp_plane_n-1' and r['r'][1] > 37.9 and 49 < r['s'][0] < 51]
    assert collar_cyl and tube_cyl and groove and flank and front_flank
    collar_chamfer = [r for r in rows if r['type'] == 'cone' and r['cls'] == 'coax' and r['r'][1] > 38.4]
    c_s0 = min(r['s'][0] for r in collar_chamfer + front_flank)
    c_s1 = max(r['s'][1] for r in collar_chamfer + flank)
    s_flank = float(np.mean([r['s'][0] for r in flank]))
    out['geometry'] = {
        'housing_OD': 2 * 31.75, 'housing_OD_faces': sorted({r['i'] for r in tube_cyl}),
        'housing_OD_s_ranges': sorted({tuple(_trap_r3(r['s'])) for r in tube_cyl}),
        'groove_under_collar': {'radius': 30.5, 's': _trap_r3((min(r['s'][0] for r in groove), max(r['s'][1] for r in groove)))},
        'collar': {'OD': 77.0, 's': _trap_r3((c_s0, c_s1)),
                   's_cylindrical_part': _trap_r3((min(r['s'][0] for r in collar_cyl), max(r['s'][1] for r in collar_cyl))),
                   'edge_chamfers': '0.5 x 45 deg on all four edges (cones r 38.0-38.5 and r 30.5-31.0)',
                   'rear_flank_plane': {'s': round(s_flank, 3), 'point': _trap_r3(O + s_flank * a),
                                        'normal_out': _trap_r3(a, 6),
                                        'flat_annulus_r': _trap_r3((min(r['r'][0] for r in flank), max(r['r'][1] for r in flank))),
                                        'faces': [r['i'] for r in flank]},
                   'front_flank_s': round(float(np.mean([r['s'][0] for r in front_flank])), 3),
                   'construction': 'split ring fused to the tube: two halves, split planes at phi ~ -33.8 / 146.2 '
                                   '(axial planes, gap ~0.25 mm), two tangential M3 clamp screws (heads r 2.85 in '
                                   'r 3.1 counterbores, clearance r 1.6, tapped r 1.25) at phi ~ -31 and ~144, a radial '
                                   'r 2.5 (dia 5.0) hole at phi ~ -123.8 (axis direction (0.473,-0.473,0.743)), '
                                   'all inside s 50..60'},
        'rear_barrel': {'OD': 63.5, 's': _trap_r3((max(r['s'][1] for r in groove), L)),
                        'length': round(L - max(r['s'][1] for r in groove), 3),
                        'faces_reaching_beyond_r_31.76_at_s_60.05_to_110': sorted({r['i'] for r in rb}),
                        'faces_with_r_above_31_on_barrel': barrel_faces,
                        'faces_with_r_above_31_on_barrel_note': 'faces 4/5 = OD cylinder halves, 6 = 0.1 mm groove step, '
                                                                '16 = rear face, 8/11/12/13 = counterbore cones of the '
                                                                'recessed rear screws (r <= 31.25, inside s 109.7..110)',
                        'features_on_OD': 'none: only the OD cylinder (two half faces), the 0.1 mm groove step at s 60.0-60.1 and the rear face'},
        'entrance': {'aperture_diameter': 51.0, 'aperture_s': [0.0, 2.0], 'bore_diameter_behind': 56.7,
                     'front_face': 'flat annulus r 25.5..31.75 at s 0 with three recessed socket screws (r 1.5 heads) on r 29.45 at phi ~56, 176, -64'},
        'inside': 'bore r 28.35 from s 2 to 108; absorber cone (semi-angle 19.5 deg) apex at s 28.366 on the axis, base r 28.2 at s 108',
        'rear_end': 'flat face at s 110 (OD 63.5); central countersunk screw (countersink r 3.47, 0.62 deep, head r 2.85), '
                    'three recessed screws (r 1.5) on r 29.45 at phi ~56, 176, -64; nothing protrudes beyond s 110',
    }
    # cross-check numbers from face table
    ap = [r for r in ent_cyl]
    out['geometry']['entrance']['aperture_faces'] = [r['i'] for r in ap]
    out['geometry']['entrance']['aperture_s_measured'] = _trap_r3((min(r['s'][0] for r in ap), max(r['s'][1] for r in ap)))

    # ---------------- second method: meridian sections
    mer = _trap_meridian(trap, P0, a, u, v)
    out['profile_meridian_check'] = {
        'how': 'BRepAlgoAPI_Section of the trap with 4 meridian planes through the axis (8 half-planes), section '
               'edges sampled every 0.02 mm, max radius in +-0.03 mm windows around each station',
        'by_half_plane_phi': _trap_profile_from_meridian(mer, float(s_lo)),
    }
    out['_mer'] = mer
    out['_s_lo'] = float(s_lo)

    _trap_log('profile done')
    # ---------------- 2. pose / clamp frame
    def yax(s):
        return float((O + s * a)[1])
    C = O + s_flank * a
    out['pose'] = {
        'entrance_centre': _trap_r3(O), 'rear_centre': _trap_r3(Rr),
        'axis_height_above_board_at_flank': round(C[1] - _TRAP_BOARD_TOP_Y, 3),
        'axis_height_above_board_at_rear_end': round(Rr[1] - _TRAP_BOARD_TOP_Y, 3),
        'clamp_frame': {'origin_on_axis_at_rear_flank': _trap_r3(C), 'a': _trap_r3(a, 6), 'u_up': _trap_r3(u, 6),
                        'v_horizontal': _trap_r3(v, 6), 'u_dot_Y': round(float(u[1]), 6),
                        'note': 'right-handed (a, u, v); v has zero Y component'},
        'axis_point_formula': 'P(s) = entrance_centre + s * a',
    }

    # ---------------- 3. DMD + off-state beam
    dmd = _trap_dmd_array(sc)
    Cd, nd = dmd['centre'], dmd['normal']
    w = Cd - O
    t_ax = float(w @ a)
    perp = w - t_ax * a
    ang = math.degrees(math.acos(abs(float(a @ nd))))
    out['dmd'] = {
        'array_face': {'object': dmd['object'], 'label': dmd['label'], 'face_index': dmd['face_index'],
                       'centre': _trap_r3(dmd['centre']), 'normal': _trap_r3(nd, 6),
                       'size_x_by_y': _trap_r3((dmd['width_x'], dmd['height_y']), 4), 'area': round(dmd['area'], 3),
                       'corners': [_trap_r3(c) for c in dmd['corners']],
                       'how': 'planar face under container %r whose rectangle best matches 19.35 x 12.10 '
                              '(area = w*h to 1e-3, %d vertices on the rectangle outline)' % (_TRAP_DMD_CONTAINER, dmd['n_vertices'])},
        'axis_to_dmd_centre_distance': round(float(np.linalg.norm(perp)), 3),
        'axis_foot_point_s': round(t_ax, 3),
        'axis_foot_point': _trap_r3(O + t_ax * a),
        'dmd_centre_offset_from_axis_in_uv': _trap_r3((perp @ u, perp @ v)),
        'angle_axis_to_dmd_normal_deg': round(ang, 3),
        'entrance_to_dmd_centre_distance': round(float(np.linalg.norm(w)), 3),
        'axis_hits_dmd_plane_at': None,
    }
    tpl = float(((Cd - O) @ nd) / (a @ nd))
    hit = O + tpl * a
    out['dmd']['axis_hits_dmd_plane_at'] = {'point': _trap_r3(hit), 'offset_from_array_centre_xy': _trap_r3(hit - Cd),
                                            's': round(tpl, 3)}

    # hull
    r_ap = 25.5
    P = _trap_hull_points(dmd['corners'], O, a, u, v, r_ap)
    hull, H = _trap_hull_solid(P)
    hv = volume(hull)
    assert abs(hv - H.volume) < 1e-3 * H.volume, (hv, H.volume)
    Lh = float(np.linalg.norm(O - Cd))
    nh = (O - Cd) / Lh
    e1 = _trap_unit(np.array([0, 1.0, 0]) - nh[1] * nh)
    e2 = np.cross(nh, e1)
    secs = []
    for t in list(np.arange(0.0, Lh, 20.0)) + [Lh]:
        p0 = Cd + t * nh
        sp = _trap_convex_section(P, p0, nh)
        loc2 = np.c_[(sp - p0) @ e1, (sp - p0) @ e2]
        if len(sp) >= 3:
            poly, A, (c1, c2) = _trap_poly2d(loc2)
            cen = p0 + c1 * e1 + c2 * e2
        else:
            A, cen = 0.0, p0
        secs.append({'t': round(float(t), 3), 'axis_point': _trap_r3(p0), 'centroid': _trap_r3(cen),
                     'extent_e1': _trap_r3((loc2[:, 0].min(), loc2[:, 0].max())),
                     'extent_e2': _trap_r3((loc2[:, 1].min(), loc2[:, 1].max())), 'area': round(A, 3),
                     'global_bbox': _trap_r3(list(sp.min(0)) + list(sp.max(0)))})
    hb = bbox(hull)
    plan_hull, plan_A, _ = _trap_poly2d(P[:, [0, 2]])
    out['offstate_beam'] = {
        'model': 'convex hull of the DMD array rectangle (4 corners) and the entrance aperture circle (r 25.5 at s 0, '
                 'as a circumscribed 72-gon, r %.4f) -> polyhedral solid (scipy ConvexHull -> sewn triangles)' % (r_ap / math.cos(math.pi / 72)),
        'volume_mm3': round(hv, 3), 'bbox': _trap_r3(hb), 'length_dmd_centre_to_entrance_centre': round(Lh, 3),
        'section_frame': {'n': _trap_r3(nh, 6), 'e1_near_Y': _trap_r3(e1, 6), 'e2': _trap_r3(e2, 6),
                          'how': 'planes perpendicular to the line DMD centre -> entrance centre, every 20 mm from the '
                                 'DMD centre (t), plus the entrance; exact convex section of the point hull'},
        'sections': secs,
        'plan_xz_polygon': [_trap_r3(p) for p in plan_hull], 'plan_xz_area': round(plan_A, 3),
    }

    _trap_log('hull done')
    # ---------------- parts
    fixed_keys = ['stage_fixed', 'mirror', 'evm', 'db9', 'llg', 'condenser', 'breadboard']
    parts = {k: sc[k] for k in fixed_keys + list(_TRAP_MOVING)}
    spreader_box = bbox(sc['spreader'], optimal=False)

    def at_shift(k, s):
        return moved(parts[k], dz=s) if k in _TRAP_MOVING else parts[k]

    _trap_log('parts loaded')
    # per-solid sets with mesh nodes (evm per FreeCAD object so that labels are known)
    sets = {}
    for k in fixed_keys + list(_TRAP_MOVING):
        if k in ('breadboard',):
            continue
        if k == 'evm':
            lst = []
            for n in sc.names('evm'):
                if sc.doc.obj[n]['label'] == '2505028':        # unbounded cylinder artefact (CONVENTIONS.md)
                    continue
                sh = sc.doc.shape(n)
                if max(abs(x) for x in bbox(sh, optimal=False)) > 1e6:
                    continue
                lst.append(('%s %s' % (n, sc.doc.obj[n]['label']), sh))
        else:
            lst = _trap_solid_parts(parts[k], k)
        sets[k] = [(t, s_, _trap_mesh_points(s_, 0.2), len(faces(s_))) for t, s_ in lst]
    _trap_log('meshes done')

    def sweep(fn, exact, k, s, thresh=15.0, max_faces=600):
        """node distances (fn) for every solid of part k at shift s; exact BRepExtrema for solids whose node
        distance is below thresh and that have <= max_faces faces."""
        best = None
        ex = None
        skipped = []
        sh = np.array([0.0, 0.0, s]) if k in _TRAP_MOVING else np.zeros(3)
        for t, sol, q, nf in sets[k]:
            if not len(q):
                continue
            dn = fn(q + sh)
            j = int(np.argmin(dn))
            if best is None or dn[j] < best[0]:
                best = (float(dn[j]), t, q[j] + sh)
            if dn[j] < thresh:
                if nf > max_faces:
                    skipped.append(t)
                    continue
                solm = moved(sol, dz=s) if k in _TRAP_MOVING else sol
                r = min_distance(exact, solm)
                if r is not None and (ex is None or r[0] < ex[0]):
                    ex = (r[0], t, r[1], r[2], solm)
        rec = {'node_min_distance': round(best[0], 3), 'node_solid': best[1], 'node_point': _trap_r3(best[2])}
        if ex is not None:
            rec.update(exact_min_distance=round(ex[0], 3), exact_solid=ex[1], exact_point_on_ref=_trap_r3(ex[2]),
                       exact_point_on_part=_trap_r3(ex[3]))
            if ex[0] < 1e-3:
                rec['overlap_volume_mm3'] = round(_trap_overlap(exact, ex[4]), 4)
        if skipped:
            rec['exact_skipped_large_solids'] = skipped
        return rec

    # ---------------- 3b. beam clearances
    hb = bbox(hull)

    def f_beam(q):
        return _trap_hull_exact_dist(H, P, q, cap=30.0)
    beam = {}
    for s in _TRAP_SHIFTS:
        row = {}
        for k in ['stage_fixed', 'mirror', 'db9', 'llg', 'condenser', 'evm'] + list(_TRAP_MOVING):
            if k not in _TRAP_MOVING and s != 0.0:
                continue
            _trap_log('beam vs %s s=%g' % (k, s))
            row[k] = sweep(f_beam, hull, k, s, thresh=(5.0 if k == 'evm' else 15.0))
        if s == 0.0:
            row['spreader'] = {'bbox_gap': round(_trap_box_gap(hb, spreader_box), 3), 'method': 'bbox only'}
            row['breadboard'] = {'analytic_gap_to_top_face': round(hb[1] - _TRAP_BOARD_TOP_Y, 3),
                                 'method': 'lowest hull point y minus board top y (hull plan inside the board)'}
        beam['s=%+g' % s] = row
    # every evm object within 5 mm of the beam (node distances; exact for small objects)
    near = []
    for t, sol, q, nf in sets['evm']:
        dn = f_beam(q)
        if dn.min() > 5.0:
            continue
        rec = {'object': t, 'faces': nf, 'node_min_distance': round(float(dn.min()), 3),
               'nodes_inside_hull': int((dn == 0).sum()), 'nearest_node': _trap_r3(q[int(np.argmin(dn))])}
        if nf <= 600:
            r = min_distance(hull, sol)
            rec['exact_min_distance'] = round(r[0], 3)
            rec['exact_point_on_part'] = _trap_r3(r[2])
            if r[0] < 1e-3:
                rec['overlap_volume_mm3'] = round(_trap_overlap(hull, sol), 4)
        near.append(rec)
    near.sort(key=lambda d: (d.get('exact_min_distance', d['node_min_distance']), d['object']))
    beam['evm_objects_within_5mm'] = near
    beam['how'] = ('node_min_distance: BRepMesh nodes (deflection 0.2) of every solid, exact point-to-hull-triangle '
                   'distance (upper bound of the true distance; nodes beyond 30 mm keep the facet-plane lower bound); '
                   'exact_min_distance: BRepExtrema hull vs solid, run for solids whose node distance is < 15 mm '
                   '(< 5 mm for evm) and that have <= 600 faces')
    out['offstate_beam']['clearance_to_parts'] = beam

    _trap_log('beam clearances done')
    # ---------------- 4. neighbourhood of the trap
    def f_trap(q):
        return _trap_env_dist(q, O, a, u, v, 0.0)
    nb = {}
    for s in _TRAP_SHIFTS:
        for k in _TRAP_MOVING:
            _trap_log('trap vs %s s=%g' % (k, s))
            nb['%s s=%+g' % (k, s)] = sweep(f_trap, trap, k, s, thresh=(50.0 if k.startswith('lens') else 15.0))
    for k in ['stage_fixed', 'mirror', 'evm', 'db9', 'llg', 'condenser']:
        _trap_log('trap vs %s' % k)
        nb[k] = sweep(f_trap, trap, k, 0.0)
    nb['spreader'] = {'bbox_gap': round(_trap_box_gap(bbox(trap, optimal=False), spreader_box), 3), 'method': 'bbox only'}
    nb['breadboard'] = {'analytic_gap_to_top_face': round(tb[1] - _TRAP_BOARD_TOP_Y, 3),
                        'method': 'lowest trap point y minus board top y'}
    out['neighbours'] = {'values': nb, 'how': (
        'node_min_distance: BRepMesh nodes (deflection 0.2) of each part vs the analytic trap envelope (tube r 31.75 '
        's 0..110 + collar r 38.5 s 50..60; the envelope is up to ~0.5 mm larger than the trap at chamfers, so this '
        'slightly underestimates); exact_min_distance: BRepExtrema trap vs the solids whose node distance is < 15 mm '
        '(< 50 mm for lens_a / lens_b)')}

    _trap_log('neighbours done')
    # ---------------- 5. tower site
    bb = parts['breadboard']
    holes = set()
    for f in faces(bb):
        d = surface_info(f)
        if d['type'] == 'cylinder' and d['is_hole'] and abs(abs(d['dir'][1]) - 1) < 1e-6 and abs(d['radius'] - 2.5) < 0.01:
            holes.add((round(d['point'][0], 3), round(d['point'][2], 3)))
    holes = sorted(holes)
    assert len(holes) == 144, len(holes)
    plan_trap, _, _ = _trap_poly2d(_trap_mesh_points(trap, 0.3)[:, [0, 2]])
    stage_box = bbox(parts['stage_fixed'], optimal=True)
    db9_box = bbox(parts['db9'], optimal=True)
    Cp = (float(C[0]), float(C[2]))
    inter = IntCurvesFace_ShapeIntersector()
    inter.Load(trap, 1e-6)
    hl = []
    for (x, z) in holes:
        if x >= -77.0:
            continue
        dpl = math.hypot(x - Cp[0], z - Cp[1])
        ds = math.hypot(max(stage_box[0] - x, 0, x - stage_box[3]), max(stage_box[2] - z, 0, z - stage_box[5]))
        dd = math.hypot(max(db9_box[0] - x, 0, x - db9_box[3]), max(db9_box[2] - z, 0, z - db9_box[5]))
        inter.Perform(gp_Lin(gp_Pnt(x, -1000.0, z), gp_Dir(0, 1, 0)), -1e9, 1e9)
        ys = sorted(inter.Pnt(i).Y() for i in range(1, inter.NbPnt() + 1))
        hl.append({'x': x, 'z': z, 'plan_dist_to_clamp_origin': round(dpl, 3), 'within_80': dpl <= 80.0,
                   'gap_to_stage_fixed_bbox': round(ds, 3), 'blocked_by_stage_3mm': ds < 3.0,
                   'gap_to_db9_bbox': round(dd, 3), 'blocked_by_db9_5mm': dd < 5.0,
                   'under_beam_plan': _trap_in_poly((x, z), plan_hull),
                   'plan_dist_to_beam': round(_trap_poly_dist((x, z), plan_hull), 3),
                   'under_trap_plan': _trap_in_poly((x, z), plan_trap),
                   'plan_dist_to_trap_outline': round(_trap_poly_dist((x, z), plan_trap), 3),
                   'trap_lowest_y_above': round(ys[0], 3) if ys else None,
                   'vertical_clear_above_board': round(ys[0] - _TRAP_BOARD_TOP_Y, 3) if ys else None})
    # axis projection along the barrel
    axis_plan = [{'s': s, 'x': round(float((O + s * a)[0]), 3), 'z': round(float((O + s * a)[2]), 3),
                  'y_axis': round(yax(s), 3)} for s in (0.0, 50.0, 60.0, 70.0, 80.0, 90.0, 100.0, 110.0)]
    Rring = 31.75 + _TRAP_CLAMP_WALL
    heights = []
    for wdt in (10.0, 15.0, 20.0, 25.0, 30.0, 40.0, 50.0):
        s_end = s_flank + wdt
        top = yax(s_end) + Rring * math.sqrt(1 - a[1] ** 2)
        heights.append({'clamp_width_from_flank': wdt, 's_end': round(s_end, 3), 'ring_top_y': round(top, 3),
                        'height_above_board': round(top - _TRAP_BOARD_TOP_Y, 3)})
    trap_top = tb[4]
    out['tower_site'] = {
        'breadboard_holes_r2.5_found': len(holes),
        'clamp_origin_plan_xz': _trap_r3(Cp), 'clamp_origin_y': round(float(C[1]), 3),
        'axis_plan_projection': axis_plan,
        'trap_bbox_plan': {'x': _trap_r3((tb[0], tb[3])), 'z': _trap_r3((tb[2], tb[5]))},
        'trap_plan_outline_xz': [_trap_r3(p) for p in plan_trap],
        'stage_fixed_bbox_optimal': _trap_r3(stage_box), 'db9_bbox_optimal': _trap_r3(db9_box),
        'holes_x_lt_-77': hl,
        'ring_top_height_table': heights,
        'ring_outer_radius_used': Rring,
        'ring_top_formula': 'y_top = y_axis(s_end) + R_ring * sqrt(1 - a_y^2) = y_axis(s_end) + %.4f * R_ring' % math.sqrt(1 - a[1] ** 2),
        'trap_top_y': round(trap_top, 3), 'trap_top_above_board': round(trap_top - _TRAP_BOARD_TOP_Y, 3),
        'collar_top_y': round(yax(s_flank) + 38.5 * math.sqrt(1 - a[1] ** 2), 3),
        'ring_lowest_point_(phi=180)': [{'s': round(s_, 3), 'point': _trap_r3(O + s_ * a - Rring * u),
                                         'height_above_board': round(float((O + s_ * a - Rring * u)[1]) - _TRAP_BOARD_TOP_Y, 3)}
                                        for s_ in (s_flank, s_flank + 15.0, s_flank + 30.0)],
        'ring_extreme_x_(phi=90, -x side)': [{'s': round(s_, 3), 'point': _trap_r3(O + s_ * a + Rring * v)}
                                             for s_ in (s_flank, s_flank + 15.0, s_flank + 30.0)],
        'ring_note': 'ring = disc of outer radius R_ring perpendicular to a; phi=180 (-u) is its lowest point, '
                     'phi=90 (+v, horizontal) its -x extreme',
    }

    _trap_log('tower site done')
    # ---------------- 6. clamp band free directions
    band = (s_flank, s_flank + 30.0)
    r_in, r_out = 31.75, 31.75 + _TRAP_CLAMP_WALL + _TRAP_BOSS_REACH
    # exact: solid envelope cylinder (r_out over the band) vs each part
    cyl_o = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*map(float, O + band[0] * a)), gp_Dir(*map(float, a))), r_out, band[1] - band[0]).Shape()

    def f_band(q):
        s_, r_, _ = _trap_local(q, O, a, u, v)
        ds = np.maximum(np.maximum(band[0] - s_, 0.0), s_ - band[1])
        return np.hypot(ds, np.maximum(r_ - r_out, 0.0))
    env = {}
    for s in _TRAP_SHIFTS:
        for k in [x for x in fixed_keys if x != 'breadboard'] + list(_TRAP_MOVING):
            if k not in _TRAP_MOVING and s != 0.0:
                continue
            env['%s%s' % (k, (' s=%+g' % s) if k in _TRAP_MOVING else '')] = sweep(f_band, cyl_o, k, s)
    env['offstate_beam_hull'] = round(min_distance(cyl_o, hull)[0], 3)
    env['spreader_bbox_gap'] = round(_trap_box_gap(bbox(cyl_o, optimal=False), spreader_box), 3)
    env['breadboard_gap_to_top_face'] = round(bbox(cyl_o)[1] - _TRAP_BOARD_TOP_Y, 3)
    # per direction: free radial reach (mesh nodes of all parts + breadboard top plane), from the barrel surface
    allp = []
    for k, lst in sets.items():
        for t, sol, q, nf in lst:
            if k in _TRAP_MOVING:
                for s in _TRAP_SHIFTS:
                    allp.append(q + np.array([0, 0, s]))
            else:
                allp.append(q)
    allp = np.vstack(allp)
    ss, rr, pp = _trap_local(allp, O, a, u, v)
    m = (ss > band[0] - 3) & (ss < band[1] + 3)
    dirs = []
    for ph in range(0, 360, 15):
        rd = math.cos(math.radians(ph)) * u + math.sin(math.radians(ph)) * v
        # breadboard plane y = -89.3 along this ray from the axis point at mid band
        ymid = yax(0.5 * (band[0] + band[1]))
        rb_hit = (_TRAP_BOARD_TOP_Y - ymid) / rd[1] if rd[1] < -1e-9 else float('inf')
        dphi = np.abs(((pp[m] - ph) + 180) % 360 - 180)
        sel = rr[m][dphi < 7.5]
        robs = float(sel.min()) if sel.size else float('inf')
        reach = min(robs, rb_hit) - r_in
        dirs.append({'phi': ph, 'radial_dir': _trap_r3(rd, 4), 'free_reach_from_barrel': (round(reach, 1) if reach < 1e5 else 'unbounded'),
                     'nearest_part_node_r': (round(robs, 1) if robs < 1e5 else None),
                     'breadboard_hit_r': (round(rb_hit, 1) if rb_hit < 1e5 else None),
                     'free_25mm_beyond_8mm_wall': reach >= _TRAP_CLAMP_WALL + _TRAP_BOSS_REACH})
    out['clamp_band'] = {'band_s': _trap_r3(band), 'envelope_r': [r_in, r_out],
                         'exact_min_distance_envelope_cylinder_to_parts': env,
                         'per_direction': dirs,
                         'how': 'envelope: solid cylinder r %.2f over s %.1f..%.1f vs each part (all shifts): mesh-node '
                                'distances, BRepExtrema for solids whose node distance is < 15 mm; per direction: part mesh nodes within s band +-3 mm and +-7.5 deg of '
                                'the direction, plus the breadboard top plane' % (r_out, band[0], band[1])}
    return out


# ----------------------------------------------------------------------------------------- plots + CLI
def _trap_plots(res, sc, outdir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    os.makedirs(outdir, exist_ok=True)
    mer, s_lo = res['_mer'], res['_s_lo']
    fig, ax = plt.subplots(figsize=(11, 5))
    for ph, (s, r) in sorted(mer.items()):
        sign = 1 if ph < 180 else -1
        ax.plot(s - s_lo, sign * r, ',', ms=1, label='phi %.0f' % ph)
    for x in (0, 50, 60, 110):
        ax.axvline(x, color='0.7', lw=0.5)
    ax.set_xlabel("s (mm, 0 = entrance face)")
    ax.set_ylabel('radius (+: phi<180 half-plane, -: phi+180)')
    ax.set_title('trap meridian sections (independent profile)')
    ax.set_aspect('equal')
    ax.legend(markerscale=10, fontsize=7, loc='lower center', ncol=4)
    fig.savefig(os.path.join(outdir, 'trap_profile.png'), dpi=130, bbox_inches='tight')
    plt.close(fig)

    ts = res['tower_site']
    fig, ax = plt.subplots(figsize=(9, 10))
    tp = np.array(ts['trap_plan_outline_xz'])
    ax.fill(tp[:, 0], tp[:, 1], color='tab:orange', alpha=0.4, label='trap (plan)')
    bp = np.array(res['offstate_beam']['plan_xz_polygon'])
    ax.fill(bp[:, 0], bp[:, 1], color='tab:red', alpha=0.3, label='off-state beam hull (plan)')
    sb = ts['stage_fixed_bbox_optimal']
    ax.add_patch(plt.Rectangle((sb[0], sb[2]), sb[3] - sb[0], sb[5] - sb[2], fill=False, ec='b', label='stage_fixed bbox'))
    db = ts['db9_bbox_optimal']
    ax.add_patch(plt.Rectangle((db[0], db[2]), db[3] - db[0], db[5] - db[2], fill=False, ec='g', label='db9 bbox'))
    xs = [-62.7 + 25 * k for k in range(12)]
    zs = [-106.8 + 25 * k for k in range(12)]
    X, Z = np.meshgrid(xs, zs)
    ax.plot(X.ravel(), Z.ravel(), 'k.', ms=3)
    for h in ts['holes_x_lt_-77']:
        c = 'tab:green' if h['within_80'] else 'k'
        ax.plot(h['x'], h['z'], 'o', mfc='none', mec=c, ms=7)
    ap = np.array([[p['x'], p['z']] for p in ts['axis_plan_projection']])
    ax.plot(ap[:, 0], ap[:, 1], 'm-', lw=1.5, label='trap axis (plan)')
    cx, cz = ts['clamp_origin_plan_xz']
    ax.plot(cx, cz, 'm*', ms=12, label='clamp origin (axis at rear flank)')
    ax.add_patch(plt.Circle((cx, cz), 80, fill=False, ls='--', ec='m'))
    ax.axvline(-77, color='0.5', ls=':')
    ax.set_xlim(-155, 60)
    ax.set_ylim(-225, 90)
    ax.set_aspect('equal')
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('z (mm)')
    ax.set_title('plan view (looking down -Y): breadboard holes, trap, beam, keep-outs')
    ax.legend(fontsize=7, loc='lower right')
    fig.savefig(os.path.join(outdir, 'trap_plan.png'), dpi=130, bbox_inches='tight')
    plt.close(fig)


def _trap_clean(o):
    if isinstance(o, dict):
        return {str(k): _trap_clean(v) for k, v in o.items() if not str(k).startswith('_')}
    if isinstance(o, (list, tuple)):
        return [_trap_clean(v) for v in o]
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    if isinstance(o, np.ndarray):
        return _trap_clean(o.tolist())
    return o


def _measure_trap_main():
    import json
    import time
    t0 = time.time()
    sc = Scene(FCSTD, CACHE)
    res = _trap_measure(sc)
    print('measure: %.1f s' % (time.time() - t0))
    os.makedirs(os.path.join(ROOT, 'measure'), exist_ok=True)
    try:
        _trap_plots(res, sc, os.path.join(ROOT, 'measure', 'plots'))
    except Exception as e:  # plots are a convenience; never lose the JSON over them
        print('plot failed:', e)
    with open(os.path.join(ROOT, 'measure', 'trap.json'), 'w', encoding='utf-8') as f:
        json.dump(_trap_clean(res), f, indent=1, sort_keys=False)
    print('wrote measure/trap.json')

# ====================================================================================================================
# MODULE fx_core.py - shared core: frames, parts, modelling helpers, keep-outs, light paths, checks, export
# ====================================================================================================================
"""fx_core.py - shared core of the fixture generator (import as:  import fx_core as fx).

Infrastructure only, no fixture parts: scene + measurements, frames, a Part container, modelling helpers,
keep-out and light-path solids, collision / clearance checks against the REAL CAD parts at every slide shift,
STEP export and a report.  Reference for builders: dev\\CORE_API.md (read that instead of this source).

Conventions (for the later single-file merge):
  * other project modules are reached only through the aliases  fs (fcstd_scene)  and  fx (this module),
    user variables only through  from user_variables import *;
  * no top-level side effects; the only module state is the lazily filled cache dict _fx_cache;
  * private names start with _fx_.
Frames: every solid is in the GLOBAL frame (mm, +Y up, +Z image axis) with the slide at s = 0.
Machine rules: single-threaded, SetRunParallel(False) on every boolean, whole-solid meshing only.
"""




_fx_cache = {}          # lazily filled caches only (scene, measurements, real solids, nodes, keep-outs, paths)

MEASURE_TOPICS = ('dmd', 'board_stage', 'achromats', 'mirror', 'condenser_llg', 'trap')
REAL_KEYS = tuple(fs.SCENE.keys())
FIXED_KEYS = tuple(k for k in REAL_KEYS if k not in fs.MOVING_KEYS)


# =============================================================================================================
# 0. small utilities
# =============================================================================================================
def _fx_unit(v):
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    if n < 1e-15:
        raise ValueError('zero vector')
    return v / n


def _fx_perp(n):
    """Two unit vectors perpendicular to n (and to each other), right-handed (e1, e2, n)."""
    n = _fx_unit(n)
    t = np.array([0.0, 1.0, 0.0]) if abs(n[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    e1 = _fx_unit(t - (t @ n) * n)
    return e1, np.cross(n, e1)


def _fx_occ(obj):
    """TopoDS_Shape from a Part, cq.Workplane, cq.Shape or TopoDS_Shape."""
    if isinstance(obj, Part):
        return obj.shape
    if isinstance(obj, cq.Workplane):
        vals = [v for v in obj.vals() if isinstance(v, cq.Shape)]
        if not vals:
            raise ValueError('Workplane holds no shape')
        return vals[0].wrapped if len(vals) == 1 else fs.compound([v.wrapped for v in vals])
    if isinstance(obj, cq.Shape):
        return obj.wrapped
    if isinstance(obj, TopoDS_Shape):
        return obj
    raise TypeError('not a shape: %r' % type(obj))


def _fx_cq(shape):
    """CadQuery wrapper (cq.Solid when the shape is a solid or a compound of exactly one solid)."""
    if isinstance(shape, cq.Shape):
        return shape
    sols = fs.solids(shape)
    if len(sols) == 1 and shape.ShapeType() != TopAbs_SOLID:
        shape = sols[0]
    return cq.Shape.cast(shape)


def _fx_like(template, shape):
    """Return shape (TopoDS) in the same kind as template (cq object -> cq.Shape, else TopoDS)."""
    return _fx_cq(shape) if isinstance(template, (cq.Shape, cq.Workplane, Part)) else shape


def _fx_transform(shape, trsf):
    return BRepBuilderAPI_Transform(shape, trsf, True).Shape()


def translated(obj, dx=0.0, dy=0.0, dz=0.0):
    """obj translated by (dx, dy, dz) (cheap: a location).  Same kind out as in (Part -> cq.Shape).
    (Named so that it cannot collide with fs.moved in the single-file merge.)"""
    return _fx_like(obj, fs.moved(_fx_occ(obj), dx, dy, dz))


def _fx_bbox(shape, optimal=True, pad=0.0):
    b = fs.bbox(shape, optimal=optimal)
    return (b[0] - pad, b[1] - pad, b[2] - pad, b[3] + pad, b[4] + pad, b[5] + pad)


def _fx_box_gap(a, b):
    dx = max(0.0, b[0] - a[3], a[0] - b[3])
    dy = max(0.0, b[1] - a[4], a[1] - b[4])
    dz = max(0.0, b[2] - a[5], a[2] - b[5])
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _fx_box_shift(b, dz):
    return (b[0], b[1], b[2] + dz, b[3], b[4], b[5] + dz)


def _fx_nfaces(shape):
    return len(fs.subshapes(shape, TopAbs_FACE))


def _fx_valid(shape):
    return BRepCheck_Analyzer(shape).IsValid()


def sweep_shifts(shifts=None, step=None):
    """Sorted shifts to check a moving/fixed pair at: the listed shifts plus every `step` mm between their
    minimum and maximum (SWEEP_CHECK_STEP by default)."""
    shifts = SLIDE_SHIFTS if shifts is None else shifts
    step = SWEEP_CHECK_STEP if step is None else step
    out = set(round(float(s), 6) for s in shifts)
    lo, hi = min(out), max(out)
    if step and step > 0:
        k = 0
        while lo + k * step < hi - 1e-9:
            out.add(round(lo + k * step, 6))
            k += 1
    return sorted(out)


# =============================================================================================================
# 1. scene and measurements
# =============================================================================================================
def scene():
    """The fcstd_scene.Scene of FCSTD_PATH with the BRep cache CACHE_DIR\\real (singleton).  A missing or stale
    cache is rebuilt once, here, for all keys.  Stale means: another file content (real_cache_ok); a cache of the
    same content under another path or time stamp (a copy, another PC) is re-stamped and reused."""
    if 'scene' not in _fx_cache:
        cdir = os.path.join(CACHE_DIR, 'real')
        real_cache_ok(write=True)
        sc = fs.Scene(FCSTD_PATH, cdir)
        if not sc._cache_ok:
            sc.build_cache()
            _fx_save_json_atomic(os.path.join(cdir, '_content.json'), source_stamp())
        _fx_cache['scene'] = sc
    return _fx_cache['scene']


def resolve_fcstd(path=None):
    """(file, note): FCSTD_PATH when it exists; otherwise a file of the same name in PROJECT_DIR\\input, then in
    PROJECT_DIR (the project unzipped on another PC, where the absolute FCSTD_PATH does not exist).  note says which
    one is used and why; file is None when none of the three exists."""
    path = FCSTD_PATH if path is None else path
    if os.path.isfile(path):
        return path, ''
    name = [p for p in path.replace('\\', '/').split('/') if p][-1]
    for d, where in ((os.path.join(PROJECT_DIR, 'input'), 'input\\ of the project folder'),
                     (PROJECT_DIR, 'the project folder')):
        cand = os.path.join(d, name)
        if os.path.isfile(cand):
            return cand, '(FCSTD_PATH %s does not exist; using the copy in %s)' % (path, where)
    return None, ('FCSTD_PATH %s does not exist, and no file %s is in %s or %s'
                  % (path, name, os.path.join(PROJECT_DIR, 'input'), PROJECT_DIR))


def _fx_file_sha256(path):
    """sha256 of a file's content, computed once per process and (path, size, time stamp)."""
    st = os.stat(path)
    key = ('sha256', os.path.abspath(path), st.st_size, st.st_mtime_ns)
    if key not in _fx_cache:
        h = hashlib.sha256()
        with open(path, 'rb') as f:
            for blk in iter(lambda: f.read(1 << 23), b''):
                h.update(blk)
        _fx_cache[key] = h.hexdigest()
    return _fx_cache[key]


def source_stamp():
    """{'size', 'sha256'} of FCSTD_PATH: the key of every cached measurement and of the real-part cache, and part of
    the run fingerprint.  The file's CONTENT, not its time stamp, so a copy (another folder, another PC, a new time
    stamp) keeps every cache valid."""
    return {'size': int(os.path.getsize(FCSTD_PATH)), 'sha256': _fx_file_sha256(FCSTD_PATH)}


def _fx_legacy_stamp():
    """{'size', 'mtime'} of FCSTD_PATH: the key the measurement cache had until 2026-11-24.  A measurement stamped
    with it is still valid for the file it describes (same size and time stamp, the rule it was cached under) and
    is re-stamped with source_stamp() by the next process that may write (not --status)."""
    st = os.stat(FCSTD_PATH)
    return {'size': int(st.st_size), 'mtime': int(st.st_mtime)}


def _fx_save_json_atomic(path, obj, indent=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path + '.tmp', 'w', encoding='utf-8') as f:
        json.dump(obj, f, indent=indent)
    os.replace(path + '.tmp', path)


def _fx_load_json(path):
    try:
        with open(path, 'r', encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def real_cache_ok(write=False):
    """True when CACHE_DIR\\real holds the real parts of FCSTD_PATH's content.  fcstd_scene keys that cache to the
    file's path, size and time stamp (_source.json); _content.json next to it holds source_stamp().  Same content
    under another path or time stamp: valid, and with write=True _source.json is re-stamped to the current file so
    fcstd_scene reuses the cache.  _source.json matching but no _content.json yet (a cache from before 2026-11-24):
    valid, and with write=True _content.json is added."""
    cdir = os.path.join(CACHE_DIR, 'real')
    st = os.stat(FCSTD_PATH)
    cur = {'path': os.path.abspath(FCSTD_PATH), 'size': st.st_size, 'mtime': int(st.st_mtime)}   # = fs.Scene's key
    old = _fx_load_json(os.path.join(cdir, '_source.json'))
    content = _fx_load_json(os.path.join(cdir, '_content.json'))
    if content is not None:
        if content != source_stamp():
            return False
        if old != cur and write:
            _fx_save_json_atomic(os.path.join(cdir, '_source.json'), cur)
        return True
    if old != cur:
        return False
    if write:
        _fx_save_json_atomic(os.path.join(cdir, '_content.json'), source_stamp())
    return True


def measure_cache_path(topic):
    """CACHE_DIR\\measure\\<topic>.json: {'source': source_stamp(), 'topic', 'seconds', 'result'}."""
    return os.path.join(CACHE_DIR, 'measure', topic + '.json')


def measure_cached(topic):
    """The cached result of one topic if its stamp matches the .FCStd's content (source_stamp; the older size + time
    stamp key is accepted for the same file and re-stamped, see _fx_legacy_stamp) AND its code stamp matches the
    measurement code and the user variables passed to it (measure_code_stamp), else None."""
    path = measure_cache_path(topic)
    if not os.path.exists(path):
        return None
    try:
        with open(path, 'r', encoding='utf-8') as f:
            d = json.load(f)
    except (OSError, ValueError):
        return None
    if d.get('topic') != topic or d.get('code') != measure_code_stamp(topic):
        return None
    if d.get('source') != source_stamp():
        if d.get('source') != _fx_legacy_stamp():
            return None
        if not _fx_cache.get('read_only'):          # --status writes nothing
            d['source_before'] = d['source']
            d['source'] = source_stamp()
            _fx_save_json_atomic(path, d, indent=1)
    return d['result']


def _fx_measure_mods():
    return {'dmd': measure_dmd, 'board_stage': measure_board_stage, 'achromats': measure_achromats,
            'mirror': measure_mirror, 'condenser_llg': measure_condenser_llg, 'trap': measure_trap}


def _fx_measure_params(topic):
    """User variables a measurement topic is given (part of its cache key)."""
    return {'dmd': {'lat_clr': SPREADER_LATERAL_MIN, 'ax_gap': SPREADER_AXIAL_MIN}}.get(topic, {})


def _fx_module_code(mod, name):
    """Source of the top-level statements of project module `name` (object `mod`) without imports, sys.path lines
    and `if __name__` blocks: the same text in the dev module and in its section of the generated single script."""
    import ast
    with open(mod.__file__, 'r', encoding='utf-8') as f:
        src = f.read().replace('\r\n', '\n')
    if os.path.basename(mod.__file__) != name + '.py':           # single script: this module's section only
        i0 = src.find('\n# MODULE %s.py' % name)
        i1 = src.find('\n# MODULE ', i0 + 1)
        if i0 < 0:
            raise RuntimeError('module section %s not found in %s' % (name, mod.__file__))
        src = src[i0:(i1 if i1 > 0 else len(src))]
    out = []
    lines = src.split('\n')               # (= ast.get_source_segment per node, without re-splitting the source each time)
    for node in ast.parse(src).body:
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            continue
        a, b = node.lineno - 1, node.end_lineno - 1
        last = lines[b].encode('utf-8')[:node.end_col_offset].decode('utf-8')
        first = lines[a].encode('utf-8')[node.col_offset:].decode('utf-8')
        if a == b:
            seg = lines[a].encode('utf-8')[node.col_offset:node.end_col_offset].decode('utf-8')
        else:
            seg = '\n'.join([first] + lines[a + 1:b] + [last])
        if isinstance(node, ast.If) and ('__name__' in seg.split('\n')[0] or 'sys.path' in seg.split('\n')[0]):
            continue
        if isinstance(node, ast.Expr) and 'sys.path' in seg:
            continue
        out.append(seg)
    return '\n'.join(out)


def measure_code_stamp(topic):
    """md5 of the measurement code of `topic` (its module and the CAD reader fcstd_scene) and of the user
    variables it is given: a cached measurement is used only while both are unchanged."""
    key = 'mcode_' + topic
    if key not in _fx_cache:
        h = hashlib.md5()
        h.update(_fx_module_code(fs, 'fcstd_scene').encode('utf-8'))
        h.update(_fx_module_code(_fx_measure_mods()[topic], 'measure_' + topic).encode('utf-8'))
        h.update(json.dumps(_fx_measure_params(topic), sort_keys=True).encode('utf-8'))
        _fx_cache[key] = h.hexdigest()
    return _fx_cache[key]


def _fx_measure_fn(topic):
    fn = getattr(_fx_measure_mods()[topic], 'measure_topic_' + topic)
    kw = _fx_measure_params(topic)
    # the same post-processing as the topic's CLI, which wrote the measure\<topic>.json the parts were designed on
    post = {'mirror': lambda r: measure_mirror._mirror_jsonable(r),
            'achromats': lambda r: measure_achromats._achromats_r(r, 6)}.get(topic)
    return (lambda sc: fn(sc, **kw)) if post is None else (lambda sc: post(fn(sc, **kw)))


def M(topic=None):
    """Measurements: dict topic -> dict (or one topic's dict).  Loaded from CACHE_DIR\\measure\\<topic>.json when
    its stamp matches the .FCStd's size and content (measure_cached); otherwise measured with measure_topic_<topic>(scene())
    and written at once (one topic takes 50-95 s; measure several topics in separate processes)."""
    if 'M' not in _fx_cache:
        _fx_cache['M'] = {}
    mm = _fx_cache['M']
    topics = MEASURE_TOPICS if topic is None else (topic,)
    for t in topics:
        if t in mm:
            continue
        res = measure_cached(t)
        if res is None:
            t0 = time.time()
            res = json.loads(json.dumps(_fx_measure_fn(t)(scene())))
            path = measure_cache_path(t)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            tmp = path + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump({'source': source_stamp(), 'code': measure_code_stamp(t), 'topic': t,
                           'seconds': round(time.time() - t0, 1), 'result': res}, f, indent=1)
            os.replace(tmp, path)
        mm[t] = res
    return mm[topic] if topic is not None else {t: mm[t] for t in MEASURE_TOPICS}


def real(key, s=0.0):
    """Real part `key` (see fs.SCENE) as TopoDS_Shape in the global frame; moved by (0, 0, s) when the key is in
    fs.MOVING_KEYS (top_slide, lens_a, lens_b)."""
    sh = scene()[key]
    if s and key in fs.MOVING_KEYS:
        sh = fs.moved(sh, 0.0, 0.0, s)
    return sh


def real_solids(key):
    """[(solid, bbox)] of real part `key` at s = 0, cached.  bbox = (xmin, ymin, zmin, xmax, ymax, zmax),
    optimal (padded 0.05) for solids with < 3000 faces, else the fast box (padded 0.05).  Geometry of the key that
    is not inside a solid (e.g. the DB9 cable's loose faces) is not included."""
    c = _fx_cache.setdefault('real_solids', {})
    if key not in c:
        out = []
        for so in fs.solids(scene()[key]):
            out.append((so, _fx_bbox(so, optimal=_fx_nfaces(so) < 3000, pad=0.05)))
        c[key] = out
    return c[key]


# =============================================================================================================
# 2. frames
# =============================================================================================================
class Frame:
    """Right-handed orthonormal frame: origin + unit axes x, y, z given in GLOBAL coordinates.
    z is kept exactly, x is projected perpendicular to z, y = z cross x (a supplied y must agree in sign).
    Local -> global:  p = origin + lx*x + ly*y + lz*z."""

    def __init__(self, origin, x, y=None, z=None, name=''):
        self.name = name
        self.origin = np.asarray(origin, float)
        x = _fx_unit(x)
        if z is None:
            if y is None:
                raise ValueError('Frame needs y or z')
            z = np.cross(x, _fx_unit(y))
        z = _fx_unit(z)
        x = _fx_unit(x - (x @ z) * z)
        yy = np.cross(z, x)
        if y is not None and float(_fx_unit(y) @ yy) < 0.999:
            raise ValueError('Frame %s: given y disagrees with z x x (left-handed or not orthogonal)' % name)
        self.x, self.y, self.z = x, yy, z
        self.R = np.column_stack([self.x, self.y, self.z])          # local -> global rotation

    # points / vectors (single (3,) or arrays (N, 3))
    def to_global(self, p):
        return self.origin + np.asarray(p, float) @ self.R.T

    def to_local(self, p):
        return (np.asarray(p, float) - self.origin) @ self.R

    def vec_to_global(self, v):
        return np.asarray(v, float) @ self.R.T

    def vec_to_local(self, v):
        return np.asarray(v, float) @ self.R

    def trsf(self):
        """gp_Trsf local -> global."""
        t = gp_Trsf()
        t.SetTransformation(gp_Ax3(gp_Pnt(*self.origin), gp_Dir(*self.z), gp_Dir(*self.x)))   # global -> local
        return t.Inverted()

    def shape_to_global(self, shape):
        """A shape built in local coordinates -> global (geometry copied).  Same kind out as in."""
        return _fx_like(shape, _fx_transform(_fx_occ(shape), self.trsf()))

    def shape_to_local(self, shape):
        return _fx_like(shape, _fx_transform(_fx_occ(shape), self.trsf().Inverted()))

    def moved(self, dz):
        """The same frame translated by (0, 0, dz) (for parts that ride on the slide)."""
        return Frame(self.origin + np.array([0.0, 0.0, dz]), self.x, self.y, self.z, self.name)

    def __repr__(self):
        f = lambda v: '(%.4f, %.4f, %.4f)' % tuple(v)
        return 'Frame %s O%s x%s y%s z%s' % (self.name, f(self.origin), f(self.x), f(self.y), f(self.z))


def frames():
    """Ready-made frames from the measurements (dict name -> Frame), global frame, slide at s = 0:
      mirror    O = centre-dowel axis on the back plane; x = u (toward the outer dowel), y = v, z = n (back-plane
                outward normal, away from the mirror body).  Local (a, b, c).
      condenser O = centre of the LLG-side rim circle (t = 0); x = a (axis, downstream LLG -> mirror),
                y = b (up), z = c = a x b.  t = local x.
      llg       O = LLG tip centre; x = d (axis, rearward from the tip), y = perpendicular closest to +Y,
                z = x cross y.  s = local x.
      board     O = DMD array centre projected on the board BACK surface; x = u = -X, y = v = +Y,
                z = n = -Z (behind the board).  d = local z.
      lens      O = lens B front vertex (0, 0, -9.2) at s = 0; axes = global (moves with the slide).
      trap      O = trap axis point on the collar's rear flank (s_trap = 60); x = a (axis, entrance -> rear),
                y = u (perpendicular closest to +Y), z = v = a x u (horizontal).
      slide     O = centre of the slide top face (x -25.2, y -59.3, z -1.8) at s = 0; axes = global."""
    if 'frames' in _fx_cache:
        return _fx_cache['frames']
    m = M()
    mi = m['mirror']['mount_frame']
    cl = m['condenser_llg']
    llg = cl['llg']['axis']
    d = _fx_unit(llg['dir_rearward'])
    ly = np.array([0.0, 1.0, 0.0])
    ly = _fx_unit(ly - (ly @ d) * d)
    bd = m['dmd']['board']['frame']
    tp = m['trap']['pose']['clamp_frame']
    sl = m['board_stage']['slide']
    lo = m['achromats']['lens_frame']['origin']
    F = {
        'mirror': Frame(mi['origin_global'], mi['u'], mi['v'], mi['n'], 'mirror'),
        'condenser': Frame(cl['frame']['origin_rim_centre'], cl['frame']['a_downstream'], cl['frame']['b_up'],
                           cl['frame']['c'], 'condenser'),
        'llg': Frame(llg['tip_centre'], d, ly, np.cross(d, ly), 'llg'),
        'board': Frame(bd['origin'], bd['u'], bd['v'], bd['n'], 'board'),
        'lens': Frame(lo, (1, 0, 0), (0, 1, 0), (0, 0, 1), 'lens'),
        'trap': Frame(tp['origin_on_axis_at_rear_flank'], tp['a'], tp['u_up'], tp['v_horizontal'], 'trap'),
        'slide': Frame((sl['centre_xz'][0], sl['top_plane_y'], sl['centre_xz'][1]), (1, 0, 0), (0, 1, 0), (0, 0, 1),
                       'slide'),
    }
    _fx_cache['frames'] = F
    return F


# =============================================================================================================
# 3. part container
# =============================================================================================================
def _fx_remove_slivers_once(solid):
    """Remove faces smaller than SLIVER_FACE_AREA (zero-volume leftovers of booleans on near-coincident faces) with a defeaturing pass.  The
    result replaces the solid only if it is one valid solid whose volume differs by less than 0.5 mm3; otherwise the solid is returned
    unchanged.  Returns (solid, n_faces_removed)."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Defeaturing
    sh = solid.wrapped
    small = [f for f in fs.faces(sh) if fs.area(f) < SLIVER_FACE_AREA]
    n_edges = sum(1 for e in fs.subshapes(sh, TopAbs_EDGE) if cq.Edge(TopoDS.Edge_s(e)).Length() < SLIVER_EDGE_LEN)
    if not small and not n_edges:
        return solid, 0
    if not small:                                                  # only sliver edges: drop them with a wireframe fix
        from OCP.ShapeFix import ShapeFix_Wireframe
        wf = ShapeFix_Wireframe(sh)
        wf.SetPrecision(SLIVER_EDGE_LEN)
        wf.SetMaxTolerance(SLIVER_EDGE_LEN * 2.0)
        wf.ModeDropSmallEdges = True
        wf.FixSmallEdges()
        wf.FixWireGaps()
        r = wf.Shape()
        so = fs.solids(r)
        if len(so) == 1 and BRepCheck_Analyzer(so[0]).IsValid() and abs(fs.volume(so[0]) - fs.volume(sh)) < 0.5:
            out = cq.Solid(so[0])
            n2 = sum(1 for e in fs.subshapes(out.wrapped, TopAbs_EDGE) if cq.Edge(TopoDS.Edge_s(e)).Length() < SLIVER_EDGE_LEN)
            return (out, n_edges - n2) if n2 < n_edges else (solid, 0)
        return solid, 0
    from OCP.ShapeFix import ShapeFix_FixSmallFace
    ff = ShapeFix_FixSmallFace()                                   # strip / spot faces first (also handles slivers that Defeaturing refuses)
    ff.Init(sh)
    ff.SetPrecision(SLIVER_EDGE_LEN * 2.0)
    ff.Perform()
    r0 = ff.FixShape()
    so0 = fs.solids(r0)
    if len(so0) == 1 and BRepCheck_Analyzer(so0[0]).IsValid() and abs(fs.volume(so0[0]) - fs.volume(sh)) < 0.5:
        out0 = cq.Solid(so0[0])
        n_left = sum(1 for f in fs.faces(out0.wrapped) if fs.area(f) < SLIVER_FACE_AREA)
        if n_left < len(small):
            return out0, len(small) - n_left
    df = BRepAlgoAPI_Defeaturing()
    df.SetShape(sh)
    for f in small:
        df.AddFaceToRemove(f)
    df.SetRunParallel(False)
    df.Build()
    if not df.IsDone():
        return solid, 0
    r = df.Shape()
    so = fs.solids(r)
    if len(so) != 1 or not BRepCheck_Analyzer(so[0]).IsValid() or abs(fs.volume(so[0]) - fs.volume(sh)) > 0.5:
        return solid, 0
    out = cq.Solid(so[0])
    n_f = len(small) - sum(1 for f in fs.faces(out.wrapped) if fs.area(f) < SLIVER_FACE_AREA)
    return out, n_f


def _fx_remove_slivers(solid, passes=4):
    """_fx_remove_slivers_once repeated (dropping an edge can leave a small face and the other way round) until nothing changes."""
    total = 0
    for _ in range(passes):
        solid, n = _fx_remove_slivers_once(solid)
        if n <= 0:
            break
        total += n
    return solid, total


class Part:
    """One printed fixture part.
      name          file-safe name (STEP file names, assembly child name)
      solid         ONE solid in the global frame at s = 0 (any cq object or TopoDS; stored as cq.Shape)
      moving        True for parts that ride on the slide (plossl holder, spacer, retainer)
      print_rot     rotation into the print pose (see rotation()); default [('x', 90)] = global +Y up -> +Z up
      braces        brace / gusset solids (global, s = 0) that must stay clear of every counterbore column
      cbore_columns counterbore access columns (global, s = 0), e.g. from m6_cbore()
      color         (r, g, b) 0..1 for the assembly
      notes         list of strings for the report
      hardware      list of strings, e.g. '2 x M6x20 socket-head cap screw (board)'"""

    def __init__(self, name, solid, moving=False, print_rot=None, braces=None, cbore_columns=None,
                 color=(0.75, 0.75, 0.78), notes=None, hardware=None):
        self.name = name
        self.solid, self.n_slivers_removed = _fx_remove_slivers(_fx_cq(_fx_occ(solid)))
        self.moving = bool(moving)
        self.print_rot = [('x', 90.0)] if print_rot is None else print_rot
        self.braces = [_fx_cq(_fx_occ(b)) for b in (braces or [])]
        self.cbore_columns = [_fx_cq(_fx_occ(c)) for c in (cbore_columns or [])]
        self.color = tuple(color)
        self.notes = list(notes or [])
        self.hardware = list(hardware or [])

    @property
    def shape(self):
        return self.solid.wrapped

    def __repr__(self):
        return 'Part(%s, moving=%s, braces=%d, columns=%d)' % (self.name, self.moving, len(self.braces),
                                                               len(self.cbore_columns))


def _fx_as_part(obj, name='shape', moving=False):
    return obj if isinstance(obj, Part) else Part(name, obj, moving=moving)


# =============================================================================================================
# 4. booleans and modelling helpers (all solids in the global frame; return cq.Solid unless stated)
# =============================================================================================================
def _fx_bool(kind, args, tools, fuzzy=0.0):
    op = {'common': BRepAlgoAPI_Common, 'fuse': BRepAlgoAPI_Fuse, 'cut': BRepAlgoAPI_Cut}[kind]()
    la, lt = TopTools_ListOfShape(), TopTools_ListOfShape()
    for a in args:
        la.Append(a)
    for t in tools:
        lt.Append(t)
    op.SetArguments(la)
    op.SetTools(lt)
    op.SetRunParallel(False)
    if fuzzy:
        op.SetFuzzyValue(fuzzy)
    op.Build()
    has_err = getattr(op, 'HasErrors', None)            # absent in OCP 7.9.3
    if not op.IsDone() or (has_err is not None and has_err()):
        raise RuntimeError('boolean %s failed' % kind)
    return op.Shape()


def _fx_common_volume(a, b):
    sh = _fx_bool('common', [a], [b])
    return fs.volume(sh) if fs.subshapes(sh, TopAbs_SOLID) else 0.0


def _fx_common_va(a, b):
    """(volume, area) of a AND b (0, 0 when empty)."""
    sh = _fx_bool('common', [a], [b])
    if not fs.subshapes(sh, TopAbs_SOLID):
        return 0.0, 0.0
    v = fs.volume(sh)
    return v, (fs.area(sh) if v > OVERLAP_TOL else 0.0)


def _fx_is_contact(v, a):
    """A common of mean thickness 2V/A below CONTACT_THICKNESS is coincident-face contact, not a collision."""
    return a > 0.0 and 2.0 * v / a < CONTACT_THICKNESS


def _fx_unify(shape):
    u = ShapeUpgrade_UnifySameDomain(shape, True, True, False)
    u.Build()
    out = u.Shape()
    return out if _fx_valid(out) else shape


def _fx_solid_boxes(shape, pad=0.01):
    return [(so, _fx_bbox(so, optimal=_fx_nfaces(so) < 3000, pad=pad)) for so in fs.solids(shape)]


def _fx_overlap_sb(sa, sb):
    """Overlap volume between two lists of (solid, bbox) (bbox prefilter).  Returns (total, hits) with hits
    [(i, j, v, kind)], kind 'overlap' (counted) or 'contact' (coincident faces, 2V/A < CONTACT_THICKNESS, not
    counted)."""
    tot, hits = 0.0, []
    for i, (x, bx) in enumerate(sa):
        for j, (y, by) in enumerate(sb):
            if _fx_box_gap(bx, by) > 0.0:
                continue
            v, a = _fx_common_va(x, y)
            if v > OVERLAP_TOL:
                if _fx_is_contact(v, a):
                    hits.append((i, j, v, 'contact'))
                else:
                    tot += v
                    hits.append((i, j, v, 'overlap'))
    return tot, hits


def overlap_mm3(a, b):
    """Overlap volume (mm3) of two shapes of any kind, summed over solid pairs with a bbox prefilter
    (coincident-face contact excluded, see CONTACT_THICKNESS)."""
    return _fx_overlap_sb(_fx_solid_boxes(_fx_occ(a)), _fx_solid_boxes(_fx_occ(b)))[0]


def cylinder(p0, p1, r):
    """Solid cylinder of radius r from point p0 to point p1 (global)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L = float(np.linalg.norm(d))
    if L < 1e-9 or r <= 0:
        raise ValueError('cylinder: zero length or radius')
    return _fx_cq(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*p0), gp_Dir(*(d / L))), float(r), L).Shape())


def box(*b):
    """Axis-aligned box: box(xmin, ymin, zmin, xmax, ymax, zmax) or box((xmin, ymin, zmin), (xmax, ymax, zmax))."""
    if len(b) == 2:
        b = tuple(b[0]) + tuple(b[1])
    lo = [min(b[i], b[i + 3]) for i in range(3)]
    hi = [max(b[i], b[i + 3]) for i in range(3)]
    if min(hi[i] - lo[i] for i in range(3)) <= 0:
        raise ValueError('box: empty extent')
    return _fx_cq(BRepPrimAPI_MakeBox(gp_Pnt(*lo), gp_Pnt(*hi)).Shape())


def _fx_polygon_face(pts3):
    poly = BRepBuilderAPI_MakePolygon()
    for p in pts3:
        poly.Add(gp_Pnt(*map(float, p)))
    poly.Close()
    return BRepBuilderAPI_MakeFace(poly.Wire(), True).Face()


def prism(poly, frame, h0, h1):
    """Prism of a 2-D polygon [(lx, ly), ...] (local coordinates of `frame`, no repeated end point), extruded along
    the frame's z from lz = h0 to lz = h1.  Returned in the global frame."""
    if h1 <= h0:
        h0, h1 = h1, h0
    pts = [frame.to_global((p[0], p[1], h0)) for p in poly]
    face = _fx_polygon_face(pts)
    v = frame.z * (h1 - h0)
    sh = BRepPrimAPI_MakePrism(face, gp_Vec(*v)).Shape()
    so = fs.solids(sh)
    return _fx_cq(so[0] if so else sh)


def hull(points):
    """Convex hull of 3-D points as ONE valid solid (scipy ConvexHull -> sewn triangles -> coplanar faces merged)."""
    from scipy.spatial import ConvexHull
    P = np.asarray(points, float)
    H = ConvexHull(P)
    sew = BRepBuilderAPI_Sewing(1e-6)
    for tri in H.simplices:
        sew.Add(_fx_polygon_face(P[tri]))
    sew.Perform()
    shells = fs.subshapes(sew.SewedShape(), TopAbs_SHELL)
    if len(shells) != 1:
        raise RuntimeError('hull: sewing gave %d shells' % len(shells))
    sol = BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(shells[0])).Solid()
    BRepLib.OrientClosedSolid_s(sol)
    out = _fx_unify(sol)
    so = fs.solids(out)
    if len(so) != 1 or not _fx_valid(so[0]) or fs.volume(so[0]) <= 0:
        raise RuntimeError('hull: invalid solid')
    return _fx_cq(so[0])


def _fx_diagnose(inputs, result):
    """Which input belongs to which result solid (for a fuse that did not give one solid)."""
    sols = fs.solids(result)
    groups = {}
    for i, a in enumerate(inputs):
        hit = []
        for j, so in enumerate(sols):
            try:
                if _fx_common_volume(a, so) > OVERLAP_TOL:
                    hit.append(j)
            except RuntimeError:
                hit.append('?')
        groups.setdefault(tuple(hit), []).append(i)
    rows = []
    for j, so in enumerate(sols):
        rows.append('solid %d: volume %.3f bbox %s inputs %s' % (
            j, fs.volume(so), fs.fmt_box(fs.bbox(so)), [i for h, ii in groups.items() if j in h for i in ii]))
    return '; '.join(rows)


def fuse(*shapes):
    """Fuse shapes (varargs or one list) into ONE valid solid (coplanar faces merged).  Raises RuntimeError with a
    diagnosis (which inputs ended in which separate solid) when the result is not exactly one valid solid."""
    if len(shapes) == 1 and isinstance(shapes[0], (list, tuple)):
        shapes = tuple(shapes[0])
    occ = [_fx_occ(s) for s in shapes]
    if not occ:
        raise ValueError('fuse: nothing to fuse')
    res = occ[0] if len(occ) == 1 else _fx_bool('fuse', occ[:1], occ[1:])
    res = _fx_unify(res)
    sols = fs.solids(res)
    if len(sols) != 1:
        raise RuntimeError('fuse gave %d solids (parts not connected?): %s' % (len(sols), _fx_diagnose(occ, res)))
    so = sols[0]
    if not _fx_valid(so):
        fx_ = ShapeFix_Shape(so)
        fx_.Perform()
        so2 = fs.solids(fx_.Shape())
        if len(so2) == 1 and _fx_valid(so2[0]):
            so = so2[0]
        else:
            raise RuntimeError('fuse: result solid is not valid (BRepCheck) and ShapeFix could not repair it')
    return _fx_cq(so)


def cut(a, *tools):
    """a minus tools (varargs or one list).  Returns ONE solid; raises RuntimeError (with the volumes) when the cut
    splits the part or the result is invalid."""
    if len(tools) == 1 and isinstance(tools[0], (list, tuple)):
        tools = tuple(tools[0])
    A = _fx_occ(a)
    T = [_fx_occ(t) for t in tools]
    if not T:
        return _fx_cq(A)
    res = _fx_unify(_fx_bool('cut', [A], T))
    sols = fs.solids(res)
    if len(sols) != 1:
        raise RuntimeError('cut gave %d solids, volumes %s' % (len(sols), [round(fs.volume(s), 3) for s in sols]))
    if not _fx_valid(sols[0]):
        raise RuntimeError('cut: result solid is not valid (BRepCheck)')
    return _fx_cq(sols[0])


def common(a, b):
    """a AND b as a shape (cq; may be empty or several solids)."""
    return _fx_cq(_fx_bool('common', [_fx_occ(a)], [_fx_occ(b)]))


def m6_cbore(x, z, y_top, y_seat=None, y_bottom=None):
    """Counterbored M6 hole on a vertical axis at (x, z) through a plate whose bottom is y_bottom (default
    BOARD_TOP_Y) and whose top is y_top; the head seats at y_seat (default y_top - M6_CBORE_DEPTH).
    Returns (cut_tool, access_column):
      cut_tool       clearance M6_CLEAR_D from y_bottom - 1 to y_seat, counterbore M6_CBORE_D from y_seat to y_top + 1
      access_column  M6_CBORE_D cylinder from y_seat up to ACCESS_COLUMN_TOP_Y (keep braces out of it; cutting it
                     from the part too guarantees tool access)."""
    y_bottom = BOARD_TOP_Y if y_bottom is None else y_bottom
    y_seat = y_top - M6_CBORE_DEPTH if y_seat is None else y_seat
    if not (y_bottom < y_seat < y_top + 1):
        raise ValueError('m6_cbore: need y_bottom < y_seat < y_top + 1')
    clr = cylinder((x, y_bottom - 1.0, z), (x, y_seat + 0.01, z), M6_CLEAR_D / 2)
    cb = cylinder((x, y_seat, z), (x, y_top + 1.0, z), M6_CBORE_D / 2)
    col = cylinder((x, y_seat, z), (x, ACCESS_COLUMN_TOP_Y, z), M6_CBORE_D / 2)
    return fuse(clr, cb), col


def _fx_obround_z(x, z, half_travel, d, y0, y1):
    r = d / 2.0
    if half_travel <= 0:
        return cylinder((x, y0, z), (x, y1, z), r)
    return fuse(box(x - r, y0, z - half_travel, x + r, y1, z + half_travel),
                cylinder((x, y0, z - half_travel), (x, y1, z - half_travel), r),
                cylinder((x, y0, z + half_travel), (x, y1, z + half_travel), r))


def m6_slot_cbore(x, z, half_travel, y_top, y_seat=None, y_bottom=None):
    """Like m6_cbore, but an obround slot along global Z: screw positions z - half_travel ... z + half_travel.
    Returns (cut_tool, access_column) (the column is the counterbore obround up to ACCESS_COLUMN_TOP_Y)."""
    y_bottom = BOARD_TOP_Y if y_bottom is None else y_bottom
    y_seat = y_top - M6_CBORE_DEPTH if y_seat is None else y_seat
    if not (y_bottom < y_seat < y_top + 1):
        raise ValueError('m6_slot_cbore: need y_bottom < y_seat < y_top + 1')
    clr = _fx_obround_z(x, z, half_travel, M6_CLEAR_D, y_bottom - 1.0, y_seat + 0.01)
    cb = _fx_obround_z(x, z, half_travel, M6_CBORE_D, y_seat, y_top + 1.0)
    col = _fx_obround_z(x, z, half_travel, M6_CBORE_D, y_seat, ACCESS_COLUMN_TOP_Y)
    return fuse(clr, cb), col


def gusset(p0, p1, p2, thickness):
    """Triangular gusset: the triangle p0 p1 p2 (global points) thickened symmetrically by `thickness` along the
    triangle normal."""
    P = np.array([p0, p1, p2], float)
    n = _fx_unit(np.cross(P[1] - P[0], P[2] - P[0]))
    face = _fx_polygon_face(P - n * thickness / 2.0)
    sh = BRepPrimAPI_MakePrism(face, gp_Vec(*(n * thickness))).Shape()
    return _fx_cq(fs.solids(sh)[0])


def _fx_edge_info(e):
    c = BRepAdaptor_Curve(e)
    p0, p1 = c.Value(c.FirstParameter()), c.Value(c.LastParameter())
    a, b = np.array([p0.X(), p0.Y(), p0.Z()]), np.array([p1.X(), p1.Y(), p1.Z()])
    return c.GetType(), a, b


def _fx_vertical_edges(shape, ymin, ymax, region):
    out = []
    for e in fs.subshapes(shape, TopAbs_EDGE):
        e = TopoDS.Edge_s(e)
        if BRep_Tool.Degenerated_s(e):
            continue
        typ, a, b = _fx_edge_info(e)
        if typ != GeomAbs_Line:
            continue
        L = np.linalg.norm(b - a)
        if L < 1e-6 or abs((b - a)[1]) / L < 1 - 1e-7:
            continue
        lo, hi = min(a[1], b[1]), max(a[1], b[1])
        if ymin is not None and lo < ymin - 1e-6:
            continue
        if ymax is not None and hi > ymax + 1e-6:
            continue
        mid = (a + b) / 2
        if region is not None and not (region[0] <= mid[0] <= region[3] and region[2] <= mid[2] <= region[5]):
            continue
        out.append((e, mid))
    return out


def fillet_vertical(solid, r, ymin=None, ymax=None, region=None, log=None):
    """Fillet the straight edges parallel to global Y (vertical edges of base plates).  Optional filters: the edge
    lies within ymin..ymax, its midpoint lies in region = (xmin, ymin, zmin, xmax, ymax, zmax) (x and z used).
    All edges at r first; on failure edge by edge with r, 0.75 r, 0.5 r, 0.25 r, skipping edges that refuse.
    Never raises; returns a valid solid (unchanged when nothing could be filleted).  log: optional list that
    receives one line per decision."""
    log = log if log is not None else []
    S = _fx_occ(solid)
    edges = _fx_vertical_edges(S, ymin, ymax, region)
    if not edges:
        log.append('fillet_vertical: no vertical edges selected')
        return _fx_cq(S)

    def _try(shape, elist, rr):
        try:
            mk = BRepFilletAPI_MakeFillet(shape)
            for e in elist:
                mk.Add(float(rr), e)
            mk.Build()
            if not mk.IsDone():
                return None
            out = mk.Shape()
            so = fs.solids(out)
            if len(so) == 1 and _fx_valid(so[0]):
                return so[0]
        except Exception:                                  # OCC raises StdFail_NotDone etc.
            return None
        return None

    res = _try(S, [e for e, _ in edges], r)
    if res is not None:
        log.append('fillet_vertical: %d edges at r %.3f' % (len(edges), r))
        return _fx_cq(res)
    cur = S
    mids = [m for _, m in edges]
    for mid in mids:
        cand = [(e, m) for e, m in _fx_vertical_edges(cur, ymin, ymax, region) if np.linalg.norm(m - mid) < 1e-4]
        if not cand:
            log.append('fillet_vertical: edge at %s vanished' % np.round(mid, 3).tolist())
            continue
        done = False
        for f in (1.0, 0.75, 0.5, 0.25):
            out = _try(cur, [cand[0][0]], r * f)
            if out is not None:
                cur = out
                done = True
                log.append('fillet_vertical: edge at %s r %.3f' % (np.round(mid, 3).tolist(), r * f))
                break
        if not done:
            log.append('fillet_vertical: edge at %s skipped' % np.round(mid, 3).tolist())
    return _fx_cq(cur)


def rotation(spec):
    """gp_Trsf rotation from: None (identity), a gp_Trsf, a 3x3 matrix (rows), or a list of (axis, degrees)
    applied in order, axis = 'x' | 'y' | 'z' | (vx, vy, vz) through the origin."""
    t = gp_Trsf()
    if spec is None:
        return t
    if isinstance(spec, gp_Trsf):
        return spec
    is_mat = (len(spec) == 3 and all(hasattr(r, '__len__') and len(r) == 3 and
                                      all(isinstance(v, (int, float, np.floating, np.integer)) for v in r)
                                      for r in spec))
    if is_mat:
        m = np.asarray(spec, float)
        t.SetValues(m[0, 0], m[0, 1], m[0, 2], 0.0, m[1, 0], m[1, 1], m[1, 2], 0.0, m[2, 0], m[2, 1], m[2, 2], 0.0)
        return t
    for ax, deg in spec:
        v = {'x': (1, 0, 0), 'y': (0, 1, 0), 'z': (0, 0, 1)}.get(ax, ax)
        r = gp_Trsf()
        r.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(*map(float, v))), math.radians(deg))
        t = r.Multiplied(t)                                  # apply r after t
    return t


def rotation_between(v_from, v_to):
    """print_rot list [(axis, degrees)] that turns direction v_from into v_to (e.g. a face normal into (0,0,-1))."""
    a, b = _fx_unit(v_from), _fx_unit(v_to)
    c = float(np.clip(a @ b, -1.0, 1.0))
    if c > 1 - 1e-12:
        return []
    ax = np.cross(a, b)
    if np.linalg.norm(ax) < 1e-9:                           # opposite: any perpendicular axis
        ax = _fx_perp(a)[0]
    return [(tuple(_fx_unit(ax)), math.degrees(math.acos(c)))]


# =============================================================================================================
# 4b. breadboard holes
# =============================================================================================================
def _fx_rect_dist(x, z, r):
    """Plan distance from (x, z) to the rectangle r = (x0, x1, z0, z1) (0 inside)."""
    dx = max(r[0] - x, 0.0, x - r[1])
    dz = max(r[2] - z, 0.0, z - r[3])
    return math.hypot(dx, dz)


def board_holes():
    """The 144 breadboard M6 holes (list of dicts, cached).  Keys:
      x, z, kx, kz         axis position (x = -62.7 + 25 kx, z = -106.8 + 25 kz), top y = BOARD_TOP_Y
      stage                'free' | 'covered' | 'blocked' | 'stage_bolt'   (board_stage measurement)
      stage_status         the measurement's wording ('far from the stage' for holes it did not list)
      access_clearance     plan clearance of a D11 column to the stage (None = far / not measured)
      in_stage_keepout     a D M6_CBORE_D column on the axis meets the plan footprint of keepout_stage()
      keepout_clearance    plan distance from the column edge to that footprint (negative = inside)
      in_db9_keepout       same against the plan footprint of keepout_db9()
      in_heatsink_plan     the column meets the plan (x, z) footprint of keepout_heatsink()
      board_cbore_dist     plan distance to the nearest of the 4 counterbored board-mounting holes
      near_board_cbore     board_cbore_dist < 20 (one of those 4 holes is a diagonal neighbour)
      overhead             real keys above the access column, as listed by the measurements
      usable               stage == 'free' and not in_stage_keepout and not in_db9_keepout"""
    if 'board_holes' in _fx_cache:
        return _fx_cache['board_holes']
    m = M()
    bs = m['board_stage']
    near = {(h['x'], h['z']): h for h in bs['board_holes_near_stage']['holes']}
    dmd = {(h['x'], h['z']): h for h in m['dmd']['breadboard_holes']['holes']}
    mir = {(h['x'], h['z']): h for h in m['mirror']['breadboard_holes']['holes_within_60mm_of_footprint']}
    cb = [(h['x'], h['z']) for h in bs['breadboard']['counterbored_mounting_holes']]
    st_rects = [(b[0], b[3], b[2], b[5]) for b in _fx_stage_boxes()]
    db_rects = [(b[0], b[3], b[2], b[5]) for b in _fx_db9_boxes()]
    hz = _fx_cache.get('hsz_plan')
    if hz is None:
        hb = _fx_bbox(_fx_occ(keepout_heatsink()), optimal=True)
        hz = (hb[0], hb[3], hb[2], hb[5])
        _fx_cache['hsz_plan'] = hz
    rc = M6_CBORE_D / 2.0
    out = []
    for x, z in bs['breadboard']['m6_holes']['list_xz']:
        h = {'x': x, 'z': z, 'kx': int(round((x + 62.7) / 25.0)), 'kz': int(round((z + 106.8) / 25.0))}
        n = near.get((x, z))
        st = n['status'] if n else 'far from the stage'
        h['stage_status'] = st
        h['stage'] = ('covered' if st.startswith('covered') else 'blocked' if st.startswith('blocked') else
                      'stage_bolt' if st.startswith('stage mounting') else 'free')
        h['access_clearance'] = n.get('access_clearance_to_stage') if n else None
        dmin = min(_fx_rect_dist(x, z, r) for r in st_rects)
        h['keepout_clearance'] = round(dmin - rc, 3)
        h['in_stage_keepout'] = dmin < rc
        h['in_db9_keepout'] = min(_fx_rect_dist(x, z, r) for r in db_rects) < rc
        h['in_heatsink_plan'] = _fx_rect_dist(x, z, hz) < rc
        d = min(math.hypot(x - a, z - b) for a, b in cb)
        h['board_cbore_dist'] = round(d, 3)
        h['near_board_cbore'] = d < 20.0
        ov = set()
        if n and isinstance(n.get('other_parts_near_access_column'), dict):
            ov.update(n['other_parts_near_access_column'].keys())
        if (x, z) in dmd:
            ov.update(dmd[(x, z)].get('blocked_by') or [])
        if (x, z) in mir:
            cl = mir[(x, z)]['vertical_axis_clearance_to_real_parts_mm']
            ov.update(k for k, v in cl.items() if v is not None and v < rc and not k.startswith('top_slide')
                      and not k.endswith('_over_travel') and k != 'stage_fixed')
        h['overhead'] = sorted(ov)
        h['usable'] = h['stage'] == 'free' and not h['in_stage_keepout'] and not h['in_db9_keepout']
        out.append(h)
    _fx_cache['board_holes'] = out
    return out


def board_hole(x, z):
    """The board_holes() entry at (x, z) (KeyError when there is no hole there)."""
    for h in board_holes():
        if abs(h['x'] - x) < 1e-6 and abs(h['z'] - z) < 1e-6:
            return h
    raise KeyError('no breadboard hole at (%r, %r)' % (x, z))


# =============================================================================================================
# 5. keep-out solids
# =============================================================================================================
def _fx_stage_boxes():
    """Dilated unit boxes of the stage keep-out (x0, y0, z0, x1, y1, z1): the measured undilated boxes of the
    fixed stage units and of the slide swept over -5..+25, grown by STAGE_KEEPOUT_RADIAL in x/y and
    STAGE_KEEPOUT_AXIAL in z, clipped at the board top."""
    if 'stage_boxes' not in _fx_cache:
        ub = M('board_stage')['keepout']['unit_boxes_undilated']
        r, a = STAGE_KEEPOUT_RADIAL, STAGE_KEEPOUT_AXIAL
        out = []
        for name in sorted(ub):
            b = ub[name]
            out.append((b[0] - r, max(b[1] - r, BOARD_TOP_Y), b[2] - a, b[3] + r, b[4] + r, b[5] + a))
        _fx_cache['stage_boxes'] = out
    return _fx_cache['stage_boxes']


def keepout_stage():
    """SPEC stage keep-out as ONE solid: union of the 16 measured unit boxes (fixed stage units + slide swept over
    -5..+25), each grown by STAGE_KEEPOUT_RADIAL (x, y) and STAGE_KEEPOUT_AXIAL (z), clipped at the board top.
    Overall bbox x[-73.2, 22.8] y[-89.3, -42.3] z[-184.8, 78.2].  Moving plossl parts sit inside it by design
    (exempt them)."""
    if 'ko_stage' not in _fx_cache:
        _fx_cache['ko_stage'] = fuse([box(*b) for b in _fx_stage_boxes()])
    return _fx_cache['ko_stage']


def _fx_spreader_outline_xy(margin):
    """Spreader full-depth projected outline grown by margin, as list of (x, y) (board frame -> global)."""
    dm = M('dmd')
    hz = dm['heat_sink_zone']
    if abs(margin - hz['margin']) < 1e-9 and hz['outline'] and 'xy' in hz['outline'][0]:
        return [tuple(p) for p in hz['outline'][0]['xy']], 'measured outline (margin %.1f)' % hz['margin']
    O = dm['board']['frame']['origin']
    uv = dm['spreader']['projection_full_depth']['outer'][0]['uv']
    pts = [(O[0] - p[0], O[1] + p[1]) for p in uv]
    z0 = 0.0
    face = _fx_polygon_face([(x, y, z0) for x, y in pts])
    wire = TopoDS.Wire_s(fs.subshapes(face, TopAbs_WIRE)[0])
    off = BRepOffsetAPI_MakeOffset(wire, GeomAbs_Arc)
    off.Perform(float(margin))
    sh = off.Shape()
    ws = fs.subshapes(sh, TopAbs_WIRE)
    if not ws:
        raise RuntimeError('spreader outline offset failed')
    return TopoDS.Wire_s(ws[0]), 'OCC offset of the measured projection by %.3f' % margin


def keepout_heatsink():
    """Heat-sink zone as ONE solid: the spreader's full-depth projected outline grown by HEATSINK_MARGIN (arc
    joins), from HEATSINK_ZONE_START behind the board back surface (z = -107.390 - 9) rearward to BOARD_REAR_Z."""
    if 'ko_heatsink' in _fx_cache:
        return _fx_cache['ko_heatsink']
    zb = M('dmd')['board']['back_surface']['z']
    z0, z1 = zb - HEATSINK_ZONE_START, BOARD_REAR_Z
    ol, _how = _fx_spreader_outline_xy(HEATSINK_MARGIN)
    if isinstance(ol, list):
        face = _fx_polygon_face([(x, y, z0) for x, y in ol])
    else:
        t = gp_Trsf()
        t.SetTranslation(gp_Vec(0.0, 0.0, z0))
        face = BRepBuilderAPI_MakeFace(TopoDS.Wire_s(_fx_transform(ol, t)), True).Face()
    sh = BRepPrimAPI_MakePrism(face, gp_Vec(0.0, 0.0, z1 - z0)).Shape()
    so = fs.solids(sh)
    _fx_cache['ko_heatsink'] = _fx_cq(_fx_unify(so[0]))
    return _fx_cache['ko_heatsink']


def _fx_db9_boxes():
    """Boxes of the DB9 keep-out: per 2 mm DB9 slice pair (x/y extents of both slices, +DB9_MIN), the end caps
    (+DB9_MIN in z) and the stage's DB9 receptacle (stage_fixed solids 7/9/33 bbox, +DB9_MIN)."""
    if 'db9_boxes' in _fx_cache:
        return _fx_cache['db9_boxes']
    db = M('dmd')['db9']
    m = DB9_MIN
    sl = sorted(db['z_slices_every_2mm'], key=lambda q: -q['z'])
    bb = db['bbox_optimal']
    out = []
    for a, b in zip(sl[:-1], sl[1:]):
        out.append((min(a['x'][0], b['x'][0]) - m, min(a['y'][0], b['y'][0]) - m, b['z'],
                    max(a['x'][1], b['x'][1]) + m, max(a['y'][1], b['y'][1]) + m, a['z']))
    f, l = sl[0], sl[-1]
    out.append((f['x'][0] - m, f['y'][0] - m, f['z'], f['x'][1] + m, f['y'][1] + m, bb['z'][1] + m))
    out.append((l['x'][0] - m, l['y'][0] - m, bb['z'][0] - m, l['x'][1] + m, l['y'][1] + m, l['z']))
    rec = None
    for o in db['overlap_with_stage_fixed_solids']:
        b = o['stage_solid_bbox']
        q = (b['x'][0], b['y'][0], b['z'][0], b['x'][1], b['y'][1], b['z'][1])
        rec = q if rec is None else (min(rec[0], q[0]), min(rec[1], q[1]), min(rec[2], q[2]),
                                     max(rec[3], q[3]), max(rec[4], q[4]), max(rec[5], q[5]))
    if rec is not None:
        out.append((rec[0] - m, rec[1] - m, rec[2] - m, rec[3] + m, rec[4] + m, rec[5] + m))
    out = [(b[0], max(b[1], BOARD_TOP_Y), b[2], b[3], b[4], b[5]) for b in out]
    _fx_cache['db9_boxes'] = out
    return out


def keepout_db9():
    """DB9 keep-out as ONE solid: per-2-mm-slice extents of the DB9 cable plug grown by DB9_MIN, plus the stage's
    DB9 receptacle bbox grown by DB9_MIN (clipped at the board top).  Inside the 5 mm bbox
    x[-71.842, -44.503] y[-85.906, -36.300] z[-289.575, -112.353] (receptacle box reaches z -101.8)."""
    if 'ko_db9' not in _fx_cache:
        _fx_cache['ko_db9'] = fuse([box(*b) for b in _fx_db9_boxes()])
    return _fx_cache['ko_db9']


def reserve_mirror_seat():
    """Volume the plossl builder must leave free for the optics block's mirror seat (mirror frame O, n, u, v):
    a disc of radius RESERVE_MIRROR_R about the mirror axis for c = 0 ... RESERVE_MIRROR_T (behind the back plane,
    along +n), fused with three D RESERVE_KEY_D columns on the #4-40 screw axes for c = 0 ... RESERVE_KEY_LEN."""
    if 'reserve_mirror' in _fx_cache:
        return _fx_cache['reserve_mirror']
    F = frames()['mirror']
    parts = [cylinder(F.to_global((0, 0, 0)), F.to_global((0, 0, RESERVE_MIRROR_T)), RESERVE_MIRROR_R)]
    for h in M('mirror')['holes']:
        if h['class'].startswith('#4-40'):
            p = np.asarray(h['centre_on_back_plane_global'], float)
            loc = F.to_local(p)
            loc[2] = 0.0
            parts.append(cylinder(F.to_global(loc), F.to_global(loc + np.array([0, 0, RESERVE_KEY_LEN])),
                                  RESERVE_KEY_D / 2))
    _fx_cache['reserve_mirror'] = fuse(parts)
    return _fx_cache['reserve_mirror']


# ----------------------------------------------------------------------------------------- light paths
def _fx_circle_pts(c, n, r, k=144):
    """k points of the polygon CIRCUMSCRIBED about the circle (centre c, normal n, radius r); its corners lie
    r (1/cos(pi/k) - 1) outside the circle (0.006 mm at r 25.5 for k = 144)."""
    e1, e2 = _fx_perp(n)
    rc = r / math.cos(math.pi / k)
    c = np.asarray(c, float)
    return np.array([c + rc * (math.cos(2 * math.pi * i / k) * e1 + math.sin(2 * math.pi * i / k) * e2)
                     for i in range(k)])


def _fx_dmd_rect():
    a = M('dmd')['dmd']['array_face']
    cx, cy, z = a['centre'][0], a['centre'][1], a['z']
    hx, hy = a['size_x'] / 2.0, a['size_y'] / 2.0
    return np.array([(cx - hx, cy - hy, z), (cx + hx, cy - hy, z), (cx + hx, cy + hy, z), (cx - hx, cy + hy, z)])


def _fx_mirror_rim(k=72):
    """Rim of the mirror's reflective face: the fitted paraboloid c = q (a^2 + b^2) + p1 a + p2 b + p0 (mirror
    frame) on the body radius 12.7 (the true face ends 0.05-0.3 mm inside, at the rim bevel)."""
    mi = M('mirror')
    f = mi['reflective_surface']['fit_paraboloid_axis_parallel_n']
    R = mi['body']['cylinder']['diameter_mm'] / 2.0
    F = frames()['mirror']
    pts = []
    for i in range(k):
        t = 2 * math.pi * i / k
        a, b = R * math.cos(t), R * math.sin(t)
        c = f['q'] * (a * a + b * b) + f['p1'] * a + f['p2'] * b + f['p0']
        pts.append(F.to_global((a, b, c)))
    return np.array(pts)


def _fx_path_points():
    """name -> (points at s = 0, moving_end) where moving_end is None (both ends fixed), 'all' (the whole path
    rides on the slide) or an index array of the points that ride on the slide."""
    if 'path_pts' in _fx_cache:
        return _fx_cache['path_pts']
    m = M()
    cl = m['condenser_llg']
    F = frames()
    cond = F['condenser']
    llg = cl['llg']
    tip = np.asarray(llg['axis']['tip_centre'], float)
    t_end = cl['condenser']['edge_band']['t_end']
    R_c = cl['condenser']['outer_diameter'] / 2.0
    rect = _fx_dmd_rect()
    rim = _fx_mirror_rim()
    tp = m['trap']
    E = np.asarray(tp['axis']['entrance_centre'], float)
    r_ap = tp['geometry']['entrance']['aperture_diameter'] / 2.0
    zb = m['achromats']['lenses']['lens_b']['faces'][0]['vertex_z']          # lens B front vertex z at s = 0
    lb = _fx_circle_pts((0.0, 0.0, zb), (0, 0, 1), LENS_APERTURE_R)
    P = {
        'llg_to_condenser': (np.vstack([_fx_circle_pts(tip, cond.x, llg['tip_plane']['disc_radius']),
                                        _fx_circle_pts(cond.origin, cond.x, R_c)]), None),
        'condenser_to_mirror': (np.vstack([_fx_circle_pts(cond.to_global((t_end, 0, 0)), cond.x, R_c), rim]), None),
        'mirror_to_dmd': (np.vstack([rim, rect]), None),
        'dmd_to_lens': (np.vstack([rect, lb]), np.arange(4, 4 + len(lb))),
        # the aperture circle sits 0.01 mm in front of the entrance face: no coplanar boolean with the trap
        'offstate': (np.vstack([rect, _fx_circle_pts(E - 0.01 * _fx_unit(tp['axis']['a']), tp['axis']['a'], r_ap)]),
                     None),
    }
    _fx_cache['path_pts'] = P
    return P


def light_paths(frame='fixed'):
    """dict name -> ONE convex solid (circles as circumscribed 72-gons):
      llg_to_condenser     LLG tip disc (r 2.5) -> condenser LLG-side rim circle (t = 0, r 12.7)
      condenser_to_mirror  condenser dome-side rim circle (end of the edge band, t = 1.410, r 12.7) -> rim of the
                           mirror's reflective face (contains the condenser dome by construction)
      mirror_to_dmd        reflective-face rim -> DMD array rectangle (19.354 x 12.096 at z -100.939)
      dmd_to_lens          DMD array rectangle -> lens B front aperture circle r LENS_APERTURE_R in the lens B front
                           vertex plane, hull over all slide shifts
      offstate             DMD array rectangle -> trap entrance aperture (r 25.5, entrance face)
      image_out            cylinder r IMAGE_OUT_R about the lens axis from the lens A back vertex (z 20.8 + s) to
                           z = IMAGE_OUT_Z_END, over all shifts
    frame='fixed' : as seen by FIXED parts (global, union over the shifts of whatever rides on the slide).
    frame='moving': as seen by MOVING parts modelled at s = 0 (global s = 0 frame of the slide; fixed paths swept
                    by -s over the shifts).  check_light() picks the frame from part.moving."""
    key = 'paths_' + frame
    if key in _fx_cache:
        return _fx_cache[key]
    if frame not in ('fixed', 'moving'):
        raise ValueError("frame must be 'fixed' or 'moving'")
    smin, smax = min(SLIDE_SHIFTS), max(SLIDE_SHIFTS)
    ez = np.array([0.0, 0.0, 1.0])
    out = {}
    for name, (P, mov) in _fx_path_points().items():
        if mov is None:
            Q = P if frame == 'fixed' else np.vstack([P - smin * ez, P - smax * ez])
        else:
            fixed_idx = np.setdiff1d(np.arange(len(P)), mov)
            if frame == 'fixed':
                Q = np.vstack([P[fixed_idx], P[mov] + smin * ez, P[mov] + smax * ez])
            else:
                Q = np.vstack([P[fixed_idx] - smin * ez, P[fixed_idx] - smax * ez, P[mov]])
        out[name] = hull(Q)
    za = M('achromats')['lenses']['lens_a']['faces'][3]['vertex_z']          # lens A back vertex z at s = 0
    if frame == 'fixed':
        z0, z1 = za + smin, IMAGE_OUT_Z_END
    else:
        z0, z1 = za, IMAGE_OUT_Z_END - smin
    out['image_out'] = cylinder((0, 0, z0), (0, 0, z1), IMAGE_OUT_R)
    _fx_cache[key] = out
    return out


# =============================================================================================================
# 6. checks
# =============================================================================================================
class Check:
    """Result of one check.  ok (bool), value and limit (numbers, units in the name/detail), detail (dict or
    str), seconds (run time).  bool(check) == check.ok."""

    def __init__(self, name, ok, value=None, limit=None, detail=None, seconds=None):
        self.name, self.ok, self.value, self.limit, self.detail, self.seconds = name, bool(ok), value, limit, \
            detail, seconds

    def __bool__(self):
        return self.ok

    def as_dict(self):
        return {'name': self.name, 'ok': self.ok, 'value': self.value, 'limit': self.limit,
                'detail': self.detail, 'seconds': self.seconds}

    def __repr__(self):
        v = ('%.4f' % self.value) if isinstance(self.value, float) else repr(self.value)
        return '%s %s value %s limit %r (%.1f s)' % ('PASS' if self.ok else 'FAIL', self.name, v, self.limit,
                                                    self.seconds or 0.0)


def _fx_timed(fn):
    def wrap(*a, **k):
        t0 = time.time()
        c = fn(*a, **k)
        c.seconds = round(time.time() - t0, 2)
        return c
    wrap.__name__, wrap.__doc__ = fn.__name__, fn.__doc__
    return wrap


def _fx_sliver_counts(shape):
    nf = sum(1 for f in fs.faces(shape) if fs.area(f) < SLIVER_FACE_AREA)
    ne = 0
    for e in fs.subshapes(shape, TopAbs_EDGE):
        e = TopoDS.Edge_s(e)
        if BRep_Tool.Degenerated_s(e):
            continue
        if GCPnts_AbscissaPoint.Length_s(BRepAdaptor_Curve(e)) < SLIVER_EDGE_LEN:
            ne += 1
    return nf, ne


@_fx_timed
def check_solid(part):
    """Exactly one solid, BRepCheck valid, volume > 0, bbox, mass (PC_DENSITY), fits PRINTER_VOLUME in its print
    pose (x/y may be swapped), no sliver faces (< SLIVER_FACE_AREA) or edges (< SLIVER_EDGE_LEN)."""
    P = _fx_as_part(part)
    S = P.shape
    sols = fs.solids(S)
    d = {'n_solids': len(sols)}
    ok = len(sols) == 1
    so = sols[0] if sols else S
    d['valid'] = _fx_valid(S)
    vol = fs.volume(S)
    d['volume_mm3'] = round(vol, 3)
    b = fs.bbox(S)
    d['bbox'] = [round(v, 3) for v in b]
    d['size'] = [round(b[i + 3] - b[i], 3) for i in range(3)]
    d['mass_g'] = round(vol * PC_DENSITY / 1000.0, 2)
    try:
        pp = _fx_occ(print_pose(P))
        pb = fs.bbox(pp)
        ps = [pb[i + 3] - pb[i] for i in range(3)]
        d['print_size'] = [round(v, 3) for v in ps]
        fits = all(a <= c for a, c in zip(sorted(ps[:2]), sorted(PRINTER_VOLUME[:2]))) and ps[2] <= PRINTER_VOLUME[2]
    except Exception as ex:                                   # report, do not crash the caller
        d['print_size'] = 'print_pose failed: %s' % ex
        fits = False
    d['fits_printer'] = fits
    nf, ne = _fx_sliver_counts(so)
    d['sliver_faces'], d['sliver_edges'] = nf, ne
    d['n_faces'] = _fx_nfaces(so)
    ok = ok and d['valid'] and vol > 0 and fits and nf == 0 and ne == 0
    return Check('check_solid[%s]' % P.name, ok, round(vol, 3), 'one valid solid, fits, no slivers', d)


def _fx_mixed(a_moving, b_moving):
    return bool(a_moving) != bool(b_moving)


@_fx_timed
def overlap_real(part, keys=None, shifts=None, sweep_step=None, skip=('spreader',)):
    """Overlap volume (mm3) of the part with every real part, exact booleans per solid pair with a bbox prefilter.
    Motion logic: a moving part vs moving real parts and a fixed part vs fixed real parts once (s = 0); mixed pairs
    at every listed shift plus every sweep_step mm between them (sweep_shifts()).  The slide's hard stop
    S_HARD_STOP is evaluated too but reported only (detail['hard_stop']).  Keys in `skip` (default the 17549-face
    'spreader', see overlap_spreader) are reported as skipped.  ok: every volume <= OVERLAP_TOL."""
    P = _fx_as_part(part)
    keys = [k for k in (keys or REAL_KEYS)]
    skipped = [k for k in keys if k in skip]
    keys = [k for k in keys if k not in skip]
    mixed = sweep_shifts(shifts, sweep_step)
    sp = _fx_solid_boxes(P.shape)
    per, worst, hits, hard = {}, 0.0, [], {}
    for k in keys:
        rs = real_solids(k)
        km = k in fs.MOVING_KEYS
        ss = mixed if _fx_mixed(P.moving, km) else [0.0]
        per[k] = {}
        for s in ss:
            dz = (s if km else -s) if _fx_mixed(P.moving, km) else 0.0      # real part relative to the part
            rb = [(fs.moved(so, 0, 0, dz) if dz else so, _fx_box_shift(bb, dz)) for so, bb in rs]
            v, h = _fx_overlap_sb(sp, rb)
            per[k]['%g' % s] = round(v, 6)
            worst = max(worst, v)
            for i, j, vv, kind in h:
                hits.append({'key': k, 's': s, 'real_solid': j, 'volume': round(vv, 6), 'kind': kind})
        if _fx_mixed(P.moving, km):
            dz = S_HARD_STOP if km else -S_HARD_STOP
            rb = [(fs.moved(so, 0, 0, dz), _fx_box_shift(bb, dz)) for so, bb in rs]
            hard[k] = round(_fx_overlap_sb(sp, rb)[0], 6)
    d = {'per_key': per, 'hits': hits, 'skipped': skipped, 'shifts_mixed': mixed,
         'hard_stop': {'s': S_HARD_STOP, 'per_key': hard, 'report_only': True}}
    return Check('overlap_real[%s]' % P.name, worst <= OVERLAP_TOL, round(worst, 6), OVERLAP_TOL, d)


@_fx_timed
def overlap_spreader(part, shifts=None, sweep_step=None):
    """Exact overlap of the part with the real heat spreader (one closed solid of 17549 planar faces).  A fixed part
    is checked once; a moving part at every sweep shift.  The bbox prefilter makes far parts instant; a part whose
    box meets the spreader box costs one boolean of ~3-15 s (measured in the self-test, see CORE_API.md)."""
    P = _fx_as_part(part)
    so, bb = real_solids('spreader')[0]
    ss = sweep_shifts(shifts, sweep_step) if P.moving else [0.0]
    sp = _fx_solid_boxes(P.shape)
    per, worst = {}, 0.0
    for s in ss:
        dz = -s
        v = _fx_overlap_sb(sp, [(fs.moved(so, 0, 0, dz) if dz else so, _fx_box_shift(bb, dz))])[0]
        per['%g' % s] = round(v, 6)
        worst = max(worst, v)
    return Check('overlap_spreader[%s]' % P.name, worst <= OVERLAP_TOL, round(worst, 6), OVERLAP_TOL,
                 {'per_shift': per})


# ---------------------------------------------------------------------------------------- robust distance
def _fx_shells(shape):
    sh = fs.subshapes(shape, TopAbs_SHELL)
    return fs.compound(sh) if sh else shape


def _fx_shell_dist(A, B):
    """Exact boundary-to-boundary distance per solid pair (shells, so no inside test and no classifier artefact),
    bbox-gap pruned.  Returns (d, point_a, point_b) or None."""
    sa = fs.solids(A) or [A]
    sb = fs.solids(B) or [B]
    ba = [fs.bbox(s, optimal=False) for s in sa]
    bb = [fs.bbox(s, optimal=False) for s in sb]
    cand = sorted((_fx_box_gap(ba[i], bb[j]), i, j) for i in range(len(sa)) for j in range(len(sb)))
    best = None
    for g, i, j in cand:
        if best is not None and g > best[0]:
            break
        d = BRepExtrema_DistShapeShape(_fx_shells(sa[i]), _fx_shells(sb[j]))
        if not d.IsDone() or d.NbSolution() < 1:
            continue
        v = d.Value()
        if best is None or v < best[0]:
            p, q = d.PointOnShape1(1), d.PointOnShape2(1)
            best = (v, (p.X(), p.Y(), p.Z()), (q.X(), q.Y(), q.Z()))
    return best


def _fx_face_boxes(shape):
    """[(face, fast bbox)] of every face (fast boxes are never smaller than the face: safe for pruning)."""
    return [(f, fs.bbox(f, optimal=False)) for f in fs.faces(shape)]


def _fx_real_face_boxes(key):
    c = _fx_cache.setdefault('face_boxes', {})
    if key not in c:
        c[key] = _fx_face_boxes(scene()[key])
    return c[key]


def _fx_face_dist(A, B, cap, fa=None, fb=None):
    """Exact boundary distance using only faces whose box lies within `cap` of the other side (cap must be an upper
    bound of the true distance, e.g. the mesh-node distance; then the result is exact).  fa / fb: optional
    precomputed (faces_with_boxes, dz): the faces of the UNMOVED shape and the z shift that places them like A / B.
    Returns (d, point_a, point_b, faces_a, faces_b) or None."""
    fa, dza = (_fx_face_boxes(A), 0.0) if fa is None else fa
    fb, dzb = (_fx_face_boxes(B), 0.0) if fb is None else fb
    ba, bb = fs.bbox(A, optimal=False), fs.bbox(B, optimal=False)
    sa = [fs.moved(f, 0, 0, dza) if dza else f for f, b in fa if _fx_box_gap(_fx_box_shift(b, dza), bb) <= cap]
    sb = [fs.moved(f, 0, 0, dzb) if dzb else f for f, b in fb if _fx_box_gap(_fx_box_shift(b, dzb), ba) <= cap]
    if not sa or not sb:
        return None
    for _ in range(2):                                    # tighten with the boxes of the selected faces
        ua = [fs.bbox(f, optimal=False) for f in sa]
        ub = [fs.bbox(f, optimal=False) for f in sb]
        BA = (min(b[0] for b in ua), min(b[1] for b in ua), min(b[2] for b in ua),
              max(b[3] for b in ua), max(b[4] for b in ua), max(b[5] for b in ua))
        BB = (min(b[0] for b in ub), min(b[1] for b in ub), min(b[2] for b in ub),
              max(b[3] for b in ub), max(b[4] for b in ub), max(b[5] for b in ub))
        sa = [f for f, b in zip(sa, ua) if _fx_box_gap(b, BB) <= cap]
        sb = [f for f, b in zip(sb, ub) if _fx_box_gap(b, BA) <= cap]
        if not sa or not sb:
            return None
    CA, CB = fs.compound(sa), fs.compound(sb)
    d = BRepExtrema_DistShapeShape(CA, CB)
    if not d.IsDone() or d.NbSolution() < 1:
        return None
    p, q = d.PointOnShape1(1), d.PointOnShape2(1)
    return d.Value(), (p.X(), p.Y(), p.Z()), (q.X(), q.Y(), q.Z()), CA, CB


def _fx_nodes(shape, defl=None):
    """Triangulation nodes (N, 3) of a whole shape (meshed whole; never single faces)."""
    defl = NODE_DEFLECTION if defl is None else defl
    BRepMesh_IncrementalMesh(shape, defl, False, 0.5, False)
    pts = []
    for f in fs.faces(shape):
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None:
            continue
        t = loc.Transformation()
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(t)
            pts.append((p.X(), p.Y(), p.Z()))
    return np.array(pts) if pts else np.zeros((0, 3))


def _fx_real_nodes(key, defl=None):
    defl = NODE_DEFLECTION if defl is None else defl
    c = _fx_cache.setdefault('nodes', {})
    if (key, defl) not in c:
        c[(key, defl)] = _fx_nodes(scene()[key], defl)
    return c[(key, defl)]


def _fx_resolve(obj):
    """(shape, nodes-or-None, label) for a Part / cq / TopoDS / real key 'mirror' / (real key, s)."""
    if isinstance(obj, str):
        return real(obj), (obj, 0.0), obj
    if isinstance(obj, tuple) and len(obj) == 2 and isinstance(obj[0], str):
        k, s = obj
        s = float(s) if k in fs.MOVING_KEYS else 0.0
        return real(k, s), (k, s), '%s@s=%g' % (k, s)
    if isinstance(obj, Part):
        return obj.shape, None, obj.name
    return _fx_occ(obj), None, 'shape'


def _fx_node_dist(na, nb, box_a=None, box_b=None, cap=None):
    from scipy.spatial import cKDTree
    if len(na) == 0 or len(nb) == 0:
        return None
    if cap is not None and box_a is not None and box_b is not None:         # keep nodes near the other box
        ea = np.array(box_b[:3]) - cap, np.array(box_b[3:]) + cap
        eb = np.array(box_a[:3]) - cap, np.array(box_a[3:]) + cap
        ma = np.all((na >= ea[0]) & (na <= ea[1]), axis=1)
        mb = np.all((nb >= eb[0]) & (nb <= eb[1]), axis=1)
        if ma.any() and mb.any():
            na, nb = na[ma], nb[mb]
    d, _ = cKDTree(nb).query(na, k=1)
    return float(d.min())


def _fx_point_to_shells(p, S):
    """Distance from point p to the boundary S (a shell / face compound; solids are reduced to their shells)."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    v = BRepBuilderAPI_MakeVertex(gp_Pnt(*p)).Vertex()
    d = BRepExtrema_DistShapeShape(v, _fx_shells(S) if fs.solids(S) else S)
    return d.Value() if d.IsDone() and d.NbSolution() > 0 else None


def _fx_exact_dist(A, B, cap, fa=None, fb=None):
    """(d, point_a, point_b, boundary_a, boundary_b): exact boundary distance.  With an upper bound `cap` only the
    faces within cap of the other side go to BRepExtrema (exact and fast on many-face parts); otherwise (or if that
    selection fails) per-solid shells with bbox pruning."""
    if cap is not None:
        r = _fx_face_dist(A, B, cap, fa, fb)
        if r is not None:
            return r
    r = _fx_shell_dist(A, B)
    return None if r is None else (r[0], r[1], r[2], _fx_shells(A), _fx_shells(B))


def _fx_gap_core(A, B, na, nb, exact=True, fa=None, fb=None):
    t0 = time.time()
    ba, bb = fs.bbox(A, optimal=False), fs.bbox(B, optimal=False)
    ov, hits = (_fx_overlap_sb(_fx_solid_boxes(A), _fx_solid_boxes(B)) if _fx_box_gap(ba, bb) == 0.0
                else (0.0, []))
    contact = any(h[3] == 'contact' for h in hits)
    t1 = time.time()
    nd = _fx_node_dist(na, nb)                       # nodes lie on both surfaces: an upper bound of the distance
    t2 = time.time()
    sd = _fx_exact_dist(A, B, None if nd is None else nd + 0.01, fa, fb) if exact else None
    t3 = time.time()
    shell = sd[0] if sd is not None else None
    verify = None
    artefact = False
    if shell is not None and shell < 1e-9 and ov <= OVERLAP_TOL and not contact:
        # a true touch: the reported point lies on BOTH boundaries
        da, db = _fx_point_to_shells(sd[1], sd[4]), _fx_point_to_shells(sd[2], sd[3])
        verify = None if da is None or db is None else max(da, db)
        artefact = (verify is None or verify > 1e-4) and nd is not None and nd > ARTEFACT_NODE_MIN
    if ov > OVERLAP_TOL:
        value = 0.0
    elif artefact or shell is None:
        value = nd
    else:
        value = shell
    return {'distance': None if value is None else round(value, 4), 'shell': None if shell is None else round(shell, 4),
            'nodes': None if nd is None else round(nd, 4), 'overlap': round(ov, 6), 'artefact': artefact,
            'contact': contact, 'touch_verify': verify,
            'points': None if sd is None else [[round(v, 3) for v in sd[1]], [round(v, 3) for v in sd[2]]],
            'seconds': {'overlap': round(t1 - t0, 2), 'nodes': round(t2 - t1, 2), 'shell': round(t3 - t2, 2)}}


@_fx_timed
def gap(a, b, limit=None, exact=True, defl=None):
    """Robust distance between a and b.  a, b: Part, cq object, TopoDS shape, real key ('mirror') or
    (real key, s) such as ('lens_b', -5).  Gives
      nodes    mesh-node KD-tree distance (deflection NODE_DEFLECTION): an UPPER bound of the true distance;
      shell    exact boundary-to-boundary BRepExtrema distance (shells / faces, never solid-solid), computed only
               on the faces whose box lies within the node distance of the other side (exact, and fast even for
               the 17549-face spreader);
      overlap  boolean overlap volume (coincident-face contact is reported as contact, not overlap).
    artefact = exact 0 while overlap 0, the closest point does not lie on both boundaries and the node distance
    > ARTEFACT_NODE_MIN; then value = node distance.  value = 0 when they overlap, else shell (nodes if
    exact=False).  ok = no overlap and (limit is None or value >= limit)."""
    A, ka, la = _fx_resolve(a)
    B, kb, lb = _fx_resolve(b)
    na = (_fx_real_nodes(ka[0], defl) + np.array([0, 0, ka[1]])) if ka else _fx_nodes(A, defl)
    nb = (_fx_real_nodes(kb[0], defl) + np.array([0, 0, kb[1]])) if kb else _fx_nodes(B, defl)
    fa = (_fx_real_face_boxes(ka[0]), ka[1]) if ka else None
    fb = (_fx_real_face_boxes(kb[0]), kb[1]) if kb else None
    r = _fx_gap_core(A, B, na, nb, exact, fa, fb)
    ok = r['overlap'] <= OVERLAP_TOL and (limit is None or (r['distance'] is not None and r['distance'] >= limit))
    return Check('gap[%s|%s]' % (la, lb), ok, r['distance'], limit, r)


@_fx_timed
def overlap_parts(part_a, part_b, shifts=None, sweep_step=None):
    """Fixture against fixture: overlap volume with the motion logic of overlap_real (same motion -> once,
    mixed -> every sweep shift).  ok: <= OVERLAP_TOL."""
    A, B = _fx_as_part(part_a, 'a'), _fx_as_part(part_b, 'b')
    ss = sweep_shifts(shifts, sweep_step) if _fx_mixed(A.moving, B.moving) else [0.0]
    sa = _fx_solid_boxes(A.shape)
    sb0 = _fx_solid_boxes(B.shape)
    per, worst = {}, 0.0
    for s in ss:
        dz = (s if B.moving else -s) if _fx_mixed(A.moving, B.moving) else 0.0
        sb = [(fs.moved(so, 0, 0, dz) if dz else so, _fx_box_shift(bb, dz)) for so, bb in sb0]
        v = _fx_overlap_sb(sa, sb)[0]
        per['%g' % s] = round(v, 6)
        worst = max(worst, v)
    return Check('overlap_parts[%s|%s]' % (A.name, B.name), worst <= OVERLAP_TOL, round(worst, 6), OVERLAP_TOL,
                 {'per_shift': per})


@_fx_timed
def gap_parts(part_a, part_b, limit=None, shifts=None, sweep_step=None, exact=True):
    """Fixture against fixture: robust gap (as gap()) at every relevant shift (same motion -> once, mixed -> every
    sweep shift); value = the smallest gap.  ok = never an overlap and (limit None or min gap >= limit)."""
    A, B = _fx_as_part(part_a, 'a'), _fx_as_part(part_b, 'b')
    ss = sweep_shifts(shifts, sweep_step) if _fx_mixed(A.moving, B.moving) else [0.0]
    na, nb0 = _fx_nodes(A.shape), _fx_nodes(B.shape)
    fa, fb0 = _fx_face_boxes(A.shape), _fx_face_boxes(B.shape)
    per, best, okk = {}, None, True
    for s in ss:
        dz = (s if B.moving else -s) if _fx_mixed(A.moving, B.moving) else 0.0
        r = _fx_gap_core(A.shape, fs.moved(B.shape, 0, 0, dz) if dz else B.shape, na, nb0 + np.array([0, 0, dz]),
                         exact, (fa, 0.0), (fb0, dz))
        per['%g' % s] = r
        if r['overlap'] > OVERLAP_TOL:
            okk = False
        if r['distance'] is not None and (best is None or r['distance'] < best):
            best = r['distance']
    ok = okk and (limit is None or (best is not None and best >= limit))
    return Check('gap_parts[%s|%s]' % (A.name, B.name), ok, best, limit, {'per_shift': per})


def audit_insert_pockets(part, n_az=72, n_depth=5):
    """Every heat-set insert pocket of a part, found from the geometry: blind bores of the chart's hole radii (INSERTS hole_d / 2).
    Per pocket: type (M3x3 / M3x5.7 / M6x12.7 by hole size and depth), depth, minimum wall around it (radial rays at n_depth depths x
    n_az azimuths) and floor (material behind the bottom, measured on the ledge just inside the pocket wall; 0 when the pocket
    opens into a void, e.g. the clamp slit).  Returns a list of dicts."""
    sh = part.shape
    radii = {}
    for k, v in INSERTS.items():
        radii.setdefault(round(v['hole_d'] / 2.0, 3), []).append(k)
    groups = {}
    for f in fs.faces(sh):
        i = fs.surface_info(f)
        if i['type'] != 'cylinder' or not i['is_hole'] or round(i['radius'], 3) not in radii:
            continue
        d = i['dir']
        if d[0] + 1e-9 < 0 or (abs(d[0]) < 1e-9 and (d[1] < -1e-9 or (abs(d[1]) < 1e-9 and d[2] < 0))):
            d = (-d[0], -d[1], -d[2])
        pt = i['point']
        t0 = pt[0] * d[0] + pt[1] * d[1] + pt[2] * d[2]
        foot = (pt[0] - t0 * d[0], pt[1] - t0 * d[1], pt[2] - t0 * d[2])      # axis point nearest the origin
        key = (round(foot[0], 2), round(foot[1], 2), round(foot[2], 2), round(d[0], 3), round(d[1], 3), round(d[2], 3), round(i['radius'], 3))
        ts = []
        ex = TopExp_Explorer(f, TopAbs_VERTEX)
        while ex.More():
            q = BRep_Tool.Pnt_s(TopoDS.Vertex_s(ex.Current()))
            ts.append(q.X() * d[0] + q.Y() * d[1] + q.Z() * d[2])
            ex.Next()
        g = groups.setdefault(key, {'foot': foot, 'dir': d, 'r': i['radius'], 't': [], 'arc': 0.0})
        g['t'].extend(ts)
        g['arc'] += abs(i['uv'][1] - i['uv'][0])
    inter = IntCurvesFace_ShapeIntersector()
    inter.Load(sh, 1e-6)
    out = []
    for key, g in groups.items():
        d, foot, r = g['dir'], g['foot'], g['r']
        if g['arc'] < 2.0 * math.pi * 0.98:            # a partial cylinder (a rounded corner), not a pocket
            continue
        t0, t1 = min(g['t']), max(g['t'])
        # orthonormal frame about the axis
        ref = (0.0, 0.0, 1.0) if abs(d[2]) < 0.9 else (1.0, 0.0, 0.0)
        e1 = (d[1] * ref[2] - d[2] * ref[1], d[2] * ref[0] - d[0] * ref[2], d[0] * ref[1] - d[1] * ref[0])
        n1 = math.sqrt(sum(c * c for c in e1)); e1 = tuple(c / n1 for c in e1)
        e2 = (d[1] * e1[2] - d[2] * e1[1], d[2] * e1[0] - d[0] * e1[2], d[0] * e1[1] - d[1] * e1[0])
        P = lambda t, rad, a: (foot[0] + t * d[0] + rad * (math.cos(a) * e1[0] + math.sin(a) * e2[0]),
                               foot[1] + t * d[1] + rad * (math.cos(a) * e1[1] + math.sin(a) * e2[1]),
                               foot[2] + t * d[2] + rad * (math.cos(a) * e1[2] + math.sin(a) * e2[2]))
        sides = []
        for (tend, sgn) in ((t0, -1.0), (t1, 1.0)):
            st = fs.point_in_solid(sh, P(tend + sgn * 0.05, r - 0.05, 0.0))
            sides.append(st == 'in')
        if sides[0] == sides[1] == True:
            continue                                   # an internal void, not a pocket
        if sides[0]:                                    # material beyond t0: bottom at t0, open end at t1
            tb, tin, bdir = t0, 1.0, 1.0
        elif sides[1]:
            tb, tin, bdir = t1, -1.0, -1.0
        else:
            tb, tin, bdir = t0, 1.0, 1.0                # through: both ends open
        depth = t1 - t0
        wall = 1e9
        for k in range(n_depth):
            t = t0 + depth * (0.05 + 0.9 * k / max(1, n_depth - 1))
            for j in range(n_az):
                a = 2.0 * math.pi * j / n_az
                o = P(t, 0.0, 0.0)
                dv = tuple(P(0.0, 1.0, a)[m] - foot[m] for m in range(3))
                inter.Perform(gp_Lin(gp_Pnt(*o), gp_Dir(*dv)), r + 1e-3, 500.0)
                if inter.IsDone() and inter.NbPnt() > 0:
                    wall = min(wall, min(inter.WParameter(q) for q in range(1, inter.NbPnt() + 1)) - r)
        floor = 1e9
        if sides[0] != sides[1]:
            for j in range(8):
                a = 2.0 * math.pi * j / 8
                o = P(tb + bdir * 0.2, r - 0.05, a)
                inter.Perform(gp_Lin(gp_Pnt(*o), gp_Dir(*[-bdir * c for c in d])), 0.0, 500.0)
                if inter.IsDone() and inter.NbPnt() >= 2:
                    ws = sorted(inter.WParameter(q) for q in range(1, inter.NbPnt() + 1))
                    floor = min(floor, ws[1] - ws[0])
                else:
                    floor = 0.0
        else:
            floor = 0.0
        if r < 3.0:
            kind = 'M3x3' if depth < 6.0 else 'M3x5.7'
        else:
            kind = 'M6x12.7'
        c_open = P(t1 if bdir > 0 else t0, 0.0, 0.0)
        out.append({'part': part.name, 'type': kind, 'axis': tuple(round(c, 3) for c in d), 'open_end': tuple(round(c, 2) for c in c_open),
                    'depth': round(depth, 3), 'wall': round(wall, 3), 'floor': round(min(floor, 99.0), 3)})
    return out


@_fx_timed
def check_spreader_clearance(parts):
    """dmd_ring vs the real 'Heat spreader': the ring keeps SPREADER_LATERAL_MIN in x / y and SPREADER_AXIAL_MIN in z.  Tested by sliding the
    whole spreader 99.5 % of those distances (x, y, the four diagonals at the same radius, and z) and requiring zero overlap with the ring."""
    ring = next((P for P in parts if P.name == 'dmd_ring'), None)
    if ring is None:
        return Check('check_spreader_clearance', True, 0.0, 0, {'skipped': 'dmd_ring not built'})
    U = cq.Shape.cast(spreader_union(scene()['spreader']))
    lat, ax = 0.995 * SPREADER_LATERAL_MIN, 0.995 * SPREADER_AXIAL_MIN
    moves = [(lat, 0, 0), (-lat, 0, 0), (0, lat, 0), (0, -lat, 0)] + [(lat * math.cos(a), lat * math.sin(a), 0) for a in (math.pi / 4, 3 * math.pi / 4, 5 * math.pi / 4, 7 * math.pi / 4)] + [(0, 0, ax), (0, 0, -ax)]
    worst, bad = 0.0, []
    for mv in moves:
        v = common_volume(ring.shape, U.translate(cq.Vector(*mv)).wrapped)[0]
        worst = max(worst, v)
        if v > 1e-3:
            bad.append({'shift': tuple(round(c, 3) for c in mv), 'overlap_mm3': round(v, 4)})
    return Check('check_spreader_clearance', not bad, round(worst, 5), 1e-3, {'shifts_tested': len(moves), 'violations': bad})


@_fx_timed
def check_insert_pockets(parts):
    """Heat-set insert pockets of all parts: depth >= the chart minimum, wall >= INSERT_WALL_MIN, floor >= INSERT_FLOOR_MIN.  Every pocket
    that is still an M3x3 is flagged in the detail (the goal is none)."""
    rows, bad = [], []
    for P in parts:
        rows.extend(audit_insert_pockets(P))
    for r in rows:
        why = []
        if r['depth'] < INSERTS[r['type']]['min_depth'] - 1e-3:
            why.append('depth %.2f < %.2f' % (r['depth'], INSERTS[r['type']]['min_depth']))
        if r['wall'] < INSERT_WALL_MIN - 1e-3:
            why.append('wall %.2f < %.1f' % (r['wall'], INSERT_WALL_MIN))
        fmin = DMD_RING_FLOOR_MIN if r['part'] == 'dmd_ring' else INSERT_FLOOR_MIN
        if r['floor'] < fmin - 1e-3:
            why.append('floor %.3f < %.2f' % (r['floor'], fmin))
        r['violations'] = why
        r['flag_M3x3'] = r['type'] == 'M3x3'
        if why:
            bad.append(r)
    n33 = sum(1 for r in rows if r['flag_M3x3'])
    return Check('check_insert_pockets', not bad, len(bad), 0,
                 {'pockets': len(rows), 'violations': [{k: v for k, v in r.items()} for r in bad], 'remaining_M3x3': n33,
                  'all': rows})


@_fx_timed
def check_cbore_columns(parts, shifts=None, sweep_step=None):
    """Boolean of every brace of every part against every counterbore access column of every part (same part
    included), with the motion logic of overlap_parts.  ok: every volume <= OVERLAP_TOL."""
    parts = list(parts)
    rows, worst, n = [], 0.0, 0
    for pa in parts:
        for bi, br in enumerate(pa.braces):
            sbr = _fx_solid_boxes(_fx_occ(br))
            for pb in parts:
                mixed = _fx_mixed(pa.moving, pb.moving)
                ss = sweep_shifts(shifts, sweep_step) if mixed else [0.0]
                for ci, col in enumerate(pb.cbore_columns):
                    sc0 = _fx_solid_boxes(_fx_occ(col))
                    for s in ss:
                        dz = (s if pb.moving else -s) if mixed else 0.0
                        scol = [(fs.moved(so, 0, 0, dz) if dz else so, _fx_box_shift(bb, dz)) for so, bb in sc0]
                        v = _fx_overlap_sb(sbr, scol)[0]
                        n += 1
                        if v > OVERLAP_TOL:
                            rows.append({'brace_part': pa.name, 'brace': bi, 'column_part': pb.name,
                                         'column': ci, 's': s, 'volume': round(v, 6)})
                        worst = max(worst, v)
    return Check('check_cbore_columns', worst <= OVERLAP_TOL, round(worst, 6), OVERLAP_TOL,
                 {'pairs_checked': n, 'hits': rows})


@_fx_timed
def check_light(part, exempt=(), exact=True):
    """Overlap of the part with each light path (frame from part.moving) must be 0; the gap to each path is
    reported, and the off-state beam additionally needs gap >= BEAM_MARGIN.  exempt: path names to skip."""
    P = _fx_as_part(part)
    paths = light_paths('moving' if P.moving else 'fixed')
    na = _fx_nodes(P.shape)
    per, ok = {}, True
    for name, sol in paths.items():
        if name in exempt:
            per[name] = 'exempt'
            continue
        S = sol.wrapped
        r = _fx_gap_core(P.shape, S, na, _fx_nodes(S, 0.5), exact)
        per[name] = {'overlap': r['overlap'], 'gap': r['distance'], 'artefact': r['artefact']}
        if r['overlap'] > OVERLAP_TOL:
            ok = False
        if name == 'offstate' and (r['distance'] is None or r['distance'] < BEAM_MARGIN):
            ok = False
    gaps = [v['gap'] for v in per.values() if isinstance(v, dict) and v['gap'] is not None]
    return Check('check_light[%s]' % P.name, ok, min(gaps) if gaps else None,
                 'overlap 0; offstate gap >= %g' % BEAM_MARGIN, {'per_path': per, 'exempt': list(exempt)})


@_fx_timed
def check_keepouts(part, exempt=(), shifts=None, sweep_step=None):
    """Overlap of the part with keepout_stage() ('stage'), keepout_heatsink() ('heatsink') and keepout_db9()
    ('db9'); a moving part at every sweep shift.  exempt: names to skip (moving plossl parts exempt 'stage').
    ok: every volume <= OVERLAP_TOL."""
    P = _fx_as_part(part)
    kos = {'stage': keepout_stage, 'heatsink': keepout_heatsink, 'db9': keepout_db9}
    ss = sweep_shifts(shifts, sweep_step) if P.moving else [0.0]
    sp = _fx_solid_boxes(P.shape)
    per, worst = {}, 0.0
    for name, fn in kos.items():
        if name in exempt:
            per[name] = 'exempt'
            continue
        k0 = _fx_solid_boxes(_fx_occ(fn()))
        per[name] = {}
        for s in ss:
            dz = -s
            kb = [(fs.moved(so, 0, 0, dz) if dz else so, _fx_box_shift(bb, dz)) for so, bb in k0]
            v = _fx_overlap_sb(sp, kb)[0]
            per[name]['%g' % s] = round(v, 6)
            worst = max(worst, v)
    return Check('check_keepouts[%s]' % P.name, worst <= OVERLAP_TOL, round(worst, 6), OVERLAP_TOL,
                 {'per_keepout': per, 'exempt': list(exempt)})


@_fx_timed
def check_pin_in_hole(real_key, point, direction, pin_d, depth, s=0.0):
    """Proves that a fixture hole lines up with a REAL hole: a pin of diameter pin_d from `point` along
    `direction` (into the real part) for `depth` has zero overlap with the real part (at shift s for moving keys),
    while a pin of pin_d + PIN_TEST_OVERSIZE overlaps it.  value = overlap of the nominal pin (mm3)."""
    p0 = np.asarray(point, float)
    d = _fx_unit(direction)
    p1 = p0 + depth * d
    R = real(real_key, s)
    rs = _fx_solid_boxes(R, pad=0.05)
    small = _fx_overlap_sb(_fx_solid_boxes(_fx_occ(cylinder(p0, p1, pin_d / 2.0))), rs)[0]
    big = _fx_overlap_sb(_fx_solid_boxes(_fx_occ(cylinder(p0, p1, (pin_d + PIN_TEST_OVERSIZE) / 2.0))), rs)[0]
    ok = small <= OVERLAP_TOL and big > OVERLAP_TOL
    return Check('pin_in_hole[%s]' % real_key, ok, round(small, 6), OVERLAP_TOL,
                 {'pin_d': pin_d, 'oversize_d': pin_d + PIN_TEST_OVERSIZE, 'overlap_pin': round(small, 6),
                  'overlap_oversize': round(big, 6), 'point': [round(v, 4) for v in p0],
                  'direction': [round(v, 6) for v in d], 'depth': depth})


# =============================================================================================================
# 7. export and report
# =============================================================================================================
def print_pose(part):
    """The part's solid rotated by part.print_rot, lowest point on z = 0, bbox centred on x = y = 0 (cq.Shape)."""
    P = _fx_as_part(part)
    S = _fx_transform(P.shape, rotation(P.print_rot))
    b = fs.bbox(S)
    t = gp_Trsf()
    t.SetTranslation(gp_Vec(-(b[0] + b[3]) / 2.0, -(b[1] + b[4]) / 2.0, -b[2]))
    return _fx_cq(_fx_transform(S, t))


def _fx_write_step(shape, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    _fx_cq(_fx_occ(shape)).exportStep(path)
    if not os.path.exists(path) or os.path.getsize(path) == 0:
        raise RuntimeError('STEP export failed: %s' % path)
    return path


def export_all(parts, out_dir=None, report=None):
    """Writes out_dir\\parts\\<name>.step (global frame, s = 0), out_dir\\print\\<name>_print.step (print pose)
    and out_dir\\assembly.step (cq.Assembly, one named coloured child per part, moving parts at s = 0; with
    ASSEMBLY_WITH_REAL_PARTS the real parts are added as grey children 'real_<key>').  Returns a dict of paths.
    report: optional Report that receives every part (size, mass, hardware)."""
    out_dir = OUT_DIR if out_dir is None else out_dir
    paths = {'parts': {}, 'print': {}}
    assy = cq.Assembly(name='fixtures')
    for p in parts:
        paths['parts'][p.name] = _fx_write_step(p.solid, os.path.join(out_dir, 'parts', p.name + '.step'))
        paths['print'][p.name] = _fx_write_step(print_pose(p), os.path.join(out_dir, 'print',
                                                                            p.name + '_print.step'))
        assy.add(p.solid, name=p.name, color=cq.Color(*p.color, 1.0))
        if report is not None:
            report.add_part(p)
    if ASSEMBLY_WITH_REAL_PARTS:
        for k in REAL_KEYS:
            assy.add(_fx_cq(real(k)), name='real_' + k, color=cq.Color(0.6, 0.6, 0.6, 0.4))
    ap = os.path.join(out_dir, 'assembly.step')
    os.makedirs(out_dir, exist_ok=True)
    if hasattr(assy, 'export'):
        assy.export(ap)
    else:
        assy.save(ap, 'STEP')
    paths['assembly'] = ap
    return paths


class Report:
    """Collects hardware lines, per-part size and mass, check results and assumptions; write() produces
    out_dir\\report.md and out_dir\\report.json."""

    def __init__(self, title='DLP scope fixtures'):
        self.title = title
        self.parts = {}
        self.hardware = []
        self.checks = []
        self.assumptions = []
        self.notes = []

    def add_part(self, part):
        b = fs.bbox(part.shape)
        vol = fs.volume(part.shape)
        try:
            pb = fs.bbox(_fx_occ(print_pose(part)))
            ps = [round(pb[i + 3] - pb[i], 2) for i in range(3)]
        except Exception:
            ps = None
        self.parts[part.name] = {'moving': part.moving, 'size_mm': [round(b[i + 3] - b[i], 2) for i in range(3)],
                                 'print_size_mm': ps, 'volume_mm3': round(vol, 1),
                                 'mass_g': round(vol * PC_DENSITY / 1000.0, 1), 'notes': list(part.notes)}
        for h in part.hardware:
            if (part.name, h) not in self.hardware:
                self.hardware.append((part.name, h))

    def add_check(self, check, part=None):
        self.checks.append((part.name if isinstance(part, Part) else (part or ''), check))

    def add_checks(self, checks, part=None):
        for c in checks:
            self.add_check(c, part)

    def add_assumption(self, text):
        if text not in self.assumptions:
            self.assumptions.append(text)

    def add_note(self, text):
        self.notes.append(text)

    def all_ok(self):
        return all(c.ok for _, c in self.checks)

    def write(self, out_dir=None):
        out_dir = OUT_DIR if out_dir is None else out_dir
        os.makedirs(out_dir, exist_ok=True)
        js = {'title': self.title, 'parts': self.parts, 'hardware': [{'part': p, 'line': h} for p, h in self.hardware],
              'checks': [dict(part=p, **c.as_dict()) for p, c in self.checks], 'assumptions': self.assumptions,
              'notes': self.notes, 'all_ok': self.all_ok()}
        jp = os.path.join(out_dir, 'report.json')
        with open(jp, 'w', encoding='utf-8') as f:
            json.dump(js, f, indent=1, default=str)
        L = ['# %s' % self.title, '', 'All checks passed: **%s**' % ('yes' if self.all_ok() else 'NO'), '',
             '## Parts', '', '| part | moving | size x y z (mm) | print size (mm) | mass (g) |', '|---|---|---|---|---|']
        for n, d in self.parts.items():
            L.append('| %s | %s | %s | %s | %.1f |' % (n, 'yes' if d['moving'] else 'no',
                                                     ' x '.join('%.1f' % v for v in d['size_mm']),
                                                     ' x '.join('%.1f' % v for v in d['print_size_mm'])
                                                     if d['print_size_mm'] else '-', d['mass_g']))
        L += ['', '## Hardware', '']
        L += ['- %s: %s' % (p, h) for p, h in self.hardware] or ['- (none)']
        L += ['', '## Checks', '', '| part | check | result | value | limit | s |', '|---|---|---|---|---|---|']
        for p, c in self.checks:
            v = ('%.4f' % c.value) if isinstance(c.value, float) else str(c.value)
            L.append('| %s | %s | %s | %s | %s | %s |' % (p, c.name, 'PASS' if c.ok else '**FAIL**', v, c.limit,
                                                          c.seconds))
        L += ['', '## Assumptions', ''] + (['- ' + a for a in self.assumptions] or ['- (none)'])
        if self.notes:
            L += ['', '## Notes', ''] + ['- ' + a for a in self.notes]
        mp = os.path.join(out_dir, 'report.md')
        with open(mp, 'w', encoding='utf-8') as f:
            f.write('\n'.join(L) + '\n')
        return mp, jp


# ====================================================================================================================
# MODULE part_plossl.py - plossl holder, spacer, retainer
# ====================================================================================================================
"""part_plossl.py - plossl holder, spacer and retainer (all ride on the top slide; modelled at s = 0).

Stack along +Z: front lip (holder) -> lens B -> spacer -> lens A -> retainer.  Four conical seats on the band
SEAT_R_IN ... SEAT_R_OUT, each a cone fitted at run time to the MEASURED rim profile of its glass surface
(fx.M('achromats')['rim_profiles']) and moved SEAT_GAP off the glass along the surface normal.

CLI:  python -I dev\\part_plossl.py   -> builds, checks, exports into out\\dev\\plossl\\, writes checks.json.
"""


_plossl_cache = {}


# =============================================================================================================
# geometry derived from the measurements (run time)
# =============================================================================================================
def _plossl_cone(face_key):
    """Least-squares line z = a + k r through the measured rim profile of one glass face over the seat band,
    then moved SEAT_GAP off the glass along the normal (towards the air side).  Global z at s = 0."""
    rp = fx.M('achromats')['rim_profiles'][face_key]
    rows = [(row['r'], row['z']) for row in rp['rows'] if SEAT_R_IN - 1e-9 <= row['r'] <= SEAT_R_OUT + 1e-9]
    if len(rows) < 3:
        raise RuntimeError('plossl: fewer than 3 measured profile rows of %s in the seat band' % face_key)
    r = np.array([p[0] for p in rows])
    z = np.array([p[1] for p in rows])
    k, a = np.polyfit(r, z, 1)
    dev = float(np.max(np.abs(z - (a + k * r))))
    air = -1.0 if rp['convex_toward'] == '-Z' else 1.0          # convex toward -Z: the air side is -Z
    a_seat = a + air * SEAT_GAP * math.sqrt(1.0 + k * k)
    return {'face': face_key, 'k': float(k), 'a_glass': float(a), 'a_seat': float(a_seat), 'fit_max_dev': dev,
            'n_rows': len(rows), 'air_side': air, 'corner_z': rp['corner_z_analytic'],
            'half_angle_from_axis_deg': math.degrees(math.atan2(1.0, abs(k)))}


def _plossl_geom():
    """All derived numbers of the plossl group (cached)."""
    if 'geom' in _plossl_cache:
        return _plossl_cache['geom']
    A = fx.M('achromats')
    BS = fx.M('board_stage')
    F = fx.frames()['lens']
    oz = float(F.origin[2])
    od = float(A['lenses']['lens_a']['outer_diameter'])
    if abs(od - float(A['lenses']['lens_b']['outer_diameter'])) > 1e-6:
        raise RuntimeError('plossl: lens A and B diameters differ')
    g = {'F': F, 'oz': oz, 'ox': float(F.origin[0]), 'oy': float(F.origin[1]), 'lens_od': od}
    g['cone'] = {k: _plossl_cone(k) for k in ('B_front', 'B_back', 'A_front', 'A_back')}
    g['R_bore'] = (od + PLOSSL_BORE_FIT) / 2.0
    g['R_out'] = g['R_bore'] + RING_WALL
    g['R_fl'] = RING_FLANGE_R
    g['R_sp_out'] = (od + PLOSSL_BORE_FIT - PLOSSL_SPACER_FIT) / 2.0
    g['R_nose'] = (od + PLOSSL_BORE_FIT - PLOSSL_RETAINER_FIT) / 2.0
    g['R_bc'] = (g['R_bore'] + g['R_fl']) / 2.0                 # bolt circle midway between bore and flange rim
    g['z_front'] = oz - LIP_T
    g['z_rear'] = g['cone']['A_back']['corner_z'] + PLOSSL_REAR_FACE_BEYOND
    g['z_f0'] = min(oz + RING_FLANGE_Z0, g['z_rear'] - PLOSSL_INSERT_HOLE_DEPTH - PLOSSL_INSERT_FLOOR_MIN)   # thickened only as far as the inserts need
    g['z_ret_back'] = g['z_rear'] + PLOSSL_RETAINER_T
    g['z_open'] = oz + RING_OPEN_ZMAX
    # slide (moves with the holder; s = 0)
    sl = BS['slide']
    g['slide_top'] = float(fx.frames()['slide'].origin[1])
    g['slide_x'] = tuple(sl['outline_xz']['x'])
    g['slide_z'] = tuple(sl['outline_xz']['z'])
    g['plate_top'] = g['slide_top'] + PLOSSL_PLATE_T
    holes = [(h['x'], h['z']) for h in sl['holes_on_top_face'] if h.get('family') == 'M6']
    g['slide_m6_holes'] = holes
    for (x, z) in PLOSSL_SLOT_HOLES:
        if not any(abs(x - hx) < 1e-3 and abs(z - hz) < 1e-3 for hx, hz in holes):
            raise RuntimeError('plossl: slot (%.1f, %.1f) is not on a measured slide M6 hole' % (x, z))
    # mirror-side opening span (2 mm clearance at s = -5, measured), widened
    a0, a1 = A['opening_datum']['opening_azimuth_span_2mm_s-5']
    g['open_az'] = (a0 - RING_OPEN_AZ_MARGIN, a1 + RING_OPEN_AZ_MARGIN)
    # sanity of the stack
    if not (g['z_front'] < g['cone']['B_front']['a_seat'] + g['cone']['B_front']['k'] * PLOSSL_LIP_R_IN):
        raise RuntimeError('plossl: lip front face lies behind the lens B seat')
    g['insert_floor'] = g['z_rear'] - PLOSSL_INSERT_HOLE_DEPTH - g['z_f0']   # flange behind an insert hole (outer part)
    g['flange_thickness'] = g['z_rear'] - g['z_f0']
    _plossl_cache['geom'] = g
    return g


def _plossl_zseat(g, key, r):
    c = g['cone'][key]
    return c['a_seat'] + c['k'] * r


# =============================================================================================================
# modelling helpers
# =============================================================================================================
def _plossl_revolve(g, profile_rz):
    """Solid of revolution about the lens axis from a closed polygon [(r, z_global), ...] (r >= 0)."""
    poly = BRepBuilderAPI_MakePolygon()
    for r, z in profile_rz:
        poly.Add(gp_Pnt(g['ox'] + float(r), g['oy'], float(z)))
    poly.Close()
    face = BRepBuilderAPI_MakeFace(poly.Wire(), True).Face()
    sh = BRepPrimAPI_MakeRevol(face, gp_Ax1(gp_Pnt(g['ox'], g['oy'], 0.0), gp_Dir(0, 0, 1)), 2.0 * math.pi).Shape()
    so = fs.solids(sh)
    if len(so) != 1:
        raise RuntimeError('plossl: revolve gave %d solids' % len(so))
    return cq.Solid(so[0])


def _plossl_axial_cyl(g, r_pos, az_deg, z0, z1, rad):
    a = math.radians(az_deg)
    x, y = g['ox'] + r_pos * math.cos(a), g['oy'] + r_pos * math.sin(a)
    return fx.cylinder((x, y, z0), (x, y, z1), rad)


def _plossl_bolt_az():
    """Azimuths (deg about the lens axis) of the flange bolts: n evenly spaced, clocked clear of the optics-block cut (planned in
    _plossl_holder from the real cut volume; the holder is built first when only the retainer is asked for)."""
    g = _plossl_geom()
    if 'bolt_az' not in g:
        _plossl_holder(g)
    return g['bolt_az']


def _plossl_n():
    return len(_plossl_bolt_az())


def _plossl_bolt_plan(g, hits):
    """Most bolts (PLOSSL_N_BOLTS_MAX down to PLOSSL_N_BOLTS_MIN), evenly spaced, and a clocking such that no insert pocket (hole + wall, and
    the floor below it) touches the optics-block cut volume `hits`.  Returns (azimuths, info).  Raises if even the minimum cannot clear."""
    r_h = INSERTS[PLOSSL_INSERT]['hole_d'] / 2.0
    zr, dep = g['z_rear'], PLOSSL_INSERT_HOLE_DEPTH
    step = PLOSSL_BOLT_SCAN_STEP
    ring = fx.cut(fx.cylinder((g['ox'], g['oy'], zr - dep - PLOSSL_INSERT_FLOOR_MIN - 1.0), (g['ox'], g['oy'], zr + 1.0), g['R_bc'] + r_h + INSERT_WALL_MIN + 1.0),
                  [fx.cylinder((g['ox'], g['oy'], zr - dep - PLOSSL_INSERT_FLOOR_MIN - 2.0), (g['ox'], g['oy'], zr + 2.0), g['R_bc'] - r_h - INSERT_WALL_MIN - 1.0)])
    near = [fx.common(h, ring) for h in hits]
    near = [h for h in near if h.Volume() > 1e-6]
    n_az = int(round(360.0 / step))
    blocked = [False] * n_az
    if near:
        for k in range(n_az):
            tool = fx.fuse(_plossl_axial_cyl(g, g['R_bc'], k * step, zr + 0.5, zr - dep, r_h + INSERT_WALL_MIN),
                           _plossl_axial_cyl(g, g['R_bc'], k * step, zr - dep + 0.5, zr - dep - PLOSSL_INSERT_FLOOR_MIN, r_h))
            if any(fx.overlap_mm3(tool, h) > 1e-4 for h in near):
                blocked[k] = True
    marg = int(math.ceil(PLOSSL_BOLT_ANG_MARGIN / step - 1e-9))
    bl = [any(blocked[(k + j) % n_az] for j in range(-marg, marg + 1)) for k in range(n_az)]
    bl_idx = [k for k in range(n_az) if blocked[k]]

    def room(az):                                  # angular distance (deg) from az to the nearest blocked sample
        if not bl_idx:
            return 180.0
        return min(min(abs((az / step - k + n_az / 2.0) % n_az - n_az / 2.0) for k in bl_idx) * step, 180.0)
    tried = {}
    for n in range(PLOSSL_N_BOLTS_MAX, PLOSSL_N_BOLTS_MIN - 1, -1):
        pitch = 360.0 / n
        phases = [PLOSSL_BOLT_PHASE % pitch] if PLOSSL_BOLT_PHASE is not None else [i * PLOSSL_BOLT_PHASE_STEP for i in range(int(round(pitch / PLOSSL_BOLT_PHASE_STEP)))]
        best = None
        for ph in phases:
            azs = [ph + i * pitch for i in range(n)]
            if any(bl[int(round(a / step)) % n_az] for a in azs):
                continue
            r = round(min(room(a) for a in azs), 2)
            dp = abs(((ph - PLOSSL_BOLT_PHASE_PREF + pitch / 2.0) % pitch) - pitch / 2.0)
            if best is None or r > best[0] + 1e-9 or (abs(r - best[0]) <= 1e-9 and dp < best[3] - 1e-9):
                best = (r, ph, azs, dp)
        tried[n] = None if best is None else round(best[0], 2)
        if best is not None:
            return best[2], {'n': n, 'phase_deg': round(best[1], 3), 'room_deg': round(best[0], 2), 'tried': tried,
                             'blocked_sectors_deg': [round(k * step, 1) for k in bl_idx][:1] + ['..'] + [round(k * step, 1) for k in bl_idx][-1:] if bl_idx else []}
    raise RuntimeError('plossl: no evenly spaced clocking of %d..%d bolts clears the optics-block cut (blocked samples %d of %d); tried %s'
                       % (PLOSSL_N_BOLTS_MIN, PLOSSL_N_BOLTS_MAX, len(bl_idx), n_az, tried))


def _plossl_wedge(g):
    """Opening tool: angular sector over the mirror-side azimuths, from the axis out to the ring outside + 5,
    for z from in front of the lip to z' = RING_OPEN_ZMAX."""
    a0, a1 = g['open_az']
    R = g['R_out'] + 5.0
    n = max(2, int(math.ceil((a1 - a0) / 2.0)))
    pts = [(0.0, 0.0)] + [(R * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
                           R * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]
    oz = g['oz']
    return fx.prism(pts, g['F'], g['z_front'] - 1.0 - oz, g['z_open'] - oz)


def _plossl_ramp(g):
    """Round 3, point 1: the opening's cut face at its upper azimuth a1 (material at az > a1, outward normal
    n0 = (sin a1, -cos a1, 0), nearly straight down in the print pose) is replaced by ONE plane sloping along z:
    depth below the former face along n0 = k (z' - zA).  k follows from PLOSSL_OPEN_RAMP_DEG (angle from horizontal
    in the print pose, +Y up); behind zA the ramp ADDS holder material (PLOSSL_OPEN_RAMP_ADD at z' = RING_OPEN_ZMAX),
    in front of zA it removes holder material.  The optics block imports this (its plossl trim envelope)."""
    a1 = g['open_az'][1] if 'open_az' in g else None
    if a1 is None:
        raise RuntimeError('plossl: ramp needs the opening azimuths')
    r = math.radians(a1)
    n0 = np.array([math.sin(r), -math.cos(r), 0.0])
    er = np.array([math.cos(r), math.sin(r), 0.0])
    ny = -math.cos(math.radians(PLOSSL_OPEN_RAMP_DEG))              # wanted y component of the ramp's normal
    if abs(n0[1]) <= abs(ny):
        k = 0.0                                                     # the former face is steep enough already
    else:
        k = math.sqrt((n0[1] / ny) ** 2 - 1.0)
    zA = RING_OPEN_ZMAX - (PLOSSL_OPEN_RAMP_ADD / k if k > 0 else 0.0)
    nrm = np.array([n0[0], n0[1], -k]) / math.sqrt(1.0 + k * k)    # outward normal of the ramp face (material side d < ramp)
    return {'a1': a1, 'n0': n0, 'er': er, 'k': k, 'zA': zA, 'add': PLOSSL_OPEN_RAMP_ADD,
            'cut_front': k * (zA + LIP_T), 'normal': nrm,
            'deg_from_horizontal': math.degrees(math.acos(min(1.0, -nrm[1]))) if nrm[1] < 0 else 90.0}


def _plossl_open_tool(g):
    """Opening tool of round 3: (former angular sector a0 ... a1  +  a strip on the material side of the a1 face)
    AND the half-space beyond the ramp plane d >= k (z' - zA)  (d = distance below the a1 face along n0)."""
    rp = _plossl_ramp(g)
    oz = g['oz']
    zl0, zl1 = g['z_front'] - 1.0 - oz, g['z_open'] - oz             # local z' range of the tool
    fan = _plossl_wedge(g)
    T = g['R_out'] + 5.0
    Dc = rp['k'] * (rp['zA'] - zl0) + 1.0                          # deepest cut along -n0 (front end) + 1
    er, n0 = rp['er'], rp['n0']
    strip = [tuple((t * er + d * n0)[:2]) for t, d in ((0.0, 0.0), (T, 0.0), (T, -Dc), (0.0, -Dc))]
    S = fx.prism(strip, g['F'], zl0, zl1)
    # half-space d - k (z' - zA) >= 0 as a prism in a frame x = n0 (d), z = er, y = er x n0 = -Z  (ly = -(z' - zA))
    Fr = fx.Frame((g['ox'], g['oy'], oz + rp['zA']), tuple(n0), None, tuple(er))
    k, L, D = rp['k'], 60.0, 120.0
    hs = fx.prism([(k * L, -L), (D, -L), (D, L), (-k * L, L)], Fr, -80.0, 80.0)
    return fx.common(fx.fuse(fan, S), hs)


def _plossl_m6_screw(g):
    """Longest listed M6 length whose thread engagement into the slide stays within PLOSSL_M6_ENGAGE_MAX."""
    under_head = g['plate_top'] - M6_CBORE_DEPTH - g['slide_top']      # plastic under the head
    ok = [L for L in PLOSSL_M6_LENGTHS if L - under_head <= PLOSSL_M6_ENGAGE_MAX]
    if not ok:
        raise RuntimeError('plossl: no M6 length fits the engagement limit')
    L = max(ok)
    return L, L - under_head, under_head


def _plossl_m3_screw():
    """M3 low-head screw: plastic under the head + engagement into the insert (tip at least PLOSSL_SCREW_TIP_CLEAR
    short of the insert hole bottom)."""
    floor = PLOSSL_RETAINER_T - PLOSSL_RETAINER_CBORE_DEPTH
    best = None
    for L in PLOSSL_M3_LENGTHS:
        eng = L - floor
        if eng <= PLOSSL_INSERT_HOLE_DEPTH - PLOSSL_SCREW_TIP_CLEAR + 1e-9:
            best = (L, eng, floor)
    if best is None:
        raise RuntimeError('plossl: no M3 length fits')
    return best


# =============================================================================================================
# parts
# =============================================================================================================
def _plossl_holder(g):
    zb = lambda r: _plossl_zseat(g, 'B_front', r)
    prof = [(PLOSSL_LIP_R_IN, g['z_front']), (g['R_out'], g['z_front']), (g['R_out'], g['z_f0']),
            (g['R_fl'], g['z_f0']), (g['R_fl'], g['z_rear']), (g['R_bore'], g['z_rear']),
            (g['R_bore'], zb(g['R_bore'])), (PLOSSL_LIP_R_IN, zb(PLOSSL_LIP_R_IN))]
    ring = _plossl_revolve(g, prof)

    # plate on the slide top
    x0 = g['slide_x'][0] + PLOSSL_PLATE_SIDE_INSET
    x1 = g['slide_x'][1] - PLOSSL_PLATE_SIDE_INSET
    z0 = g['slide_z'][0] + PLOSSL_PLATE_MINUS_Z_INSET
    z1 = max(z for _, z in PLOSSL_SLOT_HOLES) + SLOT_HALF_TRAVEL + M6_CBORE_D / 2.0 + PLOSSL_PLATE_REAR_MARGIN
    yb, yt = g['slide_top'], g['plate_top']
    plate = fx.box(x0, yb, z0, x1, yt, z1)
    flog = []
    plate = fx.fillet_vertical(plate, PLOSSL_PLATE_FILLET_R, log=flog)

    # saddle column between plate and ring (bore cut away; the ring keeps its lip)
    cx0, cx1 = PLOSSL_COLUMN_X
    col = fx.box(g['ox'] + cx0, yt - 1.0, g['z_front'], g['ox'] + cx1, g['oy'], g['z_rear'])
    col = fx.cut(col, fx.cylinder((g['ox'], g['oy'], g['z_front'] - 1), (g['ox'], g['oy'], g['z_rear'] + 1),
                                  g['R_bore']))

    # braces: transverse (XY plane) left of the column, longitudinal (YZ plane) in front and behind
    braces = []
    xl = g['ox'] + cx0
    y_tip_l = g['oy'] - math.sqrt(g['R_out'] ** 2 - cx0 ** 2) + PLOSSL_GUSSET_EMBED
    for zp in PLOSSL_LEFT_GUSSET_ZP:
        z = g['oz'] + zp
        braces.append(fx.gusset((xl + 1.0, yt - 0.5, z), (xl - PLOSSL_LEFT_GUSSET_W, yt - 0.5, z),
                                (xl + 1.0, y_tip_l, z), PLOSSL_GUSSET_T))
    xf = g['ox'] + PLOSSL_FRONT_GUSSET_X
    y_tip_f = g['oy'] - math.sqrt(g['R_out'] ** 2 - PLOSSL_FRONT_GUSSET_X ** 2) + PLOSSL_GUSSET_EMBED
    braces.append(fx.gusset((xf, yt - 0.5, g['z_front'] + 1.0), (xf, yt - 0.5, g['z_front'] - PLOSSL_FRONT_GUSSET_L),
                            (xf, y_tip_f, g['z_front'] + 1.0), PLOSSL_GUSSET_T))
    xr = g['ox'] + PLOSSL_REAR_GUSSET_X
    xin = abs(PLOSSL_REAR_GUSSET_X) - PLOSSL_GUSSET_T / 2.0                  # gusset face nearest the axis
    y_tip_r = g['oy'] - math.sqrt(g['R_fl'] ** 2 - xin ** 2) - PLOSSL_RETAINER_CLEAR
    braces.append(fx.gusset((xr, yt - 0.5, g['z_rear'] - 1.0), (xr, yt - 0.5, g['z_rear'] + PLOSSL_REAR_GUSSET_L),
                            (xr, y_tip_r, g['z_rear'] - 1.0), PLOSSL_GUSSET_T))

    body = fx.fuse([ring, col, plate] + braces)

    # mirror-side opening in front of z' = RING_OPEN_ZMAX; round 3 (point 1): its upper cut face is a ramp along z
    old = fx.common(body, _plossl_wedge(g))                       # what the round-2 opening removed
    tool = _plossl_open_tool(g)
    new = fx.common(body, tool)                                   # what the round-3 opening removes
    v_old, v_new = fs.volume(old.wrapped), fs.volume(new.wrapped)
    v_both = fx.overlap_mm3(old, tool)
    ramp_info = {'added_mm3': round(v_old - v_both, 2), 'removed_mm3': round(v_new - v_both, 2)}
    body = fx.cut(body, tool)
    # optics-block cut volume first: it decides how many flange bolts fit and where (clocking)
    hits, cut_info = _plossl_block_cut_hits(body) if PLOSSL_BLOCK_CUT else ([], None)
    g['bolt_az'], g['bolt_plan'] = _plossl_bolt_plan(g, hits)
    # M3 heat-set insert holes in the flange (from the rear face)
    ins = [_plossl_axial_cyl(g, g['R_bc'], az, g['z_rear'] + 1.0, g['z_rear'] - PLOSSL_INSERT_HOLE_DEPTH,
                             INSERTS[PLOSSL_INSERT]['hole_d'] / 2.0) for az in g['bolt_az']]
    body = fx.cut(body, ins)
    # M6 slots on the slide holes; cut the tools, then the access columns (must remove nothing more)
    tools, cols = [], []
    w2 = PLOSSL_SLOT_CLEAR_W / 2.0
    for (x, z) in PLOSSL_SLOT_HOLES:
        t, c = fx.m6_slot_cbore(x, z, SLOT_HALF_TRAVEL, yt, y_bottom=yb)
        tools.append(t)
        cols.append(c)
        if w2 > M6_CLEAR_D / 2.0 + 1e-9:                      # slot clearance widened to PLOSSL_SLOT_CLEAR_W
            ys = yt - M6_CBORE_DEPTH + 0.5
            tools.append(fx.fuse(fx.box(x - w2, yb - 1.0, z - SLOT_HALF_TRAVEL, x + w2, ys, z + SLOT_HALF_TRAVEL),
                                 fx.cylinder((x, yb - 1.0, z - SLOT_HALF_TRAVEL), (x, ys, z - SLOT_HALF_TRAVEL), w2),
                                 fx.cylinder((x, yb - 1.0, z + SLOT_HALF_TRAVEL), (x, ys, z + SLOT_HALF_TRAVEL), w2)))
    body = fx.cut(body, tools)
    v_before = fs.volume(body.wrapped)
    body = fx.cut(body, cols)
    col_cut = v_before - fs.volume(body.wrapped)

    if PLOSSL_BLOCK_CUT:
        v0 = body.Volume()
        for ov in hits:                    # one small cut per copy (a single many-tool boolean is far slower)
            body = fx.cut(body, [ov])
        cut_info = '%s: %.1f mm3 removed' % (cut_info, v0 - body.Volume())
    L6, eng6, under6 = _plossl_m6_screw(g)
    L3, eng3, floor3 = _plossl_m3_screw()
    rp = _plossl_ramp(g)
    P = fx.Part('plossl_holder', body, moving=True, print_rot=[('x', 90.0)], braces=braces, cbore_columns=cols,
                color=PART_COLORS['plossl_holder'],
                notes=['lens bore D %.3f; lip seat cone fitted to lens B front rim profile, %.3f mm off the glass'
                       % (2 * g['R_bore'], SEAT_GAP),
                       'mirror-side opening az %.1f ... %.1f deg for z\' < %.1f; its upper cut face is a ramp %.1f deg '
                       'from horizontal in the print pose (%.1f mm3 added behind z\' %.2f, %.1f mm3 removed in front)'
                       % (g['open_az'][0], g['open_az'][1], RING_OPEN_ZMAX, rp['deg_from_horizontal'],
                          ramp_info['added_mm3'], rp['zA'], ramp_info['removed_mm3']),
                       ('optics_block clearance cut: %s' % cut_info) if cut_info else 'optics_block clearance cut: off',
                       'print: plate on the bed; supports inside the top of the lens bore and under the ring/flange '
                       'right of the column (the opening\'s upper face is a self-supporting ramp)'],
                hardware=['%d x M6x%d ISO 4762 socket-head cap screw, no washer (slide; %.1f under the head, '
                          '%.1f thread engagement)' % (len(PLOSSL_SLOT_HOLES), L6, under6, eng6),
                          '%d x CNC Kitchen M3 x %.1f heat-set insert (hole D%.1f x %.1f) in the holder flange'
                          % (len(g['bolt_az']), PLOSSL_INSERT_LEN, INSERTS[PLOSSL_INSERT]['hole_d'], PLOSSL_INSERT_HOLE_DEPTH)])
    P._plossl_ramp = dict(ramp_info, **{k: v for k, v in rp.items() if k not in ('n0', 'er', 'normal')},
                          normal=[round(float(x), 6) for x in rp['normal']])
    P._plossl_column_cut_mm3 = col_cut
    P._plossl_fillet_log = flog
    return P


def _plossl_spacer(g):
    r0, r1 = PLOSSL_SPACER_R_IN, g['R_sp_out']
    prof = [(r0, _plossl_zseat(g, 'B_back', r0)), (r1, _plossl_zseat(g, 'B_back', r1)),
            (r1, _plossl_zseat(g, 'A_front', r1)), (r0, _plossl_zseat(g, 'A_front', r0))]
    s = _plossl_revolve(g, prof)
    return fx.Part('plossl_spacer', s, moving=True, print_rot=[('z', 0.0)], color=PART_COLORS['plossl_spacer'],
                   notes=['axial length %.3f (r %.2f) ... %.3f (r %.2f); radial wall %.2f'
                          % (prof[3][1] - prof[0][1], r0, prof[2][1] - prof[1][1], r1, r1 - r0),
                          'print: lens axis vertical, lens-B end down (the end faces are seat cones)'])


def _plossl_retainer(g):
    za = lambda r: _plossl_zseat(g, 'A_back', r)
    r0 = PLOSSL_RETAINER_R_IN
    prof = [(r0, za(r0)), (g['R_nose'], za(g['R_nose'])), (g['R_nose'], g['z_rear']), (g['R_fl'], g['z_rear']),
            (g['R_fl'], g['z_ret_back']), (r0, g['z_ret_back'])]
    s = _plossl_revolve(g, prof)
    holes = []
    for az in _plossl_bolt_az():
        holes.append(_plossl_axial_cyl(g, g['R_bc'], az, g['z_rear'] - 1.0, g['z_ret_back'] + 1.0, M3_CLEAR_D / 2.0))
        holes.append(_plossl_axial_cyl(g, g['R_bc'], az, g['z_ret_back'] - PLOSSL_RETAINER_CBORE_DEPTH,
                                       g['z_ret_back'] + 1.0, M3_CBORE_D / 2.0))
    s = fx.cut(s, holes)
    L3, eng3, floor3 = _plossl_m3_screw()
    return fx.Part('plossl_retainer', s, moving=True, print_rot=[('x', 180.0)], color=PART_COLORS['plossl_retainer'],
                   notes=['flange %.2f thick, %d counterbored M3 holes on R %.2f; seat cone fitted to lens A back '
                          'rim profile' % (PLOSSL_RETAINER_T, len(g['bolt_az']), g['R_bc']),
                          'print: rear face on the bed, lens axis vertical; the counterbore floors are small bridges'],
                   hardware=['%d x M3x%d DIN 7984 low-head cap screw (retainer -> holder inserts; %.1f under the '
                             'head, %.1f into the insert)' % (len(g['bolt_az']), L3, floor3, eng3)])


def build_plossl():
    """-> [plossl_holder, plossl_spacer, plossl_retainer] (global frame, s = 0, moving=True)."""
    g = _plossl_geom()
    return [_plossl_holder(g), _plossl_spacer(g), _plossl_retainer(g)]


# =============================================================================================================
# checks
# =============================================================================================================


def _plossl_block_cut_hits(body):
    """The optics block swept 0 .. PLOSSL_BLOCK_CUT_TRAVEL mm toward the DLP (in the holder's frame it moves by +t along Z), grown by
    PLOSSL_BLOCK_CUT_MARGIN in x / y / z (a square margin built from shifted copies; robust where an OCC offset is not): the parts of all
    those copies that lie inside the holder.  Returns (list of solids, info string); the caller subtracts them."""
    m, T, step = PLOSSL_BLOCK_CUT_MARGIN, PLOSSL_BLOCK_CUT_TRAVEL, PLOSSL_BLOCK_CUT_STEP
    bb = fs.bbox(body.wrapped)
    blk = OpticsBlock().build_solid()
    pad = m + 1.0
    crop = fx.box(bb[0] - pad, bb[1] - pad, bb[2] - T - pad, bb[3] + pad, bb[4] + pad, bb[5] + pad)
    piece = fx.common(blk, crop)
    if piece.Volume() < 1e-6:
        return [], 'optics_block cut: no overlap (travel %.1f, margin %.2f)' % (T, m)
    n = max(1, int(math.ceil((T + 2 * m) / step - 1e-9)))
    ts = sorted(set([-m + min(T + 2 * m, i * step) for i in range(n + 1)]))
    xy = [(0.0, 0.0)] if m <= 0 else [(0.0, 0.0), (m, 0.0), (-m, 0.0), (0.0, m), (0.0, -m)]      # a cross of shifts: rounded corners of the grown block
    hits = []
    for t in ts:
        for dx, dy in xy:
            ov = fx.common(body, piece.translate(cq.Vector(dx, dy, t)))
            if ov.Volume() > 1e-6:
                hits.append(ov)
    return hits, 'optics_block swept 0..%.1f mm (step %.2f, margin %.2f)' % (T, step, m)


# ====================================================================================================================
# MODULE part_dmd.py - DMD wall unit, ring, fused left post + arm
# ====================================================================================================================
"""part_dmd.py - DMD side fixtures: dmd_wall_unit (right wall + base strip), dmd_ring, dmd_left_post_arm.

All parts are fixed, global frame (+Y up, +Z image axis), slide at s = 0.  Board frame fx.frames()['board']:
u = -X, v = +Y, n = -Z, d = depth behind the board back surface.

Concept
- dmd_ring: a flat frame behind the board between d = DMD_RING_TOP_D (3.2) and DMD_MOUNT_MAX_D (9.0).  Its inner
  contour is cut per 0.5 mm layer from the measured spreader keep-outs (union of the slab silhouettes within +-1 mm,
  grown by 3 mm, plus DMD_KEEPOUT_EXTRA).  Four bosses on the measured mounting holes (seat at d = DMD_SHIM) carry
  M3 heat-set inserts that open toward the board; boss radius and insert depth come from the same keep-outs.
  Two tongues (left / right, on the side holes' row) reach past the board's side edges; each carries TWO M3 screws,
  one above the other (round 3, point 5): shims between a tongue and its rebate floor under the upper or lower pair
  tip the DMD, under the left or right pair tilt it.
- dmd_wall_unit: base strip (joint face on JOINT_Z, slip-fit dowel holes, M6 counterbored board bolts) with a thick
  wall right of the ring; the right tongue sits in a snug rebate in the wall's front face, fixed by two M3 screws
  into heat-set inserts, reachable from the front with the DMD board installed.  Gussets front (to the joint face),
  back and sides.
- dmd_left_post_arm (round 3, point 8: the round-2 dmd_left_post and dmd_left_arm fused): base pad left of the stage
  keep-out, one straight rectangular column from the pad to the arm top, the arm beam to the left tongue (slip-fit
  rebate, slotted M3 screws) with a 45 deg ramp as its underside (from just above the stage / DB9 keep-outs up to the
  tip), a full-height triangular buttress behind the beam (point 6), base gussets toward -X, +Z and -Z.
  Printed pad down (Y up) without supports; the downward faces are checked face by face.
"""





# =============================================================================================================
# geometry helpers (private)
# =============================================================================================================
def _dmd_frame():
    fr = fx.frames()['board']
    assert abs(fr.z[2] + 1.0) < 1e-6 and abs(fr.x[0] + 1.0) < 1e-6, 'board frame is not u = -X, n = -Z: %s' % fr
    return fr


def _dmd_z(d):
    """Global z of depth d behind the board back surface."""
    return float(_dmd_frame().to_global((0.0, 0.0, d))[2])


def _dmd_xy(u, v):
    p = _dmd_frame().to_global((u, v, 0.0))
    return float(p[0]), float(p[1])


def _dmd_holes():
    """The four measured mounting holes: list of dict(name, x, y, d)."""
    H = fx.M('dmd')['mounting_holes']['holes']
    assert len(H) == 4, 'expected four mounting holes'
    hs = [{'x': float(h['centre'][0]), 'y': float(h['centre'][1]), 'd': float(h['d'])} for h in H]
    cx = np.mean([h['x'] for h in hs])
    cy = np.mean([h['y'] for h in hs])
    for h in hs:                                       # name by position: left / right / bottom / top
        dx, dy = h['x'] - cx, h['y'] - cy
        h['name'] = ('right' if dx > 0 else 'left') if abs(dx) > abs(dy) else ('top' if dy > 0 else 'bottom')
    assert sorted(h['name'] for h in hs) == ['bottom', 'left', 'right', 'top'], 'hole pattern is not a diamond'
    return hs


def _dmd_board_edges(y):
    """x of the board's left and right outline edges at height y (measured outline polygon)."""
    P = np.asarray(fx.M('dmd')['board']['outline']['vertices_xy_ccw'], float)
    xs = []
    n = len(P)
    for i in range(n):
        a, b = P[i], P[(i + 1) % n]
        if (a[1] - y) * (b[1] - y) <= 0 and abs(b[1] - a[1]) > 1e-9:
            xs.append(a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]))
    assert len(xs) >= 2, 'board outline does not cross y = %.3f' % y
    return min(xs), max(xs)


# ---- heat spreader clearance: the real 'Heat spreader' solids grown by SPREADER_LATERAL_MIN in x / y and SPREADER_AXIAL_MIN in z
def _dmd_wire_polygon(w, defl=0.01):
    """Ordered x-y polygon [(x, y), ...] of a closed planar wire (curves sampled to `defl`, collinear points removed)."""
    from OCP.BRepTools import BRepTools_WireExplorer
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.GCPnts import GCPnts_QuasiUniformDeflection
    from OCP.TopAbs import TopAbs_REVERSED
    ex = BRepTools_WireExplorer(w)
    pts = []
    while ex.More():
        e = ex.Current()
        c = BRepAdaptor_Curve(e)
        qd = GCPnts_QuasiUniformDeflection(c, defl)
        ps = ([c.Value(qd.Parameter(i)) for i in range(1, qd.NbPoints() + 1)] if qd.IsDone()
              else [c.Value(c.FirstParameter()), c.Value(c.LastParameter())])
        P = [(q.X(), q.Y()) for q in ps]
        if e.Orientation() == TopAbs_REVERSED:
            P.reverse()
        pts.extend(P)
        ex.Next()
    out = []
    for q in pts:
        if not out or math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) > 1e-4:
            out.append(q)
    if len(out) > 1 and math.hypot(out[0][0] - out[-1][0], out[0][1] - out[-1][1]) < 1e-4:
        out.pop()
    res = []
    n = len(out)
    for i in range(n):
        a, b, c2 = out[i - 1], out[i], out[(i + 1) % n]
        if abs((b[0] - a[0]) * (c2[1] - b[1]) - (b[1] - a[1]) * (c2[0] - b[0])) > 1e-7:
            res.append(b)
    return res


def _dmd_in_polygon(pt, poly):
    x, y = pt
    c = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            c = not c
    return c


def _dmd_outer_outlines(solid, z):
    """Outer x-y outlines (holes ignored) of the section of a solid at height z.  The section is the bottom face of a 0.02 mm thick slab of
    the solid (BRepAlgoAPI_Section drops edges of the spline-faced scan bodies: its outline came out up to 0.3 mm too small)."""
    slab = cq.Solid.makeBox(1000.0, 1000.0, 0.02, pnt=cq.Vector(-500.0, -500.0, z))
    c = cq.Solid(solid).intersect(slab)
    polys = []
    for f in c.Faces():
        if f.geomType() == 'PLANE' and abs(f.normalAt().z) > 0.999 and abs(f.Center().z - z) < 1e-6:
            q = _dmd_wire_polygon(f.outerWire().wrapped)
            if len(q) >= 3:
                polys.append(q)
    return [q for i, q in enumerate(polys) if not any(j != i and _dmd_in_polygon(q[0], r) for j, r in enumerate(polys))]


def _dmd_spreader_keepout():
    """The ring's spreader clearance tool: the real 'Heat spreader' (every solid of that compound with a volume, zero-volume pins
    dropped) grown by SPREADER_LATERAL_MIN in x / y and by SPREADER_AXIAL_MIN in z.  Built per z band (bands from the solids' bounding
    boxes and horizontal faces, the section sampled at both ends and the middle): outer outline of the section, offset by
    SPREADER_LATERAL_MIN with arc joins, extruded over the band grown by SPREADER_AXIAL_MIN at both ends.  Holes / cavities of the
    spreader are filled (the ring never needs to reach into them).  Returns (list of cq.Solid, info dict)."""
    if 'spreader_keepout' in _DMD_CACHE:
        return _DMD_CACHE['spreader_keepout']
    parts = spreader_solids(fx.scene()['spreader'])
    tools, seen, nb = [], set(), 0
    for sol in parts:
        bb = fs.bbox(sol)
        zs = [bb[2], bb[5]]
        for f in fs.faces(sol):
            info = fs.surface_info(f)
            if info['type'] == 'plane' and abs(abs(info['normal'][2]) - 1.0) < 1e-6:
                zs.append(float(info['point'][2]))
        zs = sorted(zs)
        edges = [zs[0]]
        for z in zs[1:]:
            if z - edges[-1] > 0.02:
                edges.append(z)
        for za, zb_ in zip(edges[:-1], edges[1:]):
            nb += 1
            for zq in (za + 0.01, 0.5 * (za + zb_), zb_ - 0.01):
                for poly in _dmd_outer_outlines(sol, zq):
                    key = (round(za, 3), round(zb_, 3), len(poly), round(sum(x for x, _ in poly), 2), round(sum(y for _, y in poly), 2))
                    if key in seen:
                        continue
                    seen.add(key)
                    w = cq.Wire.makePolygon([cq.Vector(x, y, za - SPREADER_AXIAL_MIN) for x, y in poly], close=True)
                    off = w.offset2D(SPREADER_LATERAL_MIN, 'arc')
                    tools.append(cq.Solid.extrudeLinear(cq.Face.makeFromWires(off[0]), cq.Vector(0, 0, zb_ - za + 2.0 * SPREADER_AXIAL_MIN)))
    bb = fs.bbox(spreader_union(fx.scene()['spreader']))
    info = {'n_solids': len(parts), 'n_bands': nb, 'n_tools': len(tools), 'spreader_z': (bb[2], bb[5])}
    _DMD_CACHE['spreader_keepout'] = (tools, info)
    return tools, info


_DMD_CACHE = {}


def _dmd_prism_xy(pts, za, zb):
    """Prism of a global x-y polygon from z = za to z = zb."""
    z0 = min(za, zb)
    w = cq.Wire.makePolygon([cq.Vector(float(x), float(y), z0) for x, y in pts], close=True)
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), cq.Vector(0, 0, abs(zb - za)))


def _dmd_prism_xz(pts, ya, yb):
    """Prism of a global x-z polygon [(x, z), ...] from y = ya to y = yb."""
    y0 = min(ya, yb)
    w = cq.Wire.makePolygon([cq.Vector(float(x), y0, float(z)) for x, z in pts], close=True)
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), cq.Vector(0, abs(yb - ya), 0))


def _dmd_one_solid(shape):
    """The single solid of a boolean result (raises if there is not exactly one)."""
    s = fs.solids(shape.wrapped if hasattr(shape, 'wrapped') else shape)
    if len(s) != 1:
        raise RuntimeError('expected one solid, got %d' % len(s))
    return cq.Solid(s[0])


def _dmd_ramp(L):
    """Arm underside ramp y = tan * x + c: DMD_RAMP_ANGLE from horizontal, rising toward the tip, passing
    DMD_RAMP_KEEPOUT_GAP (perpendicular) above the top-left corner of every stage / DB9 keep-out box that lies under
    the arm (x between the column and the tip, z over the part's span).  Measured at run time from the keep-out boxes."""
    a = math.radians(DMD_RAMP_ANGLE)
    t = math.tan(a)
    x0, x1 = DMD_POST_X[1], L['arm_end_x']
    z0, z1 = min(DMD_POST_Z[0], DMD_ARM_BUTTRESS[1]), L['z_top']
    off = DMD_RAMP_KEEPOUT_GAP / math.cos(a)
    g = DMD_RAMP_KEEPOUT_GAP
    c, lim = None, None
    for b in list(fx._fx_stage_boxes()) + list(fx._fx_db9_boxes()):
        if b[3] <= x0 or b[0] >= x1 or b[5] <= z0 - g or b[2] >= z1 + g or b[4] >= L['part_top_y']:
            continue
        xl = max(b[0], x0)
        ci = b[4] + off - t * xl
        if c is None or ci > c:
            c, lim = ci, [round(v, 3) for v in b]
    assert c is not None, 'no keep-out box under the arm: check the stage / DB9 measurements'
    return {'tan': t, 'c': c, 'limiting_box': lim, 'angle_deg': DMD_RAMP_ANGLE}


def _dmd_ramp_y(L, x):
    return L['ramp']['tan'] * x + L['ramp']['c']


def _dmd_rounded_box_z(x0, y0, x1, y1, z0, z1, r):
    """Box with its four edges parallel to Z rounded by r."""
    zl, zh = min(z0, z1), max(z0, z1)
    wp = (cq.Workplane('XY', origin=(0, 0, zl)).center((x0 + x1) / 2.0, (y0 + y1) / 2.0)
          .rect(x1 - x0, y1 - y0).extrude(zh - zl))
    if r > 0:
        wp = wp.edges('|Z').fillet(r)
    return wp.val()


def _dmd_slot_z(x, y, half, d, z0, z1):
    """Obround hole along Z (axis direction), slot along X from x - half to x + half."""
    r = d / 2.0
    if half <= 0:
        return fx.cylinder((x, y, z0), (x, y, z1), r)
    return fx.fuse(fx.box(x - half, y - r, min(z0, z1), x + half, y + r, max(z0, z1)),
                   fx.cylinder((x - half, y, z0), (x - half, y, z1), r),
                   fx.cylinder((x + half, y, z0), (x + half, y, z1), r))


def _dmd_pick_length(avail, stock):
    ok = [L for L in stock if L <= avail + 1e-9]
    return max(ok) if ok else None


def _dmd_pick_short(grip, hole_depth, extra=0.0):
    """Shortest stock M3 length that reaches DMD_SCREW_ENGAGE_MIN into the insert with `extra` (shims) added to the
    grip, and whose tip stays DMD_SCREW_BOTTOM_CLEAR above the hole bottom without the extra; None if none."""
    ok = [L for L in DMD_M3_LENGTHS if L - grip - extra >= DMD_SCREW_ENGAGE_MIN - 1e-9
          and L - grip <= hole_depth - DMD_SCREW_BOTTOM_CLEAR + 1e-9]
    return min(ok) if ok else None


# =============================================================================================================
# layout: every derived number in one place (measured at run time)
# =============================================================================================================
def _dmd_layout():
    hs = _dmd_holes()
    H = {h['name']: h for h in hs}
    zone = list(fs.bbox(fx.keepout_heatsink().wrapped))
    zone[0] += DMD_ZONE_SHIFT_X
    zone[3] += DMD_ZONE_SHIFT_X
    ty = (H['left']['y'] + H['right']['y']) / 2.0 + DMD_TONGUE_Y_OFFSET   # tongue centre = side-hole row + offset (round 3)
    bl, br = _dmd_board_edges(ty)
    L = {'holes': H, 'zone_bbox': zone, 'tongue_y': ty,
         'tongue_y0': ty - DMD_TONGUE_H / 2.0,
         'tongue_y1': (H['top']['y'] + DMD_RING_MARGIN_Y) if DMD_TONGUE_TOP_AT_RING else ty + DMD_TONGUE_H / 2.0,
         'board_edge_left': bl, 'board_edge_right': br,
         'z_top': _dmd_z(DMD_RING_TOP_D), 'z_board': _dmd_z(0.0)}
    L['ring_x0'] = H['left']['x'] - DMD_RING_MARGIN_X
    L['ring_x1'] = H['right']['x'] + DMD_RING_MARGIN_X
    L['ring_y0'] = H['bottom']['y'] - DMD_RING_MARGIN_Y
    L['ring_y1'] = H['top']['y'] + DMD_RING_MARGIN_Y
    L['screw_left_x'] = bl - DMD_TONGUE_SCREW_EDGE
    L['screw_right_x'] = br + DMD_TONGUE_SCREW_EDGE
    L['tongue_left_x'] = L['screw_left_x'] - DMD_TONGUE_BEYOND_SCREW
    L['tongue_right_x'] = L['screw_right_x'] + DMD_TONGUE_BEYOND_SCREW
    L['arm_end_x'] = min(L['ring_x0'] - DMD_SIDE_GAP, zone[0] - DMD_ZONE_CLEAR)
    L['wall_x0'] = max(L['ring_x1'] + DMD_SIDE_GAP, zone[3] + DMD_ZONE_CLEAR)
    L['wall_x1'] = L['wall_x0'] + DMD_WALL_W
    # tongue screws: two per tongue, one above the other in Y (round 3, point 5)
    L['screw_ys'] = (L['tongue_y0'] + DMD_TONGUE_SCREW_EDGE_Y, L['tongue_y1'] - DMD_TONGUE_SCREW_EDGE_Y)      # (lower, upper): symmetric about the tongue edges
    L['screw_dy'] = L['screw_ys'][1] - L['screw_ys'][0]
    L['part_top_y'] = L['ring_y1'] if DMD_PART_TOP_AT_RING else None
    L['tongue_screws'] = [{'side': s, 'level': lv, 'x': L['screw_%s_x' % s], 'y': y}
                          for s in ('left', 'right') for lv, y in zip(('lower', 'upper'), L['screw_ys'])]
    if L['part_top_y'] is None:
        L['part_top_y'] = DMD_ARM_TOP_Y
    # fused left post + arm: ramp under the arm, the rebate opens at the bottom where the front lip would be thin
    L['ramp'] = _dmd_ramp(L)
    L['rebate_left_y'] = (L['tongue_y0'] - SLIP_FIT / 2.0, L['tongue_y1'] + SLIP_FIT / 2.0)
    L['rebate_open_x'] = (L['rebate_left_y'][0] - DMD_REBATE_LIP_MIN - L['ramp']['c']) / L['ramp']['tan']
    # ring thickness: the deeper of DMD_MOUNT_MAX_D and what the board inserts need (seat + insert pocket + floor), never closer
    # than SPREADER_AXIAL_MIN to the back of the spreader
    ins = INSERTS[DMD_RING_INSERT]
    ins_depth = ins['min_depth'] + INSERT_DEPTH_EXTRA
    sp_dmax = float(fx.M('dmd')['spreader']['extent_along_n']['d_max'])
    need = DMD_SHIM + ins_depth + INSERT_FLOOR_MIN
    L['mount_d'] = max(DMD_MOUNT_MAX_D, need)
    if L['mount_d'] > sp_dmax - SPREADER_AXIAL_MIN + 1e-9:
        raise RuntimeError('dmd_ring: the %s inserts need the ring back at d %.2f, deeper than the spreader allows (d %.2f)'
                           % (DMD_RING_INSERT, L['mount_d'], sp_dmax - SPREADER_AXIAL_MIN))
    L['z_back'] = _dmd_z(L['mount_d'])
    L['ring_insert'] = DMD_RING_INSERT
    # bosses and inserts per hole: boss radius = insert hole radius + wall; the spreader clearance tool trims it where it must
    seat = DMD_SHIM
    for h in hs:
        h['boss_r'] = ins['hole_d'] / 2.0 + DMD_RING_INSERT_WALL
        h['seat_ok'] = True
        h['insert_depth'] = ins_depth
        board_t = _dmd_z(0.0) - float(fx.M('dmd')['board']['front_surface']['z'])   # negative of thickness
        h['board_t'] = abs(board_t)
        grip = h['board_t'] + DMD_BOARD_WASHER_T + seat
        h['screw_len'] = _dmd_pick_short(grip, h['insert_depth'])
        h['into_hole'] = (h['screw_len'] - grip) if h['screw_len'] else None
        h['engagement'] = min(ins['length'], h['into_hole']) if h['screw_len'] else None
    return L


# =============================================================================================================
# parts
# =============================================================================================================
def _dmd_ring_probe(ring, h, z_seat, depth):
    """(min wall, floor) of one board insert pocket in the built ring: wall = material left radially around the pocket over its
    depth (360 deg x 5 depths), floor = ring material behind the pocket bottom along the axis."""
    inter = IntCurvesFace_ShapeIntersector()
    inter.Load(ring.wrapped, 1e-6)
    r = DMD_RING_INSERT_HOLE_D / 2.0
    wall = 1e9
    for k in range(5):
        z = z_seat - depth * (0.05 + 0.9 * k / 4.0)
        for a in range(0, 360, 5):
            ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
            inter.Perform(gp_Lin(gp_Pnt(h['x'], h['y'], z), gp_Dir(ca, sa, 0)), r + 1e-3, 200.0)
            if inter.IsDone() and inter.NbPnt() > 0:
                wall = min(wall, min(inter.WParameter(i) for i in range(1, inter.NbPnt() + 1)) - r)
            else:
                wall = min(wall, 0.0)
    zb = z_seat - depth
    inter.Perform(gp_Lin(gp_Pnt(h['x'], h['y'], zb), gp_Dir(0, 0, -1)), 1e-3, 200.0)
    floor = min(inter.WParameter(i) for i in range(1, inter.NbPnt() + 1)) if inter.IsDone() and inter.NbPnt() > 0 else 0.0
    return wall, floor


def _dmd_build_ring(L):
    H = L['holes']
    zt, zb = L['z_top'], L['z_back']
    body = _dmd_rounded_box_z(L['ring_x0'], L['ring_y0'], L['ring_x1'], L['ring_y1'], zb, zt, DMD_RING_CORNER_R)
    ov = 1.0                                                             # tongue overlap into the ring body
    tl = fx.box(L['tongue_left_x'], L['tongue_y0'], zb, L['ring_x0'] + ov, L['tongue_y1'], zt)
    tr = fx.box(L['ring_x1'] - ov, L['tongue_y0'], zb, L['tongue_right_x'], L['tongue_y1'], zt)
    top_strip = fx.box(L['ring_x0'], L['ring_y1'] - DMD_RING_CORNER_R, zb, L['ring_x1'], L['ring_y1'], zt)   # squares the two top corners: one flat top (+y) across ring and tongues
    pieces = [body, tl, tr, top_strip]
    z_seat = _dmd_z(DMD_SHIM)
    for h in H.values():                                                 # bosses carry the seat (DMD_SHIM < DMD_RING_TOP_D)
        if DMD_SHIM < DMD_RING_TOP_D:
            pieces.append(fx.cylinder((h['x'], h['y'], zt - 0.5), (h['x'], h['y'], z_seat), h['boss_r']))
    ring = fx.fuse(pieces)
    # spreader clearance: one opening = the real spreader grown by SPREADER_LATERAL_MIN (x, y) and SPREADER_AXIAL_MIN (z)
    tools, kinfo = _dmd_spreader_keepout()
    L['keepout_info'] = kinfo
    ring = fx.cut(ring, tools)
    # insert holes (open toward the board) and tongue screw holes
    holes = []
    for h in H.values():
        holes.append(fx.cylinder((h['x'], h['y'], z_seat + 1.0), (h['x'], h['y'], _dmd_z(DMD_SHIM + h['insert_depth'])),
                                 DMD_RING_INSERT_HOLE_D / 2.0))
    for sc in L['tongue_screws']:                    # two screws per tongue; the left (slip) ones in slots along X
        if sc['side'] == 'left':
            holes.append(_dmd_slot_z(sc['x'], sc['y'], DMD_LEFT_SLOT_HALF, DMD_M3_CLEAR_D, zt + 1.0, zb - 1.0))
        else:
            holes.append(fx.cylinder((sc['x'], sc['y'], zt + 1.0), (sc['x'], sc['y'], zb - 1.0), DMD_M3_CLEAR_D / 2.0))
    ring = fx.cut(ring, holes)
    L['pockets'] = {}
    for n, h in H.items():
        w, f = _dmd_ring_probe(ring, h, z_seat, h['insert_depth'])
        L['pockets'][n] = {'wall': round(w, 3), 'floor': round(f, 3)}
    hw = []
    for n in ('left', 'right', 'bottom', 'top'):
        h = H[n]
        hw.append('1 x M3 heat-set insert CNC Kitchen %s, hole d%.1f x %.1f deep (%s board hole; wall %.2f, floor %.2f)' % (
            DMD_RING_INSERT, DMD_RING_INSERT_HOLE_D, h['insert_depth'], n, L['pockets'][n]['wall'], L['pockets'][n]['floor']))
        hw.append('1 x M3x%s screw + M3 washer 3.2 x 7.0 x %.1f (board screw from the front, %s hole; %s into the insert)'
                  % (h['screw_len'], DMD_BOARD_WASHER_T, n, 'NO STOCK LENGTH' if h['into_hole'] is None else '%.2f' % h['into_hole']))
    notes = ['seat faces at d = DMD_SHIM = %.3f; boss radius %.2f (insert hole r + %.1f wall), trimmed by the spreader opening' % (
                 DMD_SHIM, H['left']['boss_r'], DMD_RING_INSERT_WALL),
             'opening = real Heat spreader (%d solids, %d z bands) grown %.1f mm in x / y and %.1f mm in z; ring d %.1f ... %.2f' % (
                 kinfo['n_solids'], kinfo['n_bands'], SPREADER_LATERAL_MIN, SPREADER_AXIAL_MIN, DMD_RING_TOP_D, L['mount_d']),
             'tongues y %.2f ... %.2f (height %.1f), two M3 screw holes per tongue at y %.2f / %.2f, x %.2f (slots '
             '+-%.1f in X) and %.2f' % (L['tongue_y0'], L['tongue_y1'], DMD_TONGUE_H, L['screw_ys'][0], L['screw_ys'][1],
                                        L['screw_left_x'], DMD_LEFT_SLOT_HALF, L['screw_right_x']),
             'insert pockets (wall / floor, mm): %s' % L['pockets'],
             'print: back face (d %.1f) on the bed, bosses up' % L['mount_d']]
    return fx.Part('dmd_ring', ring, print_rot=[], color=PART_COLORS['dmd_ring'], notes=notes, hardware=hw)


def _dmd_build_wall_unit(L):
    yb, yt = BOARD_TOP_Y, BOARD_TOP_Y + BASE_T
    zt, zb = L['z_top'], L['z_back']
    e = DMD_GUSSET_EMBED
    x0, x1 = WALL_PLATE_X
    zf = plate_gap_edges()[0]                  # front (+Z) edge of the base plate: gap line to the optics block
    base = fx.box(x0, yb, DMD_BASE_REAR_Z, x1, yt, zf)
    wx0, wx1 = L['wall_x0'], L['wall_x1']
    wall = fx.box(wx0, yt - e, DMD_WALL_BACK_Z, wx1, L['part_top_y'] if DMD_PART_TOP_AT_RING else DMD_WALL_TOP_Y, zt)
    braces = []
    for gx, gy, gz in DMD_WALL_FRONT_GUSSETS:
        gz = (zf - DMD_WALL_FOOT_INSET) if gz is None else gz      # foot inside the plate edge; the apex height is kept, so the slope steepens
        braces.append(fx.gusset((gx, yt - e, zt - e), (gx, yt - e, gz), (gx, gy, zt - e), DMD_GUSSET_T))
    for gx, gy, gz in DMD_WALL_BACK_GUSSETS:
        braces.append(fx.gusset((gx, yt - e, DMD_WALL_BACK_Z + e), (gx, yt - e, gz), (gx, gy, DMD_WALL_BACK_Z + e),
                                DMD_GUSSET_T))
    for gz, gxf, gy in DMD_WALL_SIDE_GUSSETS:
        xw = wx0 + e if gxf < wx0 else wx1 - e
        braces.append(fx.gusset((xw, yt - e, gz), (gxf, yt - e, gz), (xw, gy, gz), DMD_GUSSET_T))
    S = fx.fuse([base, wall] + braces)
    S = fx.fillet_vertical(S, BASE_FILLET_R, ymax=yt, region=(x0 - 1, yb, -1e6, x1 + 1, yt, zf + 1.0))   # all four plate corners, the two +Z ones included
    tools, cols = [], []
    for bx, bz in DMD_BASE_BOLTS:
        t, c = fx.m6_cbore(bx, bz, yt)
        tools += [t, c]
        cols.append(c)
    # snug rebate for the right tongue (open toward the ring and toward the board) + insert hole in its floor
    tools.append(fx.box(wx0 - 1.0, L['tongue_y0'] - SNUG_FIT / 2.0, zb, L['tongue_right_x'] + SNUG_FIT / 2.0,
                        L['tongue_y1'] + SNUG_FIT / 2.0, zt + 1.0))
    for sc in L['tongue_screws']:
        if sc['side'] == 'right':
            tools.append(fx.cylinder((sc['x'], sc['y'], zb + 0.5), (sc['x'], sc['y'], zb - DMD_WALL_TONGUE_INSERT_DEPTH),
                                     DMD_M3_INSERT_D / 2.0))
    S = fx.cut(S, tools)
    m6 = _dmd_m6_len()
    sl = _dmd_tongue_screw()
    hw = ['%d x M6x%d SHCS (board, counterbored; head on the plastic, D11 counterbore)' % (len(DMD_BASE_BOLTS), m6),
          '2 x M3 heat-set insert %s (rebate floor, right tongue, upper and lower), hole d%.1f x %.1f'
          % (DMD_TONGUE_INSERT, DMD_M3_INSERT_D, DMD_WALL_TONGUE_INSERT_DEPTH),
          '2 x M3x%s SHCS + M3 washer (right tongue screws, from the front)' % sl['length']]
    notes = ['base plate front edge z %.2f (gap %.1f mm to optics_block); +Z gussets end %.1f mm inside it' % (zf, PLATE_GAP, DMD_WALL_FOOT_INSET),
             'right tongue screws at x %.2f, y %.2f / %.2f into inserts in the rebate floor (shims for tip / tilt go '
             'between the tongue and the rebate floor); the rebate is open at the top (tongue top = ring top)'
             % (L['screw_right_x'], L['screw_ys'][0], L['screw_ys'][1]),
             'print: base strip on the bed; the two insert holes print horizontally']
    return fx.Part('dmd_wall_unit', S, braces=braces, cbore_columns=cols, color=PART_COLORS['dmd_wall_unit'], notes=notes,
                   hardware=hw)


def _dmd_m6_len():
    # under the head: BASE_T - M6_CBORE_DEPTH of plastic; at most the board thickness into the (through) tapped hole
    plastic = BASE_T - M6_CBORE_DEPTH
    ok = [L for L in M6_BOARD_LENGTHS if M6_THREAD_MIN <= L - plastic <= BOARD_T - 0.5]
    if not ok:
        raise RuntimeError('dmd: no length in M6_BOARD_LENGTHS gives %.1f ... %.1f mm of thread in the board'
                           % (M6_THREAD_MIN, BOARD_T - 0.5))
    return max(ok)


def _dmd_tongue_screw():
    """Tongue screws (M3 SHCS from the front through the tongue into the rebate-floor inserts): the shortest stock
    length that still reaches DMD_SCREW_ENGAGE_MIN into the insert with DMD_TONGUE_SHIM_MAX of shims between the tongue
    and the rebate floor, and whose tip stays DMD_SCREW_BOTTOM_CLEAR above the hole bottom with no shim."""
    grip = _dmd_L()['mount_d'] - DMD_RING_TOP_D + DMD_WASHER_M3_T
    depth = min(DMD_WALL_TONGUE_INSERT_DEPTH, DMD_ARM_TONGUE_INSERT_DEPTH)
    L = _dmd_pick_short(grip, depth, DMD_TONGUE_SHIM_MAX)
    return {'length': L, 'grip': grip, 'insert_depth': depth, 'shim_max': DMD_TONGUE_SHIM_MAX,
            'into_hole_no_shim': None if L is None else L - grip,
            'into_hole_max_shim': None if L is None else L - grip - DMD_TONGUE_SHIM_MAX,
            'engage_no_shim': None if L is None else min(DMD_TONGUE_INSERT_LEN, L - grip),
            'engage_max_shim': None if L is None else min(DMD_TONGUE_INSERT_LEN, L - grip - DMD_TONGUE_SHIM_MAX)}


def _dmd_tongue_screw_len():
    return _dmd_tongue_screw()['length']


def _dmd_build_post_arm(L):
    """dmd_left_post_arm: base pad + straight column + arm beam with a ramp underside + full-height buttress."""
    yb, yt = BOARD_TOP_Y, BOARD_TOP_Y + BASE_T
    zt, zb = L['z_top'], L['z_back']
    e = DMD_GUSSET_EMBED
    px0, px1 = DMD_POST_X
    pz0, pz1 = DMD_POST_Z
    ytop = L['part_top_y']
    xt = L['arm_end_x']
    yr = lambda x: _dmd_ramp_y(L, x)
    pad = fx.box(DMD_PAD_X[0], yb, DMD_PAD_Z[0], DMD_PAD_X[1], yt, DMD_PAD_Z[1])
    col = fx.box(px0, yt - e, pz0, px1, ytop, pz1)
    # beam: x-y profile with the ramp as underside, from 1 mm inside the column to the tip, z = back face ... ring top
    xa = px1 - 1.0
    prof = [(xa, yr(xa)), (xt, yr(xt)), (xt, ytop), (xa, ytop)]
    beam = _dmd_prism_xy(prof, DMD_ARM_BACK_Z, zt)
    # buttress (point 6): x-z triangle behind the beam, full height, its underside = the same ramp
    bx, bz = DMD_ARM_BUTTRESS
    tri = _dmd_prism_xz([(px1 - e, DMD_ARM_BACK_Z + e), (bx, DMD_ARM_BACK_Z + e), (px1 - e, bz)], yr(xa) - 1.0, ytop + 1.0)
    butt = _dmd_one_solid(fx.common(_dmd_prism_xy(prof, bz - 1.0, DMD_ARM_BACK_Z + e), tri))
    braces = []
    for gx, gy, gz in DMD_POST_FB_GUSSETS:
        zf = pz1 - e if gz > pz1 else pz0 + e
        braces.append(fx.gusset((gx, yt - e, zf), (gx, yt - e, gz), (gx, gy, zf), DMD_GUSSET_T))
    for gz, gxf, gy in DMD_POST_SIDE_GUSSETS:
        xf = px0 + e if gxf < px0 else px1 - e
        braces.append(fx.gusset((xf, yt - e, gz), (gxf, yt - e, gz), (xf, gy, gz), DMD_GUSSET_T))
    S = fx.fuse([pad, col, beam, butt] + braces)
    S = fx.fillet_vertical(S, BASE_FILLET_R, ymax=yt)
    tools, cols = [], []
    for x_, z_ in DMD_PAD_BOLTS:
        t, c = fx.m6_cbore(x_, z_, yt)
        tools += [t, c]
        cols.append(c)
    # slip-fit rebate for the left tongue (open toward the ring and the board) ...
    ry0, ry1 = L['rebate_left_y']
    tools.append(fx.box(L['tongue_left_x'] - DMD_ARM_END_GAP, ry0, zb, xt + 1.0, ry1, zt + 1.0))
    # ... open at the bottom near the tip, where the front lip under it would be thinner than DMD_REBATE_LIP_MIN
    xo = L['rebate_open_x']
    if xo < xt:
        tools.append(fx.box(xo, yr(xo) - 2.0, zb, xt + 1.0, ry0 + 1.0, zt + 1.0))
    # two M3 insert holes in the rebate floor (upper / lower left tongue screws)
    for sc in L['tongue_screws']:
        if sc['side'] == 'left':
            tools.append(fx.cylinder((sc['x'], sc['y'], zb + 0.5), (sc['x'], sc['y'], zb - DMD_ARM_TONGUE_INSERT_DEPTH),
                                     DMD_M3_INSERT_D / 2.0))
    S = fx.cut(S, tools)
    ts = _dmd_tongue_screw()
    hw = ['%d x M6x%d SHCS (board, counterbored)' % (len(DMD_PAD_BOLTS), _dmd_m6_len()),
          '2 x M3 heat-set insert (rebate floor, left tongue, upper and lower), hole d%.1f x %.1f'
          % (DMD_M3_INSERT_D, DMD_ARM_TONGUE_INSERT_DEPTH),
          '2 x M3x%s SHCS + M3 washer (left tongue screws, from the front; tongue holes slotted +-%.1f in X)'
          % (ts['length'], DMD_LEFT_SLOT_HALF)]
    notes = ['column x %.1f ... %.1f, z %.1f ... %.1f, from the pad to the arm top y %.1f (one prism, no step)'
             % (px0, px1, pz0, pz1, ytop),
             'arm underside: %.0f deg ramp y = %.4f x %+.3f (limiting keep-out box %s), y %.2f at the column face, '
             '%.2f at the tip x %.2f' % (DMD_RAMP_ANGLE, L['ramp']['tan'], L['ramp']['c'], L['ramp']['limiting_box'],
                                        yr(px1), yr(xt), xt),
             'left rebate y %.2f ... %.2f, open at the bottom for x >= %.2f (front lip >= %.1f mm before that)'
             % (ry0, ry1, xo, DMD_REBATE_LIP_MIN),
             'left tongue screws at x %.2f, y %.2f / %.2f (shims for tip / tilt between the tongue and the rebate floor)'
             % (L['screw_left_x'], L['screw_ys'][0], L['screw_ys'][1]),
             'print: base pad on the bed, Y up, no support; downward faces: the 45 deg ramp, the tongue rebate top '
             '(%.1f mm ledge) and the two horizontal M3 insert holes (see the print_downward_faces check)'
             % (zt - zb)]
    return fx.Part('dmd_left_post_arm', S, braces=braces + [butt], cbore_columns=cols,
                   color=PART_COLORS.get('dmd_left_post_arm', PART_COLORS.get('dmd_left_post', (0.21, 0.85, 0.21))),
                   notes=notes, hardware=hw)


def build_dmd():
    L = _dmd_layout()
    return [_dmd_build_wall_unit(L), _dmd_build_ring(L), _dmd_build_post_arm(L)]


# =============================================================================================================
# checks
# =============================================================================================================
def _dmd_surface_points(shape, spacing, defl=0.1, box=None):
    """Points on the surface of a shape: mesh triangles subdivided to about `spacing`.  box = (lo, hi) filter."""
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRep import BRep_Tool
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopoDS import TopoDS
    BRepMesh_IncrementalMesh(shape, defl, False, 0.5, False)
    out = []
    for f in fs.subshapes(shape, TopAbs_FACE):
        f = TopoDS.Face_s(f)
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None:
            continue
        T = loc.Transformation()
        P = np.array([[tri.Node(i).Transformed(T).X(), tri.Node(i).Transformed(T).Y(), tri.Node(i).Transformed(T).Z()]
                      for i in range(1, tri.NbNodes() + 1)])
        if box is not None:
            if (P.max(0) < box[0]).any() or (P.min(0) > box[1]).any():
                continue
        for k in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(k).Get()
            A, B, C = P[a - 1], P[b - 1], P[c - 1]
            m = max(np.linalg.norm(B - A), np.linalg.norm(C - B), np.linalg.norm(A - C))
            n = max(1, int(math.ceil(m / spacing)))
            for i in range(n + 1):
                for j in range(n + 1 - i):
                    out.append(A + (B - A) * (i / n) + (C - A) * (j / n))
    Q = np.array(out) if out else np.zeros((0, 3))
    if box is not None and len(Q):
        Q = Q[((Q >= box[0]) & (Q <= box[1])).all(1)]
    return Q


def _dmd_lateral_check(part_shape, spacing=0.3):
    """Sampled spreader rule: min lateral (x-y) distance from part surface points to spreader surface points whose
    axial (z) distance is under SPREADER_AXIAL_MIN.  Returns (min_lateral or None, n_part, n_spreader, where)."""
    sp = fx.real('spreader')
    sb = fs.bbox(sp)
    pb = fs.bbox(part_shape)
    m = SPREADER_LATERAL_MIN + 1.0
    lo = np.array([max(sb[0], pb[0]) - m, max(sb[1], pb[1]) - m, max(sb[2], pb[2]) - m])
    hi = np.array([min(sb[3], pb[3]) + m, min(sb[4], pb[4]) + m, min(sb[5], pb[5]) + m])
    if (lo > hi).any():
        return None, 0, 0, None
    Pp = _dmd_surface_points(part_shape, spacing, box=(lo, hi))
    Ps = _dmd_surface_points(sp, spacing, box=(lo - m, hi + m))
    if not len(Pp) or not len(Ps):
        return None, len(Pp), len(Ps), None
    cl, ca = SPREADER_LATERAL_MIN, SPREADER_AXIAL_MIN
    key = lambda P: np.stack([np.floor(P[:, 0] / cl), np.floor(P[:, 1] / cl), np.floor(P[:, 2] / ca)], 1).astype(np.int64)
    ks = key(Ps)
    cells = {}
    order = np.lexsort((ks[:, 2], ks[:, 1], ks[:, 0]))
    ks_o = ks[order]
    brk = np.r_[0, np.nonzero((np.diff(ks_o, axis=0) != 0).any(1))[0] + 1, len(ks_o)]
    for i in range(len(brk) - 1):
        cells[tuple(ks_o[brk[i]])] = order[brk[i]:brk[i + 1]]
    kp = key(Pp)
    best, where = None, None
    uk, inv = np.unique(kp, axis=0, return_inverse=True)
    inv = np.asarray(inv).ravel()
    for ci, c in enumerate(uk):
        idx = [cells[(c[0] + a, c[1] + b, c[2] + g)] for a in (-1, 0, 1) for b in (-1, 0, 1) for g in (-1, 0, 1)
               if (c[0] + a, c[1] + b, c[2] + g) in cells]
        if not idx:
            continue
        S = Ps[np.concatenate(idx)]
        Q = Pp[inv == ci]
        dz = np.abs(Q[:, None, 2] - S[None, :, 2])
        dl = np.sqrt((Q[:, None, 0] - S[None, :, 0]) ** 2 + (Q[:, None, 1] - S[None, :, 1]) ** 2)
        dl = np.where(dz < ca, dl, np.inf)
        k = np.unravel_index(np.argmin(dl), dl.shape)
        if np.isfinite(dl[k]) and (best is None or dl[k] < best):
            best = float(dl[k])
            where = {'part_pt': [round(v, 3) for v in Q[k[0]]], 'spreader_pt': [round(v, 3) for v in S[k[1]]]}
    return best, len(Pp), len(Ps), where


def _dmd_downward_faces(shape, n=None):
    """Every face of a solid sampled on an n x n (u, v) grid inside the face: the most downward normal (global -Y is
    down in the print pose with Y up).  Faces steeper than DMD_PRINT_OVERHANG_MAX from vertical are classified:
    'bed' (planar face on the part's lowest y), 'small hole' (horizontal cylinder r <= DMD_PRINT_HOLE_R_MAX),
    'small bridge' (planar, narrower horizontal side <= DMD_PRINT_BRIDGE_MAX) or 'OVERHANG' (not allowed)."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepLProp import BRepLProp_SLProps
    from OCP.BRepTopAdaptor import BRepTopAdaptor_FClass2d
    from OCP.TopAbs import TopAbs_REVERSED, TopAbs_IN, TopAbs_ON
    from OCP.gp import gp_Pnt2d
    n = n or DMD_PRINT_SAMPLES
    lim = -math.sin(math.radians(DMD_PRINT_OVERHANG_MAX)) - 1e-6
    ymin = fs.bbox(shape)[1]
    rows, nf, steepest_ok = [], 0, None
    for f in fs.faces(shape):
        nf += 1
        ad = BRepAdaptor_Surface(f, True)
        u0, u1, v0, v1 = ad.FirstUParameter(), ad.LastUParameter(), ad.FirstVParameter(), ad.LastVParameter()
        cls = BRepTopAdaptor_FClass2d(f, 1e-7)
        rev = f.Orientation() == TopAbs_REVERSED
        nyv = []
        for i in range(n + 1):
            for j in range(n + 1):
                u = u0 + (u1 - u0) * (0.001 + 0.998 * i / n)
                v = v0 + (v1 - v0) * (0.001 + 0.998 * j / n)
                if cls.Perform(gp_Pnt2d(u, v)) not in (TopAbs_IN, TopAbs_ON):
                    continue
                pr = BRepLProp_SLProps(ad, u, v, 1, 1e-9)
                if not pr.IsNormalDefined():
                    continue
                d = pr.Normal()
                nyv.append(-d.Y() if rev else d.Y())
        if not nyv:
            continue
        ny = min(nyv)
        si = fs.surface_info(f)
        b = fs.bbox(f, optimal=False)
        if ny >= lim:
            if ny < -0.5 and (steepest_ok is None or ny < steepest_ok['ny']):
                steepest_ok = {'ny': round(ny, 7), 'deg_from_vertical': round(math.degrees(math.asin(-ny)), 4),
                               'type': si['type'], 'area': round(si['area'], 2), 'bbox': [round(q, 2) for q in b]}
            continue
        if si['type'] == 'plane' and b[4] <= ymin + 1e-3:
            kind = 'bed'
        elif si['type'] == 'cylinder' and si['radius'] <= DMD_PRINT_HOLE_R_MAX + 1e-9 and abs(si['dir'][1]) < 1e-6:
            kind = 'small hole'
        elif si['type'] == 'plane' and min(b[3] - b[0], b[5] - b[2]) <= DMD_PRINT_BRIDGE_MAX + 1e-6:
            kind = 'small bridge'
        else:
            kind = 'OVERHANG'
        rows.append({'kind': kind, 'type': si['type'], 'ny': round(ny, 5), 'area': round(si['area'], 2),
                     'bbox': [round(q, 2) for q in b], 'radius': si.get('radius')})
    return rows, nf, steepest_ok



# ====================================================================================================================
# MODULE part_sonnet.py - optics_block and trap_mount (CadQuery solids in the GLOBAL frame)
# ====================================================================================================================
"""part_sonnet.py - the two fixtures that come from the 'Sonnet' model: optics_block and trap_mount.

Each fixture is a class (OpticsBlock, TrapMount) with .build() -> fx.Part, so a single part can be tuned and
rendered without touching the others:  python dlp_scope_fixtures.py --parts optics_block
Their helper functions carry the prefix _s (solid helpers) so that they cannot clash with the fx_core helpers.
"""
V = cq.Vector

def _s_norm(a):
    l = math.sqrt(sum(c * c for c in a)); return tuple(c / l for c in a)
def _s_cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def _s_add(a, b, s=1.0):
    return tuple(x + s*y for x, y in zip(a, b))
def _s_dot(a, b):
    return sum(x*y for x, y in zip(a, b))

def _sbox(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1-x0, y1-y0, z1-z0, V(x0, y0, z0))
def _scyl(p, d, r, h):
    return cq.Solid.makeCylinder(r, h, V(*p), V(*d))
def _sframe(origin, xdir, zdir):
    return cq.Location(cq.Plane(origin=V(*origin), xDir=V(*xdir), normal=V(*zdir)))
def _sfuse(*s):
    return s[0].fuse(*s[1:]) if len(s) > 1 else s[0]
def _scut(base, *tools):
    for t in tools:
        base = base.cut(t)
    return base
def _sprism_z(pts, z0, z1):
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0).val()
def _sprism_y(pts_xz, y0, y1):
    """Extrude a polygon given in (x, z) between y0 and y1."""
    pl = cq.Plane(origin=(0, y0, 0), xDir=(1, 0, 0), normal=(0, 1, 0))      # local y = -z
    return cq.Workplane(pl).polyline([(x, -z) for x, z in pts_xz]).close().extrude(y1 - y0).val()

def _sgusset(corner, d1, L1, d2, L2, t, embed=1.5):
    """Right-triangle brace: right angle at `corner`, legs along unit vectors d1 / d2, thickness t (centred).
    The triangle is extended `embed` mm into both parent bodies so it fuses solidly."""
    nrm = _s_cross(d1, d2)
    tri = [(-embed, -embed), (L1, -embed), (L1, 0.0), (0.0, L2), (-embed, L2)]
    s = cq.Workplane("XY").polyline(tri).close().extrude(t).val().translate(V(0, 0, -t/2))
    return s.moved(cq.Location(cq.Plane(origin=V(*corner), xDir=V(*d1), normal=V(*nrm))))

def _shull2d(points):
    pts = sorted(set(points))
    def cr(o, a, b): return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cr(up[-2], up[-1], p) <= 0: up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]

def _s_axial_frame(origin, zdir):
    return _sframe(origin, _s_cross((0.0, 1.0, 0.0), zdir), zdir)

def _s_fillet_y(solid, r, skip=()):
    """Round the vertical (Y) edges of a base plate, except concave corners listed in `skip` as (x, z)."""
    solid = solid.clean()
    edges = []
    for e in solid.Edges():
        a, b = e.startPoint(), e.endPoint()
        if abs(a.x - b.x) < 1e-6 and abs(a.z - b.z) < 1e-6 and abs(a.y - b.y) > 1.0:
            if not any(abs(a.x - sx) < 1e-3 and abs(a.z - sz) < 1e-3 for sx, sz in skip):
                edges.append(e)
    return solid.fillet(r, edges)

def insert_spec(kind):
    """Prusa / CNC Kitchen heat-set insert table entry (INSERTS) with the blind-hole depth to cut."""
    d = dict(INSERTS[kind])
    d['depth'] = d['min_depth'] + INSERT_DEPTH_EXTRA
    return d

def _s_m6_tools(holes, base_top_y, base_t):
    t = []
    for (x, z) in holes:
        t.append(_scyl((x, BOARD_TOP_Y - 1, z), (0, 1, 0), M6_CLEAR_D / 2, base_t + 2))
        t.append(_scyl((x, base_top_y - M6_CBORE_DEPTH, z), (0, 1, 0), M6_CBORE_D / 2, M6_CBORE_DEPTH + 80))
    return t

def _s_hole_conflict(pre, holes, base_top_y):
    """Volume of `pre` (before any cuts) that lies in the M6 counterbore access columns above the base."""
    vol = 0.0
    for (x, z) in holes:
        col = _scyl((x, base_top_y, z), (0, 1, 0), M6_CBORE_D / 2 + 0.5, 90.0)
        vol += pre.intersect(col).Volume()
    return round(vol, 3)


class SonnetFrames:
    """Derived frames and numbers of the optics block / trap mount (computed from the MEASURED variables)."""
    def __init__(self):
        self.MIRROR_N = _s_norm(MIRROR_N)
        e1 = _s_norm(_s_add(MIRROR_DOWEL2, MIRROR_CENTER, -1.0))
        self.MIRROR_E1 = _s_norm(_s_add(e1, self.MIRROR_N, -_s_dot(e1, self.MIRROR_N)))
        self.MIRROR_P0 = _s_add(MIRROR_CENTER, self.MIRROR_N, MIRROR_SHIM_OFFSET)
        self.LLG_DIR, self.LENS_DIR = _s_norm(LLG_DIR), _s_norm(LENS_DIR)
        self.LENS_AXIS_PT = _s_add(LENS_COM, self.LENS_DIR, LENS_S_FLAT - _s_dot(LENS_COM, self.LENS_DIR))
        self.LLG_COLLAR_PT = _s_add(LLG_TIP, self.LLG_DIR, -LLG_SLEEVE_LEN)
        self.BASE_TOP_Y = BOARD_TOP_Y + OPT_BASE_T


class OpticsBlock:
    """optics_block: mirror seat + condenser flexure clamp + LLG set-screw mount + pedestal + base plate, ONE piece.

    Tuning: MIRROR_SHIM_OFFSET, LENS_LIP_OFFSET, LLG_SHROUD_EXT, LLG_INSERT, LLG_SETSCREW_REAR_Z, CLAMP_*, PED_*,
    OPT_BASE_*, PLATE_GAP (clearance to the dmd_wall_unit plate).  Build:  OpticsBlock().build() -> fx.Part"""
    name = 'optics_block'
    moving = False

    def __init__(self):
        self.F = SonnetFrames()

    # ---- base plate: one rectangle, rear edge on the gap line shared with dmd_wall_unit -----------------------
    def base_z0(self):
        return plate_gap_edges()[1]

    def _mirror_mount(self):
        F = self.F
        loc = _sframe(F.MIRROR_P0, F.MIRROR_E1, F.MIRROR_N)
        body = _scyl((0, 0, 0), (0, 0, 1), MIRROR_BOSS_R, MIRROR_PLATE_T)
        tools = []
        pin_d = DOWEL_PIN_DIA + DOWEL_HOLE_CLEARANCE
        for (x, y) in [(0.0, 0.0), (MIRROR_BC_R, 0.0)]:
            tools.append(_scyl((x, y, -0.5), (0, 0, 1), pin_d/2, PIN_HOLE_DEPTH + 0.5))
        for a in MIRROR_4_40_ANGLES:
            x = MIRROR_BC_R * math.cos(math.radians(a)); y = MIRROR_BC_R * math.sin(math.radians(a))
            tools.append(_scyl((x, y, -0.5), (0, 0, 1), M4_CLEAR_DIA/2, MIRROR_PLATE_T + 1.0))
            tools.append(_scyl((x, y, MIRROR_PLATE_T - M4_CBORE_DEPTH), (0, 0, 1), M4_CBORE_DIA/2,
                               M4_CBORE_DEPTH + M4_ACCESS_LEN))
        caps = []
        for s in (0.0, MIRROR_PLATE_T):
            c = _s_add(F.MIRROR_P0, F.MIRROR_N, s)
            for k in range(24):
                a = 2*math.pi*k/24
                p = _s_add(_s_add(c, F.MIRROR_E1, MIRROR_BOSS_R*math.cos(a)), _s_cross(F.MIRROR_N, F.MIRROR_E1),
                           MIRROR_BOSS_R*math.sin(a))
                caps.append((round(p[0], 3), round(p[2], 3)))
        foot = _shull2d(caps)
        yc = _s_add(F.MIRROR_P0, F.MIRROR_N, MIRROR_PLATE_T / 2)[1]
        wall = _sprism_y(foot, F.BASE_TOP_Y - 1.0, yc).intersect(_sbox(24.0, 200.0, -500, 500, -500, 500))
        env = _scyl((0, 0, -MIRROR_LEN), (0, 0, 1), MIRROR_R + 0.8, MIRROR_LEN).moved(loc)
        wall = wall.cut(env)
        return _sfuse(body.moved(loc), wall), [t.moved(loc) for t in tools]

    def _lens_clamp(self):
        F = self.F
        loc = _s_axial_frame(F.LENS_AXIS_PT, F.LENS_DIR)
        nut_af, nut_depth = CLAMP_NUT
        nut_rc = nut_af / math.sqrt(3.0)                       # corner radius of the hex pocket
        R_in = (LENS_DIA + LENS_BORE_CLEAR) / 2
        R_out = R_in + LENS_WALL
        lip_z0, lip_z1 = -LENS_LIP_T + LENS_LIP_OFFSET, LENS_LIP_OFFSET
        band_z1 = lip_z1 + LENS_BAND_LEN
        zc = (lip_z0 + band_z1) / 2
        ring_half = (band_z1 - lip_z0) / 2                     # the ring's half-length along the lens axis: the base of the ear is no thicker than this
        HW = SLIT_W / 2 + CLAMP_EAR_T                          # half-width of the ear pair (x)
        y_ped = PED_TOP_Y - F.LENS_AXIS_PT[1]
        ring = _scyl((0, 0, lip_z0), (0, 0, 1), R_out, band_z1 - lip_z0)
        # teardrop ear (profile in the y-z plane, extruded along the bolt): round head of radius CLAMP_EAR_EDGE_R about the bolt axis,
        # tangent lines at CLAMP_EAR_TAPER_ANGLE down to the ring's width.  The bolt is raised if needed so that the taper leaves the ring
        # width no closer than CLAMP_EAR_APERTURE_MARGIN to the inner aperture.
        Re, ta = CLAMP_EAR_EDGE_R, math.radians(CLAMP_EAR_TAPER_ANGLE)
        if Re - nut_rc < CLAMP_EAR_WALL_MIN - 1e-9 or Re - M3_CBORE_D / 2 < CLAMP_EAR_WALL_MIN - 1e-9:
            raise RuntimeError('condenser clamp: CLAMP_EAR_EDGE_R %.2f leaves less than %.1f mm around the nut pocket / counterbore' % (Re, CLAMP_EAR_WALL_MIN))
        dy_flare = (Re - ring_half * math.sin(ta)) / math.cos(ta)     # bolt axis above the point where the taper leaves the ring width
        y_face = math.sqrt(R_out ** 2 - HW ** 2)
        ys = max(y_face + M3_CBORE_D / 2 + CLAMP_HEAD_CLEAR, R_in + CLAMP_EAR_APERTURE_MARGIN + dy_flare)
        y_t0 = ys - dy_flare
        ear_y1 = ys + Re
        tl = (ys - Re * math.cos(ta), zc - Re * math.sin(ta))         # (y, z) tangent points of the taper on the round head
        tr = (ys - Re * math.cos(ta), zc + Re * math.sin(ta))
        y0 = R_in - 1.0
        z_r0, z_r1 = zc - ring_half, zc + ring_half
        ears = (cq.Workplane('YZ').workplane(offset=-HW).moveTo(y0, z_r0).lineTo(y_t0, z_r0).lineTo(*tl)
                .threePointArc((ys + Re, zc), tr).lineTo(y_t0, z_r1).lineTo(y0, z_r1).close().extrude(2.0 * HW).val())
        # base rectangle under the clamp: toward the LLG it runs on until it fuses with the LLG mount and its frontmost gusset
        neck_z0, neck_z1 = zc - CLAMP_NECK_HZ, zc + CLAMP_NECK_HZ
        if CLAMP_NECK_TO_LLG:
            d_llg = _s_dot(_s_add(F.LLG_COLLAR_PT, F.LENS_AXIS_PT, -1.0), F.LENS_DIR)       # LLG collar face, along the lens axis
            neck_z0 = min(neck_z0, d_llg + LLG_SLEEVE_LEN - 4.0)                             # centre plane of the frontmost LLG gusset
        neck = _sbox(-10.0, 10.0, y_ped - 1.0, -R_in + 1.0, neck_z0, neck_z1)
        bore = _scyl((0, 0, lip_z1 - 0.01), (0, 0, 1), R_in, band_z1 - lip_z1 + 1)
        lip = _scyl((0, 0, lip_z0 - 1), (0, 0, 1), LENS_LIP_DIA/2, LENS_LIP_T + 2)
        slit = _sbox(-SLIT_W/2, SLIT_W/2, 0.0, ear_y1 + 1, zc - Re - 1.0, zc + Re + 1.0)
        zs = zc
        xo = HW + 1.0
        x_floor = HW - nut_depth                               # nut bearing face (floor behind it: x_floor - SLIT_W / 2)
        head_x = -(SLIT_W / 2 + CLAMP_UNDER_HEAD)              # counterbore floor
        clear = _scyl((-xo, ys, zs), (1, 0, 0), M3_CLEAR_D/2, xo + x_floor + 1.0)
        cbore = _scyl((-xo, ys, zs), (1, 0, 0), M3_CBORE_D/2, xo + head_x)
        ipk = cq.Workplane('YZ').workplane(offset=x_floor).center(ys, zs).polygon(6, 2.0 * nut_rc).extrude(xo - x_floor).val()   # hex nut trap, flats facing +-z
        self.clamp_info = {'ear_thickness': CLAMP_EAR_T, 'slit': SLIT_W, 'bolt_y': round(ys, 3), 'taper_start_y': round(y_t0, 3), 'ear_top_y': round(ear_y1, 3),
                           'aperture_clear': round(y_t0 - R_in, 3), 'nut_wall': round(Re - nut_rc, 3), 'edge_r': Re, 'floor_behind_nut': round(CLAMP_EAR_T - nut_depth, 3),
                           'neck_z0': round(neck_z0, 3)}
        g = []
        for sgn in (1, -1):
            g.append(_sgusset((sgn * 10.0, y_ped, zc), (sgn, 0, 0), 10.0, (0, 1, 0), 14.0, band_z1 - lip_z0))
            g.append(_sgusset((sgn * CLAMP_SIDE_X, y_ped, band_z1), (0, 0, 1), CLAMP_SIDE_L, (0, 1, 0),
                              CLAMP_SIDE_TOP - y_ped, CLAMP_SIDE_T))
        solid = _sfuse(ring, ears, neck, *g).moved(loc)
        return solid, [t.moved(loc) for t in (bore, lip, slit, clear, cbore, ipk)]

    def llg_setscrews(self):
        """(z_front, z_rear, screw length) of the two LLG set screws in the LLG frame (z = 0 at the collar's tip-side face)."""
        zf = LLG_SLEEVE_LEN / 2 if LLG_SETSCREW_FRONT_Z is None else LLG_SETSCREW_FRONT_Z
        ins = insert_spec(LLG_INSERT)
        zr = LLG_SETSCREW_REAR_Z
        # 3 mm of wall between the rear pocket and the step where the chimney steps down to the sleeve (z = 0)
        zr = min(zr, -(ins['hole_d'] / 2 + INSERT_WALL_MIN))
        return zf, zr, LLG_SETSCREW_L_BY_INSERT[LLG_INSERT]

    def _llg_mount(self):
        F = self.F
        ins = insert_spec(LLG_INSERT)
        zf, zr, L_set = self.llg_setscrews()
        loc = _s_axial_frame(F.LLG_COLLAR_PT, F.LLG_DIR)
        z_front = LLG_SLEEVE_LEN
        z_rear = -(LLG_COLLAR_LEN + LLG_SHROUD_EXT)
        y_ped = PED_TOP_Y - F.LLG_COLLAR_PT[1]
        hw = LLG_BODY_W / 2
        r_s = (LLG_SLEEVE_DIA + LLG_BORE_CLEAR) / 2
        top_s = r_s - LLG_SETSCREW_PRESS + L_set
        top_c = LLG_COLLAR_DIA / 2 - LLG_SETSCREW_PRESS + L_set
        body = _sfuse(_sbox(-hw, hw, y_ped - 1.0, top_s, 0.0, z_front), _sbox(-hw, hw, y_ped - 1.0, top_c, z_rear, 0.0))
        bore_s = _scyl((0, 0, -0.01), (0, 0, 1), (LLG_SLEEVE_DIA + LLG_BORE_CLEAR)/2, z_front + 1.0)
        bore_c = _scyl((0, 0, z_rear - 1.0), (0, 0, 1), (LLG_COLLAR_DIA + LLG_BORE_CLEAR + 0.05)/2, -z_rear + 1.0)
        tools = [bore_s, bore_c]
        for zs, top in ((zf, top_s), (zr, top_c)):
            tools.append(_scyl((0, 0, zs), (0, 1, 0), 1.6, top + 1))
            tools.append(_scyl((0, top + 0.5, zs), (0, -1, 0), ins['hole_d']/2, ins['depth'] + 0.5))
        g = []
        H = (LLG_COLLAR_DIA / 2.0 - y_ped) if LLG_GUSSET_TO_LLG_TOP else LLG_GUSSET_H0       # to the top of the LLG
        L_prop = LLG_GUSSET_L0 * H / LLG_GUSSET_H0                                           # base grows with the height
        self.llg_gussets = []
        for zc in (z_front - 4.0, 0.0, z_rear + 4.0):
            for sgn in (1, -1):
                L = self._llg_gusset_len(loc, sgn, zc, y_ped, hw, L_prop)                    # shortened (steeper) if the foot would overhang the pedestal
                self.llg_gussets.append((round(zc, 1), sgn, round(H, 2), round(L, 2), round(math.degrees(math.atan2(H, L)), 1)))
                g.append(_sgusset((sgn*hw, y_ped, zc), (sgn, 0, 0), L, (0, 1, 0), H, LLG_GUSSET_T))
        return _sfuse(body, *g).moved(loc), [t.moved(loc) for t in tools]

    def _llg_gusset_len(self, loc, sgn, zc, y_ped, hw, L_prop):
        """Longest foot length <= L_prop whose whole foot (a rectangle on the pedestal top, in the LLG frame) lies inside PED_BOX minus
        LLG_GUSSET_FOOT_MARGIN: nothing of a gusset overhangs the pedestal."""
        px0, px1, pz0, pz1 = PED_BOX
        m = LLG_GUSSET_FOOT_MARGIN
        def inside(L):
            for xx in (sgn * (hw - 1.5), sgn * (hw + L)):
                for zz in (zc - LLG_GUSSET_T / 2, zc + LLG_GUSSET_T / 2):
                    p = gp_Pnt(xx, y_ped, zz).Transformed(loc.wrapped.Transformation())
                    if not (px0 + m <= p.X() <= px1 - m and pz0 + m <= p.Z() <= pz1 - m):
                        return False
            return True
        if inside(L_prop):
            return L_prop
        lo, hi = 0.0, L_prop
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if inside(mid):
                lo = mid
            else:
                hi = mid
        return lo

    def _pedestal(self):
        F = self.F
        x0, x1, z0, z1 = PED_BOX
        ped = _sbox(x0, x1, F.BASE_TOP_Y - 1.0, PED_TOP_Y, z0, z1)
        g = []
        for xc in PED_GUSSET_X:
            g.append(_sgusset((xc, F.BASE_TOP_Y, z1), (0, 0, 1), 20.0, (0, 1, 0), PED_TOP_Y - F.BASE_TOP_Y, 4.0))
            g.append(_sgusset((xc, F.BASE_TOP_Y, z0), (0, 0, -1), 20.0, (0, 1, 0), PED_TOP_Y - F.BASE_TOP_Y, 4.0))
        return _sfuse(ped, *g), []

    def build_solid(self):
        F = self.F
        x0, x1 = OPT_BASE_X
        base = _sbox(x0, x1, BOARD_TOP_Y, F.BASE_TOP_Y, self.base_z0(), OPT_BASE_Z_FAR)
        base = _s_fillet_y(base, OPT_BASE_FILLET)
        parts, tools = [base], _s_m6_tools(M6_OPTICS, F.BASE_TOP_Y, OPT_BASE_T)
        for fn in (self._pedestal, self._mirror_mount, self._lens_clamp, self._llg_mount):
            s, t = fn(); parts.append(s); tools += t
        pre = _sfuse(*parts)
        self.hole_conflict = _s_hole_conflict(pre, M6_OPTICS, F.BASE_TOP_Y)
        res = _scut(pre, *tools).clean()
        sols = sorted(res.Solids(), key=lambda x: -x.Volume())
        return sols[0] if len(sols) > 1 else res

    def build(self):
        solid = self.build_solid()
        F = self.F
        cols = [_scyl((x, F.BASE_TOP_Y, z), (0, 1, 0), M6_CBORE_D / 2, ACCESS_COLUMN_TOP_Y - F.BASE_TOP_Y) for x, z in M6_OPTICS]
        zf, zr, Ls = self.llg_setscrews()
        li = insert_spec(LLG_INSERT)
        hw = [('M6x16', len(M6_OPTICS), 'optics_block base plate -> breadboard (counterbore D%.1f x %.1f)' % (M6_CBORE_D, M6_CBORE_DEPTH)),
              ('#4-40x1/2', 3, 'mirror seat plate, from behind (counterbore D%.1f x %.1f)' % (M4_CBORE_DIA, M4_CBORE_DEPTH)),
              ('dowel 1/8x3/8', 2, 'mirror seat: centre + outer dowel holes D%.2f x %.1f (press fit)' % (DOWEL_PIN_DIA + DOWEL_HOLE_CLEARANCE, PIN_HOLE_DEPTH)),
              ('M3x12', 1, 'condenser clamp bolt (head in D%.1f counterbore), through both ears' % M3_CBORE_D),
              ('nut M3', 1, 'condenser clamp: hex nut trap in the right ear (AF %.1f x %.1f deep)' % (CLAMP_NUT[0], CLAMP_NUT[1])),
              ('insert ' + LLG_INSERT, 2, 'LLG mount set-screw chimneys (pocket D%.1f x %.1f), at z = %.1f / %.1f from the collar face' % (li['hole_d'], li['depth'], zf, zr)),
              ('nylon M3x%g' % Ls, 2, 'LLG mount: one on the D5 sleeve, one on the D9 collar')]
        P = Part('optics_block', solid, cbore_columns=cols, color=PART_COLORS['optics_block'],
                 notes=['one piece: mirror seat + condenser clamp + LLG mount + pedestal + base',
                        'base plate z %.2f ... %.2f (gap %.1f mm to dmd_wall_unit at z %.2f)' % (self.base_z0(), OPT_BASE_Z_FAR, PLATE_GAP, plate_gap_edges()[0]),
                        'print: base plate on the bed'])
        return _bom_tuple_hw(P, hw)


class TrapMount:
    """trap_mount: split-ring flexure clamp on the rear barrel of the beam trap, on a tower left of the stage."""
    name = 'trap_mount'
    moving = False

    def __init__(self):
        self.F = SonnetFrames()

    def envelope(self, margin=0.0):
        a = _s_norm(TRAP_AXIS)
        p = lambda sv: _s_add(TRAP_P0, a, sv)
        body = _scyl(p(-margin), a, TRAP_BARREL_R + margin, TRAP_LEN + 2 * margin)
        c0, c1 = TRAP_COLLAR_S
        collar = _scyl(p(c0 - margin), a, TRAP_COLLAR_R + margin, c1 - c0 + 2 * margin)
        return _sfuse(body, collar)

    def build_solid(self):
        ins = insert_spec('M6x12.7')
        top_y = BOARD_TOP_Y + OPT_BASE_T
        a = _s_norm(TRAP_AXIS)
        s0 = TRAP_COLLAR_S[1] + TRAP_RING_GAP
        R_in = TRAP_BARREL_R + TRAP_BORE_CLEAR
        R_out = R_in + TRAP_RING_WALL
        origin = _s_add(TRAP_P0, a, s0)
        loc = _s_axial_frame(origin, a)
        ring = _scyl((0, 0, 0), (0, 0, 1), R_out, TRAP_RING_W)
        ys = R_out + INSERT_WALL_MIN + 2.1                          # bolt axis: wall under the pocket
        ear_y1 = ys + ins['hole_d'] / 2 + INSERT_WALL_MIN + 1.2     # wall above it
        HW = TRAP_SLIT_W / 2 + TRAP_EAR_T                           # half-width of the ear pair: slit + two ears of TRAP_EAR_T
        ears = _sbox(-HW, HW, R_in - 1.0, ear_y1, 0.0, TRAP_RING_W)
        bore = _scyl((0, 0, -1), (0, 0, 1), R_in, TRAP_RING_W + 2)
        slit = _sbox(-TRAP_SLIT_W / 2, TRAP_SLIT_W / 2, 0.0, ear_y1 + 1, -1, TRAP_RING_W + 1)
        tools = []
        xo = HW + 1.0
        x_floor = HW - ins['depth']                                 # bottom of the insert pocket (floor behind it: x_floor - TRAP_SLIT_W / 2)
        head_x = -(TRAP_SLIT_W / 2 + TRAP_UNDER_HEAD)               # M6 head seat
        zw = ins['hole_d'] / 2 + INSERT_WALL_MIN + 1.0
        for zs in (zw, TRAP_RING_W - zw):
            tools.append(_scyl((-xo, ys, zs), (1, 0, 0), TRAP_CLAMP_CLEAR / 2, xo + x_floor + 1.0))
            tools.append(_scyl((-xo, ys, zs), (1, 0, 0), TRAP_CLAMP_CBORE / 2, xo + head_x))
            tools.append(_scyl((xo, ys, zs), (-1, 0, 0), ins['hole_d'] / 2, 1.0 + ins['depth']))
        ring_solid = _sfuse(ring, ears).moved(loc)
        n_up = _s_norm(_s_add((0, 1, 0), a, -_s_dot((0, 1, 0), a)))
        cmid = _s_add(origin, a, TRAP_RING_W / 2)
        low = _s_add(cmid, n_up, -R_out)
        zc = low[2]
        x0, x1 = TRAP_TOWER_X
        z0, z1 = zc - TRAP_TOWER_ZSPAN / 2, zc + TRAP_TOWER_ZSPAN / 2
        py1 = BOARD_TOP_Y + OPT_BASE_T
        col = _sbox(x0, x1, py1 - 1.0, cmid[1], z0, z1)
        below = _sbox(-300, 300, -300, 0.0, -300, 300).moved(_sframe(cmid, _s_cross((0, 1, 0), a), a))
        slab = _scyl(origin, a, R_out + 40.0, TRAP_RING_W)
        cutter = self.envelope(TRAP_CLEARANCE).cut(slab).fuse(_scyl(_s_add(origin, a, -1.0), a, R_in, TRAP_RING_W + 2.0))
        col = col.intersect(below).cut(cutter)
        plate = _s_fillet_y(_sbox(TRAP_PLATE_X[0], TRAP_PLATE_X[1], BOARD_TOP_Y, py1, TRAP_PLATE_Z[0], TRAP_PLATE_Z[1]), OPT_BASE_FILLET)
        xc_g = -97.0
        L_front = min(26.0, z0 - (TRAP_PLATE_Z[0] + TRAP_PLATE_EDGE))
        L_rear = min(26.0, (TRAP_PLATE_Z[1] - TRAP_PLATE_EDGE) - z1)
        L_left = min(18.0, x0 - (TRAP_PLATE_X[0] + TRAP_PLATE_EDGE))
        g = [_sgusset((xc_g, py1, z0), (0, 0, -1), L_front, (0, 1, 0), 70.0, 6.0),
             _sgusset((xc_g, py1, z1), (0, 0, 1), L_rear, (0, 1, 0), 70.0, 6.0),
             _sgusset((x0, py1, 5.7), (-1, 0, 0), L_left, (0, 1, 0), 80.0, 6.0),
             _sgusset((x0, py1, (z1 - 3.0) if TRAP_GUSSET2_FLUSH else TRAP_GUSSET2_Z), (-1, 0, 0), L_left, (0, 1, 0), 80.0, 6.0)]   # +Z of the z = 18.2 counterbore, +Z face flush with the post
        for gs in g:
            bb = gs.BoundingBox()
            assert (bb.xmin >= TRAP_PLATE_X[0] + TRAP_PLATE_EDGE - 1e-6 and bb.xmax <= TRAP_PLATE_X[1] - TRAP_PLATE_EDGE + 1e-6
                    and bb.zmin >= TRAP_PLATE_Z[0] + TRAP_PLATE_EDGE - 1e-6 and bb.zmax <= TRAP_PLATE_Z[1] - TRAP_PLATE_EDGE + 1e-6), \
                "trap_mount: a brace overhangs the plate"
        cbr = M6_CBORE_D / 2 + 1.0
        for (hx, hz) in TRAP_M6:
            assert (hx - cbr >= TRAP_PLATE_X[0] and hx + cbr <= TRAP_PLATE_X[1] and hz - cbr >= TRAP_PLATE_Z[0]
                    and hz + cbr <= TRAP_PLATE_Z[1]), "trap_mount: counterbore (%.1f, %.1f) not enclosed by the plate" % (hx, hz)
        pre = _sfuse(plate, col, *g)
        self.hole_conflict = _s_hole_conflict(pre, TRAP_M6, py1)
        mt = _s_m6_tools(TRAP_M6, py1, OPT_BASE_T)
        solid = _sfuse(pre, ring_solid)
        solid = solid.cut(bore.moved(loc)).cut(slit.moved(loc))
        for t in tools:
            solid = solid.cut(t.moved(loc))
        res = _scut(solid, *mt).clean()
        sols = sorted(res.Solids(), key=lambda x: -x.Volume())
        return sols[0] if len(sols) > 1 else res

    def build(self):
        solid = self.build_solid()
        py1 = BOARD_TOP_Y + OPT_BASE_T
        cols = [_scyl((x, py1, z), (0, 1, 0), M6_CBORE_D / 2, ACCESS_COLUMN_TOP_Y - py1) for x, z in TRAP_M6]
        ins = insert_spec('M6x12.7')
        hw = [('M6x16', len(TRAP_M6), 'trap_mount base plate -> breadboard (counterbore D%.1f x %.1f)' % (M6_CBORE_D, M6_CBORE_DEPTH)),
              ('M6x16', 2, 'trap clamp ears (head in a D%.1f counterbore)' % TRAP_CLAMP_CBORE),
              ('insert M6x12.7', 2, 'trap clamp ear pockets D%.1f x %.1f' % (ins['hole_d'], ins['depth']))]
        return _bom_tuple_hw(Part('trap_mount', solid, cbore_columns=cols, color=PART_COLORS['trap_mount'],
                    notes=['split-ring flexure clamp on the beam trap rear barrel, tower left of the stage (x < -77)',
                           'print: base plate on the bed, tower upright']), hw)


# ====================================================================================================================
# MODULE fixtures.py - one class per fixture, the plate-gap helper, BOM, checks, export and the command line
# ====================================================================================================================
"""fixtures.py - the eight fixtures as classes, the hardware BOM, the checks and the command line.

    python dlp_scope_fixtures.py --list                       # the fixtures and where each comes from
    python dlp_scope_fixtures.py --parts optics_block         # build + export only these (STEP in out/parts and out/print)
    python dlp_scope_fixtures.py                              # build all, export parts / print poses / assembly / BOM / report
    python dlp_scope_fixtures.py --check                      # also run the collision / validity checks (slow)
    python dlp_scope_fixtures.py --measure                    # (re)run the CAD measurements only

Each class has .build() -> fx.Part (solid in the global frame at slide shift s = 0) and .bom() -> [(hardware key, qty, where)].
Tune a fixture by editing its variables in the USER VARIABLES block and rebuilding just that class.
"""
from collections import OrderedDict


def plate_gap_edges():
    """(front edge of the dmd_wall_unit base plate, rear edge of the optics_block base plate), z in mm.  The gap of PLATE_GAP is centred
    between the nearest M6 counterbore rows of the two plates (wall unit row z -106.8, optics block row z -81.8)."""
    wall_row = max(z for _, z in DMD_BASE_BOLTS)
    opt_row = min(z for _, z in M6_OPTICS)
    mid = 0.5 * (wall_row + opt_row)
    return mid - PLATE_GAP / 2.0, mid + PLATE_GAP / 2.0


_CACHE = {}


def _plossl_g():
    if 'plossl_g' not in _CACHE:
        _CACHE['plossl_g'] = _plossl_geom()
    return _CACHE['plossl_g']


def _dmd_L():
    if '_dmd_L' not in _CACHE:
        _CACHE['_dmd_L'] = _dmd_layout()
    return _CACHE['_dmd_L']


class Fixture:
    name = None
    origin = None
    desc = ''

    def build(self):
        raise NotImplementedError

    def bom(self):
        return []


class PlosslHolder(Fixture):
    name, origin, desc = 'plossl_holder', 'Fable', 'ring + column + plate for the 2 x 2 in achromats, rides on the top slide (moves with it)'
    def build(self):
        P = _plossl_holder(_plossl_g())
        return P
    def bom(self):
        return [('M6x16', len(PLOSSL_SLOT_HOLES), 'plossl_holder slots -> top slide M6 holes (counterbore D%.1f x %.1f)' % (M6_CBORE_D, M6_CBORE_DEPTH)),
                ('insert ' + PLOSSL_INSERT, _plossl_n(), 'plossl_holder rear flange (hole D%.1f x %.1f, clocked clear of the optics_block cut)' % (INSERTS[PLOSSL_INSERT]['hole_d'], PLOSSL_INSERT_HOLE_DEPTH))]


class PlosslSpacer(Fixture):
    name, origin, desc = 'plossl_spacer', 'Fable', 'ring between the two achromats'
    def build(self):
        return _plossl_spacer(_plossl_g())


class PlosslRetainer(Fixture):
    name, origin, desc = 'plossl_retainer', 'Fable', 'rear plate holding the lens stack, M3 bolts on the holder flange'
    def build(self):
        return _plossl_retainer(_plossl_g())
    def bom(self):
        return [('M3x%d' % _plossl_m3_screw()[0], _plossl_n(), 'plossl_retainer -> holder flange inserts (counterbore D%.1f x %.1f)' % (M3_CBORE_D, PLOSSL_RETAINER_CBORE_DEPTH))]


class DmdRing(Fixture):
    name, origin, desc = 'dmd_ring', 'Fable', 'ring that holds the DLPLCR90EVM board on 4 bosses; tongues on both sides carry it to the wall unit and the arm'
    def build(self):
        return _dmd_build_ring(_dmd_L())
    def bom(self):
        L = _dmd_L()
        n_board = len(L['holes'])
        sl = _dmd_tongue_screw()
        return [('insert ' + DMD_RING_INSERT, n_board, 'dmd_ring board bosses (hole D%.1f x %.1f)' % (DMD_RING_INSERT_HOLE_D, INSERTS[DMD_RING_INSERT]['min_depth'] + INSERT_DEPTH_EXTRA)),
                ('M3x6', n_board, 'DMD board -> dmd_ring bosses, from the front'),
                ('M3 washer', n_board + 4, '4 under the board screw heads, 4 under the tongue screw heads'),
                ('M3x%s' % sl['length'], 4, 'ring tongues -> wall unit (2) and arm (2) rebate-floor inserts; shim washers go under the tongues'),
                ('shim', 0, 'tip / tilt and DMD_SHIM stacks as needed')]


class DmdWallUnit(Fixture):
    name, origin, desc = 'dmd_wall_unit', 'Fable', 'right support wall + base plate (to the breadboard), receives the right ring tongue'
    def build(self):
        return _dmd_build_wall_unit(_dmd_L())
    def bom(self):
        return [('M6x16', len(DMD_BASE_BOLTS), 'dmd_wall_unit base plate -> breadboard (counterbore D%.1f x %.1f)' % (M6_CBORE_D, M6_CBORE_DEPTH)),
                ('insert ' + DMD_TONGUE_INSERT, 2, 'rebate floor, right tongue (hole D%.1f x %.1f)' % (DMD_M3_INSERT_D, DMD_WALL_TONGUE_INSERT_DEPTH))]


class DmdLeftPostArm(Fixture):
    name, origin, desc = 'dmd_left_post_arm', 'Fable', 'left post + arm in one piece, receives the left ring tongue in slots'
    def build(self):
        return _dmd_build_post_arm(_dmd_L())
    def bom(self):
        return [('M6x16', len(DMD_PAD_BOLTS), 'dmd_left_post_arm base pad -> breadboard (counterbore D%.1f x %.1f)' % (M6_CBORE_D, M6_CBORE_DEPTH)),
                ('insert ' + DMD_TONGUE_INSERT, 2, 'rebate floor, left tongue (hole D%.1f x %.1f)' % (DMD_M3_INSERT_D, DMD_ARM_TONGUE_INSERT_DEPTH))]


def _bom_tuple_hw(P, rows):
    P.bom = rows
    P.hardware = ['%d x %s: %s' % (q, k, w) for k, q, w in rows]
    return P


class OpticsBlockFixture(Fixture):
    name, origin, desc = 'optics_block', 'Sonnet', 'mirror seat + condenser clamp + LLG mount + pedestal + base, one piece'
    def build(self):
        ob = OpticsBlock()
        P = ob.build()
        return P
    def bom(self):
        return OpticsBlock().build().bom


class TrapMountFixture(Fixture):
    name, origin, desc = 'trap_mount', 'Sonnet', 'split-ring flexure clamp on the beam trap, on a tower left of the stage'
    def build(self):
        return TrapMount().build()
    def bom(self):
        return TrapMount().build().bom


FIXTURES = OrderedDict((c.name, c) for c in (PlosslHolder, PlosslSpacer, PlosslRetainer, DmdRing, DmdWallUnit, DmdLeftPostArm,
                                            OpticsBlockFixture, TrapMountFixture))


# ====================================================================================================================
# hardware catalogue and BOM
# ====================================================================================================================
_MC = 'McMaster-Carr'
CATALOG = OrderedDict([
    ('M6x16', dict(item='M6 x 16 socket-head cap screw (ISO 4762)', spec='M6 x 1.0, black-oxide alloy steel, class 12.9, fully threaded',
                   vendor=_MC, pn='91290A667', link='https://www.mcmaster.com/91290A667/', pack='1 pack of 100', verified='yes (Fable BOM)')),
    ('M3x6', dict(item='M3 x 6 low-head cap screw (DIN 7984)', spec='M3 x 0.5, black-oxide alloy steel, class 8.8, head 2.0 mm',
                  vendor=_MC, pn='93070A061', link='https://www.mcmaster.com/93070A061/', pack='1 pack of 50', verified='yes (Fable BOM)')),
    ('M3x12', dict(item='M3 x 12 socket-head cap screw (ISO 4762)', spec='M3 x 0.5, black-oxide alloy steel, class 12.9, fully threaded',
                   vendor=_MC, pn='91290A500', link='https://www.mcmaster.com/91290A500/', pack='1 pack of 100', verified='yes (Fable BOM)')),
    ('M3 washer', dict(item='M3 flat washer 3.2 x 7.0 x 0.5 (ISO 7089)', spec='18-8 stainless',
                       vendor=_MC, pn='93475A210', link='https://www.mcmaster.com/93475A210/', pack='1 pack of 100', verified='yes (Fable BOM)')),
    ('nylon M3x6', dict(item='M3 x 6 nylon-tip set screw', spec='18-8 stainless body, nylon tip, hex socket',
                        vendor=_MC, pn='93285A115', link='https://www.mcmaster.com/93285A115/', pack='1 pack of 5', verified='yes (Fable BOM)')),
    ('nylon M3x10', dict(item='M3 x 10 nylon-tip set screw (only with LLG_INSERT = M3x5.7)', spec='18-8 stainless body, nylon tip, hex socket',
                         vendor=_MC, pn='93285A series, 10 mm', link='https://www.mcmaster.com/products/nylon-tip-set-screws', pack='-', verified='NO - pick the M3 x 0.5, 10 mm entry')),
    ('#4-40x1/2', dict(item='#4-40 x 1/2 in socket-head cap screw', spec='black-oxide alloy steel (mirror back face)',
                       vendor=_MC, pn='91251A110 (3/8 in version 91251A108 is verified)', link='https://www.mcmaster.com/products/socket-head-screws/thread-size~4-40/', pack='1 pack of 100', verified='NO - check the 1/2 in length')),
    ('dowel 1/8x3/8', dict(item='dowel pin 1/8 in x 3/8 in', spec='high-strength alloy steel, ASME B18.8.2',
                           vendor=_MC, pn='98381A470', link='https://www.mcmaster.com/98381A470/', pack='1 pack of 100', verified='yes (Fable BOM)')),
    ('shim', dict(item='ring shim 1/8 in ID x 3/16 in OD x 0.102 mm (0.004 in)', spec='18-8 stainless; stack as needed (tip / tilt, DMD_SHIM, MIRROR_SHIM_OFFSET)',
                  vendor=_MC, pn='99040A304', link='https://www.mcmaster.com/99040A304/', pack='1 pack of 25', verified='yes (Fable BOM)')),
    ('nut M3', dict(item='M3 hex nut (ISO 4032 / DIN 934)', spec='18-8 stainless, M3 x 0.5, 5.5 mm across flats, 2.4 mm thick',
                    vendor=_MC, pn='91828A211', link='https://www.mcmaster.com/product/91828A211/', pack='see listing', verified='yes (listing found)')),
    ('insert M3x3', dict(item='heat-set insert M3 x 3 mm ("M3 short")', spec='brass, OD 4.6, hole D4.0 x >= 4.0 deep',
                         vendor='Prusa Research (CNC Kitchen)', pn='Heat Set Inserts - M3 short 100 pcs', link='https://www.prusa3d.com/product/heat-set-inserts-m3-short-100-pcs/', pack='1 pack of 100', verified='yes (listing found)')),
    ('insert M3x5.7', dict(item='heat-set insert M3 x 5.7 mm ("M3 standard")', spec='brass, OD 4.6, hole D4.0 x >= 6.7 deep',
                           vendor='Prusa Research (CNC Kitchen)', pn='Heat Set Inserts - M3 standard 100 pcs', link='https://www.prusa3d.com/product/heat-set-inserts-m3-standard-100-pcs/', pack='1 pack of 100', verified='yes (listing found)')),
    ('insert M6x12.7', dict(item='heat-set insert M6 x 12.7 mm ("M6 standard")', spec='brass, OD 8.7, hole D8.0 x >= 13.7 deep',
                            vendor='Prusa Research (CNC Kitchen)', pn='Heat Set Inserts - M6 standard 20 pcs', link='https://www.prusa3d.com/product/heat-set-inserts-m6-standard-20-pcs/', pack='1 pack of 20', verified='yes (listing found)')),
])
BOM_SPARES = 0.2                         # suggested buy = needed x (1 + spares), rounded up


def collect_bom(parts):
    """Aggregate every part's bom() rows into {key: [qty, [where...]]}."""
    agg = OrderedDict()
    for P in parts:
        rows = getattr(P, 'bom', None)
        if rows is None:
            rows = FIXTURES[P.name]().bom() if P.name in FIXTURES else []
        for key, qty, where in rows:
            if key.startswith('M3x') and key not in CATALOG:      # a tongue screw length that is not M3x12
                CATALOG[key] = dict(CATALOG['M3x12'], item='M3 x %s socket-head cap screw (ISO 4762)' % key[3:], pn='91290A series, M3 x %s' % key[3:],
                                    link='https://www.mcmaster.com/products/socket-head-screws/', verified='NO')
            e = agg.setdefault(key, [0, []])
            e[0] += qty
            e[1].append('%s: %s' % (P.name, where))
    return agg


def write_bom(parts, out_dir):
    import csv
    agg = collect_bom(parts)
    rows = []
    for key, (qty, where) in agg.items():
        c = CATALOG.get(key, dict(item=key, spec='', vendor='', pn='', link='', pack='', verified=''))
        buy = '' if qty == 0 else str(int(math.ceil(qty * (1 + BOM_SPARES))))
        rows.append([c['item'], c['spec'], 'as needed' if qty == 0 else qty, buy, c['pack'], c['vendor'], c['pn'], c['link'], c['verified'], ' | '.join(where)])
    hdr = ['item', 'spec', 'qty needed', 'suggested buy (+%d%% spares)' % round(BOM_SPARES * 100), 'pack', 'vendor', 'part number', 'link', 'link checked', 'used where']
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'BOM.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f); w.writerow(hdr); w.writerows(rows)
    with open(os.path.join(out_dir, 'BOM.md'), 'w', encoding='utf-8') as f:
        f.write('# Hardware BOM (%d unique parts)\n\n' % len(rows))
        f.write('| # | item | qty | suggested buy | vendor / part number | link checked |\n|---|---|---|---|---|---|\n')
        for i, r in enumerate(rows, 1):
            f.write('| %d | %s | %s | %s | [%s %s](%s) | %s |\n' % (i, r[0], r[2], r[3], r[5], r[6], r[7], r[8]))
        f.write('\nUsed where:\n\n')
        for r in rows:
            f.write('- **%s** (%s): %s\n' % (r[0], r[2], r[9]))
    return rows


# ====================================================================================================================
# build, checks, export
# ====================================================================================================================
def build_parts(names=None, log=print):
    names = list(FIXTURES) if not names else names
    parts = []
    for n in names:
        if n not in FIXTURES:
            raise SystemExit('unknown part %r; choose from %s' % (n, ', '.join(FIXTURES)))
        t0 = time.time()
        P = FIXTURES[n]().build()
        if not hasattr(P, 'bom'):
            P.bom = FIXTURES[n]().bom()
        log('built %-18s %7.1f cm3  %5.1f s  (%s)' % (n, fs.volume(P.shape) / 1000.0, time.time() - t0, FIXTURES[n].origin))
        parts.append(P)
    return parts


def run_checks(parts, log=print, quick=False):
    """Validity, printability, collisions against the real parts at slide shifts -5 / 0 / +25 (and the sweep), fixture vs fixture,
    counterbore access columns, base-plate gap.  Returns a list of fx.Check."""
    checks = []
    def add(c):
        checks.append(c)
        log('  %-4s %s  value=%s' % ('ok' if c.ok else 'FAIL', c.name, c.value))
    for P in parts:
        add(fx.check_solid(P))
    for P in parts:
        add(fx.overlap_real(P, sweep_step=None if not quick else 25.0))
    for i, A in enumerate(parts):
        for B in parts[i + 1:]:
            add(fx.overlap_parts(A, B))
    add(fx.check_cbore_columns(parts))
    add(fx.check_insert_pockets(parts))
    add(fx.check_spreader_clearance(parts))
    names = {P.name: P for P in parts}
    if 'dmd_wall_unit' in names and 'optics_block' in names:
        g = fx.gap_parts(names['dmd_wall_unit'], names['optics_block'], limit=PLATE_GAP - 1e-3)
        add(g)
    return checks


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description='DLP scope fixtures (merged Fable + Sonnet model)')
    ap.add_argument('--parts', help='comma-separated fixture names (default: all)')
    ap.add_argument('--list', action='store_true', help='list the fixtures')
    ap.add_argument('--check', action='store_true', help='run collision / validity checks')
    ap.add_argument('--quick', action='store_true', help='with --check: only the three spec slide shifts')
    ap.add_argument('--measure', action='store_true', help='only (re)run the CAD measurements')
    ap.add_argument('--no-assembly', action='store_true', help='skip assembly.step (always skipped when --parts is given)')
    ap.add_argument('--out', help='output folder (default OUT_DIR)')
    ap.add_argument('--cad', help='path of the .FCStd (default FCSTD_PATH)')
    a = ap.parse_args(argv)
    if a.list:
        for n, c in FIXTURES.items():
            print('%-18s %-7s %s' % (n, c.origin, c.desc))
        return 0
    global FCSTD_PATH
    if a.cad:
        FCSTD_PATH = a.cad
    out = a.out or OUT_DIR
    names = [s.strip() for s in a.parts.split(',')] if a.parts else None
    print('FreeCAD file:', FCSTD_PATH)
    if a.measure:
        for t in ('dmd', 'board_stage', 'achromats', 'mirror', 'condenser_llg', 'trap'):
            fx.M(t)
        print('measurements done')
        return 0
    parts = build_parts(names)
    paths = fx.export_all(parts, out_dir=out) if (names is None and not a.no_assembly) else None
    if paths is None:
        for P in parts:
            fx._fx_write_step(P.solid, os.path.join(out, 'parts', P.name + '.step'))
            fx._fx_write_step(fx.print_pose(P), os.path.join(out, 'print', P.name + '_print.step'))
    rows = write_bom(parts, out)
    print('BOM: %d unique parts -> %s' % (len(rows), os.path.join(out, 'BOM.csv')))
    if a.check:
        res = run_checks(parts, quick=a.quick)
        bad = [c.name for c in res if not c.ok]
        print('checks: %d run, %d failed %s' % (len(res), len(bad), bad))
        with open(os.path.join(out, 'checks.json'), 'w') as f:
            json.dump([{'name': c.name, 'ok': bool(c.ok), 'value': c.value, 'limit': str(c.limit)} for c in res], f, indent=1, default=str)
    return 0


if __name__ == '__main__':
    sys.exit(main())
