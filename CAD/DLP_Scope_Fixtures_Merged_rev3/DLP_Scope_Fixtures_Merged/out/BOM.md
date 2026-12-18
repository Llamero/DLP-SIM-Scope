# Hardware BOM (11 unique parts)

| # | item | qty | suggested buy | vendor / part number | link checked |
|---|---|---|---|---|---|
| 1 | M6 x 16 socket-head cap screw (ISO 4762) | 41 | 50 | [McMaster-Carr 91290A667](https://www.mcmaster.com/91290A667/) | yes (Fable BOM) |
| 2 | heat-set insert M3 x 5.7 mm ("M3 standard") | 22 | 27 | [Prusa Research (CNC Kitchen) Heat Set Inserts - M3 standard 100 pcs](https://www.prusa3d.com/product/heat-set-inserts-m3-standard-100-pcs/) | yes (listing found) |
| 3 | M3 x 6 low-head cap screw (DIN 7984) | 16 | 20 | [McMaster-Carr 93070A061](https://www.mcmaster.com/93070A061/) | yes (Fable BOM) |
| 4 | M3 flat washer 3.2 x 7.0 x 0.5 (ISO 7089) | 8 | 10 | [McMaster-Carr 93475A210](https://www.mcmaster.com/93475A210/) | yes (Fable BOM) |
| 5 | M3 x 12 socket-head cap screw (ISO 4762) | 5 | 6 | [McMaster-Carr 91290A500](https://www.mcmaster.com/91290A500/) | yes (Fable BOM) |
| 6 | ring shim 1/8 in ID x 3/16 in OD x 0.102 mm (0.004 in) | as needed |  | [McMaster-Carr 99040A304](https://www.mcmaster.com/99040A304/) | yes (Fable BOM) |
| 7 | #4-40 x 1/2 in socket-head cap screw | 3 | 4 | [McMaster-Carr 91251A110 (3/8 in version 91251A108 is verified)](https://www.mcmaster.com/products/socket-head-screws/thread-size~4-40/) | NO - check the 1/2 in length |
| 8 | dowel pin 1/8 in x 3/8 in | 2 | 3 | [McMaster-Carr 98381A470](https://www.mcmaster.com/98381A470/) | yes (Fable BOM) |
| 9 | M3 hex nut (ISO 4032 / DIN 934) | 1 | 2 | [McMaster-Carr 91828A211](https://www.mcmaster.com/product/91828A211/) | yes (listing found) |
| 10 | M3 x 10 nylon-tip set screw (only with LLG_INSERT = M3x5.7) | 2 | 3 | [McMaster-Carr 93285A series, 10 mm](https://www.mcmaster.com/products/nylon-tip-set-screws) | NO - pick the M3 x 0.5, 10 mm entry |
| 11 | heat-set insert M6 x 12.7 mm ("M6 standard") | 2 | 3 | [Prusa Research (CNC Kitchen) Heat Set Inserts - M6 standard 20 pcs](https://www.prusa3d.com/product/heat-set-inserts-m6-standard-20-pcs/) | yes (listing found) |

Used where:

- **M6 x 16 socket-head cap screw (ISO 4762)** (41): plossl_holder: plossl_holder slots -> top slide M6 holes (counterbore D11.0 x 6.5) | dmd_wall_unit: dmd_wall_unit base plate -> breadboard (counterbore D11.0 x 6.5) | dmd_left_post_arm: dmd_left_post_arm base pad -> breadboard (counterbore D11.0 x 6.5) | optics_block: optics_block base plate -> breadboard (counterbore D11.0 x 6.5) | trap_mount: trap_mount base plate -> breadboard (counterbore D11.0 x 6.5) | trap_mount: trap clamp ears (head in a D11.0 counterbore)
- **heat-set insert M3 x 5.7 mm ("M3 standard")** (22): plossl_holder: plossl_holder rear flange (hole D4.0 x 6.7, clocked clear of the optics_block cut) | dmd_ring: dmd_ring board bosses (hole D4.0 x 6.7) | dmd_wall_unit: rebate floor, right tongue (hole D4.0 x 6.7) | dmd_left_post_arm: rebate floor, left tongue (hole D4.0 x 6.7) | optics_block: LLG mount set-screw chimneys (pocket D4.0 x 6.7), at z = 10.0 / -5.0 from the collar face
- **M3 x 6 low-head cap screw (DIN 7984)** (16): plossl_retainer: plossl_retainer -> holder flange inserts (counterbore D6.5 x 2.3) | dmd_ring: DMD board -> dmd_ring bosses, from the front
- **M3 flat washer 3.2 x 7.0 x 0.5 (ISO 7089)** (8): dmd_ring: 4 under the board screw heads, 4 under the tongue screw heads
- **M3 x 12 socket-head cap screw (ISO 4762)** (5): dmd_ring: ring tongues -> wall unit (2) and arm (2) rebate-floor inserts; shim washers go under the tongues | optics_block: condenser clamp bolt (head in D6.5 counterbore), through both ears
- **ring shim 1/8 in ID x 3/16 in OD x 0.102 mm (0.004 in)** (as needed): dmd_ring: tip / tilt and DMD_SHIM stacks as needed
- **#4-40 x 1/2 in socket-head cap screw** (3): optics_block: mirror seat plate, from behind (counterbore D6.6 x 3.6)
- **dowel pin 1/8 in x 3/8 in** (2): optics_block: mirror seat: centre + outer dowel holes D3.20 x 7.5 (press fit)
- **M3 hex nut (ISO 4032 / DIN 934)** (1): optics_block: condenser clamp: hex nut trap in the right ear (AF 5.7 x 2.6 deep)
- **M3 x 10 nylon-tip set screw (only with LLG_INSERT = M3x5.7)** (2): optics_block: LLG mount: one on the D5 sleeve, one on the D9 collar
- **heat-set insert M6 x 12.7 mm ("M6 standard")** (2): trap_mount: trap clamp ear pockets D8.0 x 13.7
