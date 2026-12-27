# Vision-Guided Colour Sorting with a UR5e Arm (Webots)

A UR5e arm with a 3-finger Robotiq gripper sorts red, green and blue blocks from a
conveyor belt into matching crates. Blocks arrive at **different positions across the
belt**, and a wrist camera finds each one so the arm can line up before picking
(**visual servoing**), instead of always grabbing at one fixed spot.

**Demo video:** [project5_vision_sorting.mp4](project5_vision_sorting.mp4)

## Before vs after

| | Original version | This version |
|---|---|---|
| Where blocks arrive | always the same spot (x = 0.55) | anywhere across the belt, up to 7 cm off-centre |
| What the camera does | tells the colour | tells the colour **and where** the block is |
| Where the arm picks | hard-coded `PICK = (0.55, 0.02)` | wherever the camera finds the block |
| Calibration | none | measured automatically on the first block |
| Descent | one big joint move | straight down in 2 cm steps |
| After a missed grab | retries at the same spot | goes back up, looks again, then retries |
| Holding check | any finger touching | at least two fingers touching |

## How it works

**1. See the block.** The 64 × 64 wrist camera image is turned into a colour mask per
colour (a pixel is red if `r > 100` and clearly more red than green and blue). The mask
is split into separate blobs, one per block, and the block's centre is the average of
its pixels.

**2. Calibrate (first block only).** The first block arrives centred. The arm records
where it appears in the image (`TARGET_PIXEL` = "lined up"), then moves 4 cm in x and
4 cm in y and measures how far the block moves in the image. Those shifts form the
**image Jacobian** `J` (pixels moved per metre of arm motion). No camera maths needed:
the robot measures it.

**3. Servo.** For every block, a P controller in pixels:

```
error = TARGET_PIXEL − block centre
move  = error projected onto J's x column       # metres along the belt
arm  += move                                    # repeat until error < 2 px
```

The stopper fixes the block's position across the belt, so only the position along
the belt is searched. Any error the x motion can't explain means the block isn't at
the stopper (e.g. it fell off), so it is ignored.

**4. Pick and sort.** The arm goes straight down in 2 cm steps (one big joint move
would swing the gripper sideways into the block), grips, checks that at least two
fingers are touching, lifts straight up and drops the block in its crate. After a
missed grab it goes back up and looks again before retrying.

## Results (test run)

| Block | Real offset | Camera found | Result |
|---|---|---|---|
| red 1 | 0 cm | 0 cm (calibration) | sorted |
| blue 1 | −6 cm | −5.0 cm | sorted |
| green 1 | +6 cm | +5.0 cm | sorted |
| red 2 | +5 cm | +5.0 cm | grabbed on the 2nd try, then slipped while carrying |
| green 2 | −7 cm | −7.1 cm | sorted |
| blue 2 | +7 cm | +7.0 cm | grab missed and tipped the block over |

The camera located every block to within about 1 cm. Failures came from the grasp,
not from vision. After this run I added a check that at least two fingers are
touching before a block is carried, so a barely-held block is retried instead of
dropped.

## An experiment that didn't help (and what it showed)

I suspected the far-side misses came from the camera seeing those blocks at an angle,
so I added a second, closer look from 15 cm up before grabbing (**coarse-to-fine**
servoing). The closer look worked: it corrected blue 1 from −5.0 to −6.0 cm, its true
position. But the far-side block was still missed with the arm lined up exactly, and
each miss pushed it further along the belt. So the problem isn't where the camera
thinks the block is: it's the **grasp**. Even at the centre one finger never touches
the block (`[0.9, 0.70, 0.72]`), so the grip is lopsided, and on the far side it fails.
I kept the simpler single-look version.

## What I learned

- Turning a camera image into colour masks and object centres
- Eye-in-hand calibration by experiment: measuring the image Jacobian instead of
  modelling the camera
- Visual servoing as a P controller in pixel space
- Joint-space moves curve through space; small vertical steps give a straight path
  (a simple version of Cartesian path planning)
- Debugging from logs: a far-away red crate and neighbouring blocks confused early
  versions, fixed with a region of interest and blob tracking

## Future work

- Find the gripper's true grasp centre (calibrate it, not just the camera), so all
  three fingers close evenly
- Recover tipped-over blocks
- Rebuild in ROS 2 with MoveIt 2 and camera topics

## Project structure

```
05-ur5e-vision-sorting/
├── README.md
├── project5_vision_sorting.mp4         # demo video
├── controllers/colour_sorter/
│   └── colour_sorter.py                # vision-guided sorting controller
└── worlds/
    └── colour_sorting.wbt              # UR5e cell, blocks at different positions
```

## Run it

1. Open `worlds/colour_sorting.wbt` in Webots (R2025a or newer). Needs `numpy`.
2. Press **Play**. The console shows the calibration, then each block's servo steps.
3. After one run you can paste the printed `TARGET_PIXEL` and `J` into the settings to
   skip calibration.
