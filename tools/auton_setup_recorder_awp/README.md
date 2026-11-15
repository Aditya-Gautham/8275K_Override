# JIA_setup: Solo AWP setup aligner (slot 1)

A copy of Enoch's slot-8 aligner (`../auton_setup_recorder`, see its README for
how the display and tolerances work) with our setup numbers:

| | Slot 8 (Enoch) | Slot 1 (this, JIA_setup) |
| --- | --- | --- |
| Reference spot: put the tracking center here, nose facing -Y, then start | (-6.25, -16, 180 deg) | (6.25, -16, 180 deg) |
| Target: the auton's start pose | Elims Opener (-6.55, -14, 139.32 deg), front 158 mm | Solo AWP (7.8, -14.5, 215 deg), no front check |

Same flow: start the program with the robot still on the reference, push it
until X, Y and heading are green for 0.5 s (within 0.25 in and 0.5 deg here, tighter than slot 8), leave it, switch to the match
program. The front row says "not checked" because no front distance has been
recorded for this setup; record one and set `frontMm` in `include/alignment.hpp`
to add it. Edit the target in that file if the Solo AWP `startPose()` changes;
the test here fails if they disagree.

```sh
make -C tools/auton_setup_recorder_awp -j4
pros upload --project tools/auton_setup_recorder_awp --slot 1 --after run
```
