# Measurements the code needs from the robot and the field

What to measure, where from, and which number in the code it feeds. Fill in the "Measured"
column as the team reports values; an empty cell means the code is still running on an
assumption. Inches unless it says otherwise.

**Reference point for everything on the robot:** the robot's centre, meaning the point the
Pinpoint tracks. That should be the middle of the drivetrain (where the diagonals between the
four wheels cross). If the pod offsets in `pedroPathing/Constants.java` were measured from
somewhere else, that place is the reference instead: ask the team.

**Directions on the robot:** looking down on it; "forward" is the way the turret points at its
zero; "left" is the robot's left.

## 1. Turret pivot offset (matters most for aim away from the start side)

From the robot's centre to the turret's centre of rotation (the vertical line through the
middle of the turret bearing).

| What | Sign | Code | Measured |
|---|---|---|---|
| Forward of the centre of rotation | + forward, - back | `MainTeleOp.TURRET_AXIS_OFFSET_FWD_IN` | **-1.75** (1.75 in behind the centre of rotation; 4 in behind the middle of the frame; team, 2026-11-29) |
| Left of the centre | + left, - right | `MainTeleOp.TURRET_AXIS_OFFSET_LEFT_IN` | not given (code: 0) |

## 2. Turret angle against the driver screen

Start with the turret exactly straight ahead (the "Turret" line reads 0). Turn it to each
angle below, lined up by eye or with a square against the chassis, and write down what the
screen reads. A reading that is off in proportion to the angle means the ticks-per-degree
(`MainTeleOp.TURRET_TICKS_PER_DEGREE`, built from a 2.75:1 turret drive) is wrong.

| Real angle | Screen should read | Measured |
|---|---|---|
| 90 deg left (counter-clockwise from above) | 90 | |
| 180 deg (straight back) | 180 or -180 | |
| 90 deg right | -90 | |

## 3. The HIVE on the team's own field

From the inside faces of the walls. Code values are for red on a 141.5 in field
(`TurretTracker.HIVE_X_RED_IN`, `OPENING_FROM_PIVOT_IN`, `FIELD_SIZE_IN`).

| What | Code | Measured |
|---|---|---|
| Red wall to the centre line of the red HIVE | 58.0 | |
| Audience wall to the HIVE's pivot line | 70.75 | |
| Audience wall to the lower lip of the audience CELL's opening, when it is up | 51.5 | |
| Far wall to the lower lip of the far CELL's opening, when it is up | 51.5 | |
| Wall to wall, across and along | 141.5 | |
| Tiles up to the opening's lower lip | 53.5 | |

(The aim point is 1.9 in inside the lip: 53.4 from the audience wall, 88.1 for the far CELL.)

## 4. Robot outline and start position

| What | Code | Measured |
|---|---|---|
| Robot length and width | 18 x 18 (`MainTeleOp.ROBOT_LENGTH_IN` / `ROBOT_WIDTH_IN`) | 18 in in all three dimensions (team, 2026-11-29) |
| Middle of the frame ahead of the centre of rotation | `MainTeleOp.FRAME_MIDDLE_AHEAD_IN` = 2.25 | 2.25 (= 4 - 1.75 from the two turret figures, 2026-11-29). So front face 11.25, back face 6.75 from the tracked point |
| Centre of rotation to the left and right faces | 9 each (assumed centred side to side) | |
| Start position of the centre of rotation: from the red wall, from the audience wall | 31.3, 6.75 (`YessingAuto.START_X` / `START_Y`) | 31.3, 6.75 (team, 2026-11-29: back on the audience wall, tracked point 6.75 in from the back face; 8.9 was the middle of the frame) |
| Start heading | 90 deg, facing the far wall | |

Note: `YessingAuto.ROBOT_HALF_LENGTH_IN` / `ROBOT_HALF_WIDTH_IN` are still 8.0 (they keep the
AUTO's poses off the walls). Not changed, because it would move the tuned AUTO route.

## 5. Limelight on the turret

| What | Code (`MainTeleOp`) | Measured |
|---|---|---|
| Lens ahead of the turret's pivot | `CAMERA_FWD_IN` = 3.70 | |
| Lens sideways from the turret's centre line | 0 (assumed) | |
| Lens height above the tiles | `CAMERA_HEIGHT_IN` = 12.9 | |
| Upward tilt | `CAMERA_PITCH_DEG` = 20 | |
| Looks exactly along the line the ball leaves on? | assumed yes | |

## 6. Odometry check (Pinpoint)

| Test | What to write down | Expect | Measured |
|---|---|---|---|
| Push straight forward along a tape for 96 in | Change in the "Field pose" on the screen | 96 | |
| Push straight sideways for 96 in | Change in the "Field pose" | 96 | |
| Spin 10 full turns on the spot | How far x and y end from where they started | under about 1 in | |

A wrong distance means the pod scale; x/y wandering during the spin means the pod offsets in
`pedroPathing/Constants.java` (`forwardPodY` 12 mm, `strafePodX` -90 mm).

### Pod offsets: how to measure them

Both are measured from the robot's centre (the reference point at the top of this file) to
the middle of each pod's wheel, looking down, in **millimetres**
(`pedroPathing/Constants.java`, `localizerConstants`).

| Constant | Which pod | Measure | Sign | Code | Measured |
|---|---|---|---|---|---|
| `forwardPodY` | The pod whose wheel rolls front-to-back (it measures forward travel) | How far it sits to the SIDE of the centre | left +, right - | -120.65 | **4 3/4 in right** = -120.65 mm (team, 2026-11-29; was 12) |
| `strafePodX` | The pod whose wheel rolls side-to-side (it measures sideways travel) | How far it sits AHEAD of the centre | forward +, back - | -101.6 | **4 in behind** = -101.6 mm (team, 2026-11-29; was -90) |

Only that one distance matters for each pod: how far forward the forward pod is, or how far
sideways the strafe pod is, makes no difference.

Then check, with the robot at heading 0 on the driver screen: pushing it forward must make x
go up, and pushing it to its left must make y go up. If one goes the wrong way, flip that
pod's `EncoderDirection` (both are `REVERSED` now). Finish with the 10-turn spin above.

Also confirm the pod type: the code says `goBILDA_4_BAR_POD`. Swingarm pods need
`goBILDA_SWINGARM_POD`, or every distance reads about 1.5x wrong.

## 7. The shot (lowest priority: only the fallback RPM formula uses it)

| What | Code (`MainTeleOp`) | Measured |
|---|---|---|
| Height of the ball's centre where it leaves the wheel | `SHOT_EXIT_HEIGHT_IN` = 16 | |
| Angle it leaves at, above level | `SHOT_ANGLE_DEG` = 55 | |

## Tuning numbers that came from the team's own shots (for reference)

- AUTO RPM (`MainTeleOp.RPM_POINTS`), from the team's test log of 2026-11-29 (92 volleys,
  six tiles along the audience wall, red, MANUAL RPM): (59.1, 7.3) 2210, (82.0, 7.3) 2260,
  (31.3, 6.7) 2290, (102.9, 9.0) 2365, (13.7, 7.0) 2395 or more, (125.2, 5 to 9) 2555 to 2600
  (the RPM where misses change from under to over; one line, about 10 RPM per inch).
  Distance is from the turret pivot, taking the robot as facing the far wall: the heading was
  not logged. Still wanted: a straight-on shot from 30 to 45 in, 2400 / 2425 at tile 1 (no "over" was
  ever seen there), shots at 55 to 65 in from away from the audience wall, the far CELL,
  which ball of the four missed, and tile 6 again after a wall
  re-locate (its y read 4.1 and 5.1, which a robot 6.75 in deep cannot reach: odometry had
  drifted by then).
- 2026-11-30: with that table shots went short in the TeleOp and the AUTO. Refitted to the
  RPM that scored most in the same log: 47.8 in 2230, 53.2 in 2295, 55.3 in 2315, 65.4 in
  2390, 83 in 2575. If still short, the log no longer matches the robot: new points wanted,
  first from the AUTO's two spots (the start, and (32.3, 130.8) at the far CELL).
- Tile 6 only: the team trimmed 3.5 then 4 deg LEFT (1/4, 1/4, 3/4). Not put in the code.
- Aim trim: none, on either side (removed 2026-11-29 once the pod offsets, turret pivot and
  start pose were measured).
- Extra RPM with the turret turned backward: none (removed 2026-11-29, it made shots worse).
