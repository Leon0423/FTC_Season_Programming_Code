# Gear Ratio 1 Swerve Testing Guide

## Panels / Graph

1. Deploy the robot code.
2. Connect the computer to the robot Wi-Fi.
3. Open `http://192.168.43.1:8001`.
4. Run `Swerve_TeleOp` or `Swerve Encoder Reader`.
5. In Panels Graph, select useful series:
   - `FL.angle.currentDeg`, `FL.angle.targetDeg`, `FL.turn.errorDeg`, `FL.turn.output`
   - Repeat for `FR`, `BL`, `BR`
   - `*.encoder.voltage`
   - `*.drive.output`, `*.drive.velocityMps`
   - `*.state`, `*.samples.invalid`
   - `loop.ms`, `loop.hz`, `imu.headingDeg`

`SwerveTuning` is marked configurable for Panels. Start conservative and change one value at a time.

## Step 0: Manual continuous-input and fault test

Run `Swerve_TeleOp` with the drive wheels lifted first. Keep the translation
and rotation multipliers low, then hold each input for several seconds and
change directly to the next one:

1. forward, reverse, strafe left, strafe right;
2. rotate counter-clockwise and clockwise;
3. forward + strafe, forward + rotation, then strafe + rotation;
4. all three axes together, then release all sticks;
5. toggle field/robot-oriented mode and repeat the same sequence.

Expected behavior:

- each transition remains finite and the slew limiters prevent a one-loop
  command jump;
- releasing the sticks holds each module's current angle; enable the explicit
  X-lock option when an X pose is desired;
- mixed translation + rotation keeps all four wheel speeds within the
  configured maximum after equal scaling;
- a single bad analog sample is rejected, while three consecutive bad samples
  put that module in `FAULT` and stop the complete drivetrain;
- after the encoder returns, three consecutive valid samples are required
  before drive output is enabled again. The first valid recovery sample creates
  a new angle anchor, so it is not compared with the stale angle.

Use the displayed `state`, `bad`, and `drive` fields to verify these transitions.
This is a manual sensor test: the Robot Controller cannot inject an analog
voltage in software, so deliberately wiggle or disconnect one encoder signal
only while the robot is lifted and supervised.

## Step 1: Math And Encoder Sanity

Run `Swerve Kinematics Self Test`.

Check:
- Forward: all module angles near `0 deg`, equal speed.
- Strafe: all module angles near `+/-90 deg`, equal speed.
- Rotate: wheel angles form a rotation pattern around the robot.
- `angleDifferenceRad(-178, 178)` should show about `+4 deg`.
- `angleDifferenceRad(178, -178)` should show about `-4 deg`.

Then run `Swerve Encoder Reader`.

Check:
- Each module state becomes `OK`.
- Voltage stays inside each encoder's configured min/max range.
- Slowly crossing 0/360 degrees does not create FAULT.
- No drive or turning output is commanded in this reader.

Before driving, run `Swerve Analog Min Max Tuner` and rotate every module by hand
through several full turns. Copy each module's captured `min` and `max` into its
own `DriveConstants.k...AnalogMinVolts` and `k...AnalogMaxVolts` fields, then
redeploy. The runtime angle conversion uses these four ranges independently.

The encoder reader, direction, gear-ratio, offset, turning-PID, and AutoTune
diagnostics do not use heading. They intentionally construct
`SwerveSubsystem(hardwareMap, false)`, so an IMU configuration is not required
to test those module paths. `Swerve_TeleOp` and field-oriented driving still
require the configured Control Hub IMU.

## Step 2: Gear Ratio And Offset Calibration

Run `Swerve Gear Ratio 1 Verifier`.

Rotate one module by hand through one full physical steering revolution.

Expected:
- Displayed delta should be close to `+/-360 deg`.
- If it is not close, stop and verify the mechanical gear ratio before driving.

Run `Swerve Auto Set Offset`.

Procedure:
- Physically point all four wheels straight forward.
- Press `A` once to save offsets.
- Restart the OpMode.
- Confirm calibrated angles are near `0 deg`.

## Step 3: Turning PID

Run `Swerve_TeleOp` with the robot lifted or drive wheels safely unloaded.

Use Panels Graph:
- Compare `*.angle.currentDeg` and `*.angle.targetDeg`.
- Watch `*.turn.errorDeg` and `*.turn.output`.
- Watch `*.state` and `*.samples.invalid`.

Tune in `SwerveTuning`:
- Increase `turnP` until the wheel reaches target quickly.
- If it oscillates, reduce `turnP`.
- Keep `turnI` at `0` at first.
- Add small `turnD` only if there is overshoot after `turnP` feels close.
- Keep `turnInitMaxOutput` conservative so init alignment is gentle.

## Step 4: Driving Direction And Field-Oriented Control

Keep speed multipliers low at first.

Check:
- Push left stick forward: robot moves forward.
- Push left stick sideways: robot strafes sideways.
- Push right stick X: robot rotates.
- Press `A`: heading resets.
- Press left bumper: toggles field-oriented / robot-oriented.
- Stop the drive, then press `B`: reloads saved offsets; the next voltage-valid sample becomes the new angle anchor without spike rejection. Pressing `B` while moving is ignored.

If motion is wrong:
- If one wheel drives backward, change that module's drive reversal in `Constants`.
- If one wheel turns the wrong way, change that module's CRServo reversal.
- If angle increases opposite expected direction, change that module's analog encoder reversal.
- If all field-oriented motion is rotated or mirrored, check IMU orientation constants first.

## Step 5: Pinpoint Localization And Autonomous

1. Configure the GoBilda Pinpoint device as `pinpoint` in the Robot Controller.
2. Measure the X pod sideways offset and Y pod forward/back offset from the
   tracking point. Enter them in `Constants.PinpointConstants` in millimetres.
3. Run `Pinpoint Localization Test` while pushing the robot by hand:
   - forward motion must increase `+X`;
   - left motion must increase `+Y`;
   - counter-clockwise rotation must increase heading.
4. Correct `kForwardEncoderReversed`, `kStrafeEncoderReversed`, or
   `kYawScalar` only after checking the mechanical installation.
5. Use `Swerve Pinpoint Path Demo` at low speed with the robot lifted first,
   then repeat on the floor after the pose and module directions are correct.

The native path classes live under `pathing/`. A path can be assembled with
`PathSequence.line(...)`, `bezier(...)`, heading interpolation, velocity limits,
and named distance events. The offline editor is
`tools/swerve-path-editor/index.html`; its Java output uses metres and radians.
