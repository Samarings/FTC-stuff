# Cheetahs 25920 — BIOBUZZ FTC SDK 12.0.0

This project is based on the FTC 12.0 template bundled with the user's source archive.

## Dependencies
- FTC SDK: **12.0.0** (all 8 official FTC Maven modules)
- Pedro Pathing FTC: **2.1.2**
- Pedro Pathing Telemetry: **1.0.0**
- FullPanels: **1.0.18**
- Android Gradle Plugin: **8.13.2** (bundled FTC 12 template)
- Gradle wrapper: **9.1.0** (bundled FTC 12 template)
- compileSdk: **34** to preserve Pedro requirements
- `repo.dairy.foundation/releases` and `mymaven.bylazar.com/releases` are configured for Panels dependencies.

## Current robot code included (unchanged)
- `biobuzz/teleop/MainTeleOp.java`: latest calibrated shovel/stoppers, REV turret, PIDF, Limelight auto RPM and gamepads.
- `biobuzz/teleop/ShooterPidfTuner.java`: latest G1-only tuner with Limelight AUTO/MANUAL RPM and user PIDF defaults.
- `biobuzz/teleop/ServoCalibration.java`: tied-shovel servo calibration.
- `pedroPathing/Constants.java`, `pedroPathing/Tuning.java`: preserved from user's previous working simplified project.
- FTC 12 controller and resources from the user's uploaded FTC 12 template.

## Install
1. Unzip project. Open this **whole** folder in Android Studio.
2. Choose a Gradle-compatible JDK (JDK 17 recommended), let Gradle download dependencies and sync.
3. `Build > Make Project`. Resolve any source API differences between Pedro 2.0.x tuning files and 2.1.2.
4. Deploy to Control Hub and verify drive, turret encoder sign, servo endpoints, shooter and Limelight before a match.

## Critical validation status
The ZIP archive, Java structural checks, dependencies, and project organization have been verified.
**Not compiled or hardware tested**: Android SDK/Gradle distributions and Maven artifacts aren't installed in this runtime.
Pedro's Constants and Tuning sources are carried forward without source migration; compiler adjustments may be needed for Pedro 2.1.2.
Pinpoint offsets in Pedro Constants remain at their original values and require robot-specific calibration.

This is a downloadable local repository; it has not been pushed to a remote GitHub repository.
