// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Degree;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.util.interpolatingMap.Interpolable;
import frc.robot.util.interpolatingMap.InterpolatingDouble;
import frc.robot.util.interpolatingMap.InterpolatingTreeMap;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final double globalStatorCurrentLimit = 45;

  public static final Translation2d redHubPosition =
      new Translation2d(Inches.of(469.11), Inches.of(158.845));
  public static final Translation2d blueHubPosition =
      new Translation2d(Inches.of(182.11), Inches.of(158.845));

  public static Translation2d GetHubPosition() {
    Alliance alliance = DriverStation.getAlliance().get();

    if (alliance == Alliance.Red) {
      return redHubPosition;
    } else {
      return blueHubPosition;
    }
  }

  public enum PassingTarget {
    Left,
    Right
  }

  public static boolean shootOnTheMove = true;

  public static final double maxDrivingInputWhileShooting = 0.123;
  public static final double maxSteeringInputWhileShooting = 0.15;

  public static final int maxShotInterations = 20;
  public static final double tofTolerance = 0.005;

  /*public static final Distance leftPassingY = Inches.of(158.32 * 2.0 - 12.0 * 4.3);
  public static final Distance rightPassingY = Inches.of(0 + 12.0 * 4.3);

  public static final Distance passingXOffsetFromBack = Inches.of(12 * 3.75);*/

  public static final Distance leftPassingY = Inches.of(158.32 * 2.0 - 99);
  public static final Distance rightPassingY = Inches.of(0 + 99);

  public static final Distance passingXOffsetFromBack = Inches.of(98.36 - 12 * 1.5);

  public static Translation2d GetPassingTarget(PassingTarget passingLocation) {
    Alliance alliance = DriverStation.getAlliance().get();

    Distance backWallX =
        alliance == Alliance.Red
            ? backWallX = Inches.of(651.22).minus(passingXOffsetFromBack)
            : Inches.of(0).plus(passingXOffsetFromBack);

    switch (passingLocation) {
      case Left:
        Distance leftY = alliance == Alliance.Red ? rightPassingY : leftPassingY;

        return new Translation2d(backWallX, leftY);

      case Right:
        Distance rightY = alliance == Alliance.Red ? leftPassingY : rightPassingY;

        return new Translation2d(backWallX, rightY);

      default:
        return null;
    }
  }

  public static Distance GetBackwallX() {
    Alliance alliance = DriverStation.getAlliance().get();

    if (alliance == Alliance.Red) {
      return Inches.of(651.22);
    } else {
      return Inches.of(0);
    }
  }

  public static final InterpolatingTreeMap<InterpolatingDouble, ShotParams> passingMap =
      new InterpolatingTreeMap<>();

  static { // fake time data
    /*passingMap.put(new InterpolatingDouble(6.3), new ShotParams(2800, 30, 1.1));
    passingMap.put(new InterpolatingDouble(8.45), new ShotParams(3200, 35, 1.15));
    passingMap.put(new InterpolatingDouble(10.82), new ShotParams(3800, 40, 1.2));*/

    passingMap.put(new InterpolatingDouble(6.0), new ShotParams(2850, 43, 1.2));
    passingMap.put(new InterpolatingDouble(8.2), new ShotParams(3350, 46.5, 1.3));
    passingMap.put(new InterpolatingDouble(10.46), new ShotParams(4200, 50, 1.5));
    passingMap.put(new InterpolatingDouble(11.4), new ShotParams(5000, 51, 1.7));
    passingMap.put(new InterpolatingDouble(12.26), new ShotParams(5300, 51, 1.9));
    passingMap.put(new InterpolatingDouble(13.0), new ShotParams(5920, 51, 2));
  }

  public static final InterpolatingTreeMap<InterpolatingDouble, ShotParams> shootingMap =
      new InterpolatingTreeMap<>();

  static {
    shootingMap.put(new InterpolatingDouble(2.0), new ShotParams(2000, 17.9, 0.847));
    shootingMap.put(new InterpolatingDouble(2.5), new ShotParams(2125, 19, 0.991));
    shootingMap.put(new InterpolatingDouble(3.0), new ShotParams(2250, 23, 1.031));
    shootingMap.put(new InterpolatingDouble(3.5), new ShotParams(2450, 25, 1.156));
    shootingMap.put(new InterpolatingDouble(4.0), new ShotParams(2625, 27.5, 1.27));
    shootingMap.put(new InterpolatingDouble(4.5), new ShotParams(2725, 30, 1.378818182));
    shootingMap.put(new InterpolatingDouble(5.0), new ShotParams(2900, 32, 1.433));
    shootingMap.put(new InterpolatingDouble(5.5), new ShotParams(3150, 32, 1.4945));
    shootingMap.put(new InterpolatingDouble(6.0), new ShotParams(3350, 32, 1.581));
    shootingMap.put(
        new InterpolatingDouble(6.5), new ShotParams(3583, 32, 1.6675)); // fully extrapolated
  }

  /*public static final InterpolatingTreeMap<InterpolatingDouble, ShotParams> shooterMapOne =
      new InterpolatingTreeMap<>();

  public static final InterpolatingTreeMap<InterpolatingDouble, ShotParams> shooterMapTwo =
      new InterpolatingTreeMap<>();

  static { // must be ordered by distance
    /*shooterMap.put(new InterpolatingDouble(1.9542), new ShotParams(2525, 0.9758));
    shooterMap.put(new InterpolatingDouble(2.4542), new ShotParams(2800, 1.1442));
    shooterMap.put(new InterpolatingDouble(2.9542), new ShotParams(3000, 1.2915)); dev bot*/
  /*shooterMapOne.put(new InterpolatingDouble(1.9542), new ShotParams(2120, 1.0708));
    shooterMapOne.put(new InterpolatingDouble(2.2072), new ShotParams(2160, 0.9986));
    shooterMapOne.put(new InterpolatingDouble(2.4452), new ShotParams(2280, 1.1991));
    shooterMapOne.put(new InterpolatingDouble(2.7702), new ShotParams(2310, 1.0892));
    shooterMapOne.put(new InterpolatingDouble(2.9542), new ShotParams(2350, 1.1512));
    shooterMapOne.put(new InterpolatingDouble(3.2322), new ShotParams(2500, 1.3263));
    shooterMapOne.put(new InterpolatingDouble(3.4542), new ShotParams(2600, 1.2179));
    shooterMapOne.put(new InterpolatingDouble(3.6722), new ShotParams(2650, 1.3493));
    shooterMapOne.put(new InterpolatingDouble(3.9542), new ShotParams(2850, 1.3347));
    // shooterMap.put(new InterpolatingDouble(), new ShotParams(, ));
    shooterMapOne.put(new InterpolatingDouble(4.4542), new ShotParams(3050, 1.3680));
  }

  static {
    shooterMapOne.put(new InterpolatingDouble(4.4542), new ShotParams(3050, 1.3680));
  }*/

  public record ShotParams(double rpm, double hoodAngle, double time)
      implements Interpolable<ShotParams> {
    @Override
    public ShotParams interpolate(ShotParams endValue, double t) {
      return new ShotParams(
          MathUtil.interpolate(this.rpm, endValue.rpm, t),
          MathUtil.interpolate(this.hoodAngle, endValue.hoodAngle, t),
          MathUtil.interpolate(this.time, endValue.time, t));
    }
  }

  public static class Turret {
    public static final Angle motorAngleThreshold = Degrees.of(4);

    public static final double kTurretKP = 0.25;
    public static final double kTurretKI = 0;
    public static final double kTurretKD = 0;
    public static final double kTurretKS = 0.33;
    public static final double kTurretKV = 0;
    public static final double kTurretKA = 0;

    public static final int turretEncoder1Teeth = 10;
    public static final int turretEncoder2Teeth = 9;

    public static final int turretGearTeeth = 90;

    public static final double turretRotationOffset = 90.0;

    public static final double turretEncoderDeadband = 0.005; // 0.005

    public static final double turretMotorGearRatio = 36.0;

    public static final double turretEncoder1ZeroPosition = -0.149 + 0.5; // -0.367 + 0.5;
    public static final double turretEncoder2ZeroPosition = -0.393 + 0.5; // 0.145 + 0.5;

    public static final Angle minTurretAngle = Degrees.of(0);
    public static final Angle maxTurretAngle = Degrees.of(360);

    public static final Translation2d turretOffset =
        new Translation2d(Inches.of(-5.75), Inches.of(-6.25));

    public static final AngularVelocity turretMaxVelocity = DegreesPerSecond.of(720.0 * 6);
    public static final AngularAcceleration turretMaxAcceleration =
        DegreesPerSecondPerSecond.of(360.0 * 6);

    public static final double targetingLatencyCompensation = 0;
  }

  public final class Shooter {
    public static double shooterKP = 0.7;
    public static double shooterKI = 0;
    public static double shooterKD = 0;
    public static double shooterKS = 0.215; // 0.21; - dev bot
    public static double shooterKV = 0.113;
    public static double shooterKA = 0;

    public static AngularVelocity ShooterRPMThreshold = RPM.of(20);

    public static final AngularVelocity shooterPassingVelocity = RPM.of(2800);
  }

  public final class Hood {
    public static double hoodKP = 0.15;
    public static double hoodKI = 0;
    public static double hoodKD = 0;
    public static double hoodKS = 0;
    public static double hoodKV = 0;
    public static double hoodKA = 0;

    public static double hoodKG = 0.12;

    public static final double outputToMotorGearRatio = 10.0 * (36.0 / 24.0) * (120.0 / 15.0);

    public static final Angle minAngle = Degree.of(17.9);
    public static final Angle maxAngle = Degree.of(51.8); // 51.8

    public static final Angle hoodAngleThreshold = Degrees.of(0.5);

    public static final Angle passingAngle = Degrees.of(35);

    public static final Angle zoneOneHoodAngle = minAngle;
    public static final Angle zoneTwoHoodAngle = Degrees.of(45); // need a real number here
  }

  public static class Kicker {
    public static AngularVelocity kKickerVelocity = RPM.of(-2500);
    public static AngularVelocity kickerRPMThreshold = RPM.of(50);
    public static final double kKickerKP = 0;
    public static final double kKickerKI = 0;
    public static final double kKickerKD = 0;
    public static final double kKickerKS = 0;
    public static final double kKickerKV = 0.123;
    public static final double kKickerKA = 0;
  }

  public static class Spindexer {
    public static AngularVelocity kSpindexerVelocity = RPM.of(3000);
    public static final double kSpindexerKP = 0;
    public static final double kSpindexerKI = 0;
    public static final double kSpindexerKD = 0;
    public static final double kSpindexerKS = 0;
    public static final double kSpindexerKV = 0.117;
    public static final double kSpindexerKA = 0;
  }

  public static class Intake {
    public static final double kDeployKP = 0.8;
    public static final double kDeployKI = 0;
    public static final double kDeployKD = 0;
    public static final double kDeployKS = 0;
    public static final double kDeployKV = 0;
    public static final double kDeployKA = 0;

    public static final double kIntakeKP = 0.8;
    public static final double kIntakeKI = 0;
    public static final double kIntakeKD = 0;
    public static final double kIntakeKS = 0;
    public static final double kIntakeKV = 0.0965;
    public static final double kIntakeKA = 0;
    public static double kDeployEncoderZeroPosition = 0.367; // -0.0075; - dev
    public static double kDeployEncoderToMotorEncoder =
        (48.0 / 14.0) * (60.0 / 16.0) * (34.0 / 12.0); // (60.0 / 12.0) * (36.0 / 22.0); - dev
    public static double kDeployMotorAccuracy = 0.1;
    public static double kDeployMotorUpPos = 0;
    public static double kDeployMotorDownPos = -7.8;
    public static double kIntakeMotorSpeed = 7000;
    public static double kRollerMotorStatorLimit =
        35; ////////// change ™™™¢∞¢∞£™£™∞¢£™™¢£¶§∞£•§∞¢§∞¥©˙π¶¥©©∂®§

    // Sim
    public static final Distance simIntakeWidth = Inches.of(27.5);
    public static final Distance simIntakeExtension = Inches.of(4);
    public static final int simIntakeCapacity = 60;
  }
}
