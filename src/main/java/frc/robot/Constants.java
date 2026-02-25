// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.RobotBase;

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

  public final class Shooter {
    public static double shooterKP = 0;
    public static double shooterKI = 0;
    public static double shooterKD = 0;
    public static double shooterKS = 0.21;
    public static double shooterKV = 0.113;
    public static double shooterKA = 0;
  }

  public final class Hood {
    public static double hoodKP = 0.8;
    public static double hoodKI = 0;
    public static double hoodKD = 0;
    public static double hoodKS = 0;
    public static double hoodKV = 0;
    public static double hoodKA = 0;
    public static final double gearRatio = 36.0 / 16.0;
    public static final double lowDegree = 0;
    public static final double maxDegree = 20;
    public static final double lowRotations = 0.28564453125;
    public static final double maxRotations = 1.142578125;
    public static final double hoodSpeed = 1;
    public static final double kMinHoodPos = 0.28564453125;
    public static final double kMaxHoodPos = 1.142578125;
  }

  public static class Kicker {
    public static AngularVelocity kKickerVelocity = RPM.of(-300);
    public static double kKickerVelocityThreshold = 0;
    public static final double kKickerKP = 0;
    public static final double kKickerKI = 0;
    public static final double kKickerKD = 0;
    public static final double kKickerKS = 0;
    public static final double kKickerKV = 1.1;
    public static final double kKickerKA = 0;
  }

  public static class Spindexer {
    public static AngularVelocity kSpindexerVelocity = RPM.of(300);
    public static final double kSpindexerKP = 0;
    public static final double kSpindexerKI = 0;
    public static final double kSpindexerKD = 0;
    public static final double kSpindexerKS = 0;
    public static final double kSpindexerKV = 1.14;
    public static final double kSpindexerKA = 0;
  }

  public static class Intake {
    public static final double kDeployKP = 0.8;
    public static final double kDeployKI = 0;
    public static final double kDeployKD = 0;
    public static final double kDeployKS = 0;
    public static final double kDeployKV = 0;
    public static final double kDeployKA = 0;
    public static double kDeployEncoderZeroPosition = -0.0075;
    public static double kDeployEncoderToMotorEncoder = (60.0 / 12.0) * (36.0 / 22.0);
    public static double kDeployMotorAccuracy = 0.1;
    public static double kDeployMotorUpPos = 0;
    public static double kDeployMotorDownPos = 2.30;
    public static double kIntakeMotorSpeed = 1;

    // Sim
    public static final Distance simIntakeWidth = Inches.of(27.5);
    public static final Distance simIntakeExtension = Inches.of(4);
    public static final int simIntakeCapacity = 60;
  }
}
