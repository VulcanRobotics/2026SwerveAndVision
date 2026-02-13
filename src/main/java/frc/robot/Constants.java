// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.Angle;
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

  public static class Turret {
    public static final Angle motorAngleThreshold = Degrees.of(0.01);

    public static final double kTurretKP = 0;
    public static final double kTurretKI = 0;
    public static final double kTurretKD = 0;
    public static final double kTurretKS = 0;
    public static final double kTurretKV = 0;
    public static final double kTurretKA = 0;

    public static final int turretEncoder1Teeth = 10;
    public static final int turretEncoder2Teeth = 9;

    public static final int turretGearTeeth = 90;

    public static final double turretEncoderDeadband = 0.000001;

    public static final double turretEncoder1ZeroPosition = 0;
    public static final double turretEncoder2ZeroPosition = 0;
  }
}
