package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {

  @AutoLog
  public static class IntakeIOInputs {
    public double intakeMotorSpeed = 0.0;
    public double deployMotorPostion = 0.0;
    public int numFuel = 0;
  }

  public default boolean SetDeployMotorPosition(double position) {
    return false;
  }

  public default void SetIntakeMotorSpeed(double speed) {}

  public default void updateInputs(IntakeIOInputs inputs) {}
}
