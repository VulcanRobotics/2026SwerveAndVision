package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
  @AutoLog
  public static class IntakeIOInputs {
    public boolean isRunning = false;
    public int numberOfPieces = 8;
  }

  public default void startIntake() {}

  public default void updateInputs(IntakeIOInputs inputs) {}

  public default void stopIntake() {}

  public default int fuelInIntake() {
    return 0;
  }

  public void removeFuelFromIntake();
}
