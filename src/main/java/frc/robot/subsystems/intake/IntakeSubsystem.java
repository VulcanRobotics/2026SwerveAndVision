package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSubsystem extends SubsystemBase {
  IntakeIO io;
  private final IntakeIOInputsAutoLogged intakeInputs = new IntakeIOInputsAutoLogged();
  private boolean startOfMatch = true; // Hack for starting with a coral in the intake

  public IntakeSubsystem(
      IntakeIO newIo) { // this is the constructor for the elevator subsystem, it's where we set
    // everything up
    io = newIo;

    startIntake();
  }

  public void startIntake() {
    io.startIntake();
  }

  @Override
  public void periodic() {
    io.updateInputs(intakeInputs);
  }

  public void stopIntake() {
    io.stopIntake();
  }

  public int fuelInIntake() {
    if (startOfMatch) {
      startOfMatch = false;
      return 8;
    } else {
      return io.fuelInIntake();
    }
  }

  public void removeFuelFromIntake() {
    // System.out.println("IntakeSubsystem: removeFuelFromIntake()");

    io.removeFuelFromIntake();
    // Logger.recordOutput("Intake/Fuel", io.fuelInIntake());
  }
}
