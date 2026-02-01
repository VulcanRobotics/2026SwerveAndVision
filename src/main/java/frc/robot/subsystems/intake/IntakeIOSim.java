package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Meters;

import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;
import org.littletonrobotics.junction.Logger;

public class IntakeIOSim implements IntakeIO {

  private final IntakeSimulation intakeSimulation;

  public IntakeIOSim(AbstractDriveTrainSimulation driveTrain) {
    // Here, create the intake simulation with respect to the intake on your real robot
    this.intakeSimulation =
        IntakeSimulation.InTheFrameIntake(
            // Specify the type of game pieces that the intake can collect
            "Fuel",
            // Specify the drivetrain to which this intake is attached
            driveTrain,
            // Specify width of the intake
            Meters.of(0.7),
            // The intake is mounted on the back side of the chassis
            IntakeSimulation.IntakeSide.FRONT,
            // The intake can hold up to 1 note
            25);

    this.intakeSimulation.addGamePieceToIntake();
    this.intakeSimulation.addGamePieceToIntake();
    this.intakeSimulation.addGamePieceToIntake();
    this.intakeSimulation.addGamePieceToIntake();
    this.intakeSimulation.addGamePieceToIntake();
    this.intakeSimulation.addGamePieceToIntake();
    this.intakeSimulation.addGamePieceToIntake();
    this.intakeSimulation.addGamePieceToIntake();
  }

  @Override // Defined by IntakeIO
  public void startIntake() {
    intakeSimulation
        .startIntake(); // Extends the intake out from the chassis frame and starts detecting
    // contacts with
  }

  @Override // Defined by IntakeIO
  public void stopIntake() {
    intakeSimulation.stopIntake(); // Retracts the intake back into the chassis frame
  }

  @Override // Defined by IntakeIO
  public int fuelInIntake() {
    return intakeSimulation.getGamePiecesAmount(); // True if there is a game piece in the intake
  }

  @Override // Defined by IntakeIO
  public void removeFuelFromIntake() {
    // System.out.println("IntakeIOSim: removeFuelFromIntake()");
    // Logger.recordOutput("Debug/intake", "removeFuel: " + intakeSimulation.getGamePiecesAmount());
    intakeSimulation.obtainGamePieceFromIntake(); // Removes a game piece from the intake
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    int numFuel = intakeSimulation.getGamePiecesAmount();
    inputs.numberOfPieces = numFuel;
    Logger.recordOutput("Intake/Fuel", numFuel);
  }
}
