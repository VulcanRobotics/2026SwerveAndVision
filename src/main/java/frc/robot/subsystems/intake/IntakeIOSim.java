package frc.robot.subsystems.intake;

import org.ironmaple.simulation.IntakeSimulation;

public class IntakeIOSim implements IntakeIO {
  double intakeMotorSpeed = 0.0;
  double deployMotorPostion = 0.0;
  private IntakeSimulation intakeSimulation;

  @Override
  public void SetDeployMotorPosition(double position) {
    deployMotorPostion = position;
  }

  @Override
  public void SetIntakeMotorSpeed(double speed) {
    intakeMotorSpeed = speed;
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.intakeMotorSpeed = intakeMotorSpeed;
    inputs.deployMotorPostion = deployMotorPostion;

    inputs.numFuel = intakeSimulation.getGamePiecesAmount();
  }
}
