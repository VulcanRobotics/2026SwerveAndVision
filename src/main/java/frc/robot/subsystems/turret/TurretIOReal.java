package frc.robot.subsystems.turret;

import static edu.wpi.first.units.Units.Degree;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class TurretIOReal implements TurretIO {
  private TalonFX turretMotor = new TalonFX(14);

  private TalonFXConfiguration turretMotorConfig = new TalonFXConfiguration();

  private CANcoder turretEncoder1 = new CANcoder(7, "RoboRio");
  private CANcoder turretEncoder2 = new CANcoder(8, "RoboRio");

  private Angle targetTurretAngle;

  private Constraints trapezoidConstraints = new Constraints(30, 10);
  private ProfiledPIDController turretController =
      new ProfiledPIDController(
          turretKP.get(), turretKI.get(), turretKD.get(), trapezoidConstraints);

  public TurretIOReal() {
    /*var slot0Configs = turretMotorConfig.Slot0;
    slot0Configs.kP = turretKP.get();
    slot0Configs.kI = turretKI.get();
    slot0Configs.kD = turretKD.get();
    slot0Configs.kS = turretKS.get();
    slot0Configs.kV = turretKV.get();
    slot0Configs.kA = turretKA.get();*/

    // turretMotor.getConfigurator().apply(turretMotorConfig);

    turretController.enableContinuousInput(0, 360);
  }

  @Override
  public boolean SetTurretAngle(Angle angle) {

    boolean reachedTarget =
        angle.minus(GetTurretAngle()).abs(Degrees)
            <= Constants.Turret.motorAngleThreshold.in(Degrees);

    if (reachedTarget) {
      return true;
    }

    double pidVoltage = turretController.calculate(GetTurretAngle().in(Degrees), angle.in(Degrees));

    turretMotor.setVoltage(pidVoltage);

    targetTurretAngle = angle;

    return false;
  }

  @Override
  public Angle GetTurretAngle() {

    double e1Rot =
        ((turretEncoder1.getAbsolutePosition().getValueAsDouble() + 0.5)
                - Constants.Turret.turretEncoder1ZeroPosition
                + 1)
            % 1; // right now this just converts the -0.5 to 0.5 to 0 to 1
    double e2Rot =
        ((turretEncoder2.getAbsolutePosition().getValueAsDouble() + 0.5)
                - Constants.Turret.turretEncoder2ZeroPosition
                + 1)
            % 1; // the modulo is used to handle wrapping around when the offset is added so the
    // range is kept from 0-1

    double[] possibleRots1 =
        new double
            [Math.max(Constants.Turret.turretEncoder1Teeth, Constants.Turret.turretEncoder2Teeth)];
    double[] possibleRots2 = new double[possibleRots1.length];

    for (int i = 0; i < possibleRots1.length; i++) { // populate arrays
      possibleRots1[i] =
          (i + e1Rot)
              * ((double) Constants.Turret.turretEncoder1Teeth / Constants.Turret.turretGearTeeth);
      possibleRots2[i] =
          (i + e2Rot)
              * ((double) Constants.Turret.turretEncoder2Teeth / Constants.Turret.turretGearTeeth);
    }

    double foundRot = -99999; // placeholder

    for (int i = 0; i < possibleRots1.length; i++) { // find the value present in both arrays
      for (int j = 0; j < possibleRots2.length; j++) {
        if (Math.abs(possibleRots1[i] - possibleRots2[j])
            <= Constants.Turret.turretEncoderDeadband) {
          foundRot = possibleRots1[i];
          break;
        }
      }
    }

    if (foundRot != -99999) {
      return Degrees.of(foundRot * 360);
    } else {
      return Degree.of(-1);
    }
  }

  @Override
  public void SetTurretMotorSpeed(double speed) {
    turretMotor.set(0);
  }

  @Override
  public void ApplyPID() {
    turretController.setPID(turretKP.get(), turretKI.get(), turretKD.get());

    System.out.println(turretKP.get());
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    inputs.targetTurretAngle = targetTurretAngle;
    inputs.currentTurretAngle = GetTurretAngle();

    SmartDashboard.putNumber(
        "TurretEncoder1 Angle",
        (turretEncoder1.getAbsolutePosition().getValue().in(Rotations) + 0.5));

    SmartDashboard.putNumber(
        "TurretEncoder2 Angle",
        (turretEncoder2.getAbsolutePosition().getValue().in(Rotations) + 0.5));
  }
}
