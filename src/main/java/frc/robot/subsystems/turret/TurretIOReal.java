package frc.robot.subsystems.turret;

import static edu.wpi.first.units.Units.Degrees;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.Angle;
import frc.robot.Constants;

public class TurretIOReal implements TurretIO {
  private TalonFX turretMotor = new TalonFX(13);

  private TalonFXConfiguration turretMotorConfig = new TalonFXConfiguration();

  private CANcoder turretEncoder1 = new CANcoder(7, "RoboRio");
  private CANcoder turretEncoder2 = new CANcoder(8, "RoboRio");

  private Angle targetTurretAngle;

  public TurretIOReal() {
    var slot0Configs = turretMotorConfig.Slot0;
    slot0Configs.kP = turretKP.get();
    slot0Configs.kI = turretKI.get();
    slot0Configs.kD = turretKD.get();
    slot0Configs.kS = turretKS.get();
    slot0Configs.kV = turretKV.get();
    slot0Configs.kA = turretKA.get();

    turretMotor.getConfigurator().apply(turretMotorConfig);

    ZeroTurretEncoder();
  }

  private void ZeroTurretEncoder() {}

  @Override
  public boolean SetTurretAngle(Angle angle) {

    boolean reachedTarget =
        angle.minus(GetTurretAngle()).abs(Degrees)
            <= Constants.Turret.motorAngleThreshold.magnitude();

    if (reachedTarget) {
      return true;
    }

    turretMotor.setControl(new MotionMagicVoltage(angle));

    targetTurretAngle = angle;

    return false;
  }

  @Override
  public Angle GetTurretAngle() {

    double e1Rot =
        (turretEncoder1.getAbsolutePosition().getValueAsDouble() + 1.0)
            / 2.0; // needs to include offset
    double e2Rot =
        (turretEncoder2.getAbsolutePosition().getValueAsDouble() + 1.0)
            / 2.0; // right now this just converts the -1 to 1 to 0 to 1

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
      return null;
    }
  }

  public void ApplyPID() {
    var slot0Configs = turretMotorConfig.Slot0;
    slot0Configs.kP = turretKP.get();
    slot0Configs.kI = turretKI.get();
    slot0Configs.kD = turretKD.get();
    slot0Configs.kS = turretKS.get();
    slot0Configs.kV = turretKV.get();
    slot0Configs.kA = turretKA.get();

    turretMotor.getConfigurator().apply(turretMotorConfig);
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    inputs.targetTurretAngle = targetTurretAngle;
    inputs.currentTurretAngle = GetTurretAngle();
  }
}
