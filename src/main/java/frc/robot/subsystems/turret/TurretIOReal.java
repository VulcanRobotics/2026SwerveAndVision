package frc.robot.subsystems.turret;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class TurretIOReal implements TurretIO {
  private TalonFX turretMotor = new TalonFX(14);

  private MotorOutputConfigs turretOutputConfig = new MotorOutputConfigs();

  private CANcoder turretEncoder1 = new CANcoder(7, "RoboRio");
  private CANcoder turretEncoder2 = new CANcoder(8, "RoboRio");

  private CANcoderConfiguration encoderConfig = new CANcoderConfiguration();

  private Angle targetTurretAngle;

  private Constraints trapezoidConstraints =
      new Constraints(
          Constants.Turret.turretMaxVelocity.in(DegreesPerSecond),
          Constants.Turret.turretMaxAcceleration.in(
              DegreesPerSecondPerSecond)); // degrees/s and degrees/s^2 of turret gear
  private ProfiledPIDController turretController =
      new ProfiledPIDController(
          turretKP.get(), turretKI.get(), turretKD.get(), trapezoidConstraints);

  private SimpleMotorFeedforward turretFeedForward =
      new SimpleMotorFeedforward(turretKS.get(), turretKV.get(), turretKA.get());

  private double lastTurretVelocity = 0;

  public TurretIOReal() {
    turretOutputConfig.Inverted = InvertedValue.Clockwise_Positive;

    turretMotor.getConfigurator().apply(turretOutputConfig);

    turretMotor.setNeutralMode(NeutralModeValue.Brake);

    turretController.enableContinuousInput(0, 360);

    encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;

    turretEncoder1.getConfigurator().apply(encoderConfig);
    turretEncoder2.getConfigurator().apply(encoderConfig);
  }

  @Override
  public boolean SetTurretAngle(Angle angle) {
    angle = Degrees.of(MathUtil.clamp(angle.in(Degrees), 0, 360));

    Angle currentAngle = GetTurretAngle();

    boolean reachedTarget =
        angle.minus(currentAngle).abs(Degrees) <= Constants.Turret.motorAngleThreshold.in(Degrees);

    if (reachedTarget) {
      return true;
    }

    double pidVoltage = turretController.calculate(currentAngle.in(Degrees), angle.in(Degrees));

    var setPointVel = turretController.getSetpoint().velocity;

    double ffVoltage = turretFeedForward.calculateWithVelocities(lastTurretVelocity, setPointVel);

    turretMotor.setVoltage(pidVoltage + ffVoltage);

    lastTurretVelocity = setPointVel;

    targetTurretAngle = angle;

    return false;
  }

  @Override
  public void ResetTurretController() {
    turretController.reset(
        GetTurretAngle().in(Degrees), turretMotor.getVelocity().getValueAsDouble());
  }

  @Override
  public Angle GetTurretAngle() {

    double e1Rot =
        ((turretEncoder1.getAbsolutePosition().getValueAsDouble() + 0.5)
                - Constants.Turret.turretEncoder1ZeroPosition
                + 1)
            % 1; // right now this just converts the -0.5 to 0.5 range of the encocer to 0 to 1
    double e2Rot =
        ((turretEncoder2.getAbsolutePosition().getValueAsDouble() + 0.5)
                - Constants.Turret.turretEncoder2ZeroPosition
                + 1)
            % 1; // the modulo is used to handle wrapping around when the zero offset is added so
    // the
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

    outer:
    for (int i = 0; i < possibleRots1.length; i++) { // find the value present in both arrays
      for (int j = 0; j < possibleRots2.length; j++) {
        if (Math.abs(possibleRots1[i] - possibleRots2[j])
            <= Constants.Turret.turretEncoderDeadband) {
          foundRot = possibleRots1[i];
          break outer;
        }
      }
    }

    if (foundRot != -99999) {
      return Degrees.of(foundRot * 360);
    } else {
      return Degrees.of(-1);
    }
  }

  @Override
  public void SetTurretMotorSpeed(double speed) {
    turretMotor.set(speed);
  }

  @Override
  public void ApplyPID() {
    turretController.setPID(turretKP.get(), turretKI.get(), turretKD.get());

    turretFeedForward.setKs(turretKS.get());
    turretFeedForward.setKv(turretKV.get());
    turretFeedForward.setKa(turretKA.get());
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    inputs.targetTurretAngle = targetTurretAngle;

    Angle currentTurretAngle = GetTurretAngle();
    SmartDashboard.putNumber(
        "EncoderOnePosition", (turretEncoder1.getAbsolutePosition().getValueAsDouble() + 0.5));
    SmartDashboard.putNumber(
        "EncoderTwoPosition", (turretEncoder2.getAbsolutePosition().getValueAsDouble() + 0.5));
    if (currentTurretAngle.in(Degrees)
        != -1) { // if we didn't find a valid match then don't update the angle - indicates
      // mechanical error
      inputs.currentTurretAngle = currentTurretAngle;
    }
  }
}
