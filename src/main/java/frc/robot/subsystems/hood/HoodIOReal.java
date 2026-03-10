package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Degrees;

import com.ctre.phoenix6.configs.TalonFXSConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.ctre.phoenix6.signals.MotorArrangementValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class HoodIOReal implements HoodIO {

  TalonFXS hoodMotor = new TalonFXS(19);

  TalonFXSConfiguration motorConfig = new TalonFXSConfiguration();

  public HoodIOReal() {
    var slot0Configs = motorConfig.Slot0;
    slot0Configs.kS = hoodKS.get();
    slot0Configs.kV = hoodKV.get();
    slot0Configs.kA = hoodKA.get();
    slot0Configs.kP = hoodKP.get();
    slot0Configs.kI = hoodKI.get();
    slot0Configs.kD = hoodKD.get();

    motorConfig.Commutation.MotorArrangement = MotorArrangementValue.Minion_JST;

    hoodMotor.getConfigurator().apply(motorConfig);
    hoodMotor.setNeutralMode(NeutralModeValue.Brake);
  }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    inputs.hoodMotorActualPosition = hoodMotor.getPosition().getValueAsDouble();
    SmartDashboard.putNumber("/hood motor pos", hoodMotor.getPosition().getValueAsDouble());
    // SmartDashboard.putNumber("/Target hood pos", ManualHood.degreeToRotations);
  }

  @Override
  public void SetHoodSpeed(double speed) {
    System.out.println(speed);
    hoodMotor.set(speed);
  }

  @Override
  public void SetHoodPosition(double targetPosition) { // in degrees of big gear
    /*targetPosition = MathUtil.clamp(
                ((targetPosition / 360.0) * Constants.Hood.gearRatio),
                Constants.Hood.lowDegree,
                Constants.Hood.maxDegree);

    hoodMotor.setControl(
        new MotionMagicVoltage(
            targetPosition));*/
  }

  @Override
  public boolean SetHoodAngle(Angle angle) {
    Angle currentAngle = GetHoodAngle();

    if (currentAngle.minus(angle).abs(Degrees) < Constants.Hood.hoodAngleThreshold.in(Degrees)) {
      return true;
    }

    hoodMotor.setControl(new MotionMagicVoltage(angle.times(Constants.Hood.gearRatio)));

    return false;
  }

  @Override
  public Angle GetHoodAngle() {
    return Constants.Hood.minAngle.plus(
        hoodMotor.getPosition().getValue().div(Constants.Hood.gearRatio));
  }

  @Override
  public void ApplyPID() {
    var slot0Configs = motorConfig.Slot0;
    slot0Configs.kS = hoodKS.get();
    slot0Configs.kV = hoodKV.get();
    slot0Configs.kA = hoodKA.get();
    slot0Configs.kP = hoodKP.get();
    slot0Configs.kI = hoodKI.get();
    slot0Configs.kD = hoodKD.get();

    hoodMotor.getConfigurator().apply(motorConfig);
  }
}
