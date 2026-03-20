package frc.robot.util;

import edu.wpi.first.math.geometry.Translation2d;

public class TargetingParameters {
  public Translation2d targetPosition;

  public boolean isPassing = false;
  public boolean bypassKickerDelay = false;

  public TargetingParameters(Translation2d targetPosition) {

    this.targetPosition = targetPosition;
  }

  public TargetingParameters WithPassingValue(boolean isPassing) {
    this.isPassing = isPassing;

    return this;
  }

  public TargetingParameters WithKickerDelayBypassValue(boolean bypassKickerDelay) {
    this.bypassKickerDelay = bypassKickerDelay;

    return this;
  }
}
