package frc.robot;

import org.littletonrobotics.junction.Logger;

public class BatteryLogger {

  double lastStatorCurrent = 0.0;
  double lastSupplyCurrent = 0.0;

  final double timeStep = 1.0 / 50.0;

  double totalStatorCapacity = 0.0;
  double totalSupplyCapacity = 0.0;

  String loggingKey;

  public BatteryLogger(String key) {
    loggingKey = key;
  }

  public void UpdateCapacityMeasurement(double newStatorCurrent, double newSupplyCurrent) {

    totalStatorCapacity += GetTrapezoidSum(lastStatorCurrent, newStatorCurrent);
    totalSupplyCapacity += GetTrapezoidSum(lastSupplyCurrent, newSupplyCurrent);

    Logger.recordOutput("/BatteryLogging" + loggingKey + "/StatorCapacity", totalStatorCapacity);
    Logger.recordOutput("/BatteryLogging" + loggingKey + "/SupplyCapacity", totalSupplyCapacity);
    
    lastStatorCurrent = newStatorCurrent;
    lastSupplyCurrent = newSupplyCurrent;
  }

  private double GetTrapezoidSum(double last, double current) {
    return timeStep * ((last + current) / 2.0);
  }

  public double GetTotalStatorCapacity() {
    return totalStatorCapacity;
  }

  public double GetTotalSupplyCapacity() {
    return totalSupplyCapacity;
  }
}
