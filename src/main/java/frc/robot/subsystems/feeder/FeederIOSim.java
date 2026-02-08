package frc.robot.subsystems.feeder;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class FeederIOSim implements FeederIO {
  private final FlywheelSim sim;
  private double appliedVoltage = 0;
  private boolean closedLoop = false;
  private PIDController pid = new PIDController(1.0, 0.0, 0.0);
  private double targetRadsPerSec = 0.0;
  private double targetRPM = 0;

  public FeederIOSim(double reduction, double inertia) {
    DCMotor motorModel = DCMotor.getKrakenX60(1);
    var plant = LinearSystemId.createFlywheelSystem(motorModel, inertia, reduction);
    sim = new FlywheelSim(plant, motorModel, reduction);
  }

  @Override
  public void updateInputs(FeederIOInputs inputs) {
    sim.update(0.02);
    inputs.connected = true;
    inputs.velocityRPM = Units.radiansPerSecondToRotationsPerMinute(sim.getAngularVelocityRadPerSec());
    inputs.targetRPM = this.targetRPM;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    inputs.torqueCurrentAmps = 0.0;
    inputs.tempCelsius = 0.0;
    if (closedLoop) {
      double pidVolts = pid.calculate(sim.getAngularVelocityRadPerSec(), targetRadsPerSec);
      double ffVolts = (targetRadsPerSec / Units.rotationsPerMinuteToRadiansPerSecond(6000)) * 12.0;
      appliedVoltage = MathUtil.clamp(pidVolts + ffVolts, -12, 12);
    }
    sim.setInputVoltage(appliedVoltage);
    inputs.appliedVoltage = appliedVoltage;
  }

  @Override
  public void setRPM(double rpm) {
    closedLoop = true;
    targetRadsPerSec = Units.rotationsPerMinuteToRadiansPerSecond(rpm);
    this.targetRPM = rpm;
  }

  @Override
  public void setRPMTuning() {
    // Tuning mode - can be extended if needed
  }

  @Override
  public void stop() {
    closedLoop = false;
    sim.setInputVoltage(0);
  }
}
