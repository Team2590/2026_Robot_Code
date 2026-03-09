package frc.robot.subsystems.flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class FlywheelIOSim implements FlywheelIO {
  private final FlywheelSim sim;
  private double appliedVoltage = 0;
  private boolean closedLoop = false;
  private PIDController pid = new PIDController(1.0, 0.0, 0.0);
  private double targetRadsPerSec = 0.0;
  private double targetRPM = 0;

  public FlywheelIOSim(double reduction, double inertia) {
    DCMotor motorModel = DCMotor.getKrakenX60(1);
    var plant = LinearSystemId.createFlywheelSystem(motorModel, inertia, reduction);
    sim = new FlywheelSim(plant, motorModel, reduction);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    sim.update(0.02);
    inputs.connected = true;
    inputs.velocityRPM = Units.radiansPerSecondToRotationsPerMinute(sim.getAngularVelocityRadPerSec());
    inputs.targetRPM = this.targetRPM;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    if (closedLoop) {
      double pidVolts = pid.calculate(sim.getAngularVelocityRadPerSec(), targetRadsPerSec);
      double ffvolts = (targetRadsPerSec / Units.rotationsPerMinuteToRadiansPerSecond(6000)) * 12.0;
      appliedVoltage = MathUtil.clamp(pidVolts + ffvolts, 0, 12);
    }
    sim.setInputVoltage(appliedVoltage);
    inputs.appliedVoltage = appliedVoltage;
  }

  public void setRPM(double rpm) {
    closedLoop = true;
    targetRadsPerSec = (Units.rotationsPerMinuteToRadiansPerSecond(rpm));
    this.targetRPM = rpm;
  }

  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVoltage = MathUtil.clamp(volts, 0, 12);
  }

  @Override
  public void setRPMTuning() {
    // TODO Auto-generated method stub

  }

  public void stop() {
    sim.setInputVoltage(0);
  }

  @Override
  public void setCurrent(double amps) {
    closedLoop = false;
    appliedVoltage = MathUtil.clamp(amps * 0.0328, 0, 12);
  }
}
