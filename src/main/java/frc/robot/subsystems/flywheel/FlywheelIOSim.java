package frc.robot.subsystems.flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class FlywheelIOSim implements FlywheelIO {
  private final DCMotorSim sim;
  private double appliedVoltage = 0;
  private boolean closedLoop = false;
  private double appliedVolts = 0.0;
  private PIDController pid = new PIDController(0.0, 0.0, 0.0);
  private double ffVolts = 0.0;

  public FlywheelIOSim(DCMotor motorModel, double reduction, double inertia) {
    sim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(motorModel, inertia, reduction), motorModel);
  }

  @Override
  public void setVoltage(double volts) {
    appliedVoltage = MathUtil.clamp(volts, -12.0, 12.0);
    sim.setInputVoltage(appliedVoltage);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    inputs.connected = true;
    sim.update(0.25);
    inputs.positionRads = sim.getAngularPositionRad();
    inputs.velocityRadsPerSec = sim.getAngularVelocityRadPerSec();
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
            if (closedLoop) {
      appliedVolts =
          MathUtil.clamp(pid.calculate(sim.getAngularVelocityRadPerSec()) + ffVolts, -12.0, 12.0);
      sim.setInputVoltage(appliedVolts);
            }
  }

  public void setRPM(double rpm){
    sim.setAngularVelocity(Units.rotationsPerMinuteToRadiansPerSecond(rpm));
  }

  public void setInitPosition() {}

  public void stop() {
    sim.setInputVoltage(0);
  }
}
