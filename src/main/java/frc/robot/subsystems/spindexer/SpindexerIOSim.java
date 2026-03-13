package frc.robot.subsystems.spindexer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.SubsystemConstants;

public class SpindexerIOSim implements SpindexerIO {
  private final DCMotorSim sim;
  private double appliedVoltage = 0;
  private boolean closedLoop = false;
  private double targetRadsPerSec = 0.0;
  private double targetRPM = 0.0;

  public SpindexerIOSim(DCMotor motorModel, double reduction, double inertia) {
    sim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(motorModel, inertia, reduction), motorModel);
  }

  @Override
  public void setRPM(double rpm) {
    closedLoop = true;
    targetRadsPerSec = Units.rotationsPerMinuteToRadiansPerSecond(rpm);
    targetRPM = rpm;
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVoltage = MathUtil.clamp(volts, -12.0, 12.0);
    sim.setInputVoltage(appliedVoltage);
  }

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    inputs.connected = true;
    sim.update(SubsystemConstants.SIM_UPDATE_PERIOD);
    if (closedLoop) {
      double ffVolts = (targetRadsPerSec / Units.rotationsPerMinuteToRadiansPerSecond(6000)) * 12.0;
      appliedVoltage = MathUtil.clamp(ffVolts, -12.0, 12.0);
      sim.setInputVoltage(appliedVoltage);
    }
    inputs.velocityRadsPerSec = sim.getAngularVelocityRadPerSec();
    inputs.velocityRPM = Units.radiansPerSecondToRotationsPerMinute(sim.getAngularVelocityRadPerSec());
    inputs.targetRPM = targetRPM;
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
  }

  @Override
  public void setRPMTuning() {
  }

  @Override
  public void stop() {
    sim.setInputVoltage(0);
  }
}
