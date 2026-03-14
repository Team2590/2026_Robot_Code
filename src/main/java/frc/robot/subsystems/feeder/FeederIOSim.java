package frc.robot.subsystems.feeder;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.SubsystemConstants;

public class FeederIOSim implements FeederIO {
  private final DCMotorSim sim;
  private double appliedVoltage = 0;

  public FeederIOSim(DCMotor motorModel, double reduction, double inertia) {
    sim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(motorModel, inertia, reduction), motorModel);
  }

  @Override
  public void setVoltage(double volts) {
    appliedVoltage = MathUtil.clamp(volts, -12.0, 12.0);
    sim.setInputVoltage(appliedVoltage);
  }

  @Override
  public void updateInputs(FeederIOInputs inputs) {
    inputs.connected = true;
    sim.update(SubsystemConstants.SIM_UPDATE_PERIOD);
    inputs.velocityRPM = sim.getAngularVelocityRadPerSec() * 60.0 / (2.0 * Math.PI);
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
  }

  @Override
  public void stop() {
    sim.setInputVoltage(0);
  }

  @Override
  public void setRPM(double rpm) {
    // TODO Auto-generated method stub
    
  }

  @Override
  public void setRPMTuning() {
    // TODO Auto-generated method stub
    
  }
}
