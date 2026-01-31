package frc.robot.subsystems.hood;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class HoodIOSim implements HoodIO {
  private final DCMotorSim sim;
  private double appliedVoltage = 0;

  public HoodIOSim(DCMotor motorModel, double reduction, double inertia) {
    sim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(motorModel, inertia, reduction), motorModel);
  }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    inputs.connected = true;
    sim.update(0.25);
    inputs.positionDegrees=Units.radiansToDegrees(sim.getAngularPositionRad()); 
    inputs.velocityDegreesPerSec =Units.radiansToDegrees (sim.getAngularVelocityRadPerSec());
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
  }

  public void resetRotationCount() {
    sim.setAngle(0);
  }

  public void stop() {
    sim.setInputVoltage(0);
  }

  @Override
  public void setPositionDegrees(double degrees) {
      sim.setState(Units.degreesToRadians(degrees), 0);
  }

  @Override
  public double getPositionDegrees(){
      return Units.radiansToDegrees(sim.getAngularPositionRad());
  }
}