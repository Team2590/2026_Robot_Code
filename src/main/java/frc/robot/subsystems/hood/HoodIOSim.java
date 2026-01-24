package frc.robot.subsystems.hood;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.LinearSystemSim;
import frc.robot.Constants;

public class HoodIOSim implements HoodIO {
  private final DCMotor MotorModel;
  private final LinearSystemSim<N2, N1, N2> sim;
  private double appliedVoltage = 0;

  public HoodIOSim(DCMotor motorModel, double reduction, double inertia) {
    this.MotorModel = motorModel;
    LinearSystem<N2, N1, N2> plant = LinearSystemId.createDCMotorSystem(motorModel, inertia, reduction);

    sim = new LinearSystemSim<>(plant, null);
  }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    inputs.connected = true;
    sim.update(Constants.SIM_UPDATE_PERIOD);
    inputs.positionRads = sim.getOutput(0);
    inputs.velocityRadsPerSec = sim.getOutput(1);
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = MotorModel.getCurrent(inputs.velocityRadsPerSec, appliedVoltage);
  }

    public void setVoltage(double volts) {
    appliedVoltage = MathUtil.clamp(volts, -12.0, 12.0);
  }

  public void resetRotationCount() {
    double currentVelocity = sim.getOutput(1);
    sim.setState(VecBuilder.fill(0,currentVelocity));
  }

  public void stop() {
    setVoltage(0);
  }

  @Override
  public void setPositionDegrees(double degrees) {
      double currentVelocity = sim.getOutput(1);
      sim.setState(VecBuilder.fill(Units.degreesToRadians(degrees),currentVelocity));
  }

  @Override
  public double getPositionDegrees(){
      return Units.radiansToDegrees(sim.getOutput(0));
  }
}