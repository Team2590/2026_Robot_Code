package frc.robot.subsystems.turret;

import edu.wpi.first.math.VecBuilder;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.LinearSystemSim;

public class TurretIOSim implements TurretIO {
  private final LinearSystemSim <N2, N1, N2> sim;
  private final DCMotor MotorModel;
  private double appliedVoltage = 0;

  public TurretIOSim(DCMotor motorModel, double reduction, double inertia) {
    this.MotorModel = motorModel;
    LinearSystem <N2, N1, N2> plant = LinearSystemId.createDCMotorSystem(motorModel,inertia, reduction);
    sim = new LinearSystemSim<>(plant, null);
  }

    @Override
  public void updateInputs(TurretIOInputs inputs) {
    sim.setInput(appliedVoltage);
    sim.update(0.02);
    inputs.positionRads = sim.getOutput(0);
    inputs.velocityRadsPerSec = sim.getOutput(1);
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = MotorModel.getCurrent(inputs.velocityRadsPerSec,appliedVoltage);
    inputs.torqueCurrentAmps = MotorModel.getCurrent(inputs.velocityRadsPerSec,appliedVoltage);
    inputs.tempCelsius = 25.0; // assume room temp for simulation
  }

  @Override
  public void setVoltage(double volts) {
    appliedVoltage = MathUtil.clamp(-12.0,12, (volts));
  }

  @Override
  public void stop() {
    setVoltage(0);
  }

  @Override
  public void setPositionDegrees(double positionDegrees) {
      double currentVelocity = sim.getOutput(1);
      sim.setState(VecBuilder.fill(Units.degreesToRadians(positionDegrees),currentVelocity));
  }

  @Override
  public double getPositionDegrees() {
      return Units.radiansToDegrees(sim.getOutput(0));
  }

  @Override
  public void resetRotationCount() {
    double currentVelocity = sim.getOutput(1);
    sim.setState(VecBuilder.fill(0,currentVelocity));
  }

}
