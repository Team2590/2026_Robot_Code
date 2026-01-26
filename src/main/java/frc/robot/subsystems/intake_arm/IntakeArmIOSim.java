package frc.robot.subsystems.intake_arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
// import edu.wpi.first.wpilibj.simulation.DCMotorSim;
// import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants;

public class IntakeArmIOSim implements IntakeArmIO {
  private final SingleJointedArmSim sim;
  private double appliedVoltage = 0;

  public IntakeArmIOSim(double reduction, double inertia) {
    sim = new SingleJointedArmSim(
      DCMotor.getKrakenX60(1),
      reduction,
      inertia,
      Units.inchesToMeters(20),
      Units.degreesToRadians(-90),
      Units.degreesToRadians(90),
      true,
      Units.degreesToRadians(-90)
    );


  }

  @Override
  public void setVoltage(double volts) {
    appliedVoltage = MathUtil.clamp(volts, -12.0, 12.0);
    sim.setInputVoltage(appliedVoltage);
  }

  @Override
  public void updateInputs(IntakeArmIOInputs inputs) {
    inputs.connected = true;
    sim.update(Constants.SIM_UPDATE_PERIOD);
    inputs.positionRads = sim.getAngleRads();
    inputs.velocityRadsPerSec = sim.getVelocityRadPerSec();
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
  }

  public void resetRotationCount() {
    sim.setState(0,0);
  }

  public void stop() {
    sim.setInputVoltage(0);
  }

  @Override
  public void setPosition(double positionRotations) {
      sim.setState(Units.rotationsToRadians(positionRotations), 0);
  }
}
