package frc.robot.subsystems.turret;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.SubsystemConstants;


public class TurretIOSim implements TurretIO {
  private final SingleJointedArmSim sim;
  private boolean closedLoop = false;
  private double appliedVoltage = 0;
  private double targetDegrees = 0;
  private PIDController pid = new PIDController(1.0, 0.05, 0.0);



  public TurretIOSim(DCMotor motorModel, double reduction, double inertia) {
    sim = new SingleJointedArmSim(
         motorModel,
         inertia, 
         reduction,
         0.05,
         Units.degreesToRadians(0.0), // minAngleRads
         Units.degreesToRadians(45.0), // maxAngleRads
         true, // simulateGravity
         Units.degreesToRadians(0.0));// startingAngleRads
         
         

  }

  @Override
  public void stop() {
    sim.setInputVoltage(0);
    sim.setState(0,0);

  }

  @Override
  public void setPositionDegrees(double positionDegrees) {
    closedLoop = true;
    this.targetDegrees = positionDegrees;
  }

    @Override
  public void updateInputs(TurretIOInputs inputs) {
    sim.update(SubsystemConstants.SIM_UPDATE_PERIOD);
    inputs.connected = true;
    inputs.positionDegrees = Units.radiansToDegrees(sim.getAngleRads());
    inputs.velocityDegreesPerSec = Units.radiansToDegrees(sim.getVelocityRadPerSec());
    inputs.targetDegrees = this.targetDegrees;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    inputs.supplyTorqueCurrentAmps = sim.getCurrentDrawAmps();
    if (closedLoop) {
      double pidVolts = pid.calculate(
          inputs.positionDegrees, targetDegrees);
      appliedVoltage = MathUtil.clamp(pidVolts, -12, 12);
    }
    sim.setInputVoltage(appliedVoltage);
    inputs.appliedVoltage = appliedVoltage;
    inputs.tempCelsius = 25.0;
  }

  public void resetRotationCount() {
    sim.setState(0, 0);
  }
 
}



