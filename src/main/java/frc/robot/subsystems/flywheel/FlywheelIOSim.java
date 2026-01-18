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
  private double appliedVolts = 0.0;
  private PIDController pid = new PIDController(0.0, 0.0, 0.0);
  private double targetRadsPerSec = 0.0;




  public FlywheelIOSim(double reduction) {;
    DCMotor motorModel = DCMotor.getKrakenX60(1);
    double inertia = 0.005;
    var plant = LinearSystemId.createFlywheelSystem(motorModel, inertia, reduction);
    sim = new FlywheelSim(plant, motorModel, reduction);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    inputs.connected = true;
    sim.update(0.25);
    inputs.velocityRadsPerSec = sim.getAngularVelocityRadPerSec();
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    if (closedLoop) {
      double pidVolts = pid.calculate(sim.getAngularVelocityRadPerSec(),targetRadsPerSec);
      double ffvolts = (targetRadsPerSec/ Units.rotationsPerMinuteToRadiansPerSecond(6000)) * 12.0;
      appliedVolts = MathUtil.clamp(pidVolts+ffvolts, 12, 12);
      }
    sim.setInputVoltage(appliedVolts);
    sim.update(0.02);
    

  }

  public void setRPM(double rpm){
    closedLoop = true;
    sim.setAngularVelocity(Units.rotationsPerMinuteToRadiansPerSecond(rpm));
  }

  public void setVoltage(double volts){
    closedLoop=false;
    appliedVolts=MathUtil.clamp(volts, 12, 12);
  }


  public void stop() {
    sim.setInputVoltage(0);
  }
}
