package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.util.PolynomialRegression;
import java.util.LinkedList;
import java.util.List;

/**
 * Open-loop ramp like {@link HoodCharacterization}, but adds {@link
 * TurretIOTalonFX#springCompensationVolts} so the motor mostly fights friction/inertia, not
 * the return spring. Regression uses the ramp voltage only (not the spring offset).
 */
public class TurretCharacterization extends Command {
  private static final double START_DELAY_SECS = 0.2;
  private static final double RAMP_VOLTS_PER_SEC = -0.3;

  private FeedForwardCharacterizationData data;
  private final Turret turret;
  private final Timer timer = new Timer();

  public TurretCharacterization(Turret turret) {
    addRequirements(turret);
    this.turret = turret;
  }

  @Override
  public void initialize() {
    data = new FeedForwardCharacterizationData();
    timer.reset();
    timer.start();
  }

  @Override
  public void execute() {
    if (timer.get() < START_DELAY_SECS) {
      double angleDeg = turret.getPositionDegreesRobotRelative();
      turret.setVoltage(TurretIOTalonFX.springCompensationVolts(angleDeg));
    } else {
      double rampVolts = (timer.get() - START_DELAY_SECS) * RAMP_VOLTS_PER_SEC;
      double angleDeg = turret.getPositionDegreesRobotRelative();
      double springVolts = TurretIOTalonFX.springCompensationVolts(angleDeg);
      turret.setVoltage(rampVolts + springVolts);
      data.add(turret.getCharacterizationVelocity(), rampVolts);
      data.print();
    }
  }

  @Override
  public void end(boolean interrupted) {
    turret.setVoltage(0.0);
    timer.stop();
    data.print();
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  public static class FeedForwardCharacterizationData {
    private final List<Double> velocityData = new LinkedList<>();
    private final List<Double> voltageData = new LinkedList<>();

    public void add(double velocity, double voltage) {
      if (Math.abs(velocity) > 1E-4) {
        velocityData.add(Math.abs(velocity));
        voltageData.add(Math.abs(voltage));
      }
    }

    public void print() {
      if (velocityData.size() == 0 || voltageData.size() == 0) {
        return;
      }

      PolynomialRegression regression =
          new PolynomialRegression(
              velocityData.stream().mapToDouble(Double::doubleValue).toArray(),
              voltageData.stream().mapToDouble(Double::doubleValue).toArray(),
              1);

      System.out.println("Turret FF Characterization Results (ramp volts only; spring map applied separately):");
      System.out.println("\tCount=" + Integer.toString(velocityData.size()) + "");
      System.out.println(String.format("\tR2=%.5f", regression.R2()));
      System.out.println(String.format("\tkS=%.5f", regression.beta(0)));
      System.out.println(String.format("\tkV=%.5f", regression.beta(1)));
    }
  }
}
