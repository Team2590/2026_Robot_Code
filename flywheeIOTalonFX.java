package frc.robot.subsystems.Flywheel;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants;

public class FlywheelIOTalonFX implements FlywheelIO {
  private static final double GEAR_RATIO = 1.0; // change if geared

  private final TalonFX leader =
      new TalonFX(Constants.FlywheelConstants.LEADER_ID);
  private final TalonFX follower =
      new TalonFX(Constants.FlywheelConstants.FOLLOWER_ID);

  private final StatusSignal<Double> velocity = leader.getVelocity();
  private final StatusSignal<Double> volts = leader.getMotorVoltage();
  private final StatusSignal<Double> leaderCurrent = leader.getStatorCurrent();
  private final StatusSignal<Double> followerCurrent = follower.getStatorCurrent();

  public FlywheelIOTalonFX() {
    TalonFXConfiguration cfg = new TalonFXConfiguration();
    cfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    cfg.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    leader.getConfigurator().apply(cfg);
    follower.getConfigurator().apply(cfg);

    follower.setControl(new Follower(leader.getDeviceID(), true));

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, velocity, volts, leaderCurrent, followerCurrent);
    leader.optimizeBusUtilization();
    follower.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        velocity, volts, leaderCurrent, followerCurrent);

    double motorRadPerSec =
        Units.rotationsToRadians(velocity.getValueAsDouble());

    inputs.velocityRadPerSec = motorRadPerSec / GEAR_RATIO;
    inputs.appliedVolts = volts.getValueAsDouble();
    inputs.currentAmps =
        new double[] {
          leaderCurrent.getValueAsDouble(),
          followerCurrent.getValueAsDouble()
        };
  }

  @Override
  public void setVoltage(double volts) {
    leader.setControl(new VoltageOut(volts));
  }

  @Override
  public void setVelocity(double velocityRadPerSec, double ffVolts) {
    double motorRadPerSec = velocityRadPerSec * GEAR_RATIO;
    double motorRps = Units.radiansToRotations(motorRadPerSec);

    leader.setControl(
        new VelocityVoltage(
            motorRps,
            0.0,
            true,
            ffVolts,
            0,
            false,
            false,
            false));
  }

  @Override
  public void stop() {
    leader.stopMotor();
  }

  @Override
  public void configurePID(double kP, double kI, double kD) {
    Slot0Configs slot0 = new Slot0Configs();
    slot0.kP = kP;
    slot0.kI = kI;
    slot0.kD = kD;
    leader.getConfigurator().apply(slot0);
  }
}
