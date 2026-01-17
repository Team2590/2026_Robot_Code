package frc.robot.subsystems.flywheel;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.LoggedTunableNumber;

public class FlywheelIOTalonFX implements FlywheelIO {
  private final TalonFX leader;
  private final TalonFX follower;
  private StatusSignal<Angle> position;
  private StatusSignal<AngularVelocity> velocity;
  private StatusSignal<Voltage> appliedVoltage;
  private StatusSignal<Current> supplyCurrent;
  private StatusSignal<Current> torqueCurrent;
  private StatusSignal<Temperature> tempCelsius;

  private LoggedTunableNumber kS =
      new LoggedTunableNumber("Flywheel/kS", 0);
  private LoggedTunableNumber kV =
      new LoggedTunableNumber("Flywheel/kV", 0);
  private LoggedTunableNumber kG = new LoggedTunableNumber("Flywheel/kG", 0);
  private LoggedTunableNumber kP = new LoggedTunableNumber("Flywheel/kP", 10);
  private LoggedTunableNumber kI = new LoggedTunableNumber("Flywheel/kI", 0);
  private LoggedTunableNumber kD = new LoggedTunableNumber("Flywheel/kD", 0);
  private LoggedTunableNumber cruiseVelocity =
      new LoggedTunableNumber("Flywheel/cruiseVelocity", 3000);
  private LoggedTunableNumber acceleration = new LoggedTunableNumber("Flywheel/acceleration", 150);
  private LoggedTunableNumber jerk = new LoggedTunableNumber("Flywheel/jerk", 1500);

  private double reduction;
  TalonFXConfiguration cfg = new TalonFXConfiguration();
  private Slot0Configs slot0Configs = cfg.Slot0;
  private MotionMagicConfigs motionMagicConfigs = cfg.MotionMagic;

  public FlywheelIOTalonFX(int leaderCanId, String leaderCanBus, int followerCanId, String followerCanBus,
      int currentLimitAmps,
      boolean invert,
      boolean brake,
      double reduction, boolean followerOpposeLeader) {
    cfg.MotorOutput.Inverted = invert ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    cfg.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    cfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = .05;

    leader = new TalonFX(leaderCanId, new CANBus(leaderCanBus));
    follower = new TalonFX(followerCanId, new CANBus(followerCanBus));

    follower.setControl(
        new Follower(leaderCanId, followerOpposeLeader ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    slot0Configs.kS = kS.get();
    slot0Configs.kV = kV.get();
    slot0Configs.kG = kG.get();
    slot0Configs.kP = kP.get();
    slot0Configs.kI = kI.get();
    slot0Configs.kD = kD.get();

    motionMagicConfigs.MotionMagicCruiseVelocity = cruiseVelocity.get();
    motionMagicConfigs.MotionMagicAcceleration = acceleration.get();
    motionMagicConfigs.MotionMagicJerk = jerk.get();

  leader.getConfigurator().apply(cfg);
  follower.getConfigurator().apply(cfg);

    position = leader.getPosition();
    velocity = leader.getVelocity();
    appliedVoltage = leader.getMotorVoltage();
    supplyCurrent = leader.getSupplyCurrent();
    torqueCurrent = leader.getTorqueCurrent();
    tempCelsius = leader.getDeviceTemp();
    this.reduction = reduction;

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, position, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius);
    leader.optimizeBusUtilization(0, 1);
    follower.optimizeBusUtilization(0, 1);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    inputs.connected =
        BaseStatusSignal.refreshAll(
                position, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius)
            .isOK();
    inputs.positionRads = Units.rotationsToRadians(position.getValueAsDouble()) / reduction;
    inputs.velocityRadsPerSec = Units.rotationsToRadians(velocity.getValueAsDouble()) / reduction;
    inputs.appliedVoltage = appliedVoltage.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.torqueCurrentAmps = torqueCurrent.getValueAsDouble();
    inputs.tempCelsius = tempCelsius.getValueAsDouble();
    inputs.rotationCount = leader.getPosition().getValueAsDouble();
  }

  public void setRPM(double rpm){
    leader.setControl(new VelocityVoltage(Units.rotationsPerMinuteToRadiansPerSecond(rpm)));
  }


  @Override
  public void setVoltage(double volts) {
    leader.setControl(new VoltageOut(volts));
  }

  @Override
  public void stop() {
    leader.stopMotor();
  }
}
