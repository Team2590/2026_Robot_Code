package frc.robot.subsystems.intake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

public class IntakeIOTalonFX implements IntakeIO {
  private final TalonFX leader;
  private final TalonFX follower;
  private final TalonFXConfiguration leaderCfg;
  private final TalonFXConfiguration followerCfg;
  private double reduction;
  private StatusSignal<Angle> positionRotations;
  private StatusSignal<AngularVelocity> velocityRoPS;
  private StatusSignal<Voltage> appliedVoltage;
  private StatusSignal<Current> supplyCurrent;
  private StatusSignal<Current> followerSupplyCurrent;

  public IntakeIOTalonFX(
      int leaderCanId,
      String leaderCanBus,
      int followerCanId,
      String followerCanBus,
      int currentLimitAmps,
      int statorLimitAmps,
      boolean invert,
      boolean brake,
      double reduction,
      boolean followerOpposeLeader) {
    leader = new TalonFX(leaderCanId, new CANBus(leaderCanBus));
    follower = new TalonFX(followerCanId, new CANBus(followerCanBus));

    leaderCfg = new TalonFXConfiguration();
    followerCfg = new TalonFXConfiguration();

    leaderCfg.MotorOutput.Inverted = invert ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    leaderCfg.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    leaderCfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    leaderCfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    leaderCfg.CurrentLimits.StatorCurrentLimit = statorLimitAmps;
    leaderCfg.CurrentLimits.StatorCurrentLimitEnable = true;
    leaderCfg.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = .05;
    leaderCfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = .05;
    leaderCfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = .05;

    boolean followerInverted = followerOpposeLeader ? !invert : invert;

    followerCfg.MotorOutput.Inverted =
        followerInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    followerCfg.MotorOutput.NeutralMode =
        brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    followerCfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    followerCfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    followerCfg.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = .05;
    followerCfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = .05;
    followerCfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = .05;
    followerCfg.CurrentLimits.StatorCurrentLimit = statorLimitAmps;
    followerCfg.CurrentLimits.StatorCurrentLimitEnable = true;

    leader.getConfigurator().apply(leaderCfg);
    follower.getConfigurator().apply(followerCfg);

    positionRotations = leader.getPosition();
    velocityRoPS = leader.getVelocity();
    appliedVoltage = leader.getMotorVoltage();
    supplyCurrent = leader.getSupplyCurrent();
    followerSupplyCurrent = follower.getSupplyCurrent();
    this.reduction = reduction;

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, positionRotations, velocityRoPS, appliedVoltage, supplyCurrent, followerSupplyCurrent
    // cancoderPosition,
    // cancoderAbsPosition
    );
    leader.optimizeBusUtilization(0, 1);
    follower.optimizeBusUtilization(0, 1);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(
        positionRotations, velocityRoPS, appliedVoltage, supplyCurrent, followerSupplyCurrent)
        .isOK();
    inputs.positionRads = Units.rotationsToRadians(positionRotations.getValueAsDouble()) / reduction;
    inputs.velocityRadsPerSec = Units.rotationsToRadians(velocityRoPS.getValueAsDouble()) / reduction;
    inputs.appliedVoltage = appliedVoltage.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.followerSupplyCurrentAmps = followerSupplyCurrent.getValueAsDouble();
  }

  @Override
  public void setVoltage(double voltage) {
    leader.setVoltage(voltage);
    follower.setVoltage(voltage);
  }

  @Override
  public void stop() {
    leader.set(0);
    follower.set(0);
  }

  @Override
  public void resetRotationCount() {
    leader.setPosition(0);
    follower.setPosition(0);
  }
}
