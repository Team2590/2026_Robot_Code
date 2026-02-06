package frc.robot.subsystems.climb;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.LoggedTunableNumber;

public class ClimbIOTalonFX implements ClimbIO {
  private final TalonFX leader;
  private final TalonFX follower;

  private final TalonFXConfiguration leaderCfg;
  private final TalonFXConfiguration followerCfg;

  private final Slot0Configs slot0Configs;
  private final MotionMagicConfigs motionMagicConfigs;

  private final double reduction;
  private double targetDegrees = 0.0;

  private final StatusSignal<Angle> leaderPosition;
  private final StatusSignal<AngularVelocity> leaderVelocity;
  private final StatusSignal<Voltage> leaderAppliedVoltage;
  private final StatusSignal<Current> leaderSupplyCurrent;
  private final StatusSignal<Current> leaderTorqueCurrent;
  private final StatusSignal<Current> leaderStatorCurrent;
  private final StatusSignal<Temperature> leaderTempCelsius;

  private final StatusSignal<Angle> followerPosition;
  private final StatusSignal<AngularVelocity> followerVelocity;
  private final StatusSignal<Voltage> followerAppliedVoltage;
  private final StatusSignal<Current> followerSupplyCurrent;
  private final StatusSignal<Current> followerTorqueCurrent;
  private final StatusSignal<Current> followerStatorCurrent;
  private final StatusSignal<Temperature> followerTempCelsius;

  private final LoggedTunableNumber kS = new LoggedTunableNumber("Climb/kS", 0);
  private final LoggedTunableNumber kV = new LoggedTunableNumber("Climb/kV", 0);
  private final LoggedTunableNumber kP = new LoggedTunableNumber("Climb/kP", 10);
  private final LoggedTunableNumber kI = new LoggedTunableNumber("Climb/kI", 0);
  private final LoggedTunableNumber kD = new LoggedTunableNumber("Climb/kD", 0);

  private final LoggedTunableNumber cruiseVelocity =
      new LoggedTunableNumber("Climb/cruiseVelocity", 3000);
  private final LoggedTunableNumber acceleration =
      new LoggedTunableNumber("Climb/acceleration", 150);
  private final LoggedTunableNumber jerk =
      new LoggedTunableNumber("Climb/jerk", 1500);

  /**
   * Two-motor TalonFX climb.
   * @param leaderCanId leader TalonFX CAN ID
   * @param followerCanId follower TalonFX CAN ID
   * @param canBus CAN bus name ("" for rio)
   * @param currentLimitAmps supply current limit for each motor
   * @param invertLeader motor inversion for leader
   * @param followerOpposeLeader true if follower needs opposite output direction
   * @param brake brake/coast mode
   * @param reduction motor rotations per mechanism rotation
   */
  public ClimbIOTalonFX(
      int leaderCanId,
      int followerCanId,
      String canBus,
      int currentLimitAmps,
      boolean invertLeader,
      boolean followerOpposeLeader,
      boolean brake,
      double reduction) {

    this.reduction = reduction;

    leader = new TalonFX(leaderCanId, canBus);
    follower = new TalonFX(followerCanId, canBus);

    leaderCfg = new TalonFXConfiguration();
    followerCfg = new TalonFXConfiguration();

    configureCommon(leaderCfg, currentLimitAmps, brake);
    configureCommon(followerCfg, currentLimitAmps, brake);

    leaderCfg.MotorOutput.Inverted =
        invertLeader ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;

    leader.getConfigurator().apply(leaderCfg);
    follower.getConfigurator().apply(followerCfg);

    slot0Configs = leaderCfg.Slot0;
    motionMagicConfigs = leaderCfg.MotionMagic;

    slot0Configs.kS = kS.get();
    slot0Configs.kV = kV.get();
    slot0Configs.kP = kP.get();
    slot0Configs.kI = kI.get();
    slot0Configs.kD = kD.get();

    motionMagicConfigs.MotionMagicCruiseVelocity = cruiseVelocity.get();
    motionMagicConfigs.MotionMagicAcceleration = acceleration.get();
    motionMagicConfigs.MotionMagicJerk = jerk.get();

    leader.getConfigurator().apply(leaderCfg);

    follower.setControl(
        new Follower(
            leaderCanId,
            followerOpposeLeader ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    leaderPosition = leader.getPosition();
    leaderVelocity = leader.getVelocity();
    leaderAppliedVoltage = leader.getMotorVoltage();
    leaderSupplyCurrent = leader.getSupplyCurrent();
    leaderTorqueCurrent = leader.getTorqueCurrent();
    leaderStatorCurrent = leader.getStatorCurrent();
    leaderTempCelsius = leader.getDeviceTemp();

    followerPosition = follower.getPosition();
    followerVelocity = follower.getVelocity();
    followerAppliedVoltage = follower.getMotorVoltage();
    followerSupplyCurrent = follower.getSupplyCurrent();
    followerTorqueCurrent = follower.getTorqueCurrent();
    followerStatorCurrent = follower.getStatorCurrent();
    followerTempCelsius = follower.getDeviceTemp();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        leaderPosition, leaderVelocity, leaderAppliedVoltage,
        leaderSupplyCurrent, leaderTorqueCurrent, leaderStatorCurrent, leaderTempCelsius,
        followerPosition, followerVelocity, followerAppliedVoltage,
        followerSupplyCurrent, followerTorqueCurrent, followerStatorCurrent, followerTempCelsius);

    leader.optimizeBusUtilization(0, 1);
    follower.optimizeBusUtilization(0, 1);
  }

  private void configureCommon(TalonFXConfiguration cfg, int currentLimitAmps, boolean brake) {
    cfg.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;

    cfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;

    cfg.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = 0.05;
    cfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = 0.05;
    cfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0.05;
  }

  @Override
  public void updateInputs(ClimbIOInputs inputs) {
    inputs.connectedLeader =
        BaseStatusSignal.refreshAll(
                leaderPosition, leaderVelocity, leaderAppliedVoltage,
                leaderSupplyCurrent, leaderTorqueCurrent, leaderStatorCurrent, leaderTempCelsius)
            .isOK();

    inputs.connectedFollower =
        BaseStatusSignal.refreshAll(
                followerPosition, followerVelocity, followerAppliedVoltage,
                followerSupplyCurrent, followerTorqueCurrent, followerStatorCurrent, followerTempCelsius)
            .isOK();

    inputs.positionDegrees = Units.rotationsToDegrees(leaderPosition.getValueAsDouble()) / reduction;
    inputs.velocityDegreesPerSec = Units.rotationsToDegrees(leaderVelocity.getValueAsDouble()) / reduction;

    inputs.targetDegrees = targetDegrees;

    inputs.rotationCountLeader = leaderPosition.getValueAsDouble();
    inputs.rotationCountFollower = followerPosition.getValueAsDouble();

    inputs.appliedVoltageLeader = leaderAppliedVoltage.getValueAsDouble();
    inputs.supplyCurrentAmpsLeader = leaderSupplyCurrent.getValueAsDouble();
    inputs.torqueCurrentAmpsLeader = leaderTorqueCurrent.getValueAsDouble();
    inputs.statorCurrentAmpsLeader = leaderStatorCurrent.getValueAsDouble();
    inputs.tempCelsiusLeader = leaderTempCelsius.getValueAsDouble();

    inputs.appliedVoltageFollower = followerAppliedVoltage.getValueAsDouble();
    inputs.supplyCurrentAmpsFollower = followerSupplyCurrent.getValueAsDouble();
    inputs.torqueCurrentAmpsFollower = followerTorqueCurrent.getValueAsDouble();
    inputs.statorCurrentAmpsFollower = followerStatorCurrent.getValueAsDouble();
    inputs.tempCelsiusFollower = followerTempCelsius.getValueAsDouble();
  }

  @Override
  public void setVoltage(double voltage) {
    leader.setVoltage(voltage);
  }

  @Override
  public void setPositionDegrees(double degrees) {
    MotionMagicVoltage mmv = new MotionMagicVoltage(0);
    double motorRotations = Units.degreesToRotations(degrees) * reduction;
    leader.setControl(mmv.withPosition(motorRotations));
    targetDegrees = degrees;
  }

  @Override
  public void stop() {
    leader.set(0);
  }

  @Override
  public void resetRotationCount() {
    leader.setPosition(0);
    follower.setPosition(0);
    targetDegrees = 0.0;
  }
}