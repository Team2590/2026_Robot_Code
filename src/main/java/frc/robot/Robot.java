// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Autos.NemesisAutoBuilder;
import frc.robot.CommandFactories.IntakeFactory;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;

import java.util.Optional;

/**
 * The methods in this class are called automatically corresponding to each
 * mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the
 * package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends LoggedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;
  private final RobotState robotState;
  private String lastDisabledAutoName;
  /** Refreshes auto start pose preview when alliance becomes available or changes. */
  private Optional<Alliance> lastDisabledAlliance = Optional.empty();
  /** Headless sim: enable robot on first simulationPeriodic after start pose is applied. */
  private boolean simHarnessEnablePending = false;
  /** FPGA time when the headless harness enabled autonomous. */
  private double simAutoEnabledAtSec = Double.NaN;
  /** Disable has been requested; exit on the following cycle after commands cancel. */
  private boolean simAutoDisablePending = false;

  /** Field autonomous period. Headless sim ends when this elapses. */
  private static final double SIM_AUTO_PERIOD_SEC = 15.0;

  /** Driver and operator ports. Button 5 is the Xbox left bumper. */
  private static final int[] SIM_XBOX_PORTS = {0, 1};
  private static final int SIM_XBOX_BUTTONS = XboxController.Button.kRightStick.value;
  private static final int SIM_XBOX_AXES = 6;
  private static final int SIM_XBOX_POVS = 1;

  /**
   * This function is run when the robot is first started up and should be used
   * for any
   * initialization code.
   */
  public Robot() {
    // Joystick bindings are created below. In sim the ports are empty until we publish
    // controllers, and the first read logs an unplugged-controller warning.
    if (RobotBase.isSimulation()) {
      connectSimXboxControllers();
      DriverStation.refreshData();
    }

    // Instantiate our RobotContainer. This will perform all our button bindings,
    // and put our
    // autonomous chooser on the dashboard.
    switch (SubsystemConstants.currentMode) {
      case REPLAY:
        // Replaying a log, set up replay source
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
      default:
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        break;
    }
    Logger.recordMetadata("ProjectName", "2026_Robot_Code");
    Logger.recordMetadata("GitSHA", BuildInfo.GIT_SHA);
    Logger.recordMetadata("GitBranch", BuildInfo.GIT_BRANCH);
    Logger.recordMetadata("GitDirty", Boolean.toString(BuildInfo.GIT_DIRTY));
    Logger.recordMetadata("GitPushed", Boolean.toString(BuildInfo.GIT_PUSHED));

    Logger.start();
    robotState = new RobotState();
    m_robotContainer = new RobotContainer();
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items
   * like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>
   * This runs after the mode specific periodic functions, but before LiveWindow
   * and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // Runs the Scheduler. This is responsible for polling buttons, adding
    // newly-scheduled
    // commands, running already-scheduled commands, removing finished or
    // interrupted commands,
    // and running subsystem periodic() methods. This must be called from the
    // robot's periodic
    // block in order for anything in the Command-based framework to work.
    CommandScheduler.getInstance().run();
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {
  }

  @Override
  public void disabledPeriodic() {
    Optional<Alliance> alliance = DriverStation.getAlliance();
    NemesisAutoBuilder.getSelectedAutoName().ifPresent((selectedAutoName) -> {
      boolean nameChanged = !selectedAutoName.equals(lastDisabledAutoName);
      boolean allianceChanged = !alliance.equals(lastDisabledAlliance);
      if (nameChanged || allianceChanged) {
        lastDisabledAutoName = selectedAutoName;
        lastDisabledAlliance = alliance;
        NemesisAutoBuilder.getStartPoseForAutoName(selectedAutoName).ifPresent((startPose) -> {
          RobotState.getDrive().setPose(startPose);
          RobotState.getLocalization().setQuestPose(new Pose3d(startPose));
        });
      }
    });
  }

  /**
   * This autonomous runs the autonomous command selected by your
   * {@link RobotContainer} class.
   */
  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
  }

  @Override
  public void teleopInit() {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {
  }

  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {
  }

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {
    connectSimXboxControllers();

    String simAuto = System.getProperty("sim.auto");
    if (simAuto == null || simAuto.isBlank()) {
      return;
    }

    NemesisAutoBuilder.forceSelection(simAuto.trim());

    AllianceStationID station = AllianceStationID.Blue1;
    String simAlliance = System.getProperty("sim.alliance");
    if (simAlliance != null && simAlliance.equalsIgnoreCase("red")) {
      station = AllianceStationID.Red1;
    }

    DriverStationSim.setDsAttached(true);
    DriverStationSim.setFmsAttached(true);
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.setEStop(false);
    DriverStationSim.notifyNewData();

    simHarnessEnablePending = true;
    Logger.recordOutput("SimHarness/Armed", true);
    Logger.recordOutput("SimHarness/AllianceStation", station.toString());
  }

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
    connectSimXboxControllers();

    if (simHarnessEnablePending) {
      simHarnessEnablePending = false;
      simAutoEnabledAtSec = Timer.getFPGATimestamp();
      DriverStationSim.setMatchTime(SIM_AUTO_PERIOD_SEC);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      Logger.recordOutput("SimHarness/Enabled", true);
      System.out.println("[SimHarness] Autonomous enabled for " + SIM_AUTO_PERIOD_SEC + "s");
      return;
    }

    if (Double.isNaN(simAutoEnabledAtSec)) {
      return;
    }

    // One full disabled cycle has run, so the scheduler has cancelled the auto.
    if (simAutoDisablePending) {
      Logger.recordOutput("SimHarness/Exiting", true);
      System.out.println("[SimHarness] Autonomous period ended; exiting");
      Logger.end();
      System.exit(0);
    }

    double elapsedSec = Timer.getFPGATimestamp() - simAutoEnabledAtSec;
    double matchTimeSec = Math.max(0.0, SIM_AUTO_PERIOD_SEC - elapsedSec);
    DriverStationSim.setMatchTime(matchTimeSec);
    if (elapsedSec >= SIM_AUTO_PERIOD_SEC) {
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      simAutoDisablePending = true;
      Logger.recordOutput("SimHarness/AutoPeriodEnded", true);
      return;
    }
    DriverStationSim.notifyNewData();
  }

  /**
   * Headless sim has no driver station, so joystick ports start empty and every button binding
   * logs an unplugged-controller warning. Present Xbox controllers on the ports the robot reads.
   * Counts already supplied by the sim GUI are left alone.
   */
  private static void connectSimXboxControllers() {
    boolean updated = false;
    for (int port : SIM_XBOX_PORTS) {
      if (DriverStation.getStickButtonCount(port) >= SIM_XBOX_BUTTONS
          && DriverStation.getStickAxisCount(port) >= SIM_XBOX_AXES
          && DriverStation.getStickPOVCount(port) >= SIM_XBOX_POVS) {
        continue;
      }
      DriverStationSim.setJoystickButtonCount(port, SIM_XBOX_BUTTONS);
      DriverStationSim.setJoystickAxisCount(port, SIM_XBOX_AXES);
      DriverStationSim.setJoystickPOVCount(port, SIM_XBOX_POVS);
      DriverStationSim.setJoystickIsXbox(port, true);
      DriverStationSim.setJoystickType(port, GenericHID.HIDType.kXInputGamepad.value);
      DriverStationSim.setJoystickName(port, "Sim Xbox " + port);
      updated = true;
    }
    if (updated) {
      DriverStationSim.notifyNewData();
    }
  }
}
