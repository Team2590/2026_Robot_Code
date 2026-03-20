package frc.robot.CommandFactories;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class IntakeFactory {
    public static Command runIntake0() {
        return Commands.sequence(
                Commands.runOnce(() -> CommandScheduler.getInstance().schedule(deployIntake0AndStow1())),
                Commands.run(
                        () -> RobotState.getIntake().getIO0()
                                .setVoltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE),
                        RobotState.getIntake()));
    }

    public static Command runIntake1() {
        return Commands.sequence(
                Commands.runOnce(() -> CommandScheduler.getInstance().schedule(deployIntake1AndStow0())),
                Commands.run(
                        () -> RobotState.getIntake().getIO1()
                                .setVoltage(SubsystemConstants.Intake1ConstantsMilano.INTAKE_VOLTAGE),
                        RobotState.getIntake()));
    }

    public static Command setIntake0HomePos() {
        return Commands.parallel(
                Commands.runOnce(
                        () -> RobotState.getIntakeArm().intakeArmIO0
                                .setPosition(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_HOME_POS),
                        RobotState.getIntakeArm()),
                Commands.run(
                        () -> RobotState.getIntake().getIO0().setVoltage(0),
                        RobotState.getIntake()));
    }

    public static Command setIntake1HomePos() {
        return Commands.parallel(
                Commands.runOnce(
                        () -> RobotState.getIntakeArm().intakeArmIO1
                                .setPosition(SubsystemConstants.IntakeArm1ConstantsMilano.INTAKE_HOME_POS),
                        RobotState.getIntakeArm()),
                Commands.run(
                        () -> RobotState.getIntake().getIO1().setVoltage(0),
                        RobotState.getIntake()));
    }

    public static Command deployIntake0AndStow1() {
        return Commands.sequence(
                Commands.runOnce(
                        () -> RobotState.getIntakeArm().intakeArmIO1
                                .setPosition(SubsystemConstants.IntakeArm1ConstantsMilano.INTAKE_HOME_POS),
                        RobotState.getIntakeArm()),
                Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArm1AtTarget()),
                Commands.runOnce(() -> RobotState.getIntake().getIO1().setVoltage(0)),
                Commands.runOnce(
                        () -> RobotState.getIntakeArm().intakeArmIO0
                                .setPosition(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS),
                        RobotState.getIntakeArm()),
                Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArm0AtTarget()));
    }

    public static Command deployIntake1AndStow0() {
        return Commands.sequence(
                Commands.runOnce(
                        () -> RobotState.getIntakeArm().intakeArmIO0
                                .setPosition(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_HOME_POS),
                        RobotState.getIntakeArm()),
                Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArm0AtTarget()),
                Commands.runOnce(() -> RobotState.getIntake().getIO0().setVoltage(0)),
                Commands.runOnce(
                        () -> RobotState.getIntakeArm().intakeArmIO1
                                .setPosition(SubsystemConstants.IntakeArm1ConstantsMilano.INTAKE_DOWN_POS),
                        RobotState.getIntakeArm()),
                Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArm1AtTarget()));
    }
    // should with timeout be implemented?

}
