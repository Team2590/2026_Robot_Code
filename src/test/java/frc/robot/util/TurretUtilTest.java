package frc.robot.util;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.mockito.MockedStatic;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.subsystems.drive.Drive;

import java.util.stream.Stream;

@DisplayName("TurretUtil Tests")
public class TurretUtilTest {
    
    private static final double DELTA = 0.001; // Tolerance for double comparisons
    private static final double CLOCKWISE_LIMIT = SubsystemConstants.TurretConstants.TURRET_CLOCKWISE_LIMIT;
    private static final double COUNTER_CLOCKWISE_LIMIT = SubsystemConstants.TurretConstants.TURRET_COUNTER_CLOCKWISE_LIMIT;
    
    private Drive mockDrive;
    
    @BeforeEach
    void setUp() {
        mockDrive = mock(Drive.class);
    }
    
    static Stream<Arguments> provideTurretAngleTestCases() {
        return Stream.of(
            Arguments.of(0.0, 0.0, 0.0, 0.0, 
                "No rotation needed: target and current both at 0"),
            
            Arguments.of(90.0, 0.0, 0.0, 90.0, 
                "Simple positive rotation: target 90°"),
            
            Arguments.of(-90.0, 0.0, 0.0, -90.0, 
                "Simple negative rotation: target -90°"),
            
            Arguments.of(45.0, 0.0, 50.0, 45.0, 
                "Minor adjustment: from 50° to 45°"),
            
            Arguments.of(100.0, 0.0, 0.0, -260.0,
                "Field 100°: +100° and -260° both in range; above CLOSE_THRESHOLD from 0° so midpoint rule picks -260°"),
            
            Arguments.of(-100.0, 0.0, 0.0, -100.0,
                "Normal case: -100° rotation"),
            
            Arguments.of(90.0, 45.0, 0.0, 45.0, 
                "Robot at 45°: field 90° -> robot-relative 45°"),
            
            Arguments.of(180.0, 90.0, 0.0, 90.0, 
                "Robot at 90°: field 180° -> robot-relative 90°"),
            
            Arguments.of(0.0, 90.0, 0.0, -90.0, 
                "Robot at 90°: field 0° -> robot-relative -90°"),
            
            Arguments.of(45.0, 30.0, 10.0, 15.0,
                "Robot at 30°: field 45° -> robot-relative 15°"),
            
            Arguments.of(SubsystemConstants.TurretConstants.TURRET_COUNTER_CLOCKWISE_LIMIT + 46.0, // 181
                         0.0, 0.0, -179.0,
                "Safety near positive edge: 181° field target becomes -179° within [-244, 135]"),

            Arguments.of(-SubsystemConstants.TurretConstants.TURRET_CLOCKWISE_LIMIT - 1.0,
                         0.0, 0.0, 89.0,
                "Safety near negative edge: field one degree past CW limit wraps to 89° in [-270, 135]"),

            Arguments.of(350.0, 0.0, 10.0, -10.0,
                "Wrap around 0 reverse: current 10°, target -10° (equiv 350°)"),

            Arguments.of(-170.0, 0.0, 170.0, -170.0,
                "Near 180° boundary (new limits): prefer -170° within [-244, 135]"),

            Arguments.of(360.0, 0.0, 0.0, 0.0,
                "360° wraps to 0°"),

            Arguments.of(720.0, 0.0, 0.0, 0.0,
                "720° (two full rotations) wraps to 0°"),

            Arguments.of(270.0, 0.0, 0.0, -90.0,
                "270° wraps to -90° in [-180, 180) range"),

            Arguments.of(-270.0, 0.0, 0.0, 90.0,
                "-270° wraps to 90° in [-180, 180) range"),

            Arguments.of(315.0, 45.0, 250.0, -90.0,
                "Robot at 45°: field 315° chooses in-range representation -90°"),

            Arguments.of(271.0, 0.0, 0.0, -89.0,
                "Beyond 270° threshold: 271° uses alternative (271-180=91°, wraps to -89°)")
        );
    }
   
    @ParameterizedTest(name = "[{index}] {4}")
    @MethodSource("provideTurretAngleTestCases")
    @DisplayName("Table-driven turret angle tests")
    void testGetSafeTurretAngleDeg(
            double desiredFieldDeg,
            double robotYawDeg,
            double currentTurretDeg,
            double expectedResult,
            String description) {
        
        Pose2d mockPose = new Pose2d(0, 0, Rotation2d.fromDegrees(robotYawDeg));
        when(mockDrive.getPose()).thenReturn(mockPose);
        
        try (MockedStatic<RobotState> mockedRobotState = mockStatic(RobotState.class)) {
            mockedRobotState.when(RobotState::getDrive).thenReturn(mockDrive);
            
            double result = TurretUtil.getSafeTurretAngleDeg(desiredFieldDeg, currentTurretDeg);
            
            assertEquals(expectedResult, result, DELTA,
                String.format("%s\nInputs: field=%.1f°, robot=%.1f°, current=%.1f°\nExpected: %.1f°, Got: %.1f°", 
                    description, desiredFieldDeg, robotYawDeg, currentTurretDeg, expectedResult, result));
        }
    }
    
    @Test
    @DisplayName("Result always within physical limits [-244, 135]")
    void testResultsAlwaysWithinLimits() {
        Pose2d mockPose = new Pose2d(0, 0, Rotation2d.fromDegrees(0.0));
        when(mockDrive.getPose()).thenReturn(mockPose);
        
        try (MockedStatic<RobotState> mockedRobotState = mockStatic(RobotState.class)) {
            mockedRobotState.when(RobotState::getDrive).thenReturn(mockDrive);
            
            for (double field = -720; field <= 720; field += 37.3) {
                for (double current = -720; current <= 720; current += 41.7) {
                    double result = TurretUtil.getSafeTurretAngleDeg(field, current);
                    
                    assertTrue(result >= -CLOCKWISE_LIMIT && result <= COUNTER_CLOCKWISE_LIMIT,
                        String.format("Result %.2f° out of bounds [-%.0f, %.0f] for field=%.2f°, current=%.2f°",
                            result, CLOCKWISE_LIMIT, COUNTER_CLOCKWISE_LIMIT, field, current));
                }
            }
        }
    }
    
    @Test
    @DisplayName("Zero movement when already at target (within 0.1°)")
    void testZeroMovementWhenAtTarget() {
        Pose2d mockPose = new Pose2d(0, 0, Rotation2d.fromDegrees(0.0));
        when(mockDrive.getPose()).thenReturn(mockPose);
        
        try (MockedStatic<RobotState> mockedRobotState = mockStatic(RobotState.class)) {
            mockedRobotState.when(RobotState::getDrive).thenReturn(mockDrive);
            
            // Only angles within physical range [-244, 135]; -360/-270 normalize to 0°/90° so exclude them
            double[] angles = {-244, -180, -135, -90, -45, 0, 45, 90, 120, 135};
            
            for (double angle : angles) {
                double result = TurretUtil.getSafeTurretAngleDeg(angle, angle);
                assertEquals(angle, result, DELTA,
                    String.format("When current and target both %.1f°, should not change", angle));
            }
        }
    }
    
    @Test
    @DisplayName("Avoids leaving [-244, 135] near positive edge")
    void testAvoidsExceedingPositiveLimit() {
        Pose2d mockPose = new Pose2d(0, 0, Rotation2d.fromDegrees(0.0));
        when(mockDrive.getPose()).thenReturn(mockPose);
        
        try (MockedStatic<RobotState> mockedRobotState = mockStatic(RobotState.class)) {
            mockedRobotState.when(RobotState::getDrive).thenReturn(mockDrive);
            
            double result = TurretUtil.getSafeTurretAngleDeg(181.0, 0.0);
            
            assertTrue(result >= -CLOCKWISE_LIMIT && result <= COUNTER_CLOCKWISE_LIMIT,
                String.format("Result %.2f° should stay within [-%.0f, %.0f] near positive edge",
                    result, CLOCKWISE_LIMIT, COUNTER_CLOCKWISE_LIMIT));
        }
    }
    
    @Test
    @DisplayName("Scenario: Tracking stationary target while robot rotates")
    void testTrackingWhileRotating() {
        try (MockedStatic<RobotState> mockedRobotState = mockStatic(RobotState.class)) {
            mockedRobotState.when(RobotState::getDrive).thenReturn(mockDrive);
            
            double fieldTarget = 90.0;
            
            when(mockDrive.getPose()).thenReturn(new Pose2d(0, 0, Rotation2d.fromDegrees(0.0)));
            double result1 = TurretUtil.getSafeTurretAngleDeg(fieldTarget, 0);
            assertEquals(90.0, result1, DELTA, "Robot at 0°: turret should be at 90°");
            
            when(mockDrive.getPose()).thenReturn(new Pose2d(0, 0, Rotation2d.fromDegrees(45.0)));
            double result2 = TurretUtil.getSafeTurretAngleDeg(fieldTarget, result1);
            assertEquals(45.0, result2, DELTA, "Robot at 45°: turret should be at 45°");
            
            when(mockDrive.getPose()).thenReturn(new Pose2d(0, 0, Rotation2d.fromDegrees(90.0)));
            double result3 = TurretUtil.getSafeTurretAngleDeg(fieldTarget, result2);
            assertEquals(0.0, result3, DELTA, "Robot at 90°: turret should be at 0°");
        }
    }

    @Test
    @DisplayName("Scenario: Repeated targets stay within [-244, 135] while sweeping")
    void testSafetyWhileSweepingAcrossEdges() {
        Pose2d mockPose = new Pose2d(0, 0, Rotation2d.fromDegrees(0.0));
        when(mockDrive.getPose()).thenReturn(mockPose);

        try (MockedStatic<RobotState> mockedRobotState = mockStatic(RobotState.class)) {
            mockedRobotState.when(RobotState::getDrive).thenReturn(mockDrive);

            double[] fieldTargets = {181, 200, 270, 315, 359, -181, -270, -359};
            double current = 0.0;

            for (double fieldTarget : fieldTargets) {
                double result = TurretUtil.getSafeTurretAngleDeg(fieldTarget, current);

                assertTrue(result >= -CLOCKWISE_LIMIT && result <= COUNTER_CLOCKWISE_LIMIT,
                    String.format("Result %.2f° out of bounds [-%.0f, %.0f] for field target %.2f°",
                        result, CLOCKWISE_LIMIT, COUNTER_CLOCKWISE_LIMIT, fieldTarget));

                current = result;
            }
        }
    }

}
