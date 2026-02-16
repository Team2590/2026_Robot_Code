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
            
            Arguments.of(100.0, 0.0, 0.0, 100.0,
                "Normal case: 100° rotation"),
            
            Arguments.of(-100.0, 0.0, 0.0, -100.0,
                "Normal case: -100° rotation"),
            
            Arguments.of(90.0, 45.0, 0.0, 45.0, 
                "Robot at 45°: field 90° -> robot-relative 45°"),
            
            Arguments.of(180.0, 90.0, 0.0, 90.0, 
                "Robot at 90°: field 180° -> robot-relative 90°"),
            
            Arguments.of(0.0, 90.0, 0.0, -90.0, 
                "Robot at 90°: field 0° -> robot-relative -90°"),
            
            Arguments.of(45.0, 30.0, 10.0, 25.0, 
                "Robot at 30°: field 45° -> robot-relative 15° (uses safety path: 15+10=25)"),
            
            Arguments.of(181.0, 0.0, 0.0, 181.0, 
                "SAFETY: target 181° stays at 181° (avoids -179° near -180 limit)"),
            
            Arguments.of(-181.0, 0.0, 0.0, 179.0,
                "SAFETY: target -181° becomes 179° (wraps to safe side)"),
            
            Arguments.of(179.0, 0.0, 0.0, 179.0,
                "Just below 180°: stays at 179°"),
            
            Arguments.of(-179.0, 0.0, 0.0, -179.0,
                "Just above -180°: stays at -179°"),
            
            Arguments.of(200.0, 0.0, 0.0, 200.0,
                "SAFETY: target 200° stays (within |270| threshold)"),
            
            Arguments.of(-200.0, 0.0, 0.0, 160.0,
                "SAFETY: target -200° wraps to 160° (uses closest equivalent)"),
            
            Arguments.of(10.0, 0.0, 350.0, 360.0,
                "Wrap around 0: current 350°, target 10° -> 370° clamped to 360°"),
            
            Arguments.of(350.0, 0.0, 10.0, -10.0,
                "Wrap around 0 reverse: current 10°, target -10° (equiv 350°)"),
            
            Arguments.of(-170.0, 0.0, 170.0, 0.0,
                "Near 180° boundary: current 170°, target -170° wraps, movement > 150° triggers safety: -170+170=0°"),
            
            Arguments.of(170.0, 0.0, -170.0, 170.0,
                "Near -180° boundary: current -170°, target 170° (direct)"),
            
            Arguments.of(360.0, 0.0, 0.0, 0.0,
                "360° wraps to 0°"),
            
            Arguments.of(720.0, 0.0, 0.0, 0.0,
                "720° (two full rotations) wraps to 0°"),
            
            Arguments.of(270.0, 0.0, 0.0, -90.0,
                "270° wraps to -90° in [-180, 180) range"),
            
            Arguments.of(-270.0, 0.0, 0.0, 90.0,
                "-270° wraps to 90° in [-180, 180) range"),
            
            Arguments.of(180.0, 0.0, 0.0, 180.0,
                "180° stays at 180° (wraps to -180, but uses closest path which gives 180)"),
            
            Arguments.of(-180.0, 0.0, 0.0, -180.0,
                "-180° stays at -180°"),
            
            Arguments.of(0.0, 180.0, 0.0, -180.0,
                "Robot at 180°: field 0° -> robot-relative -180°"),
            
            Arguments.of(10.0, 0.0, 360.0, 360.0,
                "Current at max limit (360°): stays at 360° (within 0.1° tolerance)"),
            
            Arguments.of(10.0, 0.0, -180.0, -170.0,
                "Current at min limit (-180°): moves to -170°"),
            
            Arguments.of(181.0, 0.0, 170.0, 351.0,
                "SAFETY with current offset: target 181°, current 170° -> 181+170=351°"),
            
            Arguments.of(315.0, 45.0, 250.0, 360.0,
                "Robot at 45°: field 315° -> robot-relative 270°, safety: 270+250=520, clamped to 360°"),
            
            Arguments.of(271.0, 0.0, 0.0, -89.0,
                "Beyond 270° threshold: 271° uses alternative (271-180=91°, wraps to -89°)"),
            
            Arguments.of(5.0, 0.0, 355.0, 360.0, 
                "Custom: Small angle transition near 0/360 boundary"),
            
            Arguments.of(0.0, 180.0, 0.0, -180.0, 
                "Custom: Robot reversed, target forward")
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
    @DisplayName("Result always within physical limits [-180, 360]")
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
            
            double[] angles = {-180, -90, 0, 45, 90, 135, 180};
            
            for (double angle : angles) {
                double result = TurretUtil.getSafeTurretAngleDeg(angle, angle);
                assertEquals(angle, result, DELTA,
                    String.format("When current and target both %.1f°, should not change", angle));
            }
        }
    }
    
    @Test
    @DisplayName("Avoids dangerous -180° limit when target is 181°")
    void testAvoidsDangerousNegative180Limit() {
        Pose2d mockPose = new Pose2d(0, 0, Rotation2d.fromDegrees(0.0));
        when(mockDrive.getPose()).thenReturn(mockPose);
        
        try (MockedStatic<RobotState> mockedRobotState = mockStatic(RobotState.class)) {
            mockedRobotState.when(RobotState::getDrive).thenReturn(mockDrive);
            
            double result = TurretUtil.getSafeTurretAngleDeg(181.0, 0.0);
            
            assertEquals(181.0, result, DELTA,
                "Should use 181° instead of -179° to avoid dangerous -180° limit");
            
            assertNotEquals(-179.0, result, DELTA,
                "Should NOT use -179° as it's too close to -180° limit");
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
    @DisplayName("Scenario: Safety logic prevents dangerous movements")
    void testSafetyLogicPreventsHazardousAngles() {
        Pose2d mockPose = new Pose2d(0, 0, Rotation2d.fromDegrees(0.0));
        when(mockDrive.getPose()).thenReturn(mockPose);
        
        try (MockedStatic<RobotState> mockedRobotState = mockStatic(RobotState.class)) {
            mockedRobotState.when(RobotState::getDrive).thenReturn(mockDrive);
            
            double[] dangerousTargets = {181, 182, 185, 190, 200};
            
            for (double target : dangerousTargets) {
                double result = TurretUtil.getSafeTurretAngleDeg(target, 0);
                
                assertTrue(result > -180 + 10 || result > 0,
                    String.format("Target %.0f° should avoid area near -180°, got %.1f°", 
                        target, result));
            }
        }
    }
    
    @Test
    @DisplayName("Scenario: Smooth transitions across 0° boundary")
    void testSmoothTransitionsAcrossZero() {
        Pose2d mockPose = new Pose2d(0, 0, Rotation2d.fromDegrees(0.0));
        when(mockDrive.getPose()).thenReturn(mockPose);
        
        try (MockedStatic<RobotState> mockedRobotState = mockStatic(RobotState.class)) {
            mockedRobotState.when(RobotState::getDrive).thenReturn(mockDrive);
            
            double result = TurretUtil.getSafeTurretAngleDeg(5.0, 355.0);
            
            assertTrue(result >= 360.0 - DELTA,
                String.format("Should smoothly transition from 355° to ~365° (clamped to 360°), got %.1f°", 
                    result));
        }
    }
}
