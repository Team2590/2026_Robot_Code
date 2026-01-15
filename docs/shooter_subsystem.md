# Shooter Subsystem Documentation

## Overview

The Shooter subsystem is designed for the 2026 FRC Reefscape game. It features a flywheel-based shooting mechanism with a hopper/feeder system for scoring algae game pieces.

## Architecture

The subsystem follows the AdvantageKit IO layering pattern with three main components:

### 1. **ShooterIO** (Interface)
Defines the contract for hardware/simulation implementations with auto-logged inputs:
- **Flywheel metrics**: position, velocity, voltage, current, temperature
- **Feeder metrics**: position, velocity, voltage, current, temperature  
- **State tracking**: algae detection, shot counter

### 2. **ShooterIOTalonFX** (Real Hardware)
Implementation for actual robot hardware:
- **Flywheel Motor**: CAN ID 20 (default), 1.5:1 gear reduction
- **Feeder Motor**: CAN ID 21 (default), 3:1 gear reduction
- Uses CTRE Phoenix 6 TalonFX motor controllers
- Current limits: 40A (flywheel), 30A (feeder)
- Flywheel in Coast mode for quick spindown
- Feeder in Brake mode for precise control

### 3. **ShooterIOSim** (Simulation)
Physics-based simulation for testing:
- **Flywheel**: 2x NEO motors, high inertia for realistic momentum
- **Feeder**: 1x NEO 550 motor, low inertia for responsive feeding
- Simulates velocity drops when shooting
- Automatic shot detection based on motor states

### 4. **Shooter** (Main Subsystem)
High-level command interface with pre-configured commands:
- `shoot()`: Full auto shoot (spins flywheel, feeds when ready)
- `spinUpFull()`: Spin flywheel to full speed
- `spinUpIdle()`: Spin flywheel to idle speed
- `feedManual()`: Manually run feeder
- `reverseFeeder()`: Reverse feeder to unjam
- `resetCounter()`: Reset shot counter

## Key Bindings

The following joystick controls are configured in `RobotContainer.java`:

| Button | Action | Description |
|--------|--------|-------------|
| Right Joystick Trigger (1) | Full Auto Shoot | Spins flywheel and auto-feeds when ready |
| Right Joystick Button 2 | Spin Up Flywheel | Spins flywheel to full speed (hold) |
| Right Joystick Button 3 | Manual Feed | Runs feeder manually (hold) |
| Right Joystick Button 4 | Reverse Feeder | Reverses feeder to clear jams (hold) |
| Right Joystick Button 5 | Reset Counter | Resets the shot counter |

## Operating Parameters

```java
// Voltages
FLYWHEEL_IDLE_VOLTAGE = 2.0V      // Low speed for standby
FLYWHEEL_SHOOT_VOLTAGE = 12.0V    // Full speed for shooting
FEEDER_FEED_VOLTAGE = 8.0V        // Forward feed speed
FEEDER_REVERSE_VOLTAGE = -6.0V    // Reverse for unjamming

// Velocity Threshold
FLYWHEEL_READY_THRESHOLD = 100.0 rad/s  // ~955 RPM minimum for shooting
```

## AdvantageScope Visualization

All shooter data is logged to NetworkTables and can be visualized in AdvantageScope:

### Key Logged Values

```
/Shooter/
├── FlywheelConnected          (boolean)
├── FeederConnected            (boolean)
├── FlywheelPositionRads       (double)
├── FlywheelVelocityRadsPerSec (double)
├── FlywheelRPM                (double) - Computed value
├── FlywheelAppliedVoltage     (double)
├── FlywheelSupplyCurrentAmps  (double)
├── FlywheelTorqueCurrentAmps  (double)
├── FlywheelTempCelsius        (double)
├── FeederPositionRads         (double)
├── FeederVelocityRadsPerSec   (double)
├── FeederRPM                  (double) - Computed value
├── FeederAppliedVoltage       (double)
├── FeederSupplyCurrentAmps    (double)
├── FeederTorqueCurrentAmps    (double)
├── FeederTempCelsius          (double)
├── AlgaeInHopper             (boolean)
├── ShotsFired                (int)
└── FlywheelReady             (boolean) - Computed value
```

### Recommended AdvantageScope Graphs

1. **Flywheel Performance**
   - X-axis: Time
   - Y-axis: `Shooter/FlywheelRPM` (line graph)
   - Add threshold line at 955 RPM

2. **Current Draw**
   - X-axis: Time
   - Y-axes: 
     - `Shooter/FlywheelSupplyCurrentAmps` (blue)
     - `Shooter/FeederSupplyCurrentAmps` (red)

3. **Shot Counter**
   - X-axis: Time
   - Y-axis: `Shooter/ShotsFired` (step graph)

4. **State Indicators**
   - Boolean indicators for:
     - `Shooter/FlywheelReady`
     - `Shooter/AlgaeInHopper`
     - `Shooter/FlywheelConnected`
     - `Shooter/FeederConnected`

## Testing in Simulation

1. **Start the robot simulator**:
   ```bash
   ./gradlew simulateJava
   ```

2. **Open AdvantageScope** and connect to the robot (localhost:5800 for NetworkTables)

3. **Test the controls**:
   - Press Right Joystick Button 2 to spin up the flywheel
   - Watch `Shooter/FlywheelRPM` increase to ~955+ RPM
   - Press Right Joystick Trigger to auto-shoot
   - Observe `Shooter/ShotsFired` increment and flywheel velocity dip

4. **Monitor health**:
   - Check temperature values remain reasonable
   - Verify current draw is within limits
   - Confirm connection status

## Hardware Configuration

To use on real hardware, ensure the following:

1. **CAN IDs are correct** in `RobotState.java`:
   ```java
   shooter = new Shooter(
       new ShooterIOTalonFX(
           20,           // Flywheel CAN ID
           21,           // Feeder CAN ID  
           "canivore",   // CAN bus name
           1.5,          // Flywheel gear reduction
           3.0));        // Feeder gear reduction
   ```

2. **Motor directions** are correct (adjust `InvertedValue` in `ShooterIOTalonFX.java` if needed)

3. **Current limits** are appropriate for your motors

4. **Sensor installation** (optional):
   - Add beam-break sensor for `algaeInHopper` detection
   - Implement in `ShooterIOTalonFX.updateInputs()`

## Troubleshooting

### Flywheel won't reach speed
- Check voltage (`FlywheelAppliedVoltage` should be 12V)
- Check current draw (shouldn't hit 40A limit constantly)
- Verify motor inversion settings
- Check for mechanical binding

### Feeder not feeding
- Check `FeederAppliedVoltage` is 8V when commanded
- Verify motor direction is correct
- Check current draw for stalls/jams
- Try reverse feeder command (Button 4)

### Shots not counting
- Verify flywheel reaches threshold speed (100 rad/s)
- Check feeder is running when shooting
- For real hardware, implement beam-break sensor

### AdvantageScope shows no data
- Verify robot code is running
- Check NetworkTables connection (port 5800)
- Ensure Logger.processInputs() is called in Shooter.periodic()
- Verify AdvantageKit is properly configured

## Future Enhancements

- [ ] Add beam-break sensor for reliable algae detection
- [ ] Implement closed-loop velocity control for consistent shots
- [ ] Add automatic shot distance compensation
- [ ] Integrate with vision system for auto-aiming
- [ ] Add shot timing/cadence limits
- [ ] Implement maintenance mode with motor health checks
