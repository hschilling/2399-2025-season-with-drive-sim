package frc.robot.subsystems.coralIntake;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.CommandFactory.Setpoint;
import frc.robot.Constants.SpeedConstants;

/**
 * Simulation implementation of the CoralIntakeIO interface.
 *
 * Simulates a single NEO Vortex motor running an intake mechanism with a 5:1 gear reduction.
 * The simulation models motor physics, current draw, and stall detection for testing
 * coral game piece manipulation without physical hardware.
 *
 * Key Features:
 * - Physics-based motor simulation using WPILib's DCMotorSim
 * - Realistic current draw based on load
 * - Stall detection when current exceeds threshold
 * - Support for intake, outtake, and passive holding modes
 */
public class CoralIntakeSim implements CoralIntakeIO {
    private static final double LOOP_PERIOD_SECS = 0.02;

    // Motor and gearing configuration
    // Beta robot uses NEO Vortex with 5:1 gear reduction
    private static final double GEAR_RATIO = 5.0;

    // Moment of inertia for intake rollers (kg*m^2)
    // Smaller value for lightweight roller mechanism
    private static final double MOI = 0.001;

    // Stall detection threshold (amps)
    // When current exceeds this, we assume a coral is being held
    private static final double STALL_CURRENT_THRESHOLD = 25.0;

    // Simulate mechanical resistance when holding a coral
    // This adds extra load to make the motor draw more current
    private static final double CORAL_HOLDING_RESISTANCE = 0.5; // Nm of torque

    // Motor simulation
    private final DCMotorSim motorSim;

    // Control state
    private double desiredVelocityRPM = 0.0;
    private double appliedVolts = 0.0;
    private double previousVelocity = 0.0;  // For derivative on measurement instead of error

    // Game piece state
    private boolean hasCoral = false;
    private double timeWithHighCurrent = 0.0;
    private static final double STALL_DEBOUNCE_TIME = 0.25; // seconds

    /**
     * Creates a new simulated coral intake.
     * Uses a NEO Vortex motor with 5:1 gear reduction.
     */
    public CoralIntakeSim() {
        // Create motor simulation for NEO Vortex
        DCMotor gearbox = DCMotor.getNeoVortex(1);
        motorSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(gearbox, MOI, GEAR_RATIO),
            gearbox
        );
    }

    @Override
    public void intake() {
        desiredVelocityRPM = SpeedConstants.BETA_CORAL_INTAKE_SPEED.in(RPM);
    }

    @Override
    public void setOuttakeSpeed(Setpoint setpoint) {
        double desiredVelocity = 0;
        if (setpoint == Setpoint.L_ONE) {
            desiredVelocity = SpeedConstants.BETA_CORAL_L1_OUTTAKE_SPEED.in(RPM);
        } else if (setpoint == Setpoint.L_FOUR) {
            desiredVelocity = SpeedConstants.BETA_CORAL_L4_OUTTAKE_SPEED.in(RPM);
        } else {
            desiredVelocity = SpeedConstants.BETA_CORAL_OUTTAKE_SPEED.in(RPM);
        }
        desiredVelocityRPM = desiredVelocity;

        // When outtaking, we no longer have the coral
        if (desiredVelocityRPM < 0) {
            hasCoral = false;
        }
    }

    @Override
    public void setZero() {
        desiredVelocityRPM = 0;
    }

    @Override
    public boolean isStalling() {
        // Simulate stall detection: high current for sustained period
        double current = Math.abs(motorSim.getCurrentDrawAmps());

        if (current > STALL_CURRENT_THRESHOLD) {
            timeWithHighCurrent += LOOP_PERIOD_SECS;
            if (timeWithHighCurrent >= STALL_DEBOUNCE_TIME) {
                hasCoral = true;
                return true;
            }
        } else {
            timeWithHighCurrent = 0.0;
        }

        return false;
    }

    @Override
    public void passiveIntake() {
        if (!isStalling()) {
            desiredVelocityRPM = SpeedConstants.BETA_CORAL_PASSIVE_SPEED.in(RPM);
        } else {
            desiredVelocityRPM = 0;
        }
    }

    @Override
    public void passiveIntakeIgnoringStall() {
        desiredVelocityRPM = SpeedConstants.BETA_CORAL_PASSIVE_SPEED.in(RPM);
    }

    @Override
    public void updateStates(CoralIntakeIOStates states) {
        // Debug output
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("coralIntake/sim desiredVelocityRPM", desiredVelocityRPM);
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putBoolean("coralIntake/sim hasCoral", hasCoral);
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("coralIntake/sim timeWithHighCurrent", timeWithHighCurrent);

        // Simple velocity controller with feedforward
        // Convert RPM to rad/s for motor sim (output shaft speed)
        double desiredRadPerSec = (desiredVelocityRPM * 2.0 * Math.PI) / 60.0;
        double currentRadPerSec = motorSim.getAngularVelocityRadPerSec();

        // Calculate desired speed as fraction of max
        // IMPORTANT: desiredVelocityRPM is already at the OUTPUT shaft (post-gearing)
        // because the SparkFlex encoder conversion factor divides by gear ratio
        // NEO Vortex free speed at OUTPUT: 6784 / 5 = 1356.8 RPM
        double maxOutputRPM = 6784.0 / GEAR_RATIO;
        double speedFraction = desiredVelocityRPM / maxOutputRPM;

        // Debug speed calculation
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("coralIntake/sim maxOutputRPM", maxOutputRPM);
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("coralIntake/sim speedFraction", speedFraction);

        // Feedforward: voltage proportional to desired speed
        double feedforward = speedFraction * 11.0;

        // PD controller for error correction
        double error = desiredRadPerSec - currentRadPerSec;
        double errorRPM = states.velocity - desiredVelocityRPM;

        // Proportional term - disabled for pure feedforward control
        double kP = 0.0;
        double proportional = error * kP;

        // Derivative term - very high damping to eliminate oscillation
        double kD = 1.5;  // Maximum damping
        double velocityRate = (currentRadPerSec - previousVelocity) / LOOP_PERIOD_SECS;
        double derivative = -velocityRate * kD;

        previousVelocity = currentRadPerSec;

        // Limit feedback contribution (only damping now)
        double feedback = proportional + derivative;
        feedback = MathUtil.clamp(feedback, -0.2, 0.2);

        appliedVolts = MathUtil.clamp(feedforward + feedback, -12.0, 12.0);

        // Debug control values
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("coralIntake/sim feedforward", feedforward);
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("coralIntake/sim feedback", feedback);
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("coralIntake/sim error", error);
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("coralIntake/sim errorRPM", errorRPM);

        // Add mechanical resistance if holding a coral
        // This doesn't change voltage but affects the simulation physics
        double totalVoltage = appliedVolts;
        if (hasCoral && desiredVelocityRPM > 0) {
            // Reduce effective voltage when holding coral (more load)
            totalVoltage *= 0.7; // 30% voltage drop due to load
        }

        // Update motor simulation
        motorSim.setInputVoltage(totalVoltage);
        motorSim.update(LOOP_PERIOD_SECS);

        // Debug motor sim raw values
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("coralIntake/sim totalVoltage applied to motor", totalVoltage);
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("coralIntake/sim motor raw current", motorSim.getCurrentDrawAmps());

        // Populate states for telemetry
        // Convert rad/s back to RPM for reporting
        states.velocity = (motorSim.getAngularVelocityRadPerSec() * 60.0) / (2.0 * Math.PI);
        states.goalVelocity = desiredVelocityRPM;

        // Simulate current draw
        // When holding coral, add extra current to simulate mechanical resistance
        double baseCurrent = Math.abs(motorSim.getCurrentDrawAmps());
        double extraLoad = hasCoral ? 15.0 : 0.0; // Extra amps when holding coral
        double totalCurrent = baseCurrent + extraLoad;

        states.leftCurrent = totalCurrent;
        states.rightCurrent = totalCurrent; // Single motor, so same current for both
        states.leftAppliedVoltage = appliedVolts;
        states.rightAppliedVoltage = appliedVolts;
    }
}
