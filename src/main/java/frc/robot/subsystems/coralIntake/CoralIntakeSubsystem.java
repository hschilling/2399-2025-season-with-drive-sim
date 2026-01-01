package frc.robot.subsystems.coralIntake;

import java.util.function.Supplier;

import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.CommandFactory;
import frc.robot.CommandFactory.Setpoint;
import frc.robot.subsystems.coralIntake.CoralIntakeIO.CoralIntakeIOStates;

public class CoralIntakeSubsystem extends SubsystemBase {
    private final CoralIntakeIOStates states = new CoralIntakeIOStates();
    private CoralIntakeIO io;
    public boolean hasCoral = false;
    private final NetworkTableEntry coralEntry = CommandFactory.scoringStateTables.getEntry("hasCoral");

    // Mechanism2d visualization for Glass
    private final Mechanism2d mechanism;
    private final MechanismRoot2d intakeRoot;
    private final MechanismLigament2d speedBar;
    private final MechanismLigament2d coralIndicator;

    public CoralIntakeSubsystem(CoralIntakeIO io) {
        this.io = io;

        // Create a 2D mechanism visualization (width: 10 units, height: 6 units)
        mechanism = new Mechanism2d(10, 6);

        // Create the root at the left side
        intakeRoot = mechanism.getRoot("Intake", 1.0, 3.0);

        // Speed bar - horizontal bar that grows with velocity
        // Length represents velocity magnitude, color represents direction
        speedBar = intakeRoot.append(
            new MechanismLigament2d("Speed_Bar", 1.0, 0, 8, new Color8Bit(Color.kGray))
        );

        // Coral indicator - vertical bar below
        // Green when hasCoral, gray when not
        coralIndicator = intakeRoot.append(
            new MechanismLigament2d("Has_Coral", 1.5, -90, 8, new Color8Bit(Color.kDimGray))
        );

        // Publish to SmartDashboard so it appears in Glass
        SmartDashboard.putData("CoralIntake/Mechanism", mechanism);
    }

    public Command intake() {
        return this.run(() -> io.intake()).withName("run coral intake");
    }

    public Command setOuttakeSpeed(Supplier<Setpoint> setpoint) {
        return this.run(() -> {
            io.setOuttakeSpeed(setpoint.get());
            setCoralEntry(false);
        });
    }

    public Command defaultBehavior() {
        return this.run(() -> {
            if (hasCoral) {
                io.passiveIntake();
            } else {
                io.setZero();
            }
        }).withName("CoralIntakeDefaultBehavior");
    }

    public Command passiveIntakeAuton() {
        return this.runOnce(() -> io.passiveIntakeIgnoringStall());
    }

    public Command intakeToStall() {
        return this.run(() -> {
            if (io.isStalling() || hasCoral) {
                io.passiveIntakeIgnoringStall();
                setCoralEntry(true);
            } else {
                io.intake();
            }
        }).withName("intakeToStall");
    }

    public void setCoralEntry(Boolean coralState) {
        coralEntry.setBoolean(coralState);
        hasCoral = coralState;
    }

    @Override
    public void periodic() {
        hasCoral = coralEntry.getBoolean(hasCoral);
        io.updateStates(states);
        SmartDashboard.putNumber("coralIntake/velocity", states.velocity);
        SmartDashboard.putNumber("coralIntake/goalVelocity", states.goalVelocity);
        SmartDashboard.putNumber("coralIntake/leftCurrent", states.leftCurrent);
        SmartDashboard.putNumber("coralIntake/rightCurrent", states.rightCurrent);
        SmartDashboard.putNumber("coralIntake/leftAppliedVoltage", states.leftAppliedVoltage);
        SmartDashboard.putNumber("coralIntake/rightAppliedVoltage", states.rightAppliedVoltage);
        SmartDashboard.putBoolean("coralIntake/isStalling", io.isStalling());
        SmartDashboard.putBoolean("coralIntake/hasCoral", hasCoral);

        // Update mechanism visualization
        updateMechanism();
    }

    /**
     * Updates the Mechanism2d visualization based on current intake state.
     * - Speed bar shows velocity magnitude and direction (color and length)
     * - Coral indicator shows whether a coral is held
     */
    private void updateMechanism() {
        // Update speed bar
        // Length represents velocity magnitude (scaled to fit display)
        // Max velocity is ~1400 RPM, scale to 7 units max length
        double speedLength = Math.abs(states.velocity) / 200.0;  // 1400 / 7 = 200
        speedLength = Math.min(speedLength, 7.0);  // Cap at 7 units
        speedLength = Math.max(speedLength, 0.5);  // Minimum 0.5 so it's always visible

        speedBar.setLength(speedLength);

        // Color based on direction:
        // Green = intaking (positive velocity)
        // Red = outtaking (negative velocity)
        // Gray = stopped
        if (states.velocity > 50) {
            // Intaking - green
            speedBar.setColor(new Color8Bit(Color.kGreen));
        } else if (states.velocity < -50) {
            // Outtaking - red
            speedBar.setColor(new Color8Bit(Color.kRed));
        } else {
            // Stopped - gray
            speedBar.setColor(new Color8Bit(Color.kGray));
        }

        // Update coral indicator
        if (hasCoral) {
            coralIndicator.setColor(new Color8Bit(Color.kLimeGreen));
        } else {
            coralIndicator.setColor(new Color8Bit(Color.kDimGray));
        }
    }
}
