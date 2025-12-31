package frc.robot.subsystems.gyro;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.StatusSignal;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

/**
 * Simulation implementation of the GyroIO interface.
 * Maintains a simulated yaw angle that can be set by the DriveSubsystem
 * during simulation based on the robot's rotational velocity.
 */
public class GyroSim implements GyroIO {
    private Angle yaw = Degrees.of(0.0);
    private AngularVelocity angularVelocity = RadiansPerSecond.of(0.0);

    @Override
    public Angle getYaw() {
        return yaw;
    }

    @Override
    public Angle getYaw(boolean refresh) {
        return yaw;
    }

    @Override
    public void setYaw(Angle yaw) {
        this.yaw = yaw;
    }

    @Override
    public StatusSignal<AngularVelocity> getAngularVelocity() {
        // Create a StatusSignal that returns the simulated angular velocity
        // Note: This is a simplified implementation for simulation
        return new StatusSignal<AngularVelocity>(null, null, null) {
            @Override
            public double getValueAsDouble() {
                return angularVelocity.in(RadiansPerSecond);
            }
        };
    }

    /**
     * Sets the simulated angular velocity.
     * This can be called from the DriveSubsystem to update the velocity.
     */
    public void setAngularVelocity(AngularVelocity velocity) {
        this.angularVelocity = velocity;
    }

    @Override
    public boolean hasFault() {
        return false;
    }
}
