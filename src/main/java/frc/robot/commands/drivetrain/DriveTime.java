package frc.robot.commands.drivetrain;

import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;

import frc.robot.subsystems.CommandSwerveDrivetrain;

public class DriveTime extends Command {
    public DriveTime(final double time, CommandSwerveDrivetrain drivetrain) {
        this.time = time;
        mDrivetrain = drivetrain;
        this.addRequirements(mDrivetrain);
    }

    public double time;
    private CommandSwerveDrivetrain mDrivetrain;
    private double end;

    @Override
    public void initialize() {
        this.end = Timer.getTimestamp() + this.time;
    }

    @Override
    public void execute() {
        mDrivetrain.controlRobotDrivetrainAutonomus(new ChassisVelocities(-2, 0, 0));
    }

    @Override
    public boolean isFinished() {
        return Timer.getTimestamp() >= this.end;
    }
}
