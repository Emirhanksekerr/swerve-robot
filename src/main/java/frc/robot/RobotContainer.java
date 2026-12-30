package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.DriveSubsystem;

public class RobotContainer {
    private final DriveSubsystem drive = new DriveSubsystem();
    private final CommandXboxController controller =
        new CommandXboxController(Constants.CONTROLLER_PORT);

    // Ani hızlanmayı yumuşatır (devrilme ve teker kaymasını azaltır)
    private final SlewRateLimiter xLimiter = new SlewRateLimiter(3.0);
    private final SlewRateLimiter yLimiter = new SlewRateLimiter(3.0);

    public RobotContainer() {
        drive.setDefaultCommand(drive.run(() -> {
            double scale = controller.getHID().getRightBumperButton()
                ? Constants.SLOW_MODE_SCALE : 1.0;
            double x = xLimiter.calculate(shape(-controller.getLeftY()) * scale);
            double y = yLimiter.calculate(shape(-controller.getLeftX()) * scale);
            double rot = shape(-controller.getRightX()) * scale;

            drive.drive(
                x * Constants.MAX_SPEED,
                y * Constants.MAX_SPEED,
                rot * Constants.MAX_ANGULAR_SPEED);
        }));

        controller.x().whileTrue(drive.run(drive::lockWheels));
    }

    /** Deadband + karesel tepki (küçük hareketlerde daha hassas). */
    private static double shape(double value) {
        double v = MathUtil.applyDeadband(value, Constants.DEADBAND);
        return Math.copySign(v * v, v);
    }

    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
