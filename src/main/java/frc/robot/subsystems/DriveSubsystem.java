package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class DriveSubsystem extends SubsystemBase {
    private final SwerveModule[] modules = new SwerveModule[4];
    private final Pigeon2 gyro = new Pigeon2(Constants.PIGEON_ID);
    private final SwerveDriveKinematics kinematics;

    private final Field2d field = new Field2d();
    private Pose2d simPose = new Pose2d(2, 2, new Rotation2d());
    private final StructArrayPublisher<SwerveModuleState> statePublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("Swerve/States", SwerveModuleState.struct)
            .publish();

    public DriveSubsystem() {
        SmartDashboard.putData("Field", field);
        for (int i = 0; i < 4; i++) {
            modules[i] = new SwerveModule(
                Constants.DRIVE_IDS[i], Constants.STEER_IDS[i],
                Constants.CANCODER_IDS[i], Constants.CANCODER_OFFSETS[i]);
        }
        double x = Constants.WHEEL_BASE / 2;
        double y = Constants.TRACK_WIDTH / 2;
        kinematics = new SwerveDriveKinematics(
            new Translation2d(x, y), new Translation2d(x, -y),
            new Translation2d(-x, y), new Translation2d(-x, -y));
    }

    /** vx: ileri, vy: sola, omega: saat yönünün tersine (robota göre). */
    public void drive(double vx, double vy, double omega) {
        ChassisSpeeds speeds = new ChassisSpeeds(vx, vy, omega);
        speeds = ChassisSpeeds.discretize(speeds, 0.02);

        SwerveModuleState[] states = kinematics.toSwerveModuleStates(speeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(states, Constants.MAX_SPEED);
        for (int i = 0; i < 4; i++) {
            modules[i].setDesiredState(states[i]);
        }
    }

    /** Tekerleri X şekline alır, robot itilmeye karşı direnir. */
    public void lockWheels() {
        double[] degrees = {45, -45, -45, 45};
        for (int i = 0; i < 4; i++) {
            modules[i].setDesiredState(
                new SwerveModuleState(0, Rotation2d.fromDegrees(degrees[i])));
        }
    }

    public void zeroGyro() {
        gyro.setYaw(0);
    }

    @Override
    public void simulationPeriodic() {
        double dt = 0.02;
        SwerveModuleState[] states = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            modules[i].simulationPeriodic(dt);
            states[i] = modules[i].getState();
        }
        // Tekerlek hareketinden robotun hareketini hesapla
        ChassisSpeeds speeds = kinematics.toChassisSpeeds(states);
        gyro.getSimState().addYaw(
            Units.radiansToDegrees(speeds.omegaRadiansPerSecond * dt));
        simPose = simPose.exp(new Twist2d(
            speeds.vxMetersPerSecond * dt,
            speeds.vyMetersPerSecond * dt,
            speeds.omegaRadiansPerSecond * dt));
        field.setRobotPose(simPose);
        statePublisher.set(states);
    }

    @Override
    public void periodic() {
        String[] names = {"OnSol", "OnSag", "ArkaSol", "ArkaSag"};
        for (int i = 0; i < 4; i++) {
            SmartDashboard.putNumber(names[i] + " CANcoder", modules[i].getAbsoluteTurns());
            SmartDashboard.putNumber(names[i] + " Aci", modules[i].getAngle().getDegrees());
        }
        SmartDashboard.putNumber("Gyro", gyro.getRotation2d().getDegrees());
    }
}
