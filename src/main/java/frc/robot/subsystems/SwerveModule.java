package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkSim;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants;

public class SwerveModule {
    private final TalonFX driveMotor;
    private final SparkMax steerMotor;
    private final RelativeEncoder steerEncoder;
    private final SparkClosedLoopController steerController;
    private final CANcoder cancoder;
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0);

    // ===== Simülasyon nesneleri (gerçek robotta kullanılmaz) =====
    private final DCMotorSim driveSim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            DCMotor.getKrakenX60(1), 0.03, Constants.DRIVE_GEAR_RATIO),
        DCMotor.getKrakenX60(1));
    private final DCMotorSim steerSim = new DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            DCMotor.getNEO(1), 0.004, Constants.STEER_GEAR_RATIO),
        DCMotor.getNEO(1));
    private SparkSim sparkSim;
    private final double offset;

    public SwerveModule(int driveId, int steerId, int cancoderId, double offset) {
        this.offset = offset;
        cancoder = new CANcoder(cancoderId);
        CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
        encoderConfig.MagnetSensor.MagnetOffset = offset;
        cancoder.getConfigurator().apply(encoderConfig);

        driveMotor = new TalonFX(driveId);
        TalonFXConfiguration driveConfig = new TalonFXConfiguration();
        driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        driveConfig.MotorOutput.Inverted = Constants.DRIVE_INVERTED
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
        driveConfig.Feedback.SensorToMechanismRatio = Constants.DRIVE_GEAR_RATIO;
        driveConfig.CurrentLimits.StatorCurrentLimit = Constants.DRIVE_CURRENT_LIMIT;
        driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        driveConfig.Slot0.kP = Constants.DRIVE_KP;
        driveConfig.Slot0.kS = Constants.DRIVE_KS;
        driveConfig.Slot0.kV = Constants.DRIVE_KV;
        driveMotor.getConfigurator().apply(driveConfig);

        steerMotor = new SparkMax(steerId, MotorType.kBrushless);
        SparkMaxConfig steerConfig = new SparkMaxConfig();
        steerConfig
            .inverted(Constants.STEER_INVERTED)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(Constants.STEER_CURRENT_LIMIT)
            .voltageCompensation(12.0);
        // Encoder birimi: modül açısı (radyan)
        double radiansPerMotorTurn = 2 * Math.PI / Constants.STEER_GEAR_RATIO;
        steerConfig.encoder
            .positionConversionFactor(radiansPerMotorTurn)
            .velocityConversionFactor(radiansPerMotorTurn / 60.0);
        steerConfig.closedLoop
            .pid(Constants.STEER_KP, 0.0, Constants.STEER_KD)
            .positionWrappingEnabled(true)
            .positionWrappingInputRange(0, 2 * Math.PI);
        steerMotor.configure(steerConfig,
            ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        steerEncoder = steerMotor.getEncoder();
        steerController = steerMotor.getClosedLoopController();
        resetToAbsolute();

        if (RobotBase.isSimulation()) {
            sparkSim = new SparkSim(steerMotor, DCMotor.getNEO(1));
            sparkSim.setPosition(0); // simülasyonda teker düz başlar
            cancoder.getSimState().setRawPosition(-offset);
            if (Constants.DRIVE_INVERTED) {
                driveMotor.getSimState().Orientation = ChassisReference.Clockwise_Positive;
            }
        }
    }

    public void simulationPeriodic(double dt) {
        // Sürüş motoru
        TalonFXSimState talon = driveMotor.getSimState();
        talon.setSupplyVoltage(12.0);
        driveSim.setInputVoltage(talon.getMotorVoltage());
        driveSim.update(dt);
        talon.setRawRotorPosition(
            driveSim.getAngularPositionRotations() * Constants.DRIVE_GEAR_RATIO);
        talon.setRotorVelocity(
            driveSim.getAngularVelocityRadPerSec() / (2 * Math.PI)
                * Constants.DRIVE_GEAR_RATIO);

        // Dönüş motoru
        steerSim.setInputVoltage(sparkSim.getAppliedOutput() * 12.0);
        steerSim.update(dt);
        sparkSim.iterate(steerSim.getAngularVelocityRadPerSec(), 12.0, dt);

        // CANcoder
        CANcoderSimState encoder = cancoder.getSimState();
        encoder.setSupplyVoltage(12.0);
        encoder.setRawPosition(
            steerSim.getAngularPositionRotations() - offset);
        encoder.setVelocity(
            steerSim.getAngularVelocityRadPerSec() / (2 * Math.PI));
    }

    /** Ölçülen hız ve açı. */
    public SwerveModuleState getState() {
        double wheelRps = driveMotor.getVelocity().getValueAsDouble();
        return new SwerveModuleState(
            wheelRps * Constants.WHEEL_CIRCUMFERENCE, getAngle());
    }

    /** NEO encoder'ını CANcoder'daki gerçek açıya eşitler. */
    public void resetToAbsolute() {
        double turns = cancoder.getAbsolutePosition().waitForUpdate(0.25).getValueAsDouble();
        steerEncoder.setPosition(turns * 2 * Math.PI);
    }

    public Rotation2d getAngle() {
        return new Rotation2d(steerEncoder.getPosition());
    }

    public void setDesiredState(SwerveModuleState state) {
        Rotation2d current = getAngle();
        state.optimize(current);    // 90 dereceden fazla dönmek yerine tekeri ters çevir
        state.cosineScale(current); // teker hedefe dönene kadar hızı azalt

        double wheelRps = state.speedMetersPerSecond / Constants.WHEEL_CIRCUMFERENCE;
        driveMotor.setControl(velocityRequest.withVelocity(wheelRps));
        steerController.setSetpoint(state.angle.getRadians(), ControlType.kPosition);
    }

    public double getAbsoluteTurns() {
        return cancoder.getAbsolutePosition().getValueAsDouble();
    }
}
