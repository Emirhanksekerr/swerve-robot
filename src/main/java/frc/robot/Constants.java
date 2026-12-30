package frc.robot;

import edu.wpi.first.math.util.Units;

public final class Constants {
    // ===== CAN ID'leri: kendi robotunuza göre DEĞİŞTİRİN =====
    // Sıra: ön sol, ön sağ, arka sol, arka sağ
    public static final int[] DRIVE_IDS = {1, 3, 5, 7};     // Kraken X60
    public static final int[] STEER_IDS = {2, 4, 6, 8};     // SPARK MAX
    public static final int[] CANCODER_IDS = {9, 10, 11, 12};
    public static final int PIGEON_ID = 13;

    // CANcoder offsetleri (tur). Ölçüp buraya yazın.
    public static final double[] CANCODER_OFFSETS = {0.0, 0.0, 0.0, 0.0};

    // ===== Modül (varsayım: SDS MK4i L2) =====
    public static final double DRIVE_GEAR_RATIO = 6.75;
    public static final double STEER_GEAR_RATIO = 150.0 / 7.0;
    public static final double WHEEL_CIRCUMFERENCE = Math.PI * Units.inchesToMeters(4.0);
    public static final boolean DRIVE_INVERTED = false;
    public static final boolean STEER_INVERTED = true;

    // ===== Şase ölçüleri (modül merkezleri arası): ÖLÇÜN =====
    public static final double TRACK_WIDTH = Units.inchesToMeters(22.0); // sağ-sol
    public static final double WHEEL_BASE = Units.inchesToMeters(22.0);  // ön-arka

    // ===== Hız sınırları =====
    public static final double MAX_SPEED = 4.5;                  // m/s
    public static final double MAX_ANGULAR_SPEED = 1.5 * Math.PI; // rad/s
    public static final double SLOW_MODE_SCALE = 0.35;

    // ===== Akım limitleri (A) =====
    public static final double DRIVE_CURRENT_LIMIT = 60;
    public static final int STEER_CURRENT_LIMIT = 30;

    // ===== PID başlangıç değerleri: robot üzerinde ayarlanacak =====
    public static final double DRIVE_KP = 0.5;
    public static final double DRIVE_KS = 0.2;
    public static final double DRIVE_KV = 0.12 * DRIVE_GEAR_RATIO;
    public static final double STEER_KP = 0.6;
    public static final double STEER_KD = 0.0;

    public static final int CONTROLLER_PORT = 0;
    public static final double DEADBAND = 0.08;
}
