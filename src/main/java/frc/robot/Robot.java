package frc.robot;

import com.ctre.phoenix.motorcontrol.InvertType;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.can.WPI_TalonSRX;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * 白輪純底盤 (Tank Drive)：Talon SRX + CIM 馬達，TimedRobot 架構。
 *
 * <p>每側兩顆 CIM，各由一顆 Talon SRX 驅動；後輪設為前輪的 follower，
 * 程式裡只需要控制左右兩顆 leader。
 */
public class Robot extends TimedRobot {

    // ==================== CAN ID (依實際接線修改) ====================
    private static final int kLeftLeaderId = 1;
    private static final int kLeftFollowerId = 2;
    private static final int kRightLeaderId = 3;
    private static final int kRightFollowerId = 4;

    // ==================== 駕駛參數 ====================
    private static final int kDriverPort = 0;
    /** 搖桿死區 */
    private static final double kDeadband = 0.1;
    /** 全域輸出上限，新手練車可以先調到 0.6 */
    private static final double kMaxOutput = 1.0;
    /** 慢速模式的倍率 (按住 X 生效) */
    private static final double kSlowScale = 0.4;
    /** 開放迴路加速緩衝 (秒)，避免電流暴衝造成 brownout */
    private static final double kOpenLoopRamp = 0.2;

    // ==================== 自動階段參數 ====================
    /** 自動階段前進秒數 */
    private static final double kAutoDriveSeconds = 2.0;
    /** 自動階段前進速度 */
    private static final double kAutoDriveSpeed = 0.4;

    private final WPI_TalonSRX leftLeader = new WPI_TalonSRX(kLeftLeaderId);
    private final WPI_TalonSRX leftFollower = new WPI_TalonSRX(kLeftFollowerId);
    private final WPI_TalonSRX rightLeader = new WPI_TalonSRX(kRightLeaderId);
    private final WPI_TalonSRX rightFollower = new WPI_TalonSRX(kRightFollowerId);

    private final DifferentialDrive drive =
            new DifferentialDrive(leftLeader::set, rightLeader::set);

    private final XboxController driver = new XboxController(kDriverPort);
    private final Timer autoTimer = new Timer();

    @Override
    public void robotInit() {
        configureMotor(leftLeader);
        configureMotor(leftFollower);
        configureMotor(rightLeader);
        configureMotor(rightFollower);

        // 同側後輪跟隨前輪
        leftFollower.follow(leftLeader);
        rightFollower.follow(rightLeader);

        // 右側馬達安裝方向相反，需反轉；follower 沿用 leader 的反轉設定
        leftLeader.setInverted(false);
        rightLeader.setInverted(true);
        leftFollower.setInverted(InvertType.FollowMaster);
        rightFollower.setInverted(InvertType.FollowMaster);

        drive.setDeadband(0.0); // 死區自己處理
        drive.setMaxOutput(kMaxOutput);
    }

    private void configureMotor(WPI_TalonSRX talon) {
        talon.configFactoryDefault();
        talon.setNeutralMode(NeutralMode.Brake);
        talon.configOpenloopRamp(kOpenLoopRamp);
        talon.configVoltageCompSaturation(12.0);
        talon.enableVoltageCompensation(true);
        // CIM 接在 Talon SRX 上的建議電流保護
        talon.configPeakCurrentLimit(60);
        talon.configPeakCurrentDuration(200);
        talon.configContinuousCurrentLimit(40);
        talon.enableCurrentLimit(true);
    }

    @Override
    public void robotPeriodic() {
        SmartDashboard.putNumber("Left Output", leftLeader.getMotorOutputPercent());
        SmartDashboard.putNumber("Right Output", rightLeader.getMotorOutputPercent());
        SmartDashboard.putNumber("Left Current", leftLeader.getStatorCurrent());
        SmartDashboard.putNumber("Right Current", rightLeader.getStatorCurrent());
    }

    // ─── 自動階段：單純往前開一段時間 ────────────────────────────────────
    @Override
    public void autonomousInit() {
        autoTimer.restart();
    }

    @Override
    public void autonomousPeriodic() {
        if (autoTimer.get() < kAutoDriveSeconds) {
            drive.arcadeDrive(kAutoDriveSpeed, 0.0, false);
        } else {
            drive.stopMotor();
        }
    }

    // ─── 手動階段 ───────────────────────────────────────────────────────
    @Override
    public void teleopPeriodic() {
        // 按住 X = 慢速模式，用來對位
        double scale = driver.getXButton() ? kSlowScale : 1.0;

        if (driver.getRightBumper()) {
            // 按住 RB：雙搖桿 tank drive，左右兩側各自控制
            double left = MathUtil.applyDeadband(-driver.getLeftY(), kDeadband) * scale;
            double right = MathUtil.applyDeadband(-driver.getRightY(), kDeadband) * scale;
            drive.tankDrive(left, right, true);
        } else {
            // 預設：arcade drive，左搖桿上下前進後退，右搖桿左右轉向
            double forward = MathUtil.applyDeadband(-driver.getLeftY(), kDeadband) * scale;
            double rotation = MathUtil.applyDeadband(-driver.getRightX(), kDeadband) * scale;
            drive.arcadeDrive(forward, rotation, true);
        }
    }

    @Override
    public void disabledInit() {
        drive.stopMotor();
    }
}