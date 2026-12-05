package frc.robot.subsystems;

import java.util.function.Supplier;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;

/**
 * IntakeSubsystem controls the front-mounted over-the-bumper intake. Physically, it consists of:
 * <ul>
 *   <li><b>Two parallel arms</b> that pivot at their base, with soft rubber roller wheels on an
 *       axle at the top. When deployed, the arms fold down ~115 degrees to place the rollers at
 *       ground level outside the robot perimeter.</li>
 *   <li><b>Arm motor</b> — a NEO (brushless) on a Spark Max, geared down for torque. Controls
 *       the arm angle using PID position control with the NEO's built-in encoder.</li>
 *   <li><b>Roller motor</b> — spins the rubber wheels to grab fuel off the ground, pull it up
 *       over the bumper, and fling it into the robot's storage hopper.</li>
 * </ul>
 *
 * <p><b>How the arm PID works:</b> The Spark Max has a built-in PID controller that runs on the
 * motor controller itself (not on the roboRIO). You give it a target angle (e.g., 115 degrees)
 * and it continuously adjusts motor power to hold that position. The output is capped at +/-40%
 * to provide "compliance" — the arm is firm enough to hold position but soft enough that fuel
 * can push it up slightly as it enters the robot.
 *
 * <p><b>Software soft limits</b> are configured on the Spark Max to prevent the arm from rotating
 * past its physical range (0 to ~120 degrees). These act as a hardware-level safety net — even
 * if the code has a bug that commands an impossible position, the Spark Max itself will refuse
 * to drive the motor past the soft limit.
 *
 * <p><b>Important:</b> The arm encoder is zeroed on startup, assuming the arm is in the stowed
 * (vertical) position. If the robot powers on with the arm not stowed, the encoder zero will be
 * wrong and all positions will be offset.
 */
public class DiskSubsystem extends SubsystemBase {

  private final SparkMax diskMotor;
  private final SparkMax diskMotor2;
  public DiskSubsystem() {
    // Disk motor — NEO (brushless), geared for torque
    diskMotor = new SparkMax(IntakeConstants.kArmMotorId, MotorType.kBrushless);
    diskMotor2 = new SparkMax(13, MotorType.kBrushless);
  }


  public Command runDisk() {
    return run(() -> {
      diskMotor.set(-IntakeConstants.kRollerSpeed);
      diskMotor2.set(-IntakeConstants.kRollerSpeed);
    });
  }


  public Command stopDisk() {
    return runOnce(() -> {
      diskMotor.set(0);
      diskMotor2.set(0);
    });
  }

  public Command stop() {
    return run(() -> {
      diskMotor.set(0);
      diskMotor2.set(0);
    });
  }

}
