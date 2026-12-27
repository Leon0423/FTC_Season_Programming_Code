package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;

import java.util.Locale;

/**
 * 測試 4：SERVO 型砲台（量正前方、左右兩端的 position，以及轉完全程要幾秒）
 *
 *   Robot Configuration 裡這個埠要設成 Servo，不是 Continuous Rotation Servo。
 *   ! 伺服不會回報角度：第一次按十字鍵時，砲台會直接轉到畫面上的 position，手先離開。
 *
 *   用法：
 *     1. INIT → START（這時還不會動）；雙砲台按 LB 換一座量
 *     2. 十字鍵 左 / 右：position 減 / 加，按住會一直動；同時按住 RB = 慢慢微調
 *     3. 轉到正前方按 Y、最左端按 X、最右端按 B，記下 position
 *        ! 兩端要在碰到機構、扯到線「之前」就停
 *     4. 用量角器量兩端的角度：從正前方算，左邊是正的、右邊是負的
 *     5. 三個都記好後按 A：先開到右端（等它停）→ 再按 A 往左端轉並開始計時 → 轉到底的瞬間再按 A
 *     6. 把畫面最下面那一行抄回 SubsystemConstants 的 TurretConstants 5-2
 *
 * 檔案分區：
 *   1. 常數
 *   2. 欄位
 *   3. 主流程 runOpMode
 *   4. 移動與記錄
 *   5. 計時
 *   6. Telemetry
 */
@TeleOp(name = "Test_4_TurretServo", group = "Swerve Test")
public class _4_TurretServoTest extends LinearOpMode {

    // =====================================================================
    // 1. 常數（鎖死，不調）
    // =====================================================================

    private static final double kJogPerSec = 0.08;       // 單位 position/s：按住十字鍵的速度，約每秒 30°
    private static final double kFineJogPerSec = 0.01;   // 同上，按住 RB 時
    private static final double kMaxStepSec = 0.05;      // 單位 s：某一圈卡住時，不要一次跳太遠

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private enum Timing {
        IDLE, AT_RIGHT, MOVING
    }

    private int index = 0;                               // 現在量哪一座
    private TurretConfig config;
    private Servo servo;                                 // 找不到時是 null
    private double position;
    private boolean moved;                               // false = 還沒送過指令
    private double front, left, right, sweepSec;         // 記下的結果；NaN = 還沒記
    private Timing timing = Timing.IDLE;
    private final ElapsedTime sweepTimer = new ElapsedTime();

    // =====================================================================
    // 3. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        select(0);
        telemetry.addLine("按 START 後用十字鍵左右轉砲台；手先離開砲台");
        telemetry.addLine(servo == null ? "! 找不到伺服 \"" + config.servoName + "\"" : "伺服 \"" + config.servoName + "\" 找到了");
        telemetry.update();
        waitForStart();

        ElapsedTime loopTimer = new ElapsedTime();
        while (opModeIsActive()) {
            double dtSec = Math.min(loopTimer.seconds(), kMaxStepSec);
            loopTimer.reset();
            if (gamepad1.leftBumperWasPressed()) select((index + 1) % TurretConstants.kTurrets.length);
            if (servo != null) {
                jog(dtSec);
                mark();
                if (gamepad1.aWasPressed() && !gamepad1.start) nextTiming();
            }
            showTelemetry();
        }
    }

    /** 換一座砲台量；Constants 裡已經有的 position 直接帶進來 */
    private void select(int newIndex) {
        index = newIndex;
        config = TurretConstants.kTurrets[index];
        servo = hardwareMap.tryGet(Servo.class, config.servoName);
        front = config.servo.frontPosition;
        left = config.servo.leftPosition;
        right = config.servo.rightPosition;
        sweepSec = config.servo.sweepSec;
        position = Double.isNaN(front) ? 0.5 : front;
        moved = false;
        timing = Timing.IDLE;
    }

    // =====================================================================
    // 4. 移動與記錄
    // =====================================================================

    private void jog(double dtSec) {
        int direction = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
        if (direction == 0) return;
        timing = Timing.IDLE;                            // 手動一動，這次計時就不算
        // * 第一下只送出畫面上的 position，不加減：讓人先看到砲台會轉到哪裡
        if (moved) position += direction * dtSec * (gamepad1.right_bumper ? kFineJogPerSec : kJogPerSec);
        write(position);
    }

    private void write(double newPosition) {
        position = SwerveMath.clamp(newPosition, 0.0, 1.0);
        servo.setPosition(position);
        moved = true;
    }

    /** 還沒動過時不能記：畫面上的 position 不是砲台真正的位置 */
    private void mark() {
        // ! 先全部讀掉：wasPressed 沒讀的話會留到下一次才生效
        boolean y = gamepad1.yWasPressed(), x = gamepad1.xWasPressed(), b = gamepad1.bWasPressed();
        if (!moved || timing != Timing.IDLE) return;
        if (y) front = position;
        if (x) left = position;
        if (b && !gamepad1.start) right = position;      // ! Start + B 是 Driver Station 指定手把的組合鍵
    }

    // =====================================================================
    // 5. 計時：伺服不會回報有沒有轉到，由人看著按
    // =====================================================================

    private void nextTiming() {
        if (Double.isNaN(left + right)) return;          // 兩端都記好才知道要轉到哪裡
        switch (timing) {
            case IDLE:
                write(right);
                timing = Timing.AT_RIGHT;
                break;
            case AT_RIGHT:
                write(left);
                sweepTimer.reset();
                timing = Timing.MOVING;
                break;
            default:
                sweepSec = sweepTimer.seconds();
                timing = Timing.IDLE;
                break;
        }
    }

    // =====================================================================
    // 6. Telemetry
    // =====================================================================

    private void showTelemetry() {
        // 6-1 目前狀態
        telemetry.addLine(config.name + "（\"" + config.servoName + "\"）"
                + (TurretConstants.kTurrets.length > 1 ? "   LB 換一座" : ""));
        if (servo == null) {
            telemetry.addLine("! 找不到伺服：檢查 Robot Configuration 的名稱與種類（要選 Servo）");
            telemetry.update();
            return;
        }
        telemetry.addLine(String.format(Locale.US, "position = %.3f%s", position, moved ? "" : "（還沒送出，按十字鍵才會動）"));
        telemetry.addLine("十字鍵 左右 = 轉（按住 RB 微調）");
        telemetry.addLine("Y 記正前方   X 記最左端   B 記最右端");
        telemetry.addLine(Double.isNaN(left + right) ? "兩端都記好之後，按 A 量秒數"
                : timing == Timing.IDLE ? "按 A：開到右端，準備量秒數"
                : timing == Timing.AT_RIGHT ? "等砲台停在右端，再按 A 開始計時"
                : String.format(Locale.US, "計時中 %.2f s：轉到左端的瞬間按 A", sweepTimer.seconds()));

        // 6-2 要填的值
        telemetry.addLine();
        telemetry.addLine("== 抄回 TurretConstants 5-2，「度」換成量角器量到的角度（左正右負）==");
        telemetry.addLine("new ServoRange(" + number(front, 3) + ", " + number(left, 3) + ", 左端度, "
                + number(right, 3) + ", 右端度, " + number(sweepSec, 2) + ")");
        telemetry.update();
    }

    private static String number(double value, int digits) {
        return Double.isNaN(value) ? "還沒量" : String.format(Locale.US, "%." + digits + "f", value);
    }
}
