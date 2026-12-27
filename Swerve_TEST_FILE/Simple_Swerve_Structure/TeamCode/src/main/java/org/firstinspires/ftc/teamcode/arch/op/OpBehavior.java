package org.firstinspires.ftc.teamcode.arch.op;

/**
 * 一個機構（手臂、滾輪、夾爪…）：繼承它，再掛到 OpMode 上，就會跟底盤一起每圈執行
 *
 * <pre>
 *   public class Intake extends OpBehavior {
 *       private DcMotor motor;
 *       public void Init()  {
 *           motor = m_object.hardwareMap.tryGet(DcMotor.class, "intake");   // 找不到會是 null，不會當掉
 *           if (motor == null) m_object.reportHardwareWarning("Intake", "找不到 intake 馬達");
 *       }
 *       public void Start() { }
 *       public void Loop()  { if (motor != null) motor.setPower(m_object.gamepad2.right_trigger); }
 *       public void Stop()  { if (motor != null) motor.setPower(0); }
 *   }
 *   // 在 Swerve_TeleOp 或自動的 Init() 裡加一行：
 *   RegisterBehavior(new Intake());
 * </pre>
 *
 * 已經寫好的機構在 subsystem/（進球、飛輪、砲台、瞄準、Limelight），用法見 SubsystemConstants
 *
 * 跟底盤一起跑時，不要做這幾件事：
 *   1. ! 不要 sleep，也不要用 while 等機構到位：這段時間底盤不會更新，車子會照舊的功率一直衝
 *        而且同一圈裡感測器的值不會變，while (!limit.getState()) 會永遠卡住
 *        要等待就用 StateMachine，或記下開始時間，下一圈再看；下完馬達命令也是下一圈才讀 isBusy()
 *   2. ! 不要再 new 一個 SwerveSubsystem：兩個會搶同樣的馬達。要用底盤就從 OpMode 傳進來
 *   3. ! 不要自己呼叫 clearBulkCache() 或改 bulk 模式：OpObject 已經每圈清一次
 *   4. ! aWasPressed() 這類方法「讀一次就清掉」：同一顆鍵被兩個地方讀，只有先讀的會收到
 *        gamepad1 的按鍵幾乎都用掉了（對照表在 Swerve_TeleOp 最上面），新機構請用 gamepad2（十字鍵除外，已用來微調瞄準點）
 *   5. ! 畫面文字用 Debug.Log(...)，不要直接 telemetry.addLine()：每圈都加會越疊越多
 *   6. ! Stop() 裡要檢查 null：INIT 找不到硬體而中斷時，Stop() 仍可能被呼叫
 *   7. ! 硬體名稱不能跟底盤的重複（lf、rf、lb、rb、*Turn、*TurnEncoder、pinpoint）
 *   8. 只有「手動和自動全部都要用」才用全域機構，而且要寫在機構類別裡，不要寫在 OpMode 的 Init()：
 *        static { OpObject.RegisterGlobalBehavior(new Intake()); }
 *        ! 全域機構的 Init() 一當掉，手動和兩種自動都不能用，所以找硬體一定要用 tryGet
 */
public abstract class OpBehavior {
    /** 目前的 OpMode：用它拿 hardwareMap、gamepad、telemetry（Init() 之後才有） */
    protected OpObject m_object;

    /** 按 INIT 執行一次：取得硬體。! 這時機器不能動 */
    public abstract void Init();

    /** 按 START 執行一次 */
    public abstract void Start();

    /** 每圈執行一次，要馬上做完 */
    public abstract void Loop();

    /** 結束時執行一次：把馬達停下來 */
    public abstract void Stop();
}
