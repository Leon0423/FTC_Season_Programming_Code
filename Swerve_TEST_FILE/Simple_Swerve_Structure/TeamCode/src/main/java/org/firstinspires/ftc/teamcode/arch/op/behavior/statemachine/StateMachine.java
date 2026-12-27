package org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;

import java.util.ArrayList;
import java.util.LinkedHashSet;

/**
 * 狀態機：讓機構「一步接一步」動作，又不會卡住底盤（取代 sleep）
 *
 * <pre>
 *   private final StateMachine machine = new StateMachine();   // 欄位：按鍵那邊才用得到
 *   private StateObject open;
 *
 *   RegisterBehavior(machine);                       // 在 OpMode 的 Init()
 *   open = new GenericState(() -> claw.setPosition(1), null, null);
 *   open.Then(new WaitForMillisecond(300))           // 等 0.3 s，底盤照常更新
 *       .Then(new GenericState(() -> arm.setPower(0.5), null, () -> armIsUp()))
 *       .Then(new GenericState(() -> arm.setPower(0), null, null));   // ! 到了要自己停
 *
 *   machine.Run(open);                               // 要做的時候呼叫一次
 * </pre>
 *
 * ! 被中斷（Interrupt、STOP）時不會通知那個狀態：關馬達要寫在呼叫 Interrupt 的地方
 * * 逾時預設當作做完，會接著做下一步；想要逾時就停住，把那個狀態的 isNormalTimeout 設成 false
 * * 同時執行的狀態照加入的順序跑（LinkedHashSet），每次開機都一樣
 *
 * 分區目錄：
 *   1. 欄位
 *   2. INIT / START / STOP
 *   3. 每圈執行
 *   4. 開始、完成、中斷
 */
public class StateMachine extends OpBehavior {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private final ElapsedTime m_timer = new ElapsedTime();
    private final ArrayList<StateObject> m_activeList = new ArrayList<>();
    private final LinkedHashSet<StateObject> m_activeStates = new LinkedHashSet<>();
    private final LinkedHashSet<StateObject> m_statesToAdd = new LinkedHashSet<>();
    private final LinkedHashSet<StateObject> m_statesToRemove = new LinkedHashSet<>();
    private boolean m_isIterating = false;

    // =====================================================================
    // 2. INIT / START / STOP
    // =====================================================================

    @Override
    public void Init() {
        m_timer.reset();
    }

    /**
     * INIT 就先 Run 的狀態，從按 START 才開始計時；不然等裁判的時間也會算進去，一開始就全部逾時
     * ! Run() 會馬上執行狀態的 init，機構會動的話要寫在 OpMode 的 Start() 或之後，不可以在 INIT 呼叫
     */
    @Override
    public void Start() {
        double timestamp = m_timer.milliseconds();
        for (int i = 0; i < m_activeList.size(); i++) {
            m_activeList.get(i).m_startTime = timestamp;
            m_activeList.get(i).m_lastLoopTime = timestamp;
        }
    }

    @Override
    public void Stop() {
        for (int i = 0; i < m_activeList.size(); i++) {
            m_activeList.get(i).m_machine = null;
        }
        for (StateObject state : m_statesToAdd) {
            state.m_machine = null;
        }
        m_activeList.clear();
        m_activeStates.clear();
        m_statesToAdd.clear();
        m_statesToRemove.clear();
        m_isIterating = false;
    }

    // =====================================================================
    // 3. 每圈執行
    // =====================================================================

    @Override
    public void Loop() {
        int count = m_activeList.size();
        if (count == 0) {
            return;
        }

        double timestamp = m_timer.milliseconds();

        m_isIterating = true;
        // 索引迴圈避免每圈建立 Iterator 物件
        for (int i = 0; i < count; i++) {
            StateObject state = m_activeList.get(i);
            // * 這一圈前面的狀態已經把它中斷，就不能再執行，不然馬達會被它重新打開
            if (!IsActive(state) || m_statesToAdd.contains(state)) {
                continue;
            }
            if (timestamp - state.m_lastLoopTime >= state.loopIntervalMsec) {
                double deltaTime = timestamp - state.m_lastLoopTime;
                state.Loop(timestamp, deltaTime);
                state.m_lastLoopTime = timestamp;
            }
            if (state.IsDone(timestamp)) {
                Done(state);
                continue;
            }
            if (state.timeoutMsec >= 0 && timestamp - state.m_startTime >= state.timeoutMsec) {
                if (state.isNormalTimeout) {
                    Done(state);
                } else {
                    Interrupt(state);
                }
            }
        }
        m_isIterating = false;

        // 僅在狀態集合有異動時才同步，避免每圈多餘操作
        if (!m_statesToRemove.isEmpty() || !m_statesToAdd.isEmpty()) {
            if (!m_statesToRemove.isEmpty()) {
                m_activeStates.removeAll(m_statesToRemove);
                m_statesToRemove.clear();
            }
            if (!m_statesToAdd.isEmpty()) {
                m_activeStates.addAll(m_statesToAdd);
                m_statesToAdd.clear();
            }
            m_activeList.clear();
            m_activeList.addAll(m_activeStates);
        }
    }

    // =====================================================================
    // 4. 開始、完成、中斷
    // =====================================================================

    /** 開始執行一個狀態；已經在跑就回傳 false，不會重複跑 */
    public final boolean Run(StateObject state) {
        if (state == null || state.m_machine != null) {
            return false;
        }
        state.m_machine = this;

        if (m_isIterating) {
            m_statesToRemove.remove(state);
            m_statesToAdd.add(state);
        } else if (m_activeStates.add(state)) {
            m_activeList.add(state);
        }

        double currentTimestamp = m_timer.milliseconds();
        state.m_startTime = currentTimestamp;
        state.m_lastLoopTime = currentTimestamp;
        state.Init(currentTimestamp);
        return true;
    }

    /** 不管做完沒，直接當成做完，接著執行後面的狀態 */
    public final void Done(StateObject state) {
        if (!IsActive(state)) {
            return;
        }

        if (m_isIterating) {
            m_statesToAdd.remove(state);
            m_statesToRemove.add(state);
        } else if (m_activeStates.remove(state)) {
            m_activeList.remove(state);
        }

        state.m_machine = null;
        if (!state.nextStates.isEmpty()) {
            for (StateObject nextState : state.nextStates) {
                if (nextState != null && nextState.m_machine == null) {
                    nextState.m_prevState = state;
                    Run(nextState);
                }
            }
        }
    }

    /** 中斷：停掉這個狀態，後面的也不執行 */
    public final void Interrupt(StateObject state) {
        if (!IsActive(state)) {
            return;
        }

        if (m_isIterating) {
            m_statesToAdd.remove(state);
            m_statesToRemove.add(state);
        } else if (m_activeStates.remove(state)) {
            m_activeList.remove(state);
        }

        state.m_machine = null;
    }

    public final boolean IsActive(StateObject state) {
        if (state == null || state.m_machine != this) {
            return false;
        }
        return (m_activeStates.contains(state) || m_statesToAdd.contains(state))
                && !m_statesToRemove.contains(state);
    }
}
