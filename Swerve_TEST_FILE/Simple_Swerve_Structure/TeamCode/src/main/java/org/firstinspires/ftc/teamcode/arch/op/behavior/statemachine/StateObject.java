package org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine;

import java.util.Arrays;
import java.util.LinkedHashSet;

public abstract class StateObject {
    protected StateMachine m_machine = null;
    protected StateObject m_prevState = null;
    protected StateObject m_primaryNext = null;
    public final LinkedHashSet<StateObject> nextStates = new LinkedHashSet<>();   // 照 Then(A, B) 寫的順序開始
    public double timeoutMsec = -1;
    public double loopIntervalMsec = 20;
    public boolean isNormalTimeout = true;
    protected double m_startTime = -1;
    protected double m_lastLoopTime = -1;

    public abstract void Init(double timestamp);

    /**
     * 進行中一直重複執行（每次至少間隔 loopIntervalMsec）
     *
     * @param timestamp 現在的時間，單位 ms
     * @param deltaTime 距離這個狀態上一次執行多久，單位 ms
     */
    public abstract void Loop(double timestamp, double deltaTime);

    public abstract boolean IsDone(double timestamp);
    public final void Interrupt(){
        if(m_machine != null)
            m_machine.Interrupt(this);
    }

    /** 接下一步（寫好幾個 = 同時開始）；回傳第一個，可以一直 .Then(...).Then(...) 接下去 */
    public final StateObject Then(StateObject... state){
        if (state == null || state.length == 0) {
            return this;
        }
        nextStates.addAll(Arrays.asList(state));
        if (state[0] != null) {
            m_primaryNext = state[0];
        }
        return state[0];
    }
}
