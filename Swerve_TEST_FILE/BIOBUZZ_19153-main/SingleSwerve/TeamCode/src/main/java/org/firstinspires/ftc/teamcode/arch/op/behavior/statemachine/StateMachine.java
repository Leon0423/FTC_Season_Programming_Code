package org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;

import java.util.ArrayList;
import java.util.HashSet;

public class StateMachine extends OpBehavior {
    private final ElapsedTime m_timer = new ElapsedTime();
    private final ArrayList<StateObject> m_activeList = new ArrayList<>();
    private final HashSet<StateObject> m_activeStates = new HashSet<>();
    private final HashSet<StateObject> m_statesToAdd = new HashSet<>();
    private final HashSet<StateObject> m_statesToRemove = new HashSet<>();
    private boolean m_isIterating = false;

    @Override
    public void Init() {
        m_timer.reset();
    }

    @Override
    public void Start() {
    }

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

    /** Mark a state is done no matter is it actually done */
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

    /** Interrupt a state, it will not invoke next state */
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
