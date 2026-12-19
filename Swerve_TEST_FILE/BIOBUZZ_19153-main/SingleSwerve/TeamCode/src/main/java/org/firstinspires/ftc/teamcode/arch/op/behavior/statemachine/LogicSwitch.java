package org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.function.BooleanSupplier;

public class LogicSwitch extends StateObject {
    private final BooleanSupplier m_condition;
    private final StateObject m_trueBranch;
    private final StateObject m_falseBranch;

    public LogicSwitch(BooleanSupplier condition, StateObject trueBranch, StateObject falseBranch) {
        m_condition = condition;
        m_trueBranch = trueBranch;
        m_falseBranch = falseBranch;
    }

    @Override
    public void Init(double timestamp) {
        // 保留接在 LogicSwitch 後方的後續狀態；若所選分支本身有 .Then(...) 串接，則掛到分支尾端執行完才接續
        ArrayList<StateObject> downstream = new ArrayList<>(nextStates);
        StateObject savedPrimary = m_primaryNext;
        nextStates.clear();
        m_primaryNext = null;

        StateObject chosen = (m_condition != null && m_condition.getAsBoolean()) ? m_trueBranch : m_falseBranch;
        if (chosen != null) {
            if (!downstream.isEmpty()) {
                StateObject tail = findChainTail(chosen);
                tail.nextStates.addAll(downstream);
                if (tail.m_primaryNext == null) {
                    tail.m_primaryNext = (savedPrimary != null) ? savedPrimary : downstream.get(0);
                }
            }
            Then(chosen);
        } else if (!downstream.isEmpty()) {
            nextStates.addAll(downstream);
            m_primaryNext = (savedPrimary != null) ? savedPrimary : downstream.get(0);
        }
    }

    /** 沿主鏈（m_primaryNext）找到分支鏈的最末端狀態，避免把後續步驟提早掛在分支起點 */
    private static StateObject findChainTail(StateObject head) {
        StateObject cur = head;
        HashSet<StateObject> visited = new HashSet<>();
        while (cur != null && visited.add(cur)) {
            if (cur.m_primaryNext != null) {
                cur = cur.m_primaryNext;
            } else if (cur.nextStates.size() == 1) {
                StateObject only = cur.nextStates.iterator().next();
                if (only == null || visited.contains(only)) {
                    break;
                }
                cur = only;
            } else {
                break;
            }
        }
        return cur;
    }

    @Override
    public void Loop(double timestamp, double deltaTime) {
    }

    @Override
    public boolean IsDone(double timestamp) {
        return true;
    }
}
