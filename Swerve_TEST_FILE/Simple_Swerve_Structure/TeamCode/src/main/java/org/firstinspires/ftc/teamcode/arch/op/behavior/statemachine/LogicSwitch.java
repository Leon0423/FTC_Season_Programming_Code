package org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.function.BooleanSupplier;

/** 分岔：執行到這裡才看條件，成立走 trueBranch，不成立走 falseBranch；走完再接 Then(...) 的後續 */
public class LogicSwitch extends StateObject {
    private final BooleanSupplier m_condition;
    private final StateObject m_trueBranch;
    private final StateObject m_falseBranch;

    // * 第一次執行時記下「後續」，之後重複執行都用這一份；
    // * 每次重新接線的話，第二次會把上一次選的分支也當成後續，兩邊都執行
    private ArrayList<StateObject> m_downstream = null;
    private StateObject m_downstreamPrimary = null;
    private final HashSet<StateObject> m_linkedBranches = new HashSet<>();

    public LogicSwitch(BooleanSupplier condition, StateObject trueBranch, StateObject falseBranch) {
        m_condition = condition;
        m_trueBranch = trueBranch;
        m_falseBranch = falseBranch;
    }

    @Override
    public void Init(double timestamp) {
        if (m_downstream == null) {
            m_downstream = new ArrayList<>(nextStates);
            m_downstreamPrimary = m_primaryNext;
        }
        nextStates.clear();
        m_primaryNext = null;

        StateObject chosen = (m_condition != null && m_condition.getAsBoolean()) ? m_trueBranch : m_falseBranch;
        if (chosen == null) {
            // 這一邊沒有事要做：直接接後續
            nextStates.addAll(m_downstream);
            m_primaryNext = m_downstreamPrimary;
            return;
        }
        // 後續接在分支的最尾端，分支全部做完才會輪到；同一個分支只接一次
        if (!m_downstream.isEmpty() && m_linkedBranches.add(chosen)) {
            StateObject tail = findChainTail(chosen);
            // * 尾端是自己 = 分支繞回來重試（沒夾到就再夾一次）：後續等條件成立那次再走，現在不能接
            // ! null = 兩個分支共用狀態，後續之前已經接好；再接一次會變成無限循環
            if (tail != null && tail != this) {
                tail.nextStates.addAll(m_downstream);
                if (tail.m_primaryNext == null) {
                    tail.m_primaryNext = m_downstreamPrimary;
                }
            }
        }
        Then(chosen);
    }

    /** 沿主鏈（m_primaryNext）找到分支鏈的最末端狀態，避免把後續步驟提早掛在分支起點；走到後續本身就回傳 null */
    private StateObject findChainTail(StateObject head) {
        StateObject cur = head;
        HashSet<StateObject> visited = new HashSet<>();
        while (cur != null && visited.add(cur)) {
            if (m_downstream.contains(cur)) {
                return null;
            }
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
