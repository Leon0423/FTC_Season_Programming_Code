package org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine;

import java.util.function.BooleanSupplier;

/**
 * 用 lambda 寫一個步驟：開始時跑 init，之後約每 20 ms 跑 loop，直到 isDone 成立
 * ! isDone 傳 null = 做完 init 就結束，loop 不保證會執行；要用 loop 就一定要給 isDone
 */
public class GenericState extends StateObject{
    private final Runnable m_init;
    private final Runnable m_loop;
    private final BooleanSupplier m_isDone;
    public GenericState(Runnable init, Runnable loop, BooleanSupplier isDone){
        m_init   = init;
        m_loop   = loop;
        m_isDone = isDone;
    }

    @Override
    public void Init(double timestamp) {
        if (m_init != null) {
            m_init.run();
        }
    }

    @Override
    public void Loop(double timestamp, double deltaTime) {
        if (m_loop != null) {
            m_loop.run();
        }
    }

    @Override
    public boolean IsDone(double timestamp) {
        return m_isDone == null || m_isDone.getAsBoolean();
    }
}
