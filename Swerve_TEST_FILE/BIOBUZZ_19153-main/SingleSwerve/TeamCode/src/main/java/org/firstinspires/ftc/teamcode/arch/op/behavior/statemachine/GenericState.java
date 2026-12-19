package org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine;

import java.util.function.BooleanSupplier;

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
