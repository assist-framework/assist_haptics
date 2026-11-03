#pragma once

#include "assist/core/model/tasks/TaskInputs.h"
#include <assist/haptics/Haptic.h>

namespace assist::haptics {

/// @brief Helper class to simulate haptic motion.
class FakeHaptic : public Haptic
{
    std::atomic<bool> m_running;
    std::thread m_haptic_thread;

public:
    core::InternalSignal<int> m_do_task;
    core::SignalOut<int> ev_step;
    core::Params<uint> p_ellapsed;
    core::Params<bool> p_asynchronous;
    core::Params<uint> p_synchronous_step;

    FakeHaptic()
        : Haptic(true)
        , m_running(true)
        , m_do_task(this)
        , ev_step(_init("step", "Emitted after each haptic sample to advance the connected simulation"))
        , p_ellapsed(_init(1u, "ms_ellapsed", "milliseconds between two haptic step"))
        , p_asynchronous(_init(true, "asynchronous", "Runs the motion on its own thread"))
        , p_synchronous_step(_init(10u, "synchronous_step", "Number of haptic step per simulation step, in the synchronous case"))
        , m_task(_init("FakeHaptic", "Produce a fake motion."))
    {
        p_asynchronous.add_callback([&](){
            if(!p_asynchronous.getValue())
                set_pause(true);
        });
        m_haptic_thread = std::thread(&FakeHaptic::haptic_loop, this);
    }

    ~FakeHaptic() override
    {
        stopHapticThread();
    }

protected:
    void stopHapticThread() {
        m_running = false;
        m_pause_required = false;
        m_pause_required.notify_all();
        if(m_haptic_thread.joinable()) m_haptic_thread.join();
    }

public:

    struct FakeHapticTask : public core::LocalTask, public core::TaskInput_OnInternalSignal<int> {
        FakeHaptic& owner;

        FakeHapticTask(core::InitTask<FakeHaptic> const& init)
            : core::LocalTask(init)
            , core::TaskInput_OnInternalSignal<int>(&init.owner->m_do_task)
            , owner(*init.owner) 
        {}

        void on_internal_signal(int*) override {
            owner.execute();
            owner.ev_step.notify_event(0);
        }
    } m_task;

    /// @brief The function called at each thread step
    virtual void execute() = 0;

    void haptic_loop() {
        while(m_running) {
            while(m_running && (m_pause_required.load() || !p_asynchronous.getValue())) {
                m_pause_granted = true;
                m_pause_granted.notify_all();
                m_pause_required.wait(true);
                m_pause_granted = false;
            }

            if(!m_running) break;

            m_do_task.notify_event();

            std::this_thread::sleep_for(std::chrono::milliseconds(p_ellapsed.getValue()));
        }
    }

    void on_signal(HapticControl * ev) override {
        if(p_asynchronous.getValue()) {
            Haptic::on_signal(ev);
        } else {
            if(ev->is_resumed()) {
                for(uint i = 0; i < p_synchronous_step.getValue(); ++i)
                    m_do_task.notify_event();
            }
        }
    }
};

} // namespace assist::asyncneedle
