#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/core/type/RigidTypes.h>
#include <atomic>

namespace assist::haptics {

struct HapticControl {
    HapticControl(bool pause) : m_paused(pause) {}

    inline bool is_paused() { return m_paused; }
    inline bool is_resumed() { return !m_paused; }

private:
    bool m_paused;
};

class Haptic : public virtual core::SimpleTaskNode
             , public core::TaskInput_OnSignal<HapticControl>
{
protected:
    std::atomic<bool> m_pause_required;
    std::atomic<bool> m_pause_granted;

public:
    SignalOut<int> ev_step;
    DataLinkIn<Vec3d> d_force;
    DataOut<Rigid3d> d_end_effector;

    Params<Vec3d> p_base_position;
    Params<Quatd> p_base_orientation;
    Params<double> p_scale;
    Params<double> p_force_scale;

    Haptic(bool is_paused = false)
    : core::TaskInput_OnSignal<HapticControl>("sync", "Stops the thread to synchronize with the simulation.")
    , m_pause_required(is_paused)
    , m_pause_granted(is_paused)
    , ev_step(_init("step", "Step the haptic thread"))
    , d_force(_init("force","Link to the force"))
    , d_end_effector(_init("end_effector","Position and orientation of the end effector"))
    , p_base_position(_init(Vec3d(0, 0, 0), "base_position", "Base haptic position"))
    , p_base_orientation(_init(Quat(0, 0, 0, 1), "base_orientation", "Base haptic orientation"))
    , p_scale(_init(1.0, "scale", "Scale of the haptic scene"))
    , p_force_scale(_init(0.001, "force_scale", "Scale applied to the rendered forces"))
    {}

    void on_signal(HapticControl* ev) override {
        set_pause(ev->is_paused());
    }

protected:
    void wait_if_paused() {
        while(m_pause_required.load()) {
            m_pause_granted = true;
            m_pause_granted.notify_all();
            m_pause_required.wait(true);
            m_pause_granted = false;
        }
    }

    inline void set_pause(bool do_pause) {
        m_pause_required.store(do_pause);
        m_pause_required.notify_all();
        if(do_pause) {
            while(!m_pause_granted.load())
                m_pause_granted.wait(false);
        }
    }
};

}
