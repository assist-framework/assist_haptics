#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/haptics/Controller.h>
#include <atomic>
#include <vector>
#include <chrono>

namespace assist::haptics {

/// @brief A base class providing a common thread-safe API for Haptics devices.
class Haptic : public virtual core::SimpleTaskNode
             , public core::TaskInput_OnSignal<HapticControl>
{
protected:
    std::atomic<bool> m_pause_required;
    std::atomic<bool> m_pause_granted;

    using clock_t = std::chrono::high_resolution_clock;
    clock_t m_clock;
    clock_t::time_point m_last_tick;

public:
    SignalOut<core::RTEvent> ev_step;
    DataLinkIn<Vec3d> d_force;
    DataOut<Rigid3d> d_end_effector;
    DataOut<std::vector<double>> d_joints;

    Params<Vec3d> p_base_position;
    Params<Quat> p_base_orientation;
    Params<Quat> p_tool_orientation;
    Params<double> p_scale;
    Params<double> p_force_scale;
    Params<double> p_max_force;

    Haptic(bool start_paused = true)
    : core::TaskInput_OnSignal<HapticControl>("sync", "Stops the thread to synchronize with the simulation.")
    , m_pause_required(start_paused)
    , m_pause_granted(start_paused)
    , ev_step(_init("step", "Step the haptic thread"))
    , d_force(_init("force","Link to the force"))
    , d_end_effector(_init("end_effector","Position and orientation of the end effector"))
    , d_joints(_init("joints","Raw joint values given by the driver of the device"))
    , p_base_position(_init(Vec3d(0, 0, 0), "base_position", "Position of the interface's base"))
    , p_base_orientation(_init(Quat(0, 0, 0, 1), "base_orientation", "Orientation of the interface's base"))
    , p_tool_orientation(_init(Quat(0, 0, 0, 1), "tool_orientation", "Orientation of the virtual tool"))
    , p_scale(_init(1.0, "scale", "Scale of the haptic scene"))
    , p_force_scale(_init(0.001, "force_scale", "Scale applied to the rendered forces"))
    , p_max_force(_init(0.0, "max_force", "Max force outputed to the device"))
    {}

    void on_signal(HapticControl* ev) override {
        set_pause(ev->is_paused());
    }

    
    /// @brief Returns the world base's position accounting for the interface's inner model
    virtual Vec3d get_world_base_position() const { return p_base_position.getValue(); }
    /// @brief Returns the world base's orientation accounting for the interface's inner model
    virtual Quatd get_world_base_orientation() const { return p_base_orientation.getValue(); }
    /// @brief Returns the world tool's orientation accounting for the interface's inner model
    virtual Quatd get_world_tool_orientation() const { return p_tool_orientation.getValue(); }
    /// @brief Returns the world scale accounting for the interface's inner model.
    /// The world of Assist is in cm: a device whose driver does not give cm overrides this function to convert its
    /// unit, for instance a driver in mm: `return p_scale.getValue() * 0.1;` (in m: * 100). `scale` stays a pure
    /// amplification (1: real size).
    virtual double get_world_scale() const { return p_scale.getValue(); }

protected:
    /// @brief Passively wait until a resume control is sent.
    /// Should be called from the haptic thread
    void wait_if_paused() {
        while(m_pause_required.load()) {
            m_pause_granted = true;
            m_pause_granted.notify_all();
            m_pause_required.wait(true);
            m_pause_granted = false;
        }
    }

    /// @brief Ask the thread to pause or resume. If paused, passively wait until the thread effectively pauses.
    /// Should be called from the control thread
    inline void set_pause(bool do_pause) {
        m_pause_required.store(do_pause);
        m_pause_required.notify_all();
        if(do_pause) {
            while(!m_pause_granted.load())
                m_pause_granted.wait(false);
        } else
            m_last_tick = clock_t::now();
    }

    /// @brief Given a position and an orientation in the haptic's frame, updates the end_effector in the simulation's frame, accordingly to the scale, base position, orientation, and tool orientation given as parameters.
    inline void set_local_end_effector(Vec3d const& position, Quat const& orientation)
    {
        auto & end_effector = d_end_effector.beginEdit();
        end_effector.getCenter() = get_world_base_orientation().rotate((get_world_scale() * position)) + get_world_base_position();
        end_effector.getOrientation() = get_world_base_orientation() * orientation * get_world_tool_orientation();
        end_effector.getOrientation().normalize();
        d_end_effector.endEdit();
    }

    /// @brief Publishes the raw joint values of the device (same thread as the end effector)
    inline void set_joints(const std::vector<double> & joints)
    {
        auto & out = d_joints.beginEdit();
        out = joints;
        d_joints.endEdit();
    }

    /// @brief Given a force expressed in the simulation's frame, transforms it to the haptic's frame, while enforcing the parameter max_force.
    inline void get_real_force(Vec3d & force)
    {
        force = get_world_base_orientation().inverseRotate(force) * p_force_scale.getValue();

        if(p_max_force.getValue() > std::numeric_limits<double>::min()) {
            auto ratio = p_max_force.getValue() / force.norm();
            if(ratio < 1.0) // if the force's norm is greater than max force
                force *= ratio;
        }
    }

    /// @brief Returns the elapsed time since the last call to get_dt
    double get_dt() {
        auto tick = m_last_tick;
        m_last_tick = clock_t::now();
        return std::chrono::duration_cast<std::chrono::microseconds>(m_last_tick - tick).count() / 1000000.0;
    }
};

}
