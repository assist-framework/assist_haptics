#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>

namespace assist::haptics {

/// @brief Clutch between a haptic device and what it drives (Lilian, 17/11/2026). The output starts at `initial`;
/// while the button is pressed it follows the motion of the input from where it was when the button was pressed
/// (input + offset, the offset taken at the press), released it stays where it is. The device can be brought
/// anywhere without moving the output, as a mouse lifted from its pad. Orientation: the one of the input.
/// The force to render passes through it: zero while the button is released (the hand is not tied to what it drives).
/// With `follower` (pose of what is driven) and `max_gap` > 0, the output never goes further than max_gap from the
/// follower: a spring pulling the follower towards the output pulls at most with its stiffness x max_gap (an
/// endoscope pushed against a wall deforms it but is not pulled through it, however far the hand goes).
/// With `start_at_device`, the first press puts the output on the device itself (no offset) and writes `start`
/// (pose of the device then): what is driven starts where the device is (Lilian, 17/11/2026).
/// Computed in the thread that writes `in` or `force` (for instance the haptic loop).
class HapticClutch : public core::SimpleTaskNode
                   , public core::TaskInput_OnModification {
public:
    core::DataLinkIn<Rigid3d> l_in;
    core::DataLinkIn<bool> l_button;
    core::DataOut<Rigid3d> d_out;
    core::DataLinkIn<Vec3d> l_force;
    core::DataOut<Vec3d> d_force;
    core::Params<Rigid3d> p_follower;
    core::Params<double> p_max_gap;

    core::Params<Vec3d> p_initial;
    core::Params<bool> p_engaged;
    core::Params<bool> p_start_at_device;
    core::DataOut<Rigid3d> d_start;

    HapticClutch()
        : l_in(_init("in", "Pose of the device"))
        , l_button(_init("button", "Button of the device: the output follows while it is pressed (for instance button1 of a Touch)"))
        , d_out(_init("out", "Driven pose"))
        , l_force(_init("force", "Force to render (for instance the force of a HapticForceResponse)"))
        , d_force(_init(Vec3d(0, 0, 0), "force_out", "Force to send to the device: the input force while the button is pressed, else zero"))
        , p_follower(_init(Rigid3d(), "follower", "Optional: pose of what is driven by the output (for instance the tip of an endoscope), written by the scene (TypeConv); unused while at the origin"))
        , p_max_gap(_init(0.0, "max_gap", "With follower: maximum distance between the output and the follower (0: no limit)"))
        , p_initial(_init(Vec3d(0, 0, 0), "initial", "Output position until the first press"))
        , p_engaged(_init(false, "engaged", "Used instead of the button when it is not connected (tests without a device)"))
        , p_start_at_device(_init(false, "start_at_device", "The first press puts the output on the device (no offset) and writes start"))
        , d_start(_init("start", "Pose of the device at the first press (with start_at_device)"))
    {
        addInputModification({&l_in, &l_force});
        p_initial.add_callback([this]() {
            if (m_started) return;
            auto & out = d_out.beginEdit();
            out.getCenter() = p_initial.getValue();
            d_out.endEdit();
        });
    }

protected:
    void on_modification(core::TaskEvent_Modification *) override {
        if (!l_in.isConnected()) return;
        const Rigid3d in = l_in.getValue();
        if (in.getCenter().norm() < 1e-9) return;   // device not read yet (pose at the origin): no engagement on it
        const bool pressed = l_button.isConnected() ? l_button.getValue() : p_engaged.getValue();
        if (pressed && !m_pressed) {
            if (!m_started && p_start_at_device.getValue()) {   // first press: start on the device
                m_offset = Vec3d(0, 0, 0);
                d_start.setValue(in);
                m_waitFollower = true;   // no gap limit until what is driven has been put at the start
            } else {
                m_offset = d_out.getValue().getCenter() - in.getCenter();   // engaged: no jump
            }
            m_started = true;
        }
        m_pressed = pressed;
        d_force.setValue(pressed && l_force.isConnected() ? l_force.getValue() : Vec3d(0, 0, 0));
        if (!pressed) return;
        Rigid3d out = in;
        out.getCenter() = in.getCenter() + m_offset;
        const double maxGap = p_max_gap.getValue();
        if (maxGap > 0.0) {
            const Vec3d follower = p_follower.getValue().getCenter();
            const Vec3d gap = out.getCenter() - follower;
            const double norm = gap.norm();
            if (m_waitFollower && (follower - d_start.getValue().getCenter()).norm() <= maxGap) m_waitFollower = false;
            if (follower.norm() > 1e-9 && norm > maxGap && !m_waitFollower) out.getCenter() = follower + gap * (maxGap / norm);
        }
        d_out.setValue(out);
    }

private:
    bool m_pressed = false, m_started = false, m_waitFollower = false;
    Vec3d m_offset{0, 0, 0};
};

} // namespace assist::haptics
