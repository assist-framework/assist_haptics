#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/type/Vec.h>
#include <assist/core/type/Quat.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/components/RTScheduler.h>

namespace assist::haptics {

/**
 * @brief Provides an end effector for Haptic classes and all affine transformation (translation, rotation, scale), with simple parameters.
 * 
 */
class EndEffectorProvider : public virtual core::SimpleTaskNode, public core::TaskInput_OnSignal<core::RTEvent> {
public:
    DataOut<Rigid3d> d_end_effector;

    Params<Vec3d> p_base_position;
    Params<Quat> p_base_orientation;
    Params<Quat> p_tool_orientation;
    Params<double> p_scale;

    EndEffectorProvider() 
        : core::TaskInput_OnSignal<core::RTEvent>("update", "Synchronize the simulation data with the device state.")
        , d_end_effector(_init("end_effector","Position and orientation of the end effector"))
        , p_base_position(_init(Vec3d(0, 0, 0), "base_position", "Position of the interface's base"))
        , p_base_orientation(_init(Quat(0, 0, 0, 1), "base_orientation", "Orientation of the interface's base"))
        , p_tool_orientation(_init(Quat(0, 0, 0, 1), "tool_orientation", "Orientation of the virtual tool"))
        , p_scale(_init(1.0, "scale", "Scale of the haptic scene"))
    {}

    /// @brief Returns the world base's position accounting for the interface's inner model
    virtual Vec3d get_world_base_position() const { return p_base_position.getValue(); }
    /// @brief Returns the world base's orientation accounting for the interface's inner model
    virtual Quatd get_world_base_orientation() const { return p_base_orientation.getValue(); }
    /// @brief Returns the world tool's orientation accounting for the interface's inner model
    virtual Quatd get_world_tool_orientation() const { return p_tool_orientation.getValue(); }
    /// @brief Returns the world scale accounting for the interface's inner model.
    virtual double get_world_scale() const { return p_scale.getValue(); }

protected:
    /// @brief Given a position and an orientation in the haptic's frame, updates the end_effector in the simulation's frame, accordingly to the scale, base position, orientation, and tool orientation given as parameters.
    inline void transform_end_effector(Rigid & result, Vec3d const& position, Quat const& orientation)
    {
        result.getCenter() = get_world_base_orientation().rotate((get_world_scale() * position)) + get_world_base_position();
        result.getOrientation() = get_world_base_orientation() * orientation * get_world_tool_orientation();
        result.getOrientation().normalize();
    }

    /// @brief Shortcut to call transform_end_effector on d_end_effector directly.
    inline void transform_end_effector(Vec3d const& position, Quat const& orientation)
    {
        transform_end_effector(d_end_effector.beginEdit(), position, orientation);
        d_end_effector.endEdit();
    }
};

} // namespace assist::haptics 