#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/haptics/AsyncControl.h>
#include <assist/haptics/EndEffectorProvider.h>

#include <vector>

namespace assist::haptics {

/**
 * @brief A base class providing a common thread-safe API for Haptics devices. 
 */
class Haptic : public virtual core::SimpleTaskNode
             , public AsyncControl
             , public virtual EndEffectorProvider
{
public:
    DataLinkIn<Vec3d> d_force;
    
    Params<double> p_force_scale;
    Params<double> p_max_force;
    
    Haptic(bool start_paused = true)
    : AsyncControl(start_paused)
    , d_force(_init("force","Link to the force"))
    , p_force_scale(_init(0.001, "force_scale", "Scale applied to the rendered forces"))
    , p_max_force(_init(0.0, "max_force", "Max force outputed to the device"))
    {}

protected:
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
};

}
