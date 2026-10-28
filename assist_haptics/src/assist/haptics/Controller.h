#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>

namespace assist::haptics {

/// @brief Controls Haptic node to either pause or resume their inner thread.
struct HapticControl {
    HapticControl(bool pause) : m_paused(pause) {}

    inline bool is_paused() { return m_paused; }
    inline bool is_resumed() { return !m_paused; }

private:
    bool m_paused;
};

/// @brief A node to control haptic interfaces.
class Controller : public core::SimpleTaskNode {
public:
    core::SignalOut<HapticControl> ev_control;

    Controller()
        : ev_control(_init("control", "Control haptic thread"))
    {
        s_controllers.push_back(this);
    }

    ~Controller() {
        for(Controller *& controller : s_controllers) {
            if(controller != this) continue;

            // O(1) deletion
            controller = s_controllers.back();
            s_controllers.pop_back();
        }
     }

    void start() const { ev_control.notify_event(false); }
    void stop() const { ev_control.notify_event(true); }

    /// @brief A list of instanciated controllers to easily iterate over them.
    inline static std::vector<Controller*> s_controllers = {};
};

} // namespace assist::haptics