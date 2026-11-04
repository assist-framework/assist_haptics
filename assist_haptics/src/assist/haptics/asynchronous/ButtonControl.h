#pragma once

#include <assist/haptics/asynchronous/ThreadRunner.h>
#include <assist/core/model/tasks/TaskInputs.h>

namespace assist::haptics {

/// @brief Converts a bool (for instance a button of a haptic device) into the control signal of the `sync` input of
/// a Haptic node: true = resume, false = pause. The signal is emitted when the value changes, in the thread that
/// writes it, and once when the scene is validated.
class ButtonControl : public core::SimpleTaskNode
                    , public core::TaskInput_OnModification
                    , public core::TaskInput_OnTaskValidation {
public:
    core::DataLinkIn<bool> l_pressed;
    core::SignalOut<ThreadControlEvent> ev_control;

    ButtonControl()
        : l_pressed(_init("pressed", "Bool to convert: true = resume, false = pause"))
        , ev_control(_init("control", "Control signal, to connect to the sync input of a Haptic node"))
    {
        addInputModification({&l_pressed});
    }

protected:
    void on_modification(core::TaskEvent_Modification *) override {
        const bool pressed = l_pressed.isConnected() && l_pressed.getValue();
        if (pressed == m_pressed) return;
        m_pressed = pressed;
        ev_control.notify_event(!pressed);
    }

    void on_validation(core::TaskEvent_TaskValidation *) override {
        m_pressed = l_pressed.isConnected() && l_pressed.getValue();
        ev_control.notify_event(!m_pressed);
    }

private:
    bool m_pressed = false;
};

} // namespace assist::haptics
