#pragma once

#include <assist/visual/custom_gui/BaseCustomGUI.h>
#include <assist/core/model/nodes/DataNode.h>
#include <imgui_internal.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/haptics/Haptic.h>

namespace assist::haptics {

class Controller : public core::SimpleTaskNode {
public:
    core::SignalOut<HapticControl> ev_control;

    Controller()
        : ev_control(_init("control", "Control haptic thread"))
    {}
};

class ControllerMenu : public visual::SubMenuBar {
public:

    ControllerMenu()
    : visual::SubMenuBar("Haptic Control") {}

    Controller * getController() {
        for (auto it=core::RootContext::getRootContext()->getTasks().cbegin();it!=core::RootContext::getRootContext()->getTasks().cend();it++) {
            if (auto a = dynamic_cast<Controller*>(*it)) {
                return a;
            }
        }

        return NULL;
    }

    void draw_menu() override {
        auto controller = getController();
        if (!controller) return;

        if (ImGui::Button("Animate")) {
            controller->ev_control.notify_event(false);
        }

        ImGui::SameLine();
        if (ImGui::Button("Stop")) {
            controller->ev_control.notify_event(true);
        }
    }
};


}

