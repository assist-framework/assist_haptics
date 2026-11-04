#pragma once

#include <assist/visual/custom_gui/BaseCustomGUI.h>
#include <assist/core/model/nodes/DataNode.h>
#include <imgui_internal.h>
#include <assist/haptics/asynchronous/ThreadRunner.h>

namespace assist::haptics {

class ControllerMenu : public visual::SubMenuBar {
public:

    ControllerMenu()
    : visual::SubMenuBar("Haptic Control") {}

    void draw_menu() override {
        if(ThreadController::s_controllers.empty()) {
            ImGui::Text("No Controller node found.");
            return;
        }

        for(ThreadController const* controller : ThreadController::s_controllers) {
            ImGui::PushID(controller);

            ImGui::Text("%s", controller->getName());
            ImGui::SameLine(); 

            if (ImGui::Button("Start")) {
                controller->start();
            }
    
            ImGui::SameLine();
            if (ImGui::Button("Stop")) {
                controller->stop();
            }
            ImGui::PopID();
        }
    }
};


}

