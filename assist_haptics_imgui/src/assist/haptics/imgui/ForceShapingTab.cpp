#include <assist/haptics/ForceShaping.h>
#include <assist/visual/inspector/InspectorTabs.h>
#include <assist/visual/widget/WidgetData.h>
#include <imgui.h>

namespace assist::haptics {

// Force tab of a selected ForceShaping, in the inspectors of the node editor and of the 3D view
namespace {

const ImVec4 GREY{0.60f, 0.60f, 0.60f, 1.0f};
const ImVec4 ORANGE{1.00f, 0.62f, 0.15f, 1.0f};

ForceShaping * selected(const visual::InspectorContext & context) { return dynamic_cast<ForceShaping *>(context.model); }

bool isForceShaping(const visual::InspectorContext & context) { return selected(context) != nullptr; }

void slider(const char * label, core::Params<double> & p, double min, double max, const char * format, const char * help) {
    double v = p.getValue();
    ImGui::SetNextItemWidth(220);
    if (ImGui::SliderScalar(label, ImGuiDataType_Double, &v, &min, &max, format, ImGuiSliderFlags_AlwaysClamp)) {
        p.setValue(v);
        visual::notify_user_data_edit(&p);
    }
    ImGui::SetItemTooltip("%s (Ctrl+click to type a value)", help);
}

void row(const char * name, const Vec3d & f) {
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(name);
    for (unsigned i = 0; i < 3; i++) { ImGui::TableSetColumnIndex(i + 1); ImGui::Text("%.2f", f[i]); }
    ImGui::TableSetColumnIndex(4); ImGui::Text("%.2f", f.norm());
}

void drawForce(const visual::InspectorContext & context) {
    ForceShaping * block = selected(context);
    if (!block) return;

    ImGui::SeparatorText("Rendering");
    bool enabled = block->p_enabled.getValue();
    if (ImGui::Checkbox("Enabled", &enabled)) {
        block->p_enabled.setValue(enabled);
        visual::notify_user_data_edit(&block->p_enabled);
    }
    ImGui::SetItemTooltip("Unchecked: the output stays at zero, nothing is rendered");

    ImGui::SeparatorText("Settings");
    slider("Low-pass cut-off", block->p_cutoff, 0.0, 100.0, "%.0f Hz", "Cut-off frequency of the low-pass filter (0 = no filter)");
    slider("Dead band", block->p_deadband, 0.0, 10.0, "%.2f N", "Forces below this norm are ignored (noise of the sensor); above it the norm is reduced by it");
    slider("Gain", block->p_gain, 0.0, 1.0, "%.3f", "Gain applied after the dead band (0.1: 10 N measured -> 1 N rendered)");
    slider("Maximum", block->p_max, 0.0, 3.0, "%.2f N", "Maximum norm of the output (0 = no limit)");

    ImGui::SeparatorText("Live (N)");
    const ForceShaping::Monitor m = block->monitor();
    if (!block->l_force.isConnected()) ImGui::TextColored(GREY, "force is not connected");
    else if (ImGui::BeginTable("force", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchSame)) {
        for (const char * h : {"", "x", "y", "z", "norm"}) ImGui::TableSetupColumn(h);
        ImGui::TableHeadersRow();
        row("input", m.input);
        row("filtered", m.filtered);
        row("output", m.output);
        ImGui::EndTable();
        if (m.saturated) ImGui::TextColored(ORANGE, "Output saturated at the maximum");
    }
}

int registration = [] {
    for (const char * view : {"node-editor", "opengl"})
        visual::register_inspector_tab(view, "Force", &isForceShaping, &drawForce);
    return 0;
}();

}

}
