#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <assist/core/type/Vec.h>

#include <chrono>
#include <cmath>
#include <mutex>

namespace assist::haptics {

/// @brief Shapes a measured force before it is rendered by a haptic device (for instance the force measured by a
/// robot, sent to the `force` input of a Touch): low-pass filter, dead band, gain and saturation, in this order.
/// With `curve` > 0 the saturation is smooth: norm = max x (1 - exp(-norm / curve)), small forces amplified (felt
/// from the first contact), large ones tending to max without a break (Lilian, 17/11/2026).
/// Computed in the thread that writes `force`; the settings are hidden parameters, set in the Force tab of the
/// inspector (plugin assist_haptics_imgui).
class ForceShaping : public core::SimpleTaskNode
                   , public core::TaskInput_OnModification {
public:
    core::DataLinkIn<Vec3d> l_force;
    core::DataOut<Vec3d> d_out;

    core::Params<bool> p_enabled;
    core::Params<double> p_cutoff;
    core::Params<double> p_deadband;
    core::Params<double> p_gain;
    core::Params<double> p_max;
    core::Params<double> p_curve;

    ForceShaping()
        : l_force(_init("force", "Measured force (N), in the world of Assist"))
        , d_out(_init("out", "Force to render, to connect to the force input of a haptic device"))
        , p_enabled(_init(false, "enabled", "false: the output stays at zero"))
        , p_cutoff(_init(25.0, "cutoff", "Cut-off frequency of the low-pass filter (Hz, 0 = no filter)"))
        , p_deadband(_init(1.5, "deadband", "Forces below this norm are ignored (N), above it the norm is reduced by it (no jump)"))
        , p_gain(_init(0.1, "gain", "Gain applied after the dead band"))
        , p_max(_init(1.0, "max", "Maximum norm of the output (N, 0 = no limit)"))
        , p_curve(_init(0.0, "curve", "Smooth saturation (with max > 0): norm = max x (1 - exp(-norm / curve)), curve in the units of the gained force; 0 = hard limit"))
    {
        addInputModification({&l_force});
    }

    /// @brief Last values, for the Force tab (any thread)
    struct Monitor {
        Vec3d input{0, 0, 0}, filtered{0, 0, 0}, output{0, 0, 0};
        bool saturated = false;
    };
    Monitor monitor() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_monitor;
    }

protected:
    void on_modification(core::TaskEvent_Modification *) override {
        if (!l_force.isConnected()) return;
        const Vec3d input = l_force.getValue();

        // first order low-pass filter, with the real time step between two measures
        const auto now = std::chrono::steady_clock::now();
        const double dt = m_started ? std::chrono::duration<double>(now - m_last).count() : 0.0;
        m_last = now;
        const double cutoff = p_cutoff.getValue();
        if (!m_started || cutoff <= 0.0 || dt <= 0.0 || dt > 0.1) m_filtered = input;
        else {
            const double alpha = dt / (dt + 1.0 / (2.0 * M_PI * cutoff));
            m_filtered += (input - m_filtered) * alpha;
        }
        m_started = true;

        // dead band on the norm, gain, saturation
        Vec3d output(0, 0, 0);
        bool saturated = false;
        const double norm = m_filtered.norm();
        const double deadband = std::max(0.0, p_deadband.getValue());
        if (p_enabled.getValue() && norm > deadband) {
            output = m_filtered * ((norm - deadband) / norm * p_gain.getValue());
            const double max = p_max.getValue();
            const double curve = p_curve.getValue();
            if (max > 0.0 && curve > 0.0) {   // smooth saturation
                const double n = output.norm();
                if (n > 1e-12) output *= max * (1.0 - std::exp(-n / curve)) / n;
            } else if (max > 0.0 && output.norm() > max) {
                output *= max / output.norm();
                saturated = true;
            }
        }
        d_out.setValue(output);

        std::lock_guard<std::mutex> lock(m_mutex);
        m_monitor.input = input;
        m_monitor.filtered = m_filtered;
        m_monitor.output = output;
        m_monitor.saturated = saturated;
    }

private:
    bool m_started = false;
    std::chrono::steady_clock::time_point m_last;
    Vec3d m_filtered{0, 0, 0};
    mutable std::mutex m_mutex;
    Monitor m_monitor;
};

} // namespace assist::haptics
