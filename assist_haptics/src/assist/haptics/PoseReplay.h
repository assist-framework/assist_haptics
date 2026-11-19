#pragma once
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <assist/core/type/Quat.h>
#include <assist/core/type/RigidTypes.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
namespace assist::haptics {
/// @brief Replays recorded poses, one per `exec` (Lilian, 18/11/2026): in place of a haptic device, to reproduce a
/// problem without it. The file is a SOFA WriteState log of a Rigid3d object ("X=" lines: x y z qx qy qz qw, the
/// first pose of each line); `pose` gives the next pose at each `exec` (once per simulation step), then stays on
/// the last one.
class PoseReplay : public core::SimpleTaskNode
                 , public core::TaskInput_OnAnySignal {
public:
    core::Params<std::string> p_filename;
    core::DataOut<Rigid3d> d_pose;
    core::DataOut<unsigned> d_index;
    PoseReplay()
        : core::TaskInput_OnAnySignal("exec", "Give the next recorded pose (once per simulation step)")
        , p_filename(_init(std::string(), "filename", "SOFA WriteState log of a Rigid3d object"))
        , d_pose(_init("pose", "Current recorded pose"))
        , d_index(_init(0u, "index", "Index of the current pose"))
    {
        p_filename.add_callback([this]() { load(); });
    }
protected:
    void on_any_signal() override {
        if (m_poses.empty()) return;
        if (m_next < m_poses.size()) d_pose.setValue(m_poses[m_next++]);
        d_index.setValue(unsigned(m_next));
    }
private:
    void load() {
        m_poses.clear();
        m_next = 0;
        std::ifstream in(p_filename.getValue());
        std::string line;
        while (std::getline(in, line)) {
            std::istringstream s(line);
            std::string key;
            s >> key;
            if (key != "X=") continue;
            double v[7];
            bool ok = true;
            for (double & x : v) ok = ok && bool(s >> x);
            if (!ok) continue;
            m_poses.emplace_back(Vec3d(v[0], v[1], v[2]), Quatd(v[3], v[4], v[5], v[6]));
        }
        if (!m_poses.empty()) d_pose.setValue(m_poses.front());
        std::cout << "PoseReplay: " << m_poses.size() << " poses read from " << p_filename.getValue() << std::endl;
    }
    std::vector<Rigid3d> m_poses;
    size_t m_next = 0;
};
} // namespace assist::haptics
