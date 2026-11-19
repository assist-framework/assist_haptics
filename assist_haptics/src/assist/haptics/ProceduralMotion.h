#pragma once

#include <assist/haptics/Haptic.h>
#include <random>

namespace assist::haptics {

class ProceduralMotion : public Haptic {
private:
    double m_t;
    double m_t_offset;

    std::random_device rd = std::random_device();
    std::mt19937 gen = std::mt19937(rd());
    std::uniform_real_distribution<> dis = std::uniform_real_distribution<>(-10, 10);

public:
    core::Params<double> p_depth;
    core::Params<double> p_speed;

    core::Params<bool> p_reset;
    core::Params<bool> p_random;

    ProceduralMotion() 
        : m_t(0)
        , p_depth(_init(1.0, "depth", "Depth of insertion"))
        , p_speed(_init(1.0, "speed", "Speed of insertion"))
        , p_reset(_init("reset", "reset motion"))
        , p_random(_init("random", "random base position"))
    {
        p_base_orientation.add_callback([&](){
            auto & pos = d_end_effector.beginEdit();
            pos.getOrientation() = p_base_orientation.getValue();
            d_end_effector.endEdit();
        });

        // end effector at the base until the first update (Lilian, 17/11/2026): else (0, 0, 0) was read by the
        // scene before the first motion step
        p_base_position.add_callback([&](){
            auto & pos = d_end_effector.beginEdit();
            pos.getCenter() = p_base_position.getValue();
            d_end_effector.endEdit();
        });

        p_speed.add_callback([&](){
            m_t_offset = 1 / p_speed.getValue();
        });

        p_random.add_callback([&](){
            auto & base = p_base_position.beginEdit();

            base[0] = dis(gen);
            base[2] = dis(gen);

            std::cout << "New base position : " << base[0] << " " << base[2] << "\n";
        });
        p_reset.add_callback([&](){
            m_t -= 2 * (m_t - m_t_offset);
        });
    }

    void on_signal(core::RTEvent*) override {
        auto & pos = d_end_effector.beginEdit().getCenter();

        auto const& base = p_base_position.getValue();

        double coeff = std::min(((m_t - m_t_offset) * p_speed.getValue()), 1.0);
        coeff = 1.0 - coeff * coeff;

        pos = base - Vec3d(0, coeff * p_depth.getValue(), 0);

        d_end_effector.endEdit();

        m_t = std::min(2.0 * m_t_offset, m_t + 0.001);
    }
};


} // assist::asyncneedle