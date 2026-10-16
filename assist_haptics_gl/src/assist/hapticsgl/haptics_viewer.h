#pragma once

#include <assist/gl/visual/VisualModel.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/gl/GLContext.h>
#include <assist/core/type/Mat.h>
#include <assist/haptics/Haptic.h>

namespace assist::haptics {

class HapticViewer : public gl::VisualModel<Haptic> {
public:
    HapticViewer(Haptic * p)
    : gl::VisualModel<Haptic>(p)
    {}

    void draw(gl::VisualFlags * ) override {
        Haptic * robot = getThis();

        auto const& e = robot->d_end_effector.getValue();
        auto const& pos = e.getCenter();
        auto const& dir = e.getOrientation();

        auto front = robot->p_scale.getValue() * dir.rotate(Vec3d(0, 0, -1));
        auto up = robot->p_scale.getValue() * dir.rotate(Vec3d(0, 1, 0));
        auto right = robot->p_scale.getValue() * dir.rotate(Vec3d(1, 0, 0));

        glDisable(GL_LIGHTING);
        glLineWidth(1);
        glBegin(GL_LINES);
            glColor3d(1,0,0);
            glVertex3d(pos[0],            pos[1],            pos[2]);
            glVertex3d(pos[0] + front[0], pos[1] + front[1], pos[2] + front[2]);
            glColor3d(0,1,0);
            glVertex3d(pos[0],            pos[1],            pos[2]);
            glVertex3d(pos[0] + up[0], pos[1] + up[1], pos[2] + up[2]);
            glColor3d(0,0,1);
            glVertex3d(pos[0],            pos[1],            pos[2]);
            glVertex3d(pos[0] + right[0], pos[1] + right[1], pos[2] + right[2]);
        glEnd();
    }
};

}

