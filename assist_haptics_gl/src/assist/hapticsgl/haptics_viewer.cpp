#include <assist/hapticsgl/haptics_viewer.h>
#include <assist/gl/visual/OpenglFactory.h>

namespace assist::haptics {

static int visual_haptic = assist::gl::OpenglFactory::RegisterGL()
.add<HapticViewer>();

}
