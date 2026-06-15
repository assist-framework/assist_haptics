#include <assist/haptics/imgui/ControllerMenu.h>

namespace assist::haptics {

static void initPlugin(void) __attribute__((constructor));
static void initPlugin(void) {
    visual::MenuBar::getMenu().addItem(visual::BaseMenuBar::SPtr(new ControllerMenu));
}


static int hapticClass = core::ObjectFactory::RegisterObject()
.add<Controller>("Creates a tab to control haptic threads");

}
