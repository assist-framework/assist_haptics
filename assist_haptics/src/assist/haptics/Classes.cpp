#include <assist/core/ObjectFactory.h>
#include <assist/haptics/ProceduralMotion.h>

namespace assist::haptics {

static int hapticClass = core::ObjectFactory::RegisterObject()
.add<Controller>("A controller to start and stop haptic interface's thread.")
.add<ProceduralMotion>("A procedural movement to test haptic behavior without human inaccuracies.")
;

}
