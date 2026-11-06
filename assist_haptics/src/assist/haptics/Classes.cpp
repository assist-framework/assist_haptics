#include <assist/core/ObjectFactory.h>
#include <assist/haptics/ProceduralMotion.h>
#include <assist/haptics/ForceShaping.h>

namespace assist::haptics {

static int hapticClass = core::ObjectFactory::RegisterObject()
.add<ForceShaping>("Shapes a measured force before it is rendered by a haptic device: low-pass filter, dead band, gain and saturation. Settings in the Force tab of the inspector.")
.add<ProceduralMotion>("A procedural movement to test haptic behavior without human inaccuracies.")
;

}
