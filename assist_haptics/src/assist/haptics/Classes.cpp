#include <assist/core/ObjectFactory.h>
#include <assist/haptics/ProceduralMotion.h>
#include <assist/haptics/ForceShaping.h>
#include <assist/haptics/HapticClutch.h>
#include <assist/haptics/PoseReplay.h>

namespace assist::haptics {

static int hapticClass = core::ObjectFactory::RegisterObject()
.add<ForceShaping>("Shapes a measured force before it is rendered by a haptic device: low-pass filter, dead band, gain and saturation. Settings in the Force tab of the inspector.")
.add<ProceduralMotion>("A procedural movement to test haptic behavior without human inaccuracies.")
.add<HapticClutch>("Clutch between a haptic device and what it drives: the output follows the motion of the device only while its button is pressed, from where it was (no jump).")
.add<PoseReplay>("Replays recorded poses (SOFA WriteState log of a Rigid3d object), one per step, in place of a haptic device.")
;

}
