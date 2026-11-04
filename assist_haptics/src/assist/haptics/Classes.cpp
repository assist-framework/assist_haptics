#include <assist/core/ObjectFactory.h>
#include <assist/haptics/ProceduralMotion.h>
#include <assist/haptics/ForceShaping.h>
#include <assist/haptics/asynchronous/ThreadRunner.h>
#include <assist/haptics/asynchronous/ButtonControl.h>

namespace assist::haptics {

static int hapticClass = core::ObjectFactory::RegisterObject()
.add<ThreadRunner>("A node starting a thread doing nothing but notifying its step signal.")
.add<ThreadController>("A controller to start and stop haptic interface's thread.")
.add<ButtonControl>("Converts a bool (for instance a button of a haptic device) into the control signal of the sync input of a haptic node: true = resume, false = pause.")
.add<ForceShaping>("Shapes a measured force before it is rendered by a haptic device: low-pass filter, dead band, gain and saturation. Settings in the Force tab of the inspector.")
.add<ProceduralMotion>("A procedural movement to test haptic behavior without human inaccuracies.")
;

}
