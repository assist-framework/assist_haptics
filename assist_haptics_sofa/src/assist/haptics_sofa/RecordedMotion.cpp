#include <assist/haptics_sofa/RecordedMotion.h>
#include <assist/core/ObjectFactory.h>

namespace assist::haptics {

static int GeomagicSchedulerClass = core::ObjectFactory::RegisterObject()
.add<RecordedMotion>("RecordedMotion")
;

}
