#include <assist/core/ObjectFactory.h>
#include <assist/haptics/ProceduralMotion.h>

namespace assist::haptics {

static int GeomagicSchedulerClass = core::ObjectFactory::RegisterObject()
.add<ProceduralMotion>("ProceduralMotion")
;

}
