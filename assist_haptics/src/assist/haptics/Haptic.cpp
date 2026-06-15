#include <assist/core/ObjectFactory.h>
#include <assist/haptics/ProceduralMotion.h>

namespace assist::haptics {

static int hapticClass = core::ObjectFactory::RegisterObject()
.add<ProceduralMotion>("ProceduralMotion")
;

}
