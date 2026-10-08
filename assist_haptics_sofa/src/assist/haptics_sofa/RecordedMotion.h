#include <assist/haptics/FakeHaptic.h>
#include <assist/sofaplugin/AssistSofaContext.h>
#include <assist/core/helper/Scheduler.h>
#include <assist/core/helper/FileRepository.h>

#include <sofa/component/playback/ReadState.h>
#include <sofa/component/statecontainer/MechanicalObject.h>

namespace assist::haptics {

class RecordedMotion 
    : public virtual FakeHaptic
    , public virtual sofaplugin::AssistSofaContext {
private:
    sofa::component::playback::ReadState * read_state;
    sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Rigid3Types> * mechanical_object;

public:
    core::Params<std::string> p_filename;

    RecordedMotion() : p_filename(_init("filename", "Record file"))
    {
        p_filename.add_callback([&](){
            const auto path=core::helper::FileRepository::getFullPath(p_filename.getValue());
            read_state->d_filename.read(path.empty() ? p_filename.getValue() : path);
        });

        read_state = add_sofa<sofa::component::playback::ReadState>("ReadState");
        mechanical_object = add_sofa<sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Rigid3Types> >("Object");
    }

    ~RecordedMotion() override { stopHapticThread(); }

    void execute() override {
        step();

        const auto positions = mechanical_object->readPositions();
        if(positions.empty()) return;
        auto & pos = d_end_effector.beginEdit();
        const auto& rigid = positions[0];
        auto const& p = rigid.getCenter();
        auto const& o = rigid.getOrientation();
        pos.getCenter() = {p[0], p[1], p[2]};
        pos.getOrientation() = {o[0], o[1], o[2], o[3]};

        d_end_effector.endEdit();
    }
};

} // namespace assist::asyncneedle
