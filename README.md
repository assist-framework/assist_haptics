# Haptics plugin
This plugin provides a base class for integrating haptic interfaces into assist along with some tools.

`assist_haptics` provides the core of the implementation.
`assist_haptics_gl` provides a small GL visualization to locate the end_effector in the virtual world.
`assist_haptics_imgui` provides a menu entry to easily control haptic interfaces.
`assist_haptics_sofa` provides a sofa `playback::ReadState` component fulfilling the haptic interface ; capable of reading a file of recorded motion. This implementation is somewhat temporary and should be replaced by a sofa-independent implementation.