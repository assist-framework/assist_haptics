# Assist Haptics

Assist Haptics defines device-independent interfaces for haptic state and force feedback. Device plugins can use these contracts without coupling a workflow to one manufacturer.

## Modules

- **`assist_haptics`** provides the shared haptic interfaces and components.
- **`assist_haptics_gl`** visualises an end-effector in the virtual scene.
- **`assist_haptics_imgui`** adds interactive device controls and status.

SOFA or robot integrations can consume the same haptic data through their dedicated adapter plugins.
