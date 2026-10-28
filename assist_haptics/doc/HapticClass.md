# End-user
## General information
The Haptic class provides a thread-safe interface to a haptic device.
It handles the transformation from world space to simulation space through multiple parameters.
Furthermore, helper functions are provided to handle the asynchronous control of the device.

## Pins and params
Haptic nodes interface with haptic device through a limited of data pin : 
- `Rigid` **end_effector** : exposes the position and orientation of the end_effector in the simulation space.
- `Vec3d` **force** : the force in the simulation space transmitted to the interface.
- `HapticControl` **sync** : a signal emitted by the Controller node 
- `RTEvent` **step** : a signal emitted by the inner thread, exposing the `dt` since last pulse (in microseconds)

Several parameters can be set to configure a haptic interface :
- `Vec3d` **base_position** : moves the interface's base in the simulation space.
- `Quat` **base_orientation** : rotates the interface's base in the simulation space.
- `Quat` **tool_orientation** : rotates the end effector's local frame.
    Mostly used if you don't want the z axis to be the forward direction of the tool.
- `double` **scale** : scales the whole interface in the simulation space. 
    Also scale the work area.
- `double` **force_scale** : scales the force transmitted to the interface.
- `double` **max_force** : cap the maximum force that can be transmitted to the interface.

# Developer
A lot of helper methods ease the implementation of interfaces for new haptic devices.

## Normalizing the device frame
The device frame may not correspond to your simulation needs, its scale could be off, its upward vector could be on the left, and so on.
To normalize all of these aspects, virtual method can be overridden to easily frame the device in a coherent coordinate space :
- `get_world_base_position` : moves the device's local frame
- `get_world_base_orientation` : rotates the device's local frame
- `get_world_tool_orientation` : rotates the device end effector's local frame
- `get_world_scale` : scales the whole device's local frame
When overriding these methods, the corresponding user parameter should be considered.
For example, modifying the default scale of the device should look something like:
```cpp
double get_world_scale() const override { return p_scale.getValue() / 30; }
```
Thus, the user can still parametrize the scale of its haptic interface, while using a normalized convention throughout all haptic plugins.

### Homogeneous convention
For a homogeneous implementation, all haptic interfaces should aim to the following :
- Face the positive z-axis
- Their end effector should rotate around its z-axis
- Their end effector 'forward' vector should be positive z
- Map a simulated displacement of 1 unit to a 1 cm displacement in the real world.


## Frame transformation
The simulated device can be moved and rotated in the simulation space.
However, the haptic device provides a position in its own, possibly transformed, frame.
The transformation from the device's frame to the simulation's frame is done in the `set_local_end_effector` method, which set the value of the end_effector pin to account for the global transformation.

To send the correct force to the haptic interface, the `get_real_force` will apply the required transformation and apply the max force limit to the passed force.

## Thread safety
Haptic devices often run on their own thread.
To control the execution of this thread, the `sync` signal is used along with two atomic variables `m_pause_required` and `m_pause_granted`.
Using the `wait_if_paused` method can suffice most of the time to handle asynchronous control.
It should be called at the beginning of the thread's loop, and will pause the thread if asked, and resume when told.

If the haptic device's driver forces an active thread loop, you may prefer to directly use the atomic variables.
When a pause is asked, m_pause_required is set to true, and is set back to false when the thread should start.
The calling thread will wait until m_pause_granted is set to true and notified before resuming.
Forgetting either of these actions will permanently freeze the calling thread.
Thus, it is important that your thread loop begins with a code similar to the following :
```cpp
if(m_paused_required.load()) {
    m_paused_granted = true;
    m_paused_granted.notify_all();
} else {
    m_paused_granted = false;
}
```