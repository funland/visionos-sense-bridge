# SenseBridge

A small Swift package for reading a left/right pair of PlayStation VR2 Sense controllers in a visionOS app. It exposes normalized button and stick input and converts accessory tracking into separate motion samples for each hand. It is not a controller driver, emulator, game port, or official Apple or Sony SDK.

## Requirements

- Xcode with the visionOS 27 SDK or newer. The package uses the visionOS 27 spatial accessory API when available and has a guarded controller-profile fallback on visionOS 26. The fallback does not guarantee that two independent devices are exposed.
- A Vision Pro and two paired Sense controllers for hardware use. The motion math and input tests can run on Apple silicon Mac with `swift test`.
- The host app declares `SpatialGamepad` under `GCSupportedGameControllers` and supplies `NSAccessoryTrackingUsageDescription`. Declare `ExtendedGamepad` as well if the app uses the combined controller profile. Grant accessory-tracking permission in the app's normal tracking context.

## Integration

Add this repository as a Swift Package dependency. Keep one `SenseTracking` instance on the main actor. Call `try await tracking.connect()` when the input scene becomes active or the devices change, poll `tracking.samples()` at your input tick, and call `tracking.stop()` on focus loss. In your consumer, clear held inputs on focus loss or disconnect and use your own ordinary-gamepad route if the independent pair cannot be resolved. No key-window, UI, or engine policy is imposed by the package.

Frames are returned left then right. `buttons` contains per-hand normalized controls, and `x`/`y` are stick axes. A connected controller can temporarily have no fresh tracking. Only submit a motion sample when `motion` is non-nil; never replay a sample at a new timestamp. Motion uses the original tracking timestamp in seconds. In the calibrated controller frame, `accelerationG` is gravity minus the controller’s filtered linear acceleration, in g. A stationary controller reads about 1 g in magnitude, while simulated free fall approaches 0 g as the filter settles. Angular velocity is in rad/s. On the first tracked frame after a gap, the bridge emits gravity and measured angular velocity without estimating linear acceleration across the gap.

For optional repeatable calibration, feed `capturePose()` to a separate `SensePoseCapture` for each of two quiet poses, flat face-up and top-up. Pass the resulting left/right pairs to `applyPoseCalibration(flat:upright:)`. The output convention maps flat gravity to −Z and upright gravity to −Y. Calibration persists across tracking gaps on the same device, not across device replacement.

## Verification and scope

The tests use synthetic inputs only. The standalone package does not include game code, game data, keys, firmware, generated game artifacts, or host-engine bindings. Software tests and visionOS builds do not establish physical controller compatibility; validate pairing, permission, and tracking on your own device.

MIT, see [LICENSE](LICENSE). PlayStation and PS VR2 are Sony trademarks. Not affiliated with Sony or Apple.
