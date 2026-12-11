#if os(visionOS)
import ARKit
import Foundation
import GameController
import QuartzCore
import simd

@available(visionOS 26.0, *)
@MainActor
public final class SenseTracking {
    public init() {}
    public struct Frame: Sendable {
        public let hand: SenseHand
        public let connected: Bool
        public let buttons: SenseButtons
        public let x: Float
        public let y: Float
        public let trackingFresh: Bool
        public let motion: SenseMotion.Output?
    }

    private let session = ARKitSession()
    private var provider: AccessoryTrackingProvider?
    private var devices: [SenseHand: (Accessory, any GCDevice)] = [:]
    private static func isSense(_ gamepad: GCController) -> Bool {
        let name = gamepad.vendorName?.lowercased() ?? ""
        return name.contains("sense") && (name.contains("ps vr2") || name.contains("psvr2") || name.contains("playstation vr2"))
    }

    private func insert(_ accessory: Accessory, device: any GCDevice, into result: inout [SenseHand: (Accessory, any GCDevice)]) {
        switch accessory.inherentChirality {
        case .left where result[.left] == nil: result[.left] = (accessory, device)
        case .right where result[.right] == nil: result[.right] = (accessory, device)
        default: break
        }
    }
    // ARKit loads a device asynchronously outside the main actor. Look up the
    // same connected device there and return only the Sendable Accessory.
    private nonisolated static func loadAccessory(for id: ObjectIdentifier) async -> Accessory? {
        if #available(visionOS 27.0, *),
           let device = GCSpatialAccessory.spatialAccessories.first(where: { ObjectIdentifier($0) == id }) {
            return try? await Accessory(device: device)
        }
        guard let controller = GCController.controllers().first(where: { ObjectIdentifier($0) == id }) else { return nil }
        return try? await Accessory(device: controller)
    }

    private var calibrations = SenseCalibrationCache()
    private var generation: UInt64 = 0

    public func connect(_ controllers: [GCController] = GCController.controllers()) async throws {
        stop()
        let ticket = generation
        guard AccessoryTrackingProvider.isSupported else { return }
        var found: [SenseHand: (Accessory, any GCDevice)] = [:]
        var dedicated = false
        if #available(visionOS 27.0, *) {
            let spatial = GCSpatialAccessory.spatialAccessories
            for device in spatial {
                let name = device.vendorName?.lowercased() ?? ""
                let plausibleSense = device.productCategory == GCProductCategorySpatialController ||
                    name.contains("sense") || name.contains("psvr2") || name.contains("sony")
                guard plausibleSense else { continue }
                guard let accessory = await Self.loadAccessory(for: ObjectIdentifier(device)) else { continue }
                guard generation == ticket else { return }
                insert(accessory, device: device, into: &found)
            }
            // No partial promotion: retain the existing merged pad when two real,
            // opposite-chirality spatial devices cannot be resolved.
            dedicated = found[.left] != nil && found[.right] != nil
            if !dedicated { found.removeAll() }
        }
        if !dedicated {
            for controller in controllers where controller.productCategory == GCProductCategorySpatialController {
                guard let accessory = await Self.loadAccessory(for: ObjectIdentifier(controller)) else { continue }
                guard generation == ticket else { return }
                insert(accessory, device: controller, into: &found)
            }
        }
        guard found.count == 2 else { return }
        let permitted = await session.requestAuthorization(for: [.accessoryTracking])
        guard generation == ticket else { return }
        guard permitted[.accessoryTracking] == .allowed else { return }
        let next = AccessoryTrackingProvider(accessories: found.values.map { $0.0 })
        try await session.run([next])
        guard generation == ticket else { return }
        for (hand, (_, device)) in found {
            calibrations.reconnect(hand, to: device as AnyObject)
        }
        devices = found
        provider = next
    }

    private static func spatialInput(for device: any GCDevice) -> (any GCDevicePhysicalInput)? {
        if #available(visionOS 27.0, *), let spatial = device as? GCSpatialAccessory { return spatial.input }
        return (device as? GCController)?.input
    }

    public func capturePose() -> (Double, [SIMD3<Float>])? {
        guard devices.count == 2, provider?.state == .running, let anchors = provider?.latestAnchors else { return nil }
        let now = CACurrentMediaTime()
        var times = [Double](), gravity = [SIMD3<Float>]()
        for side in [SenseHand.left, .right] {
            guard let id = devices[side]?.0.id,
                  let a = anchors.first(where: { $0.accessory.id == id && $0.isTracked }),
                  a.timestamp <= now + 0.015, now - a.timestamp <= 0.15,
                  simd_length(a.velocity) < 0.08, simd_length(a.angularVelocity) < 0.20 else { return nil }
            let m = a.originFromAnchorTransform
            let g = SIMD3<Float>(-m.columns.0.y, -m.columns.1.y, -m.columns.2.y)
            times.append(a.timestamp); gravity.append(g)
        }
        guard abs(times[0] - times[1]) < 0.060 else { return nil }
        return (min(times[0], times[1]), gravity)
    }

    public func applyPoseCalibration(flat: [SIMD3<Float>], upright: [SIMD3<Float>]) -> Bool {
        guard devices.count == 2, flat.count == 2, upright.count == 2,
              let l = SenseMotion.twoPoseMap(flat: flat[0], upright: upright[0]),
              let r = SenseMotion.twoPoseMap(flat: flat[1], upright: upright[1]) else { return false }
        calibrations.setCalibration(l, for: .left)
        calibrations.setCalibration(r, for: .right)
        return true
    }

    public func samples() -> [Frame] {
        let controllers = GCController.controllers()
        let combined = controllers.first {
            Self.isSense($0) && $0.productCategory != GCProductCategorySpatialController && $0.extendedGamepad != nil
        }
        var live = Set(controllers.map { ObjectIdentifier($0) })
        if #available(visionOS 27.0, *) {
            live.formUnion(GCSpatialAccessory.spatialAccessories.map { ObjectIdentifier($0) })
        }
        let anchors = provider?.state == .running ? (provider?.latestAnchors ?? []) : []
        let now = CACurrentMediaTime()
        let frames: [Frame] = [SenseHand.left, .right].map { side in
            guard let (device, controller) = devices[side] else {
                return Frame(hand: side, connected: false, buttons: [], x: 0, y: 0, trackingFresh: false, motion: nil)
            }
            guard live.contains(ObjectIdentifier(controller)) else {
                calibrations.disconnect(side)
                return Frame(hand: side, connected: false, buttons: [], x: 0, y: 0, trackingFresh: false, motion: nil)
            }
            let input = Self.spatialInput(for: controller)
            let trigger = input?.buttons[.trigger]
            let nativeStick = input?.dpads[.thumbstick]
            let nativeControls = trigger != nil && nativeStick != nil
            let profile = combined?.physicalInputProfile
            let buttonNames: [(String, SenseButtons)] = side == .left
                ? [(GCInputButtonX, .primary), (GCInputButtonY, .secondary), (GCInputLeftThumbstickButton, .stick),
                   (GCInputLeftShoulder, .grip), (GCInputLeftTrigger, .trigger), (GCInputButtonOptions, .menu)]
                : [(GCInputButtonA, .primary), (GCInputButtonB, .secondary), (GCInputRightThumbstickButton, .stick),
                   (GCInputRightShoulder, .grip), (GCInputRightTrigger, .trigger), (GCInputButtonMenu, .menu)]
            let legacyButtons = buttonNames.reduce(into: SenseButtons()) {
                if profile?.buttons[$1.0]?.isPressed == true { $0.insert($1.1) }
            }
            let legacyStick = profile?.dpads[side == .left ? GCInputLeftThumbstick : GCInputRightThumbstick]
            var nativeButtons = SenseButtons()
            if input?.buttons[.a]?.pressedInput.isPressed == true { nativeButtons.insert(.primary) }
            if input?.buttons[.b]?.pressedInput.isPressed == true { nativeButtons.insert(.secondary) }
            if input?.buttons[.thumbstickButton]?.pressedInput.isPressed == true { nativeButtons.insert(.stick) }
            if input?.buttons[.grip]?.pressedInput.isPressed == true { nativeButtons.insert(.grip) }
            if trigger?.pressedInput.isPressed == true { nativeButtons.insert(.trigger) }
            if input?.buttons[.menu]?.pressedInput.isPressed == true { nativeButtons.insert(.menu) }
            let buttons = SenseButtons.combined(native: nativeButtons, legacy: legacyButtons)
            var motion: SenseMotion.Output?
            var trackingFresh = false
            if let anchor = anchors.first(where: { $0.accessory.id == device.id && $0.isTracked }),
               anchor.timestamp <= now + 0.015, now - anchor.timestamp <= 0.15 {
                trackingFresh = true
                let m = anchor.originFromAnchorTransform
                let rotation = simd_float3x3(columns: (
                    SIMD3(m.columns.0.x, m.columns.0.y, m.columns.0.z),
                    SIMD3(m.columns.1.x, m.columns.1.y, m.columns.1.z),
                    SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z)))
                motion = calibrations.push(.init(time: anchor.timestamp, orientation: rotation,
                                                 localVelocity: anchor.velocity, localAngularVelocity: anchor.angularVelocity),
                                           for: side)
            } else {
                calibrations.skip(side)
            }
            return Frame(hand: side, connected: nativeControls || profile != nil, buttons: buttons,
                         x: nativeControls ? (nativeStick?.xAxis.value ?? 0) : (legacyStick?.xAxis.value ?? 0),
                         y: nativeControls ? (nativeStick?.yAxis.value ?? 0) : (legacyStick?.yAxis.value ?? 0),
                         trackingFresh: trackingFresh, motion: motion)
        }
        return frames
    }

    public func stop() {
        generation &+= 1
        provider = nil
        devices.removeAll()
        calibrations.skip(.left)
        calibrations.skip(.right)
        session.stop()
    }
}
#endif
