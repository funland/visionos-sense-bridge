import Foundation
import simd

public enum SenseHand: Int, Sendable { case left = 0, right = 1 }

public struct SenseMotion {
    public init() {}
    public struct Reading: Sendable {
        public init(time: Double, orientation: simd_float3x3, localVelocity: SIMD3<Float>, localAngularVelocity: SIMD3<Float>) {
            self.time = time
            self.orientation = orientation
            self.localVelocity = localVelocity
            self.localAngularVelocity = localAngularVelocity
        }
        public let time: Double
        public let orientation: simd_float3x3
        public let localVelocity: SIMD3<Float>
        public let localAngularVelocity: SIMD3<Float>
    }
    public struct Output: Sendable {
        public let time: Double
        /// Gravity minus filtered linear acceleration, in g along the calibrated axes.
        /// At rest this points down. In sustained free fall it approaches zero.
        public let accelerationG: SIMD3<Float>
        public let radiansPerSecond: SIMD3<Float>
    }

    private var history: Reading?
    private var baselineLocalToOutput: simd_float3x3?
    private var filtered = SIMD3<Float>.zero
    private var readyFrames = 0

    public var isCalibrated: Bool { baselineLocalToOutput != nil }

    // A tracking gap invalidates differentiation, not the physical mounting axes.
    // Never reinterpret the first stationary guard pose after a gap as flat.
    public mutating func breakTracking() {
        history = nil
        filtered = .zero
        readyFrames = 0
    }

    // Two real reference poses determine all three physical axes.
    // The output convention is face-up gravity -Z and top-up gravity -Y.
    public static func twoPoseMap(flat: SIMD3<Float>, upright: SIMD3<Float>) -> simd_float3x3? {
        guard finite(flat), finite(upright),
              (0.95...1.05).contains(simd_length(flat)), (0.95...1.05).contains(simd_length(upright)) else { return nil }
        let z = simd_normalize(-flat)
        let vertical = simd_normalize(-upright)
        let alignment = simd_dot(z, vertical)
        guard abs(alignment) < 0.35 else { return nil }
        let y = simd_normalize(vertical - z * alignment)
        let x = simd_cross(y, z)
        return simd_float3x3(columns: (x, y, z)).transpose
    }

    public mutating func useCalibration(_ map: simd_float3x3) {
        baselineLocalToOutput = map
        breakTracking()
    }

    private static func finite(_ v: SIMD3<Float>) -> Bool { v.x.isFinite && v.y.isFinite && v.z.isFinite }
    private static func validRotation(_ m: simd_float3x3) -> Bool {
        finite(m.columns.0) && finite(m.columns.1) && finite(m.columns.2) && abs(simd_determinant(m) - 1) < 0.03
    }

    // Rotation and gravity are real measurements on the first fresh sample.
    // Linear acceleration needs two fresh velocities; never differentiate across
    // an occlusion or synthesize timestamps while tracking is unavailable.
    private func firstFreshSample(_ reading: Reading, gravity: SIMD3<Float>) -> Output? {
        guard let map = baselineLocalToOutput else { return nil }
        return Output(time: reading.time, accelerationG: map * gravity,
                      radiansPerSecond: map * reading.localAngularVelocity)
    }

    public mutating func push(_ value: Reading) -> Output? {
        guard value.time.isFinite, Self.validRotation(value.orientation),
              Self.finite(value.localVelocity), Self.finite(value.localAngularVelocity) else {
            breakTracking(); return nil
        }
        let worldGravity = SIMD3<Float>(0, -1, 0)
        let localGravity = value.orientation.transpose * worldGravity
        guard let prior = history else {
            history = value
            return firstFreshSample(value, gravity: localGravity)
        }
        let elapsed = value.time - prior.time
        if elapsed <= 0 { return nil }
        guard elapsed <= 0.15 else {
            breakTracking()
            history = value
            return firstFreshSample(value, gravity: localGravity)
        }
        history = value
        guard elapsed >= 0.002 else { return nil }

        if baselineLocalToOutput == nil {
            if simd_length(value.localVelocity) > 0.12 || simd_length(value.localAngularVelocity) > 0.35 {
                readyFrames = 0; return nil
            }
            readyFrames += 1
            guard readyFrames >= 10 else { return nil }
            let z = simd_normalize(-localGravity)
            let nominalX = SIMD3<Float>(1, 0, 0)
            let reference = abs(simd_dot(nominalX, z)) < 0.8 ? nominalX : SIMD3<Float>(0, 0, 1)
            let x = simd_normalize(reference - z * simd_dot(reference, z))
            let y = simd_normalize(simd_cross(z, x))
            baselineLocalToOutput = simd_float3x3(columns: (x, y, z)).transpose
        }

        guard let map = baselineLocalToOutput else { return nil }
        let localPriorVelocity = value.orientation.transpose * (prior.orientation * prior.localVelocity)
        let dynamic = (value.localVelocity - localPriorVelocity) / (Float(elapsed) * 9.80665)
        let magnitude = simd_length(dynamic)
        let bounded = magnitude > 6 ? dynamic * (6 / magnitude) : dynamic
        let smoothing = min(1, Float(elapsed) * 44)
        filtered += (bounded - filtered) * smoothing
        return Output(time: value.time, accelerationG: map * (localGravity - filtered),
                      radiansPerSecond: map * value.localAngularVelocity)
    }
}

// Relate calibration to a live device object, not an ARKit session or a
// reusable pointer. Returning from a system applet must not recalibrate.
struct SenseCalibrationCache {
    private final class Entry {
        weak var device: AnyObject?
        var processor: SenseMotion

        init(device: AnyObject, processor: SenseMotion) {
            self.device = device
            self.processor = processor
        }
    }

    private var entries: [SenseHand: Entry] = [:]

    mutating func reconnect(_ hand: SenseHand, to device: AnyObject) {
        if let entry = entries[hand], entry.device === device {
            entry.processor.breakTracking()
        } else {
            entries[hand] = Entry(device: device, processor: SenseMotion())
        }
    }

    mutating func skip(_ hand: SenseHand) {
        entries[hand]?.processor.breakTracking()
    }

    mutating func disconnect(_ hand: SenseHand) { entries[hand] = nil }

    mutating func push(_ value: SenseMotion.Reading, for hand: SenseHand) -> SenseMotion.Output? {
        entries[hand]?.processor.push(value)
    }

    mutating func setCalibration(_ map: simd_float3x3, for hand: SenseHand) {
        entries[hand]?.processor.useCalibration(map)
    }

    func isCalibrated(_ hand: SenseHand) -> Bool { entries[hand]?.processor.isCalibrated == true }
}

// Average a quiet run of distinct, timely paired frames, not a single callback.
public struct SensePoseCapture {
    public init() {}
    private var priorTime: Double?
    private var startTime: Double?
    private var sums = [SIMD3<Float>.zero, .zero]
    private var reference: [SIMD3<Float>] = []
    private var count = 0

    public mutating func push(time: Double, gravities: [SIMD3<Float>]) -> [SIMD3<Float>]? {
        guard time.isFinite, gravities.count == 2,
              gravities.allSatisfy({ (0.95...1.05).contains(simd_length($0)) }) else {
            self = Self()
            return nil
        }
        if let priorTime {
            if time <= priorTime { return nil }
            if time - priorTime > 0.15 || zip(gravities, reference).contains(where: { simd_length($0.0 - $0.1) > 0.045 }) {
                self = Self()
            }
        }
        if count == 0 { reference = gravities; startTime = time }
        priorTime = time
        for index in 0..<2 { sums[index] += gravities[index] }
        count += 1
        guard let startTime, time - startTime >= 0.45, count >= 12 else { return nil }
        return sums.map { $0 / Float(count) }
    }
}
