import Foundation
import simd
import XCTest
@testable import SenseBridge

final class SenseMotionTests: XCTestCase {
    func testIndependentHandsAndTrackingGaps() {
        let still = SIMD3<Float>.zero
        let flat = simd_quatf(angle: .pi / 2, axis: SIMD3<Float>(1,0,0))
        let raised = simd_quatf(angle: 0, axis: SIMD3<Float>(1,0,0))
        func reading(_ t: Double, _ q: simd_quatf, _ spin: SIMD3<Float> = still) -> SenseMotion.Reading {
            .init(time:t, orientation: simd_float3x3(q), localVelocity:still, localAngularVelocity:spin)
        }
        var left = SenseMotion(), right = SenseMotion()
        for i in 0 ..< 13 {
            _ = left.push(reading(1 + Double(i)/100, flat))
            _ = right.push(reading(1 + Double(i)/100, flat))
        }
        XCTAssertTrue(left.isCalibrated && right.isCalibrated)
        let f = right.push(reading(1.13, flat))!
        XCTAssertTrue(f.accelerationG.z < -0.99)
        left.breakTracking()
        XCTAssertTrue(left.isCalibrated && left.push(reading(2, raised))?.time == 2)
        let l = left.push(reading(2.01, raised))!
        XCTAssertTrue(abs(l.accelerationG.z) < 0.01 && abs(l.accelerationG.y) > 0.99)
        XCTAssertTrue(right.push(reading(2, raised))?.time == 2 && right.isCalibrated)
        let r = right.push(reading(2.01, raised, SIMD3<Float>(0,0,2)))!
        XCTAssertTrue(abs(r.accelerationG.z) < 0.01 && abs(r.accelerationG.y) > 0.99)
        XCTAssertTrue(simd_length(l.radiansPerSecond) < 0.01 && simd_length(r.radiansPerSecond) > 1.99)
        right.breakTracking()
        _ = right.push(reading(3, flat))
        XCTAssertTrue(right.push(reading(3.01, flat))!.accelerationG.z < -0.99)
    }

    func testCalibrationSurvivesFocusButNotDeviceReplacement() {
        let still = SIMD3<Float>.zero
        let flat = simd_quatf(angle: .pi / 2, axis: SIMD3<Float>(1,0,0))
        let raised = simd_quatf(angle: 0, axis: SIMD3<Float>(1,0,0))
        func reading(_ t: Double, _ q: simd_quatf) -> SenseMotion.Reading {
            .init(time: t, orientation: simd_float3x3(q), localVelocity: still, localAngularVelocity: still)
        }
        let leftHardware = NSObject(), rightHardware = NSObject(), replacement = NSObject()
        var cache = SenseCalibrationCache()
        cache.reconnect(.left, to: leftHardware)
        cache.reconnect(.right, to: rightHardware)
        for i in 0..<13 {
            for hand in [SenseHand.left, .right] { _ = cache.push(reading(4 + Double(i)/100, flat), for: hand) }
        }
        cache.skip(.left); cache.skip(.right)
        cache.reconnect(.right, to: rightHardware); cache.reconnect(.left, to: leftHardware)
        for hand in [SenseHand.left, .right] {
            XCTAssertTrue(cache.isCalibrated(hand))
            XCTAssertTrue(cache.push(reading(5, raised), for: hand)?.time == 5)
            let output = cache.push(reading(5.01, raised), for: hand)!
            XCTAssertTrue(abs(output.accelerationG.z) < 0.01 && abs(output.accelerationG.y) > 0.99)
        }
        cache.reconnect(.left, to: replacement)
        XCTAssertTrue(!cache.isCalibrated(.left) && cache.isCalibrated(.right))
        cache.disconnect(.right)
        cache.reconnect(.right, to: rightHardware)
        XCTAssertTrue(!cache.isCalibrated(.right))
    }

    func testTwoPoseCalibrationAndStableCapture() {
        var cache = SenseCalibrationCache()
        let leftHardware = NSObject()
        let localFromGuest = simd_float3x3(simd_quatf(angle: 1.28, axis: simd_normalize(SIMD3<Float>(0.3, -0.65, 0.7))))
        let trueFlat = localFromGuest * SIMD3<Float>(0, 0, -1)
        let trueUpright = localFromGuest * SIMD3<Float>(0, -1, 0)
        let fixedMap = SenseMotion.twoPoseMap(flat: trueFlat, upright: trueUpright)!
        XCTAssertTrue(abs(simd_determinant(fixedMap) - 1) < 0.001)
        XCTAssertTrue(simd_length(fixedMap * trueFlat - SIMD3<Float>(0, 0, -1)) < 0.001)
        XCTAssertTrue(simd_length(fixedMap * trueUpright - SIMD3<Float>(0, -1, 0)) < 0.001)
        XCTAssertTrue(SenseMotion.twoPoseMap(flat: trueFlat, upright: trueFlat) == nil)
        XCTAssertTrue(SenseMotion.twoPoseMap(flat: trueFlat, upright: .zero) == nil)
        var capture = SensePoseCapture()
        for i in 0..<23 { XCTAssertTrue(capture.push(time: 8 + Double(i) * 0.02, gravities: [trueFlat, trueUpright]) == nil) }
        XCTAssertTrue(capture.push(time: 8.46, gravities: [trueFlat, trueUpright]) != nil)
        XCTAssertTrue(capture.push(time: 8.48, gravities: [trueUpright, trueFlat]) == nil)
        cache.reconnect(.left, to: leftHardware)
        cache.setCalibration(fixedMap, for: .left)
        cache.reconnect(.left, to: leftHardware)
        XCTAssertTrue(cache.isCalibrated(.left) && !cache.isCalibrated(.right))
    }

    func testAccelerationGDirectionDuringTranslation() throws {
        // Values are in g in a fixed output frame, with +Y pointing up.
        let cases: [(String, SIMD3<Float>, SIMD3<Float>)] = [
            ("rest", .zero, [0, -1, 0]),
            ("free fall", [0, -1, 0], .zero),
            ("upward acceleration", [0, 1, 0], [0, -2, 0]),
            ("partial downward acceleration", [0, -0.5, 0], [0, -0.5, 0]),
            ("horizontal acceleration", [0.5, 0, -0.25], [-0.5, -1, 0.25]),
            ("reversed horizontal acceleration", [-0.5, 0, 0.25], [0.5, -1, -0.25])
        ]
        let quarterTurn = simd_float3x3(columns: ([0, 0, -1], [0, 1, 0], [1, 0, 0]))
        for localToWorld in [matrix_identity_float3x3, quarterTurn] {
            for (name, worldAccelerationG, expected) in cases {
                var motion = SenseMotion()
                motion.useCalibration(localToWorld)
                var output: SenseMotion.Output?
                // Sustain constant acceleration until the smoothing filter settles.
                for tick in 0...40 {
                    let seconds = Double(tick) / 100
                    let worldVelocity = worldAccelerationG * (9.80665 * Float(seconds))
                    output = motion.push(.init(time: seconds, orientation: localToWorld,
                                               localVelocity: localToWorld.transpose * worldVelocity,
                                               localAngularVelocity: .zero))
                }
                let sample = try XCTUnwrap(output, name)
                XCTAssertLessThan(simd_length(sample.accelerationG - expected), 0.0001, name)
            }
        }
    }

    func testFirstFreshSampleDoesNotDifferentiateAcrossGap() {
        let still = SIMD3<Float>.zero

        var recovering = SenseMotion()
        recovering.useCalibration(matrix_identity_float3x3)
        let spin = SIMD3<Float>(0.12,0.34,0.56)
        _ = recovering.push(.init(time: 1, orientation: matrix_identity_float3x3, localVelocity: [5,0,0], localAngularVelocity: still))
        recovering.breakTracking()
        let input: SenseMotion.Reading = .init(time: 1.2, orientation: matrix_identity_float3x3, localVelocity: [-5,0,0], localAngularVelocity: spin)
        let first = recovering.push(input)!
        XCTAssertTrue(first.time == 1.2 && first.accelerationG == SIMD3<Float>(0,-1,0) && first.radiansPerSecond == spin)
        XCTAssertTrue(recovering.push(input) == nil)
        let nextInput: SenseMotion.Reading = .init(time: 1.22, orientation: matrix_identity_float3x3, localVelocity: [-5,0,0], localAngularVelocity: spin)
        XCTAssertTrue(recovering.push(nextInput)!.accelerationG == SIMD3<Float>(0,-1,0))
        var uncalibrated = SenseMotion()
        XCTAssertTrue(uncalibrated.push(input) == nil)
    }
}
