import XCTest
@testable import SenseBridge

final class SenseButtonsTests: XCTestCase {
    func testSameSideLegacyTriggerComplementsNativeButtons() {
        let left = SenseButtons.combined(native: [.primary], legacy: [.trigger])
        let right = SenseButtons.combined(native: [.secondary, .trigger], legacy: [.trigger])
        XCTAssertEqual(left, [.primary, .trigger])
        XCTAssertEqual(right, [.secondary, .trigger])
        XCTAssertFalse(left.contains(.secondary))
        XCTAssertFalse(right.contains(.primary))
    }
}
