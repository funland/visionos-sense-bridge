/// Normalized controls on one side; interpret face buttons with the frame's hand.
public struct SenseButtons: OptionSet, Sendable {
    public let rawValue: UInt8

    public init(rawValue: UInt8) { self.rawValue = rawValue }

    public static let primary  = Self(rawValue: 1 << 0) // Square / Cross
    public static let secondary = Self(rawValue: 1 << 1) // Triangle / Circle
    public static let stick = Self(rawValue: 1 << 2)
    public static let grip = Self(rawValue: 1 << 3)
    public static let trigger = Self(rawValue: 1 << 4)
    public static let menu = Self(rawValue: 1 << 5)

    /// Use same-side legacy events for controls absent from the spatial profile.
    static func combined(native: Self, legacy: Self) -> Self { native.union(legacy) }
}
