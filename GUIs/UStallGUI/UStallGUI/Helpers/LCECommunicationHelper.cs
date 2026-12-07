using UStallGUI.Model;

namespace UStallGUI.Helpers
{
    /// <summary>
    /// IDs used when **sending** commands to the Pixhawk CAN bridge.
    /// Each value is a 16-bit unsigned integer (ushort).
    /// </summary>
    public enum SendAddressesControlUnit : ushort
    {
        Health = 40,
        ArmThrusters = 60,
        DisarmThrusters = 70,
        ApplyControllerValues_Manual = 90,
        ApplyControllerValues_Stabilize = 100,
        ApplyControllerValues_DepthHold = 110,
        Param = 120,
        TestMotor = 170,
        ImuConfig = 180
    }

    /// <summary>
    /// IDs used when **receiving** responses from the Pixhawk CAN bridge.
    /// Each response ID is defined as the corresponding send ID + 1.
    /// The ControllerValues don't have a response.
    /// </summary>
    public enum ReceiveAddressesControlUnit : ushort
    {
        Health = 41,
        ArmThrusters = 61,
        DisarmThrusters = 71,
        Param = 121,
        TestMotor = 171,
        ImuConfig = 181,
        ImuAttitude = 182,
        ImuGyro = 183,
        ImuAccel = 184,
        BaroDepth = 185
    }

    /// <summary>
    /// Single source of truth for mapping between GUI <see cref="FlightMode"/>,
    /// ArduSub numeric mode IDs, CAN drive arbitration IDs, and display names.
    /// </summary>
    public static class FlightModeExtensions
    {
        public static byte ToArduSubMode(this FlightMode mode) => mode switch
        {
            FlightMode.Manual => 19,
            FlightMode.DepthHold => 2,
            _ => 0,
        };

        public static SendAddressesControlUnit ToDriveCanId(this FlightMode mode) => mode switch
        {
            FlightMode.Manual => SendAddressesControlUnit.ApplyControllerValues_Manual,
            FlightMode.DepthHold => SendAddressesControlUnit.ApplyControllerValues_DepthHold,
            _ => SendAddressesControlUnit.ApplyControllerValues_Stabilize,
        };

        public static FlightMode? TryFromArduSubMode(byte arduSubMode) => arduSubMode switch
        {
            0 => FlightMode.Stabilize,
            2 => FlightMode.DepthHold,
            19 => FlightMode.Manual,
            _ => null,
        };

        public static string FormatArduSubMode(byte arduSubMode) => arduSubMode switch
        {
            0 => "STABILIZE",
            2 => "DEPTH_HOLD",
            19 => "MANUAL",
            _ => $"MODE {arduSubMode}",
        };
    }
}
