using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using SharpDX.XInput;
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Runtime.InteropServices;
using System.Threading.Tasks;
using UStallGUI.Helpers;
using UStallGUI.Model;

namespace UStallGUI.ViewModel
{
    public class ControllerHandlerViewModel : ObservableObject
    {
        public static ControllerHandlerViewModel Instance;
        public bool sendControllerValues = true;

        // --- Keyboard Polling via P/Invoke for Background Thread Safety ---
        [DllImport("user32.dll")]
        private static extern short GetAsyncKeyState(int vKey);

        private bool IsKeyDown(int vKey)
        {
            // If the high bit is set, the key is currently down.
            return (GetAsyncKeyState(vKey) & 0x8000) != 0;
        }

        // Virtual-Key Codes for mapped keys
        private const int VK_W = 0x57;
        private const int VK_S = 0x53;
        private const int VK_A = 0x41;
        private const int VK_D = 0x44;
        private const int VK_Q = 0x51;
        private const int VK_E = 0x45;
        private const int VK_X = 0x58;
        private const int VK_Y = 0x59;

        // ------------------------------------------------------------------
        private readonly object _pollingLock = new();
        private bool isPollingTaskRunning = false;

        // --- Closed-Loop Physical Yaw Rotation on FWD Reference Change ---
        private const double AutoYawToleranceDeg = 3.0;
        private const double AutoYawMinNorm = 0.14;
        private const double AutoYawMaxNorm = 0.55;
        private const double AutoYawPilotOverrideDeadband = 0.12;
        private const int AutoYawSettleMs = 150;
        private const int AutoYawAcquireTimeoutMs = 1000;
        private const int AutoYawStaleTelemetryMs = 800;
        private const int AutoYawMaxDurationMs = 8000;
        private static readonly byte[] ImuStartAttitudePayload = { 20, 1 }; // 20 Hz, Attitude only
        private static readonly byte[] ImuStopPayload = { 0, 7 };

        private readonly object _autoYawLock = new();
        private volatile bool _autoYawActive;
        private bool _autoYawHasTarget;
        private bool _autoYawEnabledImuStream;
        private double _autoYawTargetDeg;
        private double _autoYawPendingDeltaDeg;
        private DateTime _autoYawStartUtc;
        private DateTime? _autoYawSettledSinceUtc;
        private double _latestYawDeg;
        private DateTime _lastAttitudeUtc = DateTime.MinValue;

        private void OnImuAttitudeReceived(ImuAttitudeSample sample)
        {
            lock (_autoYawLock)
            {
                _latestYawDeg = sample.YawDeg;
                _lastAttitudeUtc = DateTime.UtcNow;
            }
        }

        private static double WrapAngle180(double deg)
        {
            deg %= 360.0;
            if (deg > 180.0) deg -= 360.0;
            else if (deg <= -180.0) deg += 360.0;
            return deg;
        }

        public void RequestAutoYawRotation(double deltaYawDeg, string targetThrusterName)
        {
            if (Math.Abs(deltaYawDeg) < 0.1)
                return;

            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Physical FWD rotation to {targetThrusterName} skipped: USB-CAN adapter not connected.");
                return;
            }

            if (!(SetupHandlerViewModel.Instance?.IsArmed ?? false))
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Physical FWD rotation to {targetThrusterName} skipped: ROV is disarmed.");
                return;
            }

            if (!sendControllerValues)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Physical FWD rotation to {targetThrusterName} skipped: Control Input is paused.");
                return;
            }

            bool needImuStream = false;
            DateTime now = DateTime.UtcNow;

            lock (_autoYawLock)
            {
                if (_autoYawActive && _autoYawHasTarget)
                {
                    _autoYawTargetDeg = WrapAngle180(_autoYawTargetDeg + deltaYawDeg);
                    _autoYawStartUtc = now;
                    _autoYawSettledSinceUtc = null;
                }
                else if (_autoYawActive)
                {
                    _autoYawPendingDeltaDeg = WrapAngle180(_autoYawPendingDeltaDeg + deltaYawDeg);
                    _autoYawStartUtc = now;
                    _autoYawSettledSinceUtc = null;
                }
                else
                {
                    _autoYawActive = true;
                    _autoYawStartUtc = now;
                    _autoYawSettledSinceUtc = null;

                    if ((now - _lastAttitudeUtc).TotalMilliseconds <= 300)
                    {
                        _autoYawTargetDeg = WrapAngle180(_latestYawDeg + deltaYawDeg);
                        _autoYawHasTarget = true;
                    }
                    else
                    {
                        _autoYawHasTarget = false;
                        _autoYawPendingDeltaDeg = deltaYawDeg;
                    }
                }

                if (TelemetryViewModel.Instance?.IsStreaming != true && !_autoYawEnabledImuStream)
                {
                    _autoYawEnabledImuStream = true;
                    needImuStream = true;
                }
            }

            if (needImuStream)
            {
                can.SendFrame((ushort)SendAddressesControlUnit.ImuConfig, ImuStartAttitudePayload);
            }

            string dir = deltaYawDeg > 0 ? "CW" : "CCW";
            MainWindowViewModel.Instance?.LogToControlBox($"Rotating ROV physically {Math.Abs(deltaYawDeg):0}° {dir} to align {targetThrusterName}...");
            EnsurePollingStarted();
        }

        public bool IsAutoYawActive => _autoYawActive;

        /// <summary>
        /// Called by TelemetryViewModel when stopping its own IMU stream (e.g. tab switch or manual stop).
        /// If physical auto-yaw is currently active, transfers stream ownership to auto-yaw (downgrading to
        /// 20 Hz Attitude-only) so the rotation is not aborted by stale yaw telemetry.
        /// Returns true if auto-yaw kept the IMU stream alive (caller should not stop the stream).
        /// </summary>
        public bool TakeImuStreamOwnershipIfAutoYawActive()
        {
            bool taken = false;
            lock (_autoYawLock)
            {
                if (_autoYawActive)
                {
                    _autoYawEnabledImuStream = true;
                    taken = true;
                }
            }

            if (taken && can != null && can.IsOpen)
            {
                can.SendFrame((ushort)SendAddressesControlUnit.ImuConfig, ImuStartAttitudePayload);
            }

            return taken;
        }

        public void CancelAutoYawRotation(string? reason = null)
        {
            bool shouldStopImu = false;
            bool wasActive;

            lock (_autoYawLock)
            {
                wasActive = _autoYawActive;
                _autoYawActive = false;
                _autoYawHasTarget = false;
                _autoYawSettledSinceUtc = null;
                if (_autoYawEnabledImuStream)
                {
                    _autoYawEnabledImuStream = false;
                    shouldStopImu = true;
                }
            }

            if (shouldStopImu && TelemetryViewModel.Instance?.IsStreaming != true && can != null && can.IsOpen)
            {
                can.SendFrame((ushort)SendAddressesControlUnit.ImuConfig, ImuStopPayload);
            }

            if (wasActive && !string.IsNullOrEmpty(reason))
            {
                MainWindowViewModel.Instance?.LogToControlBox(reason);
            }
        }

        private byte ApplyAutoYawIfActive(byte manualYaw)
        {
            if (!_autoYawActive)
                return manualYaw;

            if (Math.Abs(ByteToNorm(manualYaw)) > AutoYawPilotOverrideDeadband)
            {
                CancelAutoYawRotation("Physical FWD rotation cancelled by pilot yaw input.");
                return manualYaw;
            }

            string? cancelReason = null;
            byte resultYaw = 127;
            DateTime now = DateTime.UtcNow;

            lock (_autoYawLock)
            {
                if (!_autoYawActive)
                    return manualYaw;

                if (!_autoYawHasTarget)
                {
                    if (_lastAttitudeUtc >= _autoYawStartUtc || (now - _lastAttitudeUtc).TotalMilliseconds <= 300)
                    {
                        _autoYawTargetDeg = WrapAngle180(_latestYawDeg + _autoYawPendingDeltaDeg);
                        _autoYawHasTarget = true;
                    }
                    else if ((now - _autoYawStartUtc).TotalMilliseconds > AutoYawAcquireTimeoutMs)
                    {
                        cancelReason = "Physical FWD rotation cancelled: no AHRS yaw telemetry received.";
                    }
                    else
                    {
                        return 127;
                    }
                }

                if (cancelReason == null)
                {
                    if ((now - _lastAttitudeUtc).TotalMilliseconds > AutoYawStaleTelemetryMs)
                    {
                        cancelReason = "Physical FWD rotation cancelled: AHRS yaw telemetry timed out.";
                    }
                    else if ((now - _autoYawStartUtc).TotalMilliseconds > AutoYawMaxDurationMs)
                    {
                        cancelReason = "Physical FWD rotation timed out before reaching target heading.";
                    }
                    else
                    {
                        double errDeg = WrapAngle180(_autoYawTargetDeg - _latestYawDeg);
                        if (Math.Abs(errDeg) <= AutoYawToleranceDeg)
                        {
                            _autoYawSettledSinceUtc ??= now;
                            if ((now - _autoYawSettledSinceUtc.Value).TotalMilliseconds >= AutoYawSettleMs)
                            {
                                cancelReason = $"Physical FWD rotation complete (yaw {_latestYawDeg:0.0}°).";
                            }
                            resultYaw = 127;
                        }
                        else
                        {
                            _autoYawSettledSinceUtc = null;
                            double mag = Math.Clamp(Math.Abs(errDeg) / 45.0, AutoYawMinNorm, AutoYawMaxNorm);
                            resultYaw = NormToByte(Math.Sign(errDeg) * mag);
                        }
                    }
                }
            }

            if (cancelReason != null)
            {
                CancelAutoYawRotation(cancelReason);
                return 127;
            }

            return resultYaw;
        }

        private void EnsurePollingStarted()
        {
            lock (_pollingLock)
            {
                keepPolling = true;
                if (isPollingTaskRunning)
                    return;

                isPollingTaskRunning = true;
                _ = Task.Run(ControllerTimerCallback);
            }
        }

        public void StopPolling()
        {
            CancelAutoYawRotation();
            lock (_pollingLock)
            {
                keepPolling = false;
            }
        }

        public bool SendControllerValues
        {
            get => sendControllerValues;
            set
            {
                if (SetProperty(ref sendControllerValues, value))
                {
                    SetupHandlerViewModel.Instance?.NotifyControllerSendStateChanged(value);
                }
            }
        }

        // 50 Hz (20 ms interval) matches ArduSub update rate without saturating the 125 kbps CAN bus
        private readonly int pollingFrequency = 50;
        private volatile bool keepPolling = false;
        private readonly byte[] _drivePayload = new byte[6];

        // Properties for binding
        public ControllerModel CurrentControllerModel { get; set; } = new();

        private readonly UsbCANWrapper can;

        public ControllerHandlerViewModel(UsbCANWrapper can)
        {
            Instance = this;
            this.can = can;
            this.can.ImuAttitudeReceived += OnImuAttitudeReceived;
            ConnectToController = new RelayCommand(() => SetController(0));
        }

        private static int[] BuildCandidateIndices(int preferredIndex)
        {
            var indices = new List<int>(4);
            if (preferredIndex >= 0 && preferredIndex <= 3)
                indices.Add(preferredIndex);

            for (int i = 0; i <= 3; i++)
            {
                if (!indices.Contains(i))
                    indices.Add(i);
            }

            return indices.ToArray();
        }

        public bool SetController(int index)
        {
            Controller? connectedController = null;
            int connectedIndex = -1;

            foreach (int candidate in BuildCandidateIndices(index))
            {
                try
                {
                    var probe = new Controller((UserIndex)candidate);
                    if (probe.IsConnected)
                    {
                        connectedController = probe;
                        connectedIndex = candidate;
                        break;
                    }
                }
                catch (Exception ex)
                {
                    MainWindowViewModel.Instance?.LogToControlBox($"Controller probe (Index {candidate}) error: {ex.Message}");
                }
            }

            if (connectedController == null)
            {
                lock (_pollingLock)
                {
                    CurrentControllerModel.Controller = null;
                }
                CurrentControllerModel.ResetInputs();
                OnPropertyChanged(nameof(CurrentControllerModel));

                MainWindowViewModel.Instance?.LogToControlBox("No controller detected. Please connect a controller and try again.");
                if (MainWindowViewModel.Instance != null)
                    MainWindowViewModel.Instance.ConnectionStatusController = "Not Connected";

                if (!EnableKeyboardInput)
                    StopPolling();

                return false;
            }

            lock (_pollingLock)
            {
                CurrentControllerModel.Controller = connectedController;
            }

            CurrentControllerModel.UpdateControllerValues(connectedController);
            OnPropertyChanged(nameof(CurrentControllerModel));

            EnsurePollingStarted();

            MainWindowViewModel.Instance?.LogToControlBox($"Controller with Index {connectedIndex} is connected.");
            if (MainWindowViewModel.Instance != null)
                MainWindowViewModel.Instance.ConnectionStatusController = "Connected";

            return true;
        }

        private void SendDriveFrameIfReady()
        {
            // Only stream 50 Hz drive frames when armed and Control Input is active
            // (avoids wasting ~45% of 125 kbps CAN bus bandwidth while disarmed)
            var setup = SetupHandlerViewModel.Instance;
            if (can != null && can.IsOpen && sendControllerValues && (setup?.IsArmed ?? false))
            {
                FlightMode mode = setup!.SelectedFlightMode;
                can.SendFrame((ushort)mode.ToDriveCanId(), FillMappedPayload());
            }
        }

        private async Task ControllerTimerCallback()
        {
            int delayMs = pollingFrequency > 0 ? 1000 / pollingFrequency : 20;

            try
            {
                while (keepPolling)
                {
                    Controller? activeController;
                    lock (_pollingLock)
                    {
                        activeController = CurrentControllerModel.Controller;
                    }

                    if (activeController != null)
                    {
                        bool stillConnected = CurrentControllerModel.UpdateControllerValues(activeController);
                        if (!stillConnected)
                        {
                            bool cleared = false;
                            lock (_pollingLock)
                            {
                                if (ReferenceEquals(CurrentControllerModel.Controller, activeController))
                                {
                                    CurrentControllerModel.Controller = null;
                                    cleared = true;
                                }
                            }

                            if (cleared)
                            {
                                CurrentControllerModel.ResetInputs();
                                OnPropertyChanged(nameof(CurrentControllerModel));

                                MainWindowViewModel.Instance?.LogToControlBox("Controller disconnected. Reconnect the controller and click 'Connect to Controller' to retry.");
                                if (MainWindowViewModel.Instance != null)
                                    MainWindowViewModel.Instance.ConnectionStatusController = "Disconnected";

                                if (!EnableKeyboardInput)
                                {
                                    SendDriveFrameIfReady();
                                    break;
                                }
                            }
                        }
                    }

                    if (_autoYawActive)
                    {
                        var setup = SetupHandlerViewModel.Instance;
                        if (can == null || !can.IsOpen || !sendControllerValues || !(setup?.IsArmed ?? false))
                        {
                            CancelAutoYawRotation("Physical FWD rotation stopped (disarmed or control paused).");
                        }
                    }

                    if (CurrentControllerModel.Controller != null || EnableKeyboardInput || _autoYawActive)
                    {
                        SendDriveFrameIfReady();
                    }
                    else
                    {
                        break;
                    }

                    OnPropertyChanged(nameof(CurrentControllerModel));
                    await Task.Delay(delayMs);
                }
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Controller Exception: {ex.Message}");
            }
            finally
            {
                lock (_pollingLock)
                {
                    isPollingTaskRunning = false;
                    if (keepPolling && (CurrentControllerModel.Controller != null || EnableKeyboardInput || _autoYawActive))
                    {
                        isPollingTaskRunning = true;
                        _ = Task.Run(ControllerTimerCallback);
                    }
                    else
                    {
                        keepPolling = false;
                    }
                }
            }
        }

        public RelayCommand ConnectToController { get; set; }

        public List<string> MappingOptions { get; } = new()
        {
            "Left Joystick Up/Down",      // 0
            "Left Joystick Left/Right",   // 1
            "Right Joystick Up/Down",     // 2
            "Right Joystick Left/Right",  // 3
            "Back Triggers L2/R2",        // 4
            "Back Bumpers L1/R1",         // 5
            "D-Pad Up/Down",              // 6
            "D-Pad Left/Right",           // 7
            "A/B",                        // 8
            "X/Y",                        // 9
            "None",                       // 10
            "Keyboard W/S",               // 11
            "Keyboard A/D",               // 12
            "Keyboard Q/E",               // 13
            "Keyboard X/Y"                // 14
        };

        public ObservableCollection<ControllerMappingItem> ControllerMappings { get; } = new()
        {
            new() { Name = "Forward/Backwards", SelectedIndex = 0 },
            new() { Name = "Left/Right",        SelectedIndex = 1 },
            new() { Name = "Up/Down",           SelectedIndex = 4 },
            new() { Name = "Yaw",               SelectedIndex = 5 },
            new() { Name = "Pitch",             SelectedIndex = 10},
            new() { Name = "Roll",              SelectedIndex = 10},
            new() { Name = "Gripper Servo S1",  SelectedIndex = 8 },
            new() { Name = "Gripper Servo S2",  SelectedIndex = 10 },
            new() { Name = "Gripper Servo S3",  SelectedIndex = 10 }
        };

        private static byte DigitalAxis(bool positive, bool negative) =>
            positive == negative ? (byte)127 : positive ? (byte)255 : (byte)0;

        private byte ResolveMapping(int mappingIndex)
        {
            var m = CurrentControllerModel;

            return mappingIndex switch
            {
                0 => m.LeftJoystickY,
                1 => m.LeftJoystickX,
                2 => m.RightJoystickY,
                3 => m.RightJoystickX,
                4 => (byte)((m.R2Trigger - m.L2Trigger + 255) * 0.5),
                5 => DigitalAxis(m.R1Trigger, m.L1Trigger),
                6 => DigitalAxis(m.DPadUp, m.DPadDown),
                7 => DigitalAxis(m.DPadRight, m.DPadLeft),
                8 => DigitalAxis(m.ButtonA, m.ButtonB),
                9 => DigitalAxis(m.ButtonX, m.ButtonY),
                10 => 127,
                11 => EnableKeyboardInput ? DigitalAxis(IsKeyDown(VK_W), IsKeyDown(VK_S)) : (byte)127,
                12 => EnableKeyboardInput ? DigitalAxis(IsKeyDown(VK_D), IsKeyDown(VK_A)) : (byte)127,
                13 => EnableKeyboardInput ? DigitalAxis(IsKeyDown(VK_Q), IsKeyDown(VK_E)) : (byte)127,
                14 => EnableKeyboardInput ? DigitalAxis(IsKeyDown(VK_X), IsKeyDown(VK_Y)) : (byte)127,
                _ => 127
            };
        }

        private bool enableKeyboardInput = false;

        public bool EnableKeyboardInput
        {
            get => enableKeyboardInput;
            set
            {
                if (SetProperty(ref enableKeyboardInput, value))
                {
                    // Start the polling loop if keyboard is enabled; stop if nothing is active
                    if (enableKeyboardInput)
                    {
                        EnsurePollingStarted();
                    }
                    else if (CurrentControllerModel.Controller == null && !_autoYawActive)
                    {
                        StopPolling();
                    }
                }
            }
        }

        private const double Sin60 = 0.8660254037844386;

        // Indexed by 60° CCW step from M6: 0=M6 (0°), 1=M1 (60°), 2=M2 (120°), 3=M3 (180°), 4=M4 (240°), 5=M5 (300°)
        private static readonly double[] CosStep = { 1.0, 0.5, -0.5, -1.0, -0.5, 0.5 };
        private static readonly double[] SinStep = { 0.0, Sin60, Sin60, 0.0, -Sin60, -Sin60 };
        // Exact horizontal anisotropic terms: (sqrt(3)/2)*sin(a) and -(2/sqrt(3))*sin(a)
        private static readonly double[] HorzFLStep = { 0.0, 0.75, 0.75, 0.0, -0.75, -0.75 };
        private static readonly double[] HorzLFStep = { 0.0, -1.0, -1.0, 0.0, 1.0, 1.0 };

        private static double ByteToNorm(byte value) =>
            (value >= 126 && value <= 129) ? 0.0 : (value - 127.5) / 127.5;

        private static byte NormToByte(double value) =>
            Math.Abs(value) < 1e-6 ? (byte)127 : (byte)Math.Clamp((int)Math.Round((value + 1.0) * 127.5), 0, 255);

        private static void ScaleAndStorePair(double a, double b, byte[] payload, int idxA, int idxB)
        {
            double maxAbs = Math.Max(Math.Abs(a), Math.Abs(b));
            if (maxAbs > 1.0)
            {
                a /= maxAbs;
                b /= maxAbs;
            }
            payload[idxA] = NormToByte(a);
            payload[idxB] = NormToByte(b);
        }

        private byte[] FillMappedPayload()
        {
            byte fb = ResolveMapping(ControllerMappings[0].SelectedIndex);    // Forward/Backward
            byte lr = ResolveMapping(ControllerMappings[1].SelectedIndex);    // Left/Right
            byte ud = (byte)Math.Clamp(ResolveMapping(ControllerMappings[2].SelectedIndex) + CurrentControllerModel.UpDownOffset, 0, 255); // Up/Down
            byte yaw = ApplyAutoYawIfActive(ResolveMapping(ControllerMappings[3].SelectedIndex)); // Yaw
            byte pitch = ResolveMapping(ControllerMappings[4].SelectedIndex); // Pitch
            byte roll = ResolveMapping(ControllerMappings[5].SelectedIndex);  // Roll

            _drivePayload[2] = ud;
            _drivePayload[3] = yaw;

            int fwdRef = ControlParameterHandlerViewModel.Instance?.SelectedForwardReferenceIndex ?? 0;
            if (fwdRef <= 0 || fwdRef >= 6)
            {
                _drivePayload[0] = fb;
                _drivePayload[1] = lr;
                _drivePayload[4] = pitch;
                _drivePayload[5] = roll;
                return _drivePayload;
            }

            double cosA = CosStep[fwdRef];
            double sinA = SinStep[fwdRef];

            // Exact 60°-step rotation in SUB_FRAME_CUSTOM horizontal input space (accounts for 1.0 vs 0.866 Fwd/Lat scaling)
            double f = ByteToNorm(fb);
            double l = ByteToNorm(lr);
            ScaleAndStorePair(cosA * f + HorzFLStep[fwdRef] * l, HorzLFStep[fwdRef] * f + cosA * l, _drivePayload, 0, 1);

            // Isotropic 60°-step rotation for Pitch/Roll
            double p = ByteToNorm(pitch);
            double r = ByteToNorm(roll);
            ScaleAndStorePair(cosA * p - sinA * r, sinA * p + cosA * r, _drivePayload, 4, 5);

            return _drivePayload;
        }
    }

    public class ControllerMappingItem : ObservableObject
    {
        public string Name { get; set; }

        private int selectedIndex;

        public int SelectedIndex
        {
            get => selectedIndex;
            set => SetProperty(ref selectedIndex, value);
        }
    }
}
