using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Threading.Tasks;
using UStallGUI.Helpers;

namespace UStallGUI.ViewModel
{
    public class ThrusterConfigItem : ObservableObject
    {
        public int MotorIndex { get; }
        public string Label { get; }
        public string Description { get; }

        private int _selectedPortIndex;
        public int SelectedPortIndex
        {
            get => _selectedPortIndex;
            set => SetProperty(ref _selectedPortIndex, Math.Clamp(value, 0, 5));
        }

        private bool _isReversed;
        public bool IsReversed
        {
            get => _isReversed;
            set
            {
                if (SetProperty(ref _isReversed, value))
                    OnPropertyChanged(nameof(DirectionLabel));
            }
        }

        public string DirectionLabel => IsReversed ? "REV (−)" : "FWD (+)";

        public ThrusterConfigItem(int motorIndex, string label, string description)
        {
            MotorIndex = motorIndex;
            Label = label;
            Description = description;
            _selectedPortIndex = motorIndex;
        }
    }

    public class ControlParameterHandlerViewModel : ObservableObject
    {
        private readonly UsbCANWrapper can;

        // Cached last-confirmed Pixhawk parameter values for diff-only Apply writes
        private readonly bool?[] _syncedReversed = new bool?[6];
        private readonly int?[] _syncedServoFn = new int?[6]; // index 0..5 = SERVO1..6_FUNCTION
        private readonly int?[] _syncedGains = new int?[6];

        public void ClearSyncedCache()
        {
            Array.Clear(_syncedReversed);
            Array.Clear(_syncedServoFn);
            Array.Clear(_syncedGains);
        }

        public string[] OutputPortOptions { get; } = { "OUT1", "OUT2", "OUT3", "OUT4", "OUT5", "OUT6" };

        public string[] ForwardReferenceOptions { get; } = { "M6 (0°)", "M2 (120° CCW)", "M4 (120° CW)" };

        private static readonly string[] ForwardReferenceShortNames = { "M6", "M2", "M4" };

        private int _selectedForwardReferenceIndex;
        /// <summary>
        /// Active forward reference index: 0 = M6 (0° default), 1 = M2 (120° CCW), 2 = M4 (120° CW).
        /// Changing this property rotates the GUI thruster port mappings and horizontal directions
        /// in-place relative to the current configuration (does not auto-apply to Pixhawk).
        /// </summary>
        public int SelectedForwardReferenceIndex
        {
            get => _selectedForwardReferenceIndex;
            set
            {
                int clamped = Math.Clamp(value, 0, 2);
                if (clamped == _selectedForwardReferenceIndex)
                    return;

                int previous = _selectedForwardReferenceIndex;
                _selectedForwardReferenceIndex = clamped;
                RaiseForwardReferencePropertiesChanged();

                int stepsCcw = ((clamped - previous) % 3 + 3) % 3;
                RotateThrusterConfigCcw(stepsCcw);
                MainWindowViewModel.Instance?.LogToControlBox(
                    $"Rotated thruster config to FWD = {ForwardReferenceOptions[clamped]} (click 'Apply to Pixhawk' to save).");
            }
        }

        public bool IsForwardM6
        {
            get => _selectedForwardReferenceIndex == 0;
            set { if (value) SelectedForwardReferenceIndex = 0; }
        }

        public bool IsForwardM2
        {
            get => _selectedForwardReferenceIndex == 1;
            set { if (value) SelectedForwardReferenceIndex = 1; }
        }

        public bool IsForwardM4
        {
            get => _selectedForwardReferenceIndex == 2;
            set { if (value) SelectedForwardReferenceIndex = 2; }
        }

        public string ActiveForwardReferenceLabel => $"▲ FWD: {ForwardReferenceShortNames[_selectedForwardReferenceIndex]}";

        private void RaiseForwardReferencePropertiesChanged()
        {
            OnPropertyChanged(nameof(SelectedForwardReferenceIndex));
            OnPropertyChanged(nameof(IsForwardM6));
            OnPropertyChanged(nameof(IsForwardM2));
            OnPropertyChanged(nameof(IsForwardM4));
            OnPropertyChanged(nameof(ActiveForwardReferenceLabel));
        }

        public ObservableCollection<ThrusterConfigItem> Thrusters { get; } = new()
        {
            new ThrusterConfigItem(0, "M1", "Vertical - Front Left (Roll +0.866, Pitch +0.5, Heave +)"),
            new ThrusterConfigItem(1, "M2", "Horizontal - Rear Left (Fwd +, Yaw +, Lat -0.5)"),
            new ThrusterConfigItem(2, "M3", "Vertical - Rear Center (Pitch -1.0, Heave +)"),
            new ThrusterConfigItem(3, "M4", "Horizontal - Rear Right (Fwd +, Yaw -, Lat +0.5)"),
            new ThrusterConfigItem(4, "M5", "Vertical - Front Right (Roll -0.866, Pitch +0.5, Heave +)"),
            new ThrusterConfigItem(5, "M6", "Horizontal - Front Center (Lat +, Yaw +)"),
        };

        // --- Per-Axis Gains (0..100%) ---
        private int _gainForward = 100;
        public int GainForward { get => _gainForward; set => SetProperty(ref _gainForward, Math.Clamp(value, 0, 100)); }

        private int _gainLateral = 100;
        public int GainLateral { get => _gainLateral; set => SetProperty(ref _gainLateral, Math.Clamp(value, 0, 100)); }

        private int _gainHeave = 100;
        public int GainHeave { get => _gainHeave; set => SetProperty(ref _gainHeave, Math.Clamp(value, 0, 100)); }

        private int _gainYaw = 100;
        public int GainYaw { get => _gainYaw; set => SetProperty(ref _gainYaw, Math.Clamp(value, 0, 100)); }

        private int _gainPitch = 100;
        public int GainPitch { get => _gainPitch; set => SetProperty(ref _gainPitch, Math.Clamp(value, 0, 100)); }

        private int _gainRoll = 100;
        public int GainRoll { get => _gainRoll; set => SetProperty(ref _gainRoll, Math.Clamp(value, 0, 100)); }

        // --- Busy Flags ---
        private bool _testMotor_Enabled = true;
        public bool TestMotor_Enabled
        {
            get => _testMotor_Enabled;
            set
            {
                if (SetProperty(ref _testMotor_Enabled, value))
                    TestMotor.NotifyCanExecuteChanged();
            }
        }

        private bool _configSync_Enabled = true;
        public bool ConfigSync_Enabled
        {
            get => _configSync_Enabled;
            set
            {
                if (SetProperty(ref _configSync_Enabled, value))
                {
                    PullFromPixhawk_Command.NotifyCanExecuteChanged();
                    ApplyToPixhawk_Command.NotifyCanExecuteChanged();
                }
            }
        }

        // --- Test Motor PWM ---
        private int _testThrust = 1560;
        public int TestThrust
        {
            get => _testThrust;
            set => SetProperty(ref _testThrust, Math.Clamp(value, 1100, 1900));
        }

        // --- Commands ---
        public RelayCommand<object> TestMotor { get; }
        public RelayCommand PullFromPixhawk_Command { get; }
        public RelayCommand ApplyToPixhawk_Command { get; }
        public RelayCommand ResetDefaults_Command { get; }

        public ControlParameterHandlerViewModel(UsbCANWrapper can)
        {
            this.can = can;

            TestMotor = new RelayCommand<object>(p => _ = TestMotorCommandAsync(p), _ => TestMotor_Enabled);
            PullFromPixhawk_Command = new RelayCommand(() => _ = PullFromPixhawkAsync(), () => ConfigSync_Enabled);
            ApplyToPixhawk_Command = new RelayCommand(() => _ = ApplyToPixhawkAsync(), () => ConfigSync_Enabled);
            ResetDefaults_Command = new RelayCommand(ResetDefaults);
        }

        /// <summary>
        /// Sets the active forward reference indicator without mutating thruster ports/directions.
        /// </summary>
        private void SetForwardReferenceIndexSilently(int index)
        {
            int clamped = Math.Clamp(index, 0, 2);
            if (clamped == _selectedForwardReferenceIndex)
                return;

            _selectedForwardReferenceIndex = clamped;
            RaiseForwardReferencePropertiesChanged();
        }

        /// <summary>
        /// Rotates the 6-thruster configuration by <paramref name="stepsCcw"/> × 120° CCW.
        /// Each 120° CCW step shifts every logical slot m to pull from old slot (m + 2) % 6:
        ///   - Vertical thrusters (M1, M3, M5): heave +1 is invariant under Z rotation (no direction flip).
        ///   - Horizontal thrusters (M2, M4, M6): in SUB_FRAME_CUSTOM, M6 and M2 have positive Yaw (+1, CW)
        ///     while M4 has negative Yaw (-1, CCW). Moving into or out of M4 flips the direction sign.
        /// </summary>
        private void RotateThrusterConfigCcw(int stepsCcw)
        {
            int steps = ((stepsCcw % 3) + 3) % 3;
            for (int s = 0; s < steps; s++)
            {
                int[] oldPorts = new int[6];
                bool[] oldReversed = new bool[6];
                for (int m = 0; m < 6; m++)
                {
                    oldPorts[m] = Thrusters[m].SelectedPortIndex;
                    oldReversed[m] = Thrusters[m].IsReversed;
                }

                for (int m = 0; m < 6; m++)
                {
                    int src = (m + 2) % 6;
                    // Flip horizontal direction when crossing between CW slots (M2=1, M6=5) and CCW slot (M4=3)
                    bool flipDirection = (m == 1 && src == 3) || (m == 3 && src == 5);
                    Thrusters[m].SelectedPortIndex = oldPorts[src];
                    Thrusters[m].IsReversed = flipDirection ? !oldReversed[src] : oldReversed[src];
                }
            }
        }

        /// <summary>
        /// If the pulled port mapping matches a canonical 0° / 120° CCW / 120° CW rotation
        /// of OUT1..OUT6, sync the FWD reference indicator to match without rotating the config.
        /// </summary>
        private void TryInferForwardReferenceFromPorts()
        {
            for (int rot = 0; rot < 3; rot++)
            {
                int shift = rot * 2;
                bool matches = true;
                for (int m = 0; m < 6; m++)
                {
                    if (Thrusters[m].SelectedPortIndex != (m + shift) % 6)
                    {
                        matches = false;
                        break;
                    }
                }
                if (matches)
                {
                    SetForwardReferenceIndexSilently(rot);
                    return;
                }
            }
        }

        public static byte[] PwmArrayToByteArray(int[] pwmValues)
        {
            byte[] result = new byte[pwmValues.Length];
            for (int i = 0; i < pwmValues.Length; i++)
            {
                int pwm = Math.Clamp(pwmValues[i], 1100, 1900);
                result[i] = (byte)Math.Round(((pwm - 1100) / 800.0) * 255);
            }
            return result;
        }

        public async Task TestMotorCommandAsync(object? motorIndexStr)
        {
            if (motorIndexStr == null || !int.TryParse(motorIndexStr.ToString(), out int motorIndex))
                return;
            if (motorIndex < 0 || motorIndex >= 6)
                return;

            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance.LogToControlBox("Cannot test motor: USB-CAN adapter not connected.");
                return;
            }

            int speedLimit = Math.Clamp(SetupHandlerViewModel.Instance?.MaxThrusterSpeedPercent ?? 100, 0, 100);
            double factor = speedLimit / 100.0;
            int effectivePwm = 1500 + (int)Math.Round((TestThrust - 1500) * factor);

            // Pixhawk can_bridge.lua scales bench motor test PWM by global max_speed_percent;
            // send raw TestThrust here so it is not double-scaled, while checking effectivePwm for deadband.
            int[] values = { 1500, 1500, 1500, 1500, 1500, 1500 };
            values[motorIndex] = TestThrust;

            byte[] motorBytes = PwmArrayToByteArray(values);
            if (TestThrust != 1500 && (speedLimit == 0 || Math.Abs(effectivePwm - 1500) < 10))
            {
                MainWindowViewModel.Instance.LogToControlBox(
                    $"Motor M{motorIndex + 1} test skipped: scaled PWM ({effectivePwm} µs at {speedLimit}% speed limit) falls inside neutral deadband (1500 µs). Increase Speed Limit or Bench Test PWM.");
                return;
            }

            TestMotor_Enabled = false;
            try
            {
                byte duration = 150; // 1500 ms
                byte[] payload = new byte[motorBytes.Length + 1];
                Array.Copy(motorBytes, payload, motorBytes.Length);
                payload[^1] = duration;

                MainWindowViewModel.Instance.LogToControlBox($"Testing Motor M{motorIndex + 1} at {effectivePwm} µs (Speed Limit: {speedLimit}%)...");
                var resp = await can.SendAndWaitForResponseAsync(
                    (ushort)SendAddressesControlUnit.TestMotor,
                    (ushort)ReceiveAddressesControlUnit.TestMotor,
                    payload,
                    duration * 10 + 500);

                if (resp.Length > 0 && resp[0] == 1)
                    MainWindowViewModel.Instance.LogToControlBox($"Motor M{motorIndex + 1} test completed.");
                else
                    MainWindowViewModel.Instance.LogToControlBox($"Motor M{motorIndex + 1} test rejected or timed out (check Pixhawk status).");
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Motor M{motorIndex + 1} test error: {ex.Message}");
            }
            finally
            {
                TestMotor_Enabled = true;
            }
        }

        private async Task<bool> PullMotorConfigAsync()
        {
            bool allOk = true;
            for (int m = 0; m < 6; m++)
            {
                string name = $"MOT_{m + 1}_DIRECTION";
                var dirRes = await can.GetParamAsync(name, 400);
                if (dirRes.Ok)
                    SyncParameterFromPixhawk(name, dirRes.Value);
                else
                    allOk = false;
            }

            for (int port = 1; port <= 6; port++)
            {
                string name = $"SERVO{port}_FUNCTION";
                var fnRes = await can.GetParamAsync(name, 400);
                if (fnRes.Ok)
                    SyncParameterFromPixhawk(name, fnRes.Value);
                else
                    allOk = false;
            }

            if (allOk)
                TryInferForwardReferenceFromPorts();

            return allOk;
        }

        public async Task PullFromPixhawkAsync()
        {
            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance.LogToControlBox("Cannot pull thruster config: USB-CAN adapter not connected.");
                return;
            }

            ConfigSync_Enabled = false;
            try
            {
                bool motorOk = await PullMotorConfigAsync();

                bool gainOk = true;
                for (int i = 0; i < 6; i++)
                {
                    string name = $"SCR_USER{i + 1}";
                    var gRes = await can.GetParamAsync(name, 400);
                    if (gRes.Ok)
                        SyncParameterFromPixhawk(name, gRes.Value);
                    else
                        gainOk = false;
                }

                var minRes = await can.GetParamAsync("MOT_PWM_MIN", 400);
                var maxRes = await can.GetParamAsync("MOT_PWM_MAX", 400);
                if (minRes.Ok && maxRes.Ok)
                {
                    int pct = SetupHandlerViewModel.ComputeSpeedLimitPercent(minRes.Value, maxRes.Value);
                    SetupHandlerViewModel.Instance?.SyncSpeedLimitFromPixhawk(pct);
                }

                if (motorOk && gainOk)
                {
                    MainWindowViewModel.Instance.LogToControlBox("Pulled thruster directions, ESC ports, axis gains, and speed limit from Pixhawk.");
                    await CheckBoardOrientationConsistencyAsync();
                }
                else
                    MainWindowViewModel.Instance.LogToControlBox("Pull from Pixhawk incomplete or timed out.");
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Pull thruster config error: {ex.Message}");
            }
            finally
            {
                ConfigSync_Enabled = true;
            }
        }

        public async Task ApplyToPixhawkAsync()
        {
            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance.LogToControlBox("Cannot apply thruster config: USB-CAN adapter not connected.");
                return;
            }

            // Ensure all 6 ESC ports are unique before sending
            var usedPorts = new HashSet<int>();
            for (int m = 0; m < 6; m++)
            {
                int port = Thrusters[m].SelectedPortIndex + 1;
                if (!usedPorts.Add(port))
                {
                    MainWindowViewModel.Instance.LogToControlBox($"Duplicate ESC port OUT{port}! Each thruster (M1–M6) must use a unique port.");
                    return;
                }
            }

            ConfigSync_Enabled = false;
            try
            {
                bool motorOk = true;
                bool disarmRequired = false;

                for (int m = 0; m < 6; m++)
                {
                    if (_syncedReversed[m] == Thrusters[m].IsReversed)
                        continue;

                    float dirVal = Thrusters[m].IsReversed ? -1f : 1f;
                    var res = await can.SetParamAsync($"MOT_{m + 1}_DIRECTION", dirVal, saveToFlash: true, 400);
                    if (res.Ok)
                    {
                        _syncedReversed[m] = res.Value < 0f;
                    }
                    else
                    {
                        motorOk = false;
                        if (res.Status == PixhawkParamStatus.DisarmRequired)
                        {
                            disarmRequired = true;
                            break;
                        }
                    }
                }

                if (!disarmRequired)
                {
                    for (int m = 0; m < 6; m++)
                    {
                        int port = Thrusters[m].SelectedPortIndex + 1;
                        int targetFn = 32 + m + 1;
                        if (_syncedServoFn[port - 1] == targetFn)
                            continue;

                        var res = await can.SetParamAsync($"SERVO{port}_FUNCTION", targetFn, saveToFlash: true, 400);
                        if (res.Ok)
                        {
                            _syncedServoFn[port - 1] = (int)Math.Round(res.Value);
                        }
                        else
                        {
                            motorOk = false;
                            if (res.Status == PixhawkParamStatus.DisarmRequired)
                            {
                                disarmRequired = true;
                                break;
                            }
                        }
                    }
                }

                bool orientationOk = true;
                bool orientationChanged = false;
                bool customRotRebootNeeded = false;
                if (!disarmRequired && motorOk)
                {
                    (orientationOk, orientationChanged, customRotRebootNeeded) = await SyncBoardOrientationForForwardRefAsync();
                }

                if (disarmRequired)
                {
                    // Sync UI back to actual Pixhawk motor config when rejected while armed
                    await PullMotorConfigAsync();
                }

                int[] gainValues = { GainForward, GainLateral, GainHeave, GainYaw, GainPitch, GainRoll };
                bool gainOk = true;
                for (int i = 0; i < 6; i++)
                {
                    int targetGain = Math.Clamp(gainValues[i], 0, 100);
                    if (_syncedGains[i] == targetGain)
                        continue;

                    // Store gain + 1 (1..101) so 0% is distinguishable from factory default 0
                    var res = await can.SetParamAsync($"SCR_USER{i + 1}", targetGain + 1, saveToFlash: true, 400);
                    if (res.Ok)
                        _syncedGains[i] = targetGain;
                    else
                        gainOk = false;
                }

                if (motorOk && gainOk && orientationOk)
                {
                    MainWindowViewModel.Instance.LogToControlBox("Applied thruster directions, ESC ports, and axis gains to Pixhawk (saved to params).");
                    if (customRotRebootNeeded)
                    {
                        MainWindowViewModel.Instance.LogToControlBox(
                            "CUST_ROT_ENABLE was enabled on Pixhawk. Reboot Pixhawk and click 'Apply to Pixhawk' once more so STABILIZE/DEPTH_HOLD uses the rotated IMU orientation.");
                    }
                    else if (orientationChanged)
                    {
                        MainWindowViewModel.Instance.LogToControlBox(
                            $"Updated Pixhawk AHRS board orientation for FWD = {ForwardReferenceOptions[_selectedForwardReferenceIndex]}. Reboot Pixhawk before using STABILIZE/DEPTH_HOLD.");
                    }
                }
                else if (motorOk && gainOk && !orientationOk)
                {
                    MainWindowViewModel.Instance.LogToControlBox(
                        $"Thruster config & gains saved, but updating AHRS board orientation for FWD = {ForwardReferenceOptions[_selectedForwardReferenceIndex]} failed! Retry 'Apply to Pixhawk' before using STABILIZE/DEPTH_HOLD.");
                }
                else if (disarmRequired && gainOk)
                    MainWindowViewModel.Instance.LogToControlBox("Axis gains saved, but Pixhawk rejected motor direction/port changes (disarm thrusters first).");
                else
                    MainWindowViewModel.Instance.LogToControlBox("Apply to Pixhawk incomplete or timed out.");
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Apply thruster config error: {ex.Message}");
            }
            finally
            {
                ConfigSync_Enabled = true;
            }
        }

        /// <summary>
        /// Checks whether Pixhawk's AHRS_ORIENTATION / CUST_ROT1_YAW matches the inferred forward reference
        /// and warns the operator if they are out of sync (e.g. after rebooting with CUST_ROT_ENABLE=1).
        /// </summary>
        private async Task CheckBoardOrientationConsistencyAsync()
        {
            var orientRes = await can.GetParamAsync("AHRS_ORIENTATION", 400);
            if (!orientRes.Ok)
                return;

            int orient = (int)Math.Round(orientRes.Value);
            if (_selectedForwardReferenceIndex == 0)
            {
                if (orient != 4)
                {
                    MainWindowViewModel.Instance?.LogToControlBox(
                        $"Warning: FWD = M6, but Pixhawk AHRS_ORIENTATION={orient} (expected 4 / Yaw 180°). Click 'Apply to Pixhawk' and reboot.");
                }
                return;
            }

            float expectedYaw = _selectedForwardReferenceIndex == 1 ? -60f : 60f;
            if (orient != 100)
            {
                MainWindowViewModel.Instance?.LogToControlBox(
                    $"Warning: FWD = {ForwardReferenceOptions[_selectedForwardReferenceIndex]}, but Pixhawk AHRS_ORIENTATION={orient} (expected 100 / Custom 1 with yaw {expectedYaw:+#;-#;0}°). Click 'Apply to Pixhawk' and reboot.");
                return;
            }

            var yawRes = await can.GetParamAsync("CUST_ROT1_YAW", 400);
            if (yawRes.Ok && Math.Abs(yawRes.Value - expectedYaw) > 1.0f)
            {
                MainWindowViewModel.Instance?.LogToControlBox(
                    $"Warning: FWD = {ForwardReferenceOptions[_selectedForwardReferenceIndex]}, but Pixhawk CUST_ROT1_YAW={yawRes.Value:0.#}° (expected {expectedYaw:+#;-#;0}°). Click 'Apply to Pixhawk' and reboot.");
            }
        }

        /// <summary>
        /// Aligns Pixhawk AHRS_ORIENTATION (and CUST_ROT1_* for 120° rotations) with the selected
        /// forward reference so STABILIZE and DEPTH_HOLD stay aligned with the remapped thrusters.
        /// Default FWD=M6 uses ROTATION_YAW_180 (4); FWD=M2 uses custom yaw -60°; FWD=M4 uses custom yaw +60°.
        /// </summary>
        private async Task<(bool ok, bool orientationChanged, bool customRotRebootNeeded)> SyncBoardOrientationForForwardRefAsync()
        {
            var curOrientRes = await can.GetParamAsync("AHRS_ORIENTATION", 400);
            if (!curOrientRes.Ok)
                return (false, false, false);

            int curOrient = (int)Math.Round(curOrientRes.Value);

            if (_selectedForwardReferenceIndex == 0)
            {
                if (curOrient == 4)
                    return (true, false, false);

                var res = await can.SetParamAsync("AHRS_ORIENTATION", 4f, saveToFlash: true, 400);
                return (res.Ok, res.Ok, false);
            }

            float targetYawDeg = _selectedForwardReferenceIndex == 1 ? -60f : 60f;
            var curEnableRes = await can.GetParamAsync("CUST_ROT_ENABLE", 400);
            if (!curEnableRes.Ok)
                return (false, false, false);

            if ((int)Math.Round(curEnableRes.Value) != 1)
            {
                var enableRes = await can.SetParamAsync("CUST_ROT_ENABLE", 1f, saveToFlash: true, 400);
                if (!enableRes.Ok)
                    return (false, false, false);
            }

            var curYawRes = await can.GetParamAsync("CUST_ROT1_YAW", 400);
            if (!curYawRes.Ok)
            {
                // ArduPilot only registers CUST_ROT1_* parameters after rebooting with CUST_ROT_ENABLE=1
                if (curYawRes.Status == PixhawkParamStatus.NotFound)
                    return (true, false, true);
                return (false, false, false);
            }

            var curRollRes = await can.GetParamAsync("CUST_ROT1_ROLL", 400);
            var curPitchRes = await can.GetParamAsync("CUST_ROT1_PITCH", 400);
            if (!curRollRes.Ok || !curPitchRes.Ok)
                return (false, false, false);

            bool rollChanged = Math.Abs(curRollRes.Value) > 0.1f;
            bool pitchChanged = Math.Abs(curPitchRes.Value) > 0.1f;
            bool yawChanged = Math.Abs(curYawRes.Value - targetYawDeg) > 0.1f;
            bool orientChanged = curOrient != 100;

            bool allOk = true;
            if (rollChanged)
                allOk &= (await can.SetParamAsync("CUST_ROT1_ROLL", 0f, saveToFlash: true, 400)).Ok;
            if (pitchChanged)
                allOk &= (await can.SetParamAsync("CUST_ROT1_PITCH", 0f, saveToFlash: true, 400)).Ok;
            if (yawChanged)
                allOk &= (await can.SetParamAsync("CUST_ROT1_YAW", targetYawDeg, saveToFlash: true, 400)).Ok;
            if (orientChanged)
                allOk &= (await can.SetParamAsync("AHRS_ORIENTATION", 100f, saveToFlash: true, 400)).Ok; // ROTATION_CUSTOM_1

            return (allOk, allOk && (rollChanged || pitchChanged || yawChanged || orientChanged), false);
        }

        public void SyncParameterFromPixhawk(string name, float value)
        {
            if (string.IsNullOrEmpty(name))
                return;

            // MOT_1..6_DIRECTION
            if (name.StartsWith("MOT_", StringComparison.OrdinalIgnoreCase) &&
                name.EndsWith("_DIRECTION", StringComparison.OrdinalIgnoreCase) &&
                name.Length == 15 &&
                int.TryParse(name.AsSpan(4, 1), out int motNum) &&
                motNum >= 1 && motNum <= 6)
            {
                bool rev = value < 0f;
                Thrusters[motNum - 1].IsReversed = rev;
                _syncedReversed[motNum - 1] = rev;
                return;
            }

            // SERVO1..6_FUNCTION (33..38 -> M1..M6)
            if (name.StartsWith("SERVO", StringComparison.OrdinalIgnoreCase) &&
                name.EndsWith("_FUNCTION", StringComparison.OrdinalIgnoreCase) &&
                name.Length == 15 &&
                int.TryParse(name.AsSpan(5, 1), out int portNum) &&
                portNum >= 1 && portNum <= 6)
            {
                int fn = (int)Math.Round(value);
                _syncedServoFn[portNum - 1] = fn;
                if (fn >= 33 && fn <= 38)
                    Thrusters[fn - 33].SelectedPortIndex = portNum - 1;
                return;
            }

            // SCR_USER1..6 (stored as gain + 1 in 1..101; 0 = unset -> 100%)
            if (name.StartsWith("SCR_USER", StringComparison.OrdinalIgnoreCase) &&
                name.Length == 9 &&
                int.TryParse(name.AsSpan(8, 1), out int axisNum) &&
                axisNum >= 1 && axisNum <= 6)
            {
                int raw = (int)Math.Round(value);
                int gain = (raw >= 1 && raw <= 101) ? Math.Clamp(raw - 1, 0, 100) : 100;
                _syncedGains[axisNum - 1] = gain;
                switch (axisNum)
                {
                    case 1: GainForward = gain; break;
                    case 2: GainLateral = gain; break;
                    case 3: GainHeave = gain; break;
                    case 4: GainYaw = gain; break;
                    case 5: GainPitch = gain; break;
                    case 6: GainRoll = gain; break;
                }
            }
        }

        private void ResetDefaults()
        {
            SetForwardReferenceIndexSilently(0);
            for (int m = 0; m < 6; m++)
            {
                Thrusters[m].SelectedPortIndex = m;
                // Match ROV/pixhawk/firmware/default.params (MOT_3_DIRECTION = -1, MOT_6_DIRECTION = -1)
                Thrusters[m].IsReversed = (m == 2 || m == 5);
            }
            GainForward = 100;
            GainLateral = 100;
            GainHeave = 100;
            GainYaw = 100;
            GainPitch = 100;
            GainRoll = 100;
            MainWindowViewModel.Instance.LogToControlBox("Thruster config reset to defaults (FWD = M6; click 'Apply to Pixhawk' to save).");
        }
    }
}
