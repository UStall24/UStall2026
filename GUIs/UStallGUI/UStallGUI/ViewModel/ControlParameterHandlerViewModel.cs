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

        private readonly Action<int>? _onSelectedAsForward;

        public string DirectionLabel => IsReversed ? "REV (-)" : "FWD (+)";

        private bool _isForwardReference;
        public bool IsForwardReference
        {
            get => _isForwardReference;
            set
            {
                if (SetProperty(ref _isForwardReference, value))
                {
                    OnPropertyChanged(nameof(ForwardReferenceButtonLabel));
                    if (value)
                        _onSelectedAsForward?.Invoke(MotorIndex);
                }
            }
        }

        public string ForwardReferenceButtonLabel => IsForwardReference ? "▲ Front" : "Set Front";

        internal void SetForwardReferenceSilent(bool value)
        {
            if (SetProperty(ref _isForwardReference, value, nameof(IsForwardReference)))
                OnPropertyChanged(nameof(ForwardReferenceButtonLabel));
        }

        public ThrusterConfigItem(int motorIndex, string label, string description, Action<int>? onSelectedAsForward = null, bool isReversed = false)
        {
            MotorIndex = motorIndex;
            Label = label;
            Description = description;
            _selectedPortIndex = motorIndex;
            _onSelectedAsForward = onSelectedAsForward;
            _isReversed = isReversed;
        }
    }

    public class ControlParameterHandlerViewModel : ObservableObject
    {
        public static ControlParameterHandlerViewModel? Instance { get; private set; }

        private readonly UsbCANWrapper can;

        private static void Log(string message) =>
            MainWindowViewModel.Instance?.LogToControlBox(message);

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

        // Indexed by 60° CCW step from M6: 0=M6 (0°), 1=M1 (60°), 2=M2 (120°), 3=M3 (180°), 4=M4 (240°), 5=M5 (300°)
        private static readonly string[] ForwardReferenceShortNames = { "M6", "M1", "M2", "M3", "M4", "M5" };

        private bool _rotateRovOnForwardChange;
        /// <summary>
        /// When enabled, switching the FWD reference also physically yaws the ROV (using AHRS feedback)
        /// so that the newly selected front thruster rotates into the previous front's position.
        /// </summary>
        public bool RotateRovOnForwardChange
        {
            get => _rotateRovOnForwardChange;
            set
            {
                if (SetProperty(ref _rotateRovOnForwardChange, value) && !value)
                {
                    ControllerHandlerViewModel.Instance?.CancelAutoYawRotation("Physical FWD rotation cancelled.");
                }
            }
        }

        private volatile int _selectedForwardReferenceIndex;
        /// <summary>
        /// Active forward reference index in 60° CCW steps from M6:
        /// 0 = M6 (0° default), 1 = M1 (60° CCW), 2 = M2 (120° CCW), 3 = M3 (180°), 4 = M4 (120° CW), 5 = M5 (60° CW).
        /// Rotates pilot Forward/Lateral and Pitch/Roll stick inputs live in topside software
        /// without modifying Pixhawk motor ports, directions, or AHRS orientation.
        /// </summary>
        public int SelectedForwardReferenceIndex
        {
            get => _selectedForwardReferenceIndex;
            set => SetForwardReferenceIndex(value, log: true);
        }

        private void SetForwardReferenceIndex(int index, bool log)
        {
            int clamped = Math.Clamp(index, 0, 5);
            if (clamped == _selectedForwardReferenceIndex)
                return;

            int previous = _selectedForwardReferenceIndex;
            _selectedForwardReferenceIndex = clamped;
            SyncThrusterForwardFlags();
            OnPropertyChanged(nameof(SelectedForwardReferenceIndex));
            OnPropertyChanged(nameof(ActiveForwardReferenceLabel));

            if (log)
            {
                Log($"Switched topside FWD reference to {ForwardReferenceShortNames[clamped]}.");

                if (_rotateRovOnForwardChange)
                {
                    // New thruster is (clamped - previous)*60° CCW from previous -> yaw CW by that angle
                    int stepDiff = ((clamped - previous) % 6 + 6) % 6;
                    if (stepDiff > 3) stepDiff -= 6;
                    double deltaYawDeg = stepDiff * 60.0;
                    ControllerHandlerViewModel.Instance?.RequestAutoYawRotation(deltaYawDeg, ForwardReferenceShortNames[clamped]);
                }
            }
        }

        private void SyncThrusterForwardFlags()
        {
            int activeMotorIndex = (_selectedForwardReferenceIndex + 5) % 6;
            for (int i = 0; i < Thrusters.Count; i++)
                Thrusters[i].SetForwardReferenceSilent(i == activeMotorIndex);
        }

        public string ActiveForwardReferenceLabel => $"▲ FWD: {ForwardReferenceShortNames[_selectedForwardReferenceIndex]}";

        public ObservableCollection<ThrusterConfigItem> Thrusters { get; }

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
            Instance = this;
            this.can = can;

            Action<int> onForwardSelected = motorIndex => SelectedForwardReferenceIndex = (motorIndex + 1) % 6;
            // Match ROV/pixhawk/firmware/default.params (MOT_3_DIRECTION = -1, MOT_6_DIRECTION = -1)
            Thrusters = new ObservableCollection<ThrusterConfigItem>
            {
                new ThrusterConfigItem(0, "M1", "Vertical - Front Left (Roll +0.866, Pitch +0.5, Heave +)", onForwardSelected),
                new ThrusterConfigItem(1, "M2", "Horizontal - Rear Left (Fwd +, Yaw +, Lat -0.5)", onForwardSelected),
                new ThrusterConfigItem(2, "M3", "Vertical - Rear Center (Pitch -1.0, Heave +)", onForwardSelected, isReversed: true),
                new ThrusterConfigItem(3, "M4", "Horizontal - Rear Right (Fwd +, Yaw -, Lat +0.5)", onForwardSelected),
                new ThrusterConfigItem(4, "M5", "Vertical - Front Right (Roll -0.866, Pitch +0.5, Heave +)", onForwardSelected),
                new ThrusterConfigItem(5, "M6", "Horizontal - Front Center (Lat +, Yaw +)", onForwardSelected, isReversed: true),
            };
            SyncThrusterForwardFlags();

            TestMotor = new RelayCommand<object>(p => _ = TestMotorCommandAsync(p), _ => TestMotor_Enabled);
            PullFromPixhawk_Command = new RelayCommand(() => _ = PullFromPixhawkAsync(), () => ConfigSync_Enabled);
            ApplyToPixhawk_Command = new RelayCommand(() => _ = ApplyToPixhawkAsync(), () => ConfigSync_Enabled);
            ResetDefaults_Command = new RelayCommand(ResetDefaults);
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
                Log("Cannot test motor: USB-CAN adapter not connected.");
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
                Log($"Motor M{motorIndex + 1} test skipped: scaled PWM ({effectivePwm} µs at {speedLimit}% speed limit) falls inside neutral deadband (1500 µs). Increase Speed Limit or Bench Test PWM.");
                return;
            }

            TestMotor_Enabled = false;
            try
            {
                byte duration = 150; // 1500 ms
                byte[] payload = new byte[motorBytes.Length + 1];
                Array.Copy(motorBytes, payload, motorBytes.Length);
                payload[^1] = duration;

                Log($"Testing Motor M{motorIndex + 1} at {effectivePwm} µs (Speed Limit: {speedLimit}%)...");
                var resp = await can.SendAndWaitForResponseAsync(
                    (ushort)SendAddressesControlUnit.TestMotor,
                    (ushort)ReceiveAddressesControlUnit.TestMotor,
                    payload,
                    duration * 10 + 500);

                if (resp.Length > 0 && resp[0] == 1)
                    Log($"Motor M{motorIndex + 1} test completed.");
                else
                    Log($"Motor M{motorIndex + 1} test rejected or timed out (check Pixhawk status).");
            }
            catch (Exception ex)
            {
                Log($"Motor M{motorIndex + 1} test error: {ex.Message}");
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

            return allOk;
        }

        public async Task PullFromPixhawkAsync()
        {
            if (can == null || !can.IsOpen)
            {
                Log("Cannot pull thruster config: USB-CAN adapter not connected.");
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
                    Log("Pulled thruster config from Pixhawk.");
                else
                    Log("Pull from Pixhawk incomplete or timed out.");
            }
            catch (Exception ex)
            {
                Log($"Pull thruster config error: {ex.Message}");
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
                Log("Cannot apply thruster config: USB-CAN adapter not connected.");
                return;
            }

            // Ensure all 6 ESC ports are unique before sending
            var usedPorts = new HashSet<int>();
            for (int m = 0; m < 6; m++)
            {
                int port = Thrusters[m].SelectedPortIndex + 1;
                if (!usedPorts.Add(port))
                {
                    Log($"Duplicate ESC port OUT{port}! Each thruster (M1–M6) must use a unique port.");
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

                if (motorOk && gainOk)
                    Log("Applied thruster config to Pixhawk.");
                else if (disarmRequired && gainOk)
                    Log("Axis gains saved, but Pixhawk rejected motor direction/port changes (disarm thrusters first).");
                else
                    Log("Apply to Pixhawk incomplete or timed out.");
            }
            catch (Exception ex)
            {
                Log($"Apply thruster config error: {ex.Message}");
            }
            finally
            {
                ConfigSync_Enabled = true;
            }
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
            SetForwardReferenceIndex(0, log: false);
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
            Log("Thruster config reset to defaults (click 'Apply to Pixhawk' to save).");
        }
    }
}
