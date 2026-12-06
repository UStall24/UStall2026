using GalaSoft.MvvmLight;
using GalaSoft.MvvmLight.Command;
using System;
using System.Globalization;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using UStallGUI.Helpers;
using UStallGUI.Model;

namespace UStallGUI.ViewModel
{
    public class PidParameterItem : ObservableObject
    {
        public string Name { get; }
        public float DefaultValue { get; }
        public float MinValue { get; }
        public float MaxValue { get; }

        private string _valueText;
        public string ValueText
        {
            get => _valueText;
            set => Set(ref _valueText, value);
        }

        public string ToolTipText =>
            $"{Name} (Default: {FormatFloat(DefaultValue)}, Range: {FormatFloat(MinValue)}-{FormatFloat(MaxValue)})";

        public PidParameterItem(string name, float defaultValue, float minValue, float maxValue)
        {
            Name = name;
            DefaultValue = defaultValue;
            MinValue = minValue;
            MaxValue = maxValue;
            _valueText = FormatFloat(defaultValue);
        }

        public static string FormatFloat(float value) =>
            value.ToString("0.####", CultureInfo.InvariantCulture);

        public void SetValue(float value)
        {
            ValueText = FormatFloat(value);
        }

        public void ResetToDefault()
        {
            SetValue(DefaultValue);
        }

        public bool TryGetParsedValue(out float value)
        {
            value = 0f;
            if (string.IsNullOrWhiteSpace(ValueText))
                return false;

            string normalized = ValueText.Trim().Replace(',', '.');
            if (!float.TryParse(normalized, NumberStyles.Float, CultureInfo.InvariantCulture, out float parsed))
                return false;

            if (!float.IsFinite(parsed) || parsed < MinValue || parsed > MaxValue)
                return false;

            value = parsed;
            return true;
        }
    }

    public class SetupHandlerViewModel : ObservableObject
    {
        public static SetupHandlerViewModel Instance { get; private set; }

        #region Pixhawk Setup

        private byte _updateInterval = 10;
        private int _controlType = 1;
        private string _comPort = "Auto";
        private readonly object _telemetryLock = new();
        private bool _isArmed = false;
        private byte? _activeArduSubMode = null;
        private string _activeArduSubModeText = string.Empty;
        private bool _isConnecting = false;
        private bool _isArming = false;
        private bool _isDisarming = false;

        public bool CanConnect => !_isConnecting && !_isArming;
        public bool CanArm => !_isConnecting && !_isArming && !_isDisarming;
        public bool CanDisarm => !_isDisarming;

        private void NotifyActionBusyChanged()
        {
            RaisePropertyChanged(nameof(CanConnect));
            RaisePropertyChanged(nameof(CanArm));
            RaisePropertyChanged(nameof(CanDisarm));
            ConnectToPixhawk_Command?.RaiseCanExecuteChanged();
            ArmThrusters_Command?.RaiseCanExecuteChanged();
            DisarmThrusters_Command?.RaiseCanExecuteChanged();
            QuickSetupViewModel.Instance?.NotifyActionBusyChanged();
        }

        private ConfigGUI currentConfig;

        private UsbCANWrapper can;

        public string ComPort
        {
            get => _comPort;
            set => Set(ref _comPort, value);
        }

        public bool IsArmed
        {
            get { lock (_telemetryLock) return _isArmed; }
            private set
            {
                bool changed;
                lock (_telemetryLock)
                {
                    changed = _isArmed != value;
                    _isArmed = value;
                }
                if (changed)
                {
                    RaisePropertyChanged(nameof(IsArmed));
                    RaisePropertyChanged(nameof(ArmedStatusText));
                    QuickSetupViewModel.Instance?.NotifyArmedStateChanged();
                }
            }
        }

        public string ArmedStatusText
        {
            get
            {
                bool armed;
                string modeText;
                lock (_telemetryLock)
                {
                    armed = _isArmed;
                    modeText = _activeArduSubModeText;
                }
                return armed
                    ? (string.IsNullOrEmpty(modeText) ? "ARMED" : $"ARMED ({modeText})")
                    : "DISARMED";
            }
        }

        private static string FormatArduSubMode(byte arduSubMode) => arduSubMode switch
        {
            0 => "STABILIZE",
            2 => "DEPTH_HOLD",
            19 => "MANUAL",
            _ => $"MODE {arduSubMode}",
        };

        private void OnPixhawkTelemetryReceived(bool isArmed, byte arduSubMode)
        {
            string modeText = FormatArduSubMode(arduSubMode);
            bool modeChanged;
            bool armedChanged;

            lock (_telemetryLock)
            {
                _activeArduSubMode = arduSubMode;
                modeChanged = _activeArduSubModeText != modeText;
                _activeArduSubModeText = modeText;

                armedChanged = _isArmed != isArmed;
                _isArmed = isArmed;
            }

            if (armedChanged || modeChanged)
            {
                void Notify()
                {
                    RaisePropertyChanged(nameof(IsArmed));
                    RaisePropertyChanged(nameof(ArmedStatusText));
                    QuickSetupViewModel.Instance?.NotifyArmedStateChanged();
                }

                var dispatcher = Application.Current?.Dispatcher;
                if (dispatcher != null && !dispatcher.CheckAccess())
                    dispatcher.BeginInvoke(Notify);
                else
                    Notify();
            }
        }

        private static FlightMode? TryMapArduSubModeToFlightMode(byte arduSubMode) => arduSubMode switch
        {
            0 => FlightMode.Stabilize,
            2 => FlightMode.DepthHold,
            19 => FlightMode.Manual,
            _ => null,
        };

        private void SyncSelectedFlightModeSilently(FlightMode mode)
        {
            if (_selectedFlightMode == mode)
                return;

            _selectedFlightMode = mode;
            currentConfig.FlightMode = mode;
            ControllerHandlerViewModel.CurrentFlightMode = mode;
            UpdateConfig();
            RaisePropertyChanged(nameof(SelectedFlightMode));
            RaisePropertyChanged(nameof(SelectedFlightModeIndex));
            QuickSetupViewModel.Instance?.NotifyFlightModeChanged();
        }

        public byte UpdateInterval // in ms
        {
            get => _updateInterval;
            set => Set(ref _updateInterval, value);
        }

        /// <summary>
        /// 0 = Off, 1 = Controller
        /// </summary>
        public int ControlType
        {
            get => _controlType;
            set
            {
                if (!Set(ref _controlType, value))
                    return;

                if (ControllerHandlerViewModel.Instance != null)
                {
                    ControllerHandlerViewModel.Instance.SendControllerValues = (_controlType == 1);
                }
            }
        }

        public void NotifyControllerSendStateChanged(bool isEnabled)
        {
            int targetIndex = isEnabled ? 1 : 0;
            if (_controlType != targetIndex)
            {
                _controlType = targetIndex;
                RaisePropertyChanged(nameof(ControlType));
            }
        }

        public RelayCommand ConnectToPixhawk_Command { get; }
        public RelayCommand ArmThrusters_Command { get; }
        public RelayCommand DisarmThrusters_Command { get; }
        public RelayCommand ApplyUpdateInterval_Command { get; }
        public RelayCommand ResetWatchdog_Command { get; }
        public RelayCommand HealthCommand { get; }

        #endregion Pixhawk Setup

        #region PID Parameters (Attitude & Depth Hold)

        private bool _pidSync_Enabled = true;
        public bool PidSync_Enabled
        {
            get => _pidSync_Enabled;
            private set
            {
                if (Set(ref _pidSync_Enabled, value))
                {
                    PullPids_Command?.RaiseCanExecuteChanged();
                    ApplyPids_Command?.RaiseCanExecuteChanged();
                }
            }
        }

        // Attitude Roll PIDs
        public PidParameterItem RollAngP { get; } = new("ATC_ANG_RLL_P", 6.0f, 0f, 20f);
        public PidParameterItem RollRateP { get; } = new("ATC_RAT_RLL_P", 0.135f, 0f, 2f);
        public PidParameterItem RollRateI { get; } = new("ATC_RAT_RLL_I", 0.09f, 0f, 2f);
        public PidParameterItem RollRateD { get; } = new("ATC_RAT_RLL_D", 0.0036f, 0f, 0.5f);
        public PidParameterItem RollRateIMax { get; } = new("ATC_RAT_RLL_IMAX", 0.444f, 0f, 1f);

        // Attitude Pitch PIDs
        public PidParameterItem PitchAngP { get; } = new("ATC_ANG_PIT_P", 6.0f, 0f, 20f);
        public PidParameterItem PitchRateP { get; } = new("ATC_RAT_PIT_P", 0.135f, 0f, 2f);
        public PidParameterItem PitchRateI { get; } = new("ATC_RAT_PIT_I", 0.09f, 0f, 2f);
        public PidParameterItem PitchRateD { get; } = new("ATC_RAT_PIT_D", 0.0036f, 0f, 0.5f);
        public PidParameterItem PitchRateIMax { get; } = new("ATC_RAT_PIT_IMAX", 0.444f, 0f, 1f);

        // Attitude Yaw PIDs
        public PidParameterItem YawAngP { get; } = new("ATC_ANG_YAW_P", 6.0f, 0f, 20f);
        public PidParameterItem YawRateP { get; } = new("ATC_RAT_YAW_P", 0.18f, 0f, 2f);
        public PidParameterItem YawRateI { get; } = new("ATC_RAT_YAW_I", 0.018f, 0f, 2f);
        public PidParameterItem YawRateD { get; } = new("ATC_RAT_YAW_D", 0.0f, 0f, 0.5f);
        public PidParameterItem YawRateIMax { get; } = new("ATC_RAT_YAW_IMAX", 0.222f, 0f, 1f);

        // Depth Hold (ALT_HOLD) Z-axis PIDs
        public PidParameterItem DepthPosP { get; } = new("PSC_D_POS_P", 3.0f, 0f, 15f);
        public PidParameterItem DepthVelP { get; } = new("PSC_D_VEL_P", 8.0f, 0f, 25f);
        public PidParameterItem DepthVelI { get; } = new("PSC_D_VEL_I", 0.0f, 0f, 10f);
        public PidParameterItem DepthVelD { get; } = new("PSC_D_VEL_D", 0.0f, 0f, 5f);
        public PidParameterItem DepthAccP { get; } = new("PSC_D_ACC_P", 0.05f, 0f, 2f);
        public PidParameterItem DepthAccI { get; } = new("PSC_D_ACC_I", 0.01f, 0f, 2f);
        public PidParameterItem DepthAccD { get; } = new("PSC_D_ACC_D", 0.0f, 0f, 0.5f);

        private readonly PidParameterItem[] _allPidParams;

        public RelayCommand PullPids_Command { get; }
        public RelayCommand ApplyPids_Command { get; }
        public RelayCommand ResetPidsToDefault_Command { get; }

        #endregion PID Parameters (Attitude & Depth Hold)

        #region Generic Parameter Change

        private string _paramNameText = string.Empty;
        public string ParamNameText
        {
            get => _paramNameText;
            set => Set(ref _paramNameText, value);
        }

        private string _paramValueText = string.Empty;
        public string ParamValueText
        {
            get => _paramValueText;
            set => Set(ref _paramValueText, value);
        }

        private bool _paramSaveToFlash = true;
        public bool ParamSaveToFlash
        {
            get => _paramSaveToFlash;
            set => Set(ref _paramSaveToFlash, value);
        }

        private bool _paramOp_Enabled = true;
        public bool ParamOp_Enabled
        {
            get => _paramOp_Enabled;
            private set
            {
                if (Set(ref _paramOp_Enabled, value))
                {
                    ReadParam_Command?.RaiseCanExecuteChanged();
                    WriteParam_Command?.RaiseCanExecuteChanged();
                }
            }
        }

        public RelayCommand ReadParam_Command { get; }
        public RelayCommand WriteParam_Command { get; }

        #endregion Generic Parameter Change

        #region Flight Mode Options

        private FlightMode _selectedFlightMode;

        public FlightMode SelectedFlightMode
        {
            get => _selectedFlightMode;
            set
            {
                if (!Set(ref _selectedFlightMode, value))
                    return;

                currentConfig.FlightMode = value;
                ControllerHandlerViewModel.CurrentFlightMode = value;
                UpdateConfig();
                RaisePropertyChanged(nameof(SelectedFlightModeIndex));
                QuickSetupViewModel.Instance?.NotifyFlightModeChanged();

                string modeMessage = value switch
                {
                    FlightMode.Manual => "Flight Mode set to MANUAL (Direct Control, No Attitude/Depth Hold)",
                    FlightMode.DepthHold => "Flight Mode set to DEPTH_HOLD (Automatic Depth + Attitude Hold)",
                    _ => "Flight Mode set to STABILIZE (Attitude Hold)",
                };
                MainWindowViewModel.Instance?.LogToControlBox(modeMessage);
                SendFlightModeFrame(value);
            }
        }

        public int SelectedFlightModeIndex
        {
            get => (int)SelectedFlightMode;
            set
            {
                if (Enum.IsDefined(typeof(FlightMode), value))
                    SelectedFlightMode = (FlightMode)value;
            }
        }

        private int _maxThrusterSpeedPercent = 100;
        private int? _lastSyncedSpeedLimitPercent;
        private readonly SemaphoreSlim _speedLimitLock = new(1, 1);
        private CancellationTokenSource _speedLimitDebounceCts;

        public int MaxThrusterSpeedPercent
        {
            get => _maxThrusterSpeedPercent;
            set
            {
                int clamped = Math.Clamp(value, 0, 100);
                if (!Set(ref _maxThrusterSpeedPercent, clamped))
                    return;

                currentConfig.MaxThrusterSpeedPercent = clamped;
                ControllerHandlerViewModel.MaxThrusterSpeedPercent = clamped;
                UpdateConfig();
                QuickSetupViewModel.Instance?.NotifyMaxThrusterSpeedChanged();
                _ = DebouncedSendSpeedLimitAsync(clamped);
            }
        }

        public void SyncSpeedLimitFromPixhawk(int percent)
        {
            int clamped = Math.Clamp(percent, 0, 100);
            _lastSyncedSpeedLimitPercent = clamped;
            if (_maxThrusterSpeedPercent == clamped)
                return;

            _maxThrusterSpeedPercent = clamped;
            currentConfig.MaxThrusterSpeedPercent = clamped;
            ControllerHandlerViewModel.MaxThrusterSpeedPercent = clamped;
            UpdateConfig();
            RaisePropertyChanged(nameof(MaxThrusterSpeedPercent));
            QuickSetupViewModel.Instance?.NotifyMaxThrusterSpeedChanged();
        }

        private async Task DebouncedSendSpeedLimitAsync(int percent)
        {
            _speedLimitDebounceCts?.Cancel();
            _speedLimitDebounceCts?.Dispose();
            var cts = new CancellationTokenSource();
            _speedLimitDebounceCts = cts;

            try
            {
                await Task.Delay(120, cts.Token);
                await SendSpeedLimitAsync(percent);
            }
            catch (TaskCanceledException)
            {
                // Superseded by a newer slider update
            }
        }

        #endregion Flight Mode Options

        public SetupHandlerViewModel()
        {
            Instance = this;
            can = new UsbCANWrapper();
            can.TelemetryReceived += OnPixhawkTelemetryReceived;
            ComPort = !string.IsNullOrEmpty(can.ComPort) ? can.ComPort : "Not Connected";

            ConfigLoader.CurrentConfig ??= ConfigLoader.LoadConfigGUI();
            currentConfig = ConfigLoader.CurrentConfig;
            _selectedFlightMode = currentConfig.FlightMode;
            ControllerHandlerViewModel.CurrentFlightMode = _selectedFlightMode;
            _maxThrusterSpeedPercent = Math.Clamp(currentConfig.MaxThrusterSpeedPercent, 0, 100);
            ControllerHandlerViewModel.MaxThrusterSpeedPercent = _maxThrusterSpeedPercent;

            ArmThrusters_Command = new RelayCommand(() => _ = ArmThrustersAsync(), () => CanArm);
            DisarmThrusters_Command = new RelayCommand(() => _ = DisarmThrustersAsync(), () => CanDisarm);
            ApplyUpdateInterval_Command = new RelayCommand(() => _ = ApplyUpdateIntervalAsync());
            ResetWatchdog_Command = new RelayCommand(() => _ = ResetWatchdogAsync());

            ConnectToPixhawk_Command = new RelayCommand(() => _ = ConnectToControlUnitAsync(), () => CanConnect);
            HealthCommand = new RelayCommand(() => _ = SendHealthMessageAsync());

            _allPidParams = new[]
            {
                RollAngP, RollRateP, RollRateI, RollRateD, RollRateIMax,
                PitchAngP, PitchRateP, PitchRateI, PitchRateD, PitchRateIMax,
                YawAngP, YawRateP, YawRateI, YawRateD, YawRateIMax,
                DepthPosP, DepthVelP, DepthVelI, DepthVelD, DepthAccP, DepthAccI, DepthAccD
            };

            PullPids_Command = new RelayCommand(() => _ = PullPidsFromPixhawkAsync(), () => PidSync_Enabled);
            ApplyPids_Command = new RelayCommand(() => _ = ApplyPidsToPixhawkAsync(), () => PidSync_Enabled);
            ResetPidsToDefault_Command = new RelayCommand(ResetPidsToDefaults);

            ReadParam_Command = new RelayCommand(() => _ = ReadParamFromPixhawkAsync(), () => ParamOp_Enabled);
            WriteParam_Command = new RelayCommand(() => _ = WriteParamToPixhawkAsync(), () => ParamOp_Enabled);
        }

        private Task<byte[]> SendAndWaitForResponseAsync(
            ushort sendId,
            ushort recvId,
            byte[]? payload = null,
            int timeoutMs = 400,
            Func<byte[], bool>? predicate = null)
        {
            if (can == null || !can.IsOpen)
                return Task.FromResult(Array.Empty<byte>());

            return can.SendAndWaitForResponseAsync(sendId, recvId, payload, timeoutMs, predicate);
        }

        public async Task SendHealthMessageAsync()
        {
            try
            {
                MainWindowViewModel.Instance.LogToControlBox("Checking Pixhawk CAN link...");
                if (can == null || !can.IsOpen)
                {
                    MainWindowViewModel.Instance.LogToControlBox("CAN adapter is not open.");
                    return;
                }

                bool ok = await can.TestConnectionAsync(300);
                if (ok)
                    MainWindowViewModel.Instance.LogToControlBox($"Health Ping OK (Pixhawk responded — {ArmedStatusText})");
                else
                    MainWindowViewModel.Instance.LogToControlBox("Health Ping failed (no response from Pixhawk)");
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Health Ping error: {ex.Message}");
            }
        }

        #region Config helpers

        private void UpdateConfig() => ConfigLoader.UpdateConfigGUI(currentConfig);

        public async Task ConnectToControlUnitAsync()
        {
            if (_isConnecting || _isArming)
                return;

            _isConnecting = true;
            NotifyActionBusyChanged();
            try
            {
                bool wasAlreadyOpen = can != null && can.IsOpen;
                if (can == null)
                {
                    can = new UsbCANWrapper();
                    can.TelemetryReceived += OnPixhawkTelemetryReceived;
                }
                else
                {
                    can.ConnectToCanAdapter();
                }

                ComPort = !string.IsNullOrEmpty(can.ComPort) ? can.ComPort : "Not Connected";

                // Check if the adapter is connected before proceeding
                if (can == null || !can.IsOpen)
                {
                    MainWindowViewModel.Instance.LogToControlBox("USB serial CAN adapter not connected.");
                    MainWindowViewModel.Instance.UpdateConnectionStatusLCE(LceConnectionStatus.ErrorConnecting);
                    return;
                }

                MainWindowViewModel.Instance.UpdateConnectionStatusLCE(LceConnectionStatus.Connecting);
                var initResp = await SendAndWaitForResponseAsync(
                    (ushort)SendAddressesControlUnit.InitConnection,
                    (ushort)RecieveAddressesControlUnit.InitConnection,
                    null,
                    500);

                bool ok = (initResp.Length > 0 && initResp[0] == 1) || await can.TestConnectionAsync(500);

                // If the port was already open (e.g. wedged CH340 USB-serial adapter) and didn't reply, force-reopen once
                if (!ok && wasAlreadyOpen)
                {
                    MainWindowViewModel.Instance.LogToControlBox("No reply on open port — reopening USB-CAN adapter...");
                    if (can.ConnectToCanAdapter(force: true) && can.IsOpen)
                    {
                        ComPort = !string.IsNullOrEmpty(can.ComPort) ? can.ComPort : "Not Connected";
                        initResp = await SendAndWaitForResponseAsync(
                            (ushort)SendAddressesControlUnit.InitConnection,
                            (ushort)RecieveAddressesControlUnit.InitConnection,
                            null,
                            500);
                        ok = (initResp.Length > 0 && initResp[0] == 1) || await can.TestConnectionAsync(500);
                    }
                }

                if (ok)
                {
                    MainWindowViewModel.Instance.UpdateConnectionStatusLCE(LceConnectionStatus.Connected);
                    // Probe health once so armed state & active ArduSub mode are synced immediately
                    await can.TestConnectionAsync(300);
                    MainWindowViewModel.Instance.LogToControlBox($"Connected to Pixhawk on {ComPort} ({ArmedStatusText}).");
                    // Only apply the GUI's selected flight mode when disarmed; when reconnecting to an
                    // already-armed ROV, sync the GUI mode silently so the 50 Hz controller loop does
                    // not overwrite the ROV's active flight mode on the next tick.
                    if (!IsArmed)
                    {
                        SendFlightModeFrame(SelectedFlightMode);
                    }
                    else
                    {
                        byte? activeMode;
                        lock (_telemetryLock) activeMode = _activeArduSubMode;
                        if (activeMode.HasValue && TryMapArduSubModeToFlightMode(activeMode.Value) is FlightMode mapped)
                        {
                            SyncSelectedFlightModeSilently(mapped);
                        }
                    }
                    // Pull persisted motor config, axis gains, and global speed limit from Pixhawk
                    if (App.Instance?.ControlParamterHandlerViewModelGetter != null)
                    {
                        await App.Instance.ControlParamterHandlerViewModelGetter.PullFromPixhawkAsync();
                    }
                    await PullPidsFromPixhawkAsync();
                    if (TelemetryViewModel.Instance != null)
                    {
                        await TelemetryViewModel.Instance.SyncStreamIfOpenAsync();
                    }
                }
                else
                {
                    MainWindowViewModel.Instance.UpdateConnectionStatusLCE(LceConnectionStatus.ErrorConnecting);
                    MainWindowViewModel.Instance.LogToControlBox("CAN adapter open, but no reply from Pixhawk.");
                }
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.UpdateConnectionStatusLCE(LceConnectionStatus.ErrorConnecting);
                MainWindowViewModel.Instance?.LogToControlBox($"CAN connect error: {ex.Message}");
            }
            finally
            {
                _isConnecting = false;
                NotifyActionBusyChanged();
            }
        }

        public void DisarmBeforeClose()
        {
            if (can == null || !can.IsOpen)
                return;

            try
            {
                can.SendFrame((ushort)SendAddressesControlUnit.DisarmThrusters);
                Thread.Sleep(50); // Allow USB-serial TX buffer to flush before port closes
                IsArmed = false;
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Disarm before close error: {ex.Message}");
            }
        }

        public void DisconnectFromLCE()
        {
            TelemetryViewModel.Instance?.StopStreamImmediate();

            if (can != null && can.IsOpen)
            {
                bool closingSuccessful = can.Close();
                MainWindowViewModel.Instance.UpdateConnectionStatusLCE(
                    closingSuccessful ? LceConnectionStatus.ClosingSuccessful : LceConnectionStatus.ClosingFailed
                );
            }
            else
            {
                MainWindowViewModel.Instance.LogToControlBox("CAN interface is currently closed");
            }

            // Keep the shared UsbCANWrapper instance intact so other ViewModels don't hold stale references
            IsArmed = false;
            _lastSyncedSpeedLimitPercent = null;
            ComPort = "Disconnected";
        }

        public UsbCANWrapper GetCANWrapper()
        {
            return can;
        }

        #endregion Config helpers

        #region Arm / Disarm Thrusters

        public async Task ArmThrustersAsync()
        {
            if (_isConnecting || _isArming || _isDisarming)
                return;

            _isArming = true;
            NotifyActionBusyChanged();
            try
            {
                if (can == null)
                {
                    can = new UsbCANWrapper();
                    can.TelemetryReceived += OnPixhawkTelemetryReceived;
                }
                else if (!can.IsOpen)
                {
                    can.ConnectToCanAdapter();
                }

                ComPort = !string.IsNullOrEmpty(can.ComPort) ? can.ComPort : "Not Connected";

                if (can == null || !can.IsOpen)
                {
                    MainWindowViewModel.Instance.LogToControlBox("Cannot arm thrusters: USB-CAN adapter not connected.");
                    return;
                }

                if (_lastSyncedSpeedLimitPercent != MaxThrusterSpeedPercent)
                {
                    await SendSpeedLimitAsync(MaxThrusterSpeedPercent);
                }

                var modePayload = new byte[] { GetArduSubModeByte(SelectedFlightMode) };
                var response = await SendAndWaitForResponseAsync(
                    (ushort)SendAddressesControlUnit.ArmThrusters,
                    (ushort)RecieveAddressesControlUnit.ArmThrusters,
                    modePayload,
                    500);

                if (response.Length > 0 && response[0] == 1)
                {
                    byte actualMode = response.Length >= 2 ? response[1] : modePayload[0];
                    OnPixhawkTelemetryReceived(true, actualMode);
                    MainWindowViewModel.Instance.UpdateConnectionStatusLCE(LceConnectionStatus.Connected);
                    if (actualMode != modePayload[0])
                    {
                        MainWindowViewModel.Instance.LogToControlBox(
                            $"Thrusters ARMED in {FormatArduSubMode(actualMode)} (requested {FormatArduSubMode(modePayload[0])} was not accepted — check depth sensor / mode requirements).");
                    }
                    else
                    {
                        MainWindowViewModel.Instance.LogToControlBox($"Thrusters ARMED successfully ({FormatArduSubMode(actualMode)}).");
                    }
                }
                else if (response.Length > 0 && response[0] == 0)
                {
                    IsArmed = false;
                    MainWindowViewModel.Instance.LogToControlBox("Thrusters arming REJECTED by Pixhawk (check pre-arm checks / safety switch).");
                }
                else
                {
                    MainWindowViewModel.Instance.LogToControlBox("Arming failed (no CAN response from Pixhawk).");
                }
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Arm thrusters error: {ex.Message}");
            }
            finally
            {
                _isArming = false;
                NotifyActionBusyChanged();
            }
        }

        public async Task DisarmThrustersAsync()
        {
            if (_isDisarming)
                return;

            _isDisarming = true;
            NotifyActionBusyChanged();
            try
            {
                if (can == null || !can.IsOpen)
                {
                    MainWindowViewModel.Instance.LogToControlBox("Cannot disarm thrusters: USB-CAN adapter not connected.");
                    return;
                }

                var response = await SendAndWaitForResponseAsync(
                    (ushort)SendAddressesControlUnit.DisarmThrusters,
                    (ushort)RecieveAddressesControlUnit.DisarmThrusters,
                    null,
                    500);

                if (response.Length > 0 && response[0] == 1)
                {
                    IsArmed = false;
                    MainWindowViewModel.Instance.LogToControlBox("Thrusters DISARMED safely.");
                }
                else
                {
                    MainWindowViewModel.Instance.LogToControlBox("Thrusters disarm failed or timed out.");
                }
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Disarm thrusters error: {ex.Message}");
            }
            finally
            {
                _isDisarming = false;
                NotifyActionBusyChanged();
            }
        }

        #endregion Arm / Disarm Thrusters

        #region Update Interval

        private async Task ApplyUpdateIntervalAsync()
        {
            try
            {
                if (can == null || !can.IsOpen)
                {
                    MainWindowViewModel.Instance.LogToControlBox("Cannot update cycle time: CAN not open.");
                    return;
                }

                byte targetInterval = Math.Clamp(UpdateInterval, (byte)5, (byte)100);
                UpdateInterval = targetInterval;

                byte[] resp = await SendAndWaitForResponseAsync(
                    (ushort)SendAddressesControlUnit.UpdateCycleTime,
                    (ushort)RecieveAddressesControlUnit.UpdateCycleTime,
                    new byte[] { targetInterval },
                    300);

                if (resp.Length > 0)
                {
                    UpdateInterval = resp[0];
                    MainWindowViewModel.Instance.LogToControlBox($"Pixhawk CAN bridge cycle time updated to {resp[0]} ms.");
                }
                else
                {
                    MainWindowViewModel.Instance.LogToControlBox("Updating cycle time failed (no response).");
                }
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Update cycle time error: {ex.Message}");
            }
        }

        #endregion Update Interval

        #region Watchdog Reset

        private async Task ResetWatchdogAsync()
        {
            try
            {
                if (can == null || !can.IsOpen)
                {
                    MainWindowViewModel.Instance.LogToControlBox("Cannot reset watchdog: CAN not open.");
                    return;
                }

                byte[] response = await SendAndWaitForResponseAsync(
                    (ushort)SendAddressesControlUnit.ResetWatchdog,
                    (ushort)RecieveAddressesControlUnit.ResetWatchdog,
                    null,
                    300);

                if (response.Length != 0 && response[0] == 0x01)
                {
                    MainWindowViewModel.Instance.LogToControlBox("Pixhawk Watchdog reset successful.");
                }
                else
                {
                    MainWindowViewModel.Instance.LogToControlBox("Watchdog reset failed.");
                }
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Reset watchdog error: {ex.Message}");
            }
        }

        #endregion Watchdog Reset

        #region Flight Mode & Speed Limit Helpers

        private static byte GetArduSubModeByte(FlightMode mode) => mode switch
        {
            FlightMode.Manual => 19,
            FlightMode.DepthHold => 2,
            _ => 0,
        };

        private void SendFlightModeFrame(FlightMode mode)
        {
            if (can == null || !can.IsOpen)
                return;

            var cmd = mode switch
            {
                FlightMode.Manual => SendAddressesControlUnit.ApplyControllerValues_Manual,
                FlightMode.DepthHold => SendAddressesControlUnit.ApplyControllerValues_DepthHold,
                _ => SendAddressesControlUnit.ApplyControllerValues_Stabilize,
            };

            can.SendFrame((ushort)cmd, new byte[] { 127, 127, 127, 127, 127, 127 });
        }

        public static int ComputeSpeedLimitPercent(float pwmMin, float pwmMax)
        {
            if (pwmMax < 1501f || pwmMax > 1900f)
                return 100;
            if (pwmMax <= 1501f && pwmMin >= 1499f)
                return 0;
            return Math.Clamp((int)Math.Round(((pwmMax - 1500.0) / 400.0) * 100.0), 0, 100);
        }

        private async Task SendSpeedLimitAsync(int percent)
        {
            if (can == null || !can.IsOpen)
                return;

            await _speedLimitLock.WaitAsync();
            try
            {
                if (can == null || !can.IsOpen)
                    return;

                int clamped = Math.Clamp(percent, 0, 100);
                int halfSpan = Math.Max(1, (int)Math.Round(400.0 * (clamped / 100.0)));
                var minRes = await can.SetParamAsync("MOT_PWM_MIN", 1500 - halfSpan, saveToFlash: true, 400);
                var maxRes = await can.SetParamAsync("MOT_PWM_MAX", 1500 + halfSpan, saveToFlash: true, 400);

                if (minRes.Ok && maxRes.Ok)
                {
                    int actualPct = ComputeSpeedLimitPercent(minRes.Value, maxRes.Value);
                    _lastSyncedSpeedLimitPercent = actualPct;
                    MainWindowViewModel.Instance?.LogToControlBox($"Pixhawk max thruster speed set to {actualPct}%.");
                }
                else
                {
                    string err = !minRes.Ok ? minRes.StatusMessage : maxRes.StatusMessage;
                    MainWindowViewModel.Instance?.LogToControlBox($"Failed to set Pixhawk speed limit: {err}.");
                }
            }
            finally
            {
                _speedLimitLock.Release();
            }
        }

        #endregion Flight Mode & Speed Limit Helpers

        #region Generic Parameter Change Helpers

        public async Task ReadParamFromPixhawkAsync()
        {
            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance?.LogToControlBox("Cannot read parameter: USB-CAN adapter not connected.");
                return;
            }

            string name = (ParamNameText ?? string.Empty).Trim().ToUpperInvariant();
            if (string.IsNullOrEmpty(name))
            {
                MainWindowViewModel.Instance?.LogToControlBox("Enter a Pixhawk parameter name to read (e.g. MOT_SAFE_DISARM).");
                return;
            }

            if (!ParamOp_Enabled)
                return;

            ParamOp_Enabled = false;
            try
            {
                ParamNameText = name;
                var res = await can.GetParamAsync(name, 500);
                if (res.Ok)
                {
                    string formatted = PidParameterItem.FormatFloat(res.Value);
                    ParamValueText = formatted;
                    MainWindowViewModel.Instance?.LogToControlBox($"Parameter {name} = {formatted}");
                }
                else
                {
                    MainWindowViewModel.Instance?.LogToControlBox($"Failed to read parameter '{name}': {res.StatusMessage}.");
                }
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Read parameter error: {ex.Message}");
            }
            finally
            {
                ParamOp_Enabled = true;
            }
        }

        public async Task WriteParamToPixhawkAsync()
        {
            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance?.LogToControlBox("Cannot write parameter: USB-CAN adapter not connected.");
                return;
            }

            string name = (ParamNameText ?? string.Empty).Trim().ToUpperInvariant();
            if (string.IsNullOrEmpty(name))
            {
                MainWindowViewModel.Instance?.LogToControlBox("Enter a Pixhawk parameter name to write.");
                return;
            }

            string normalizedVal = (ParamValueText ?? string.Empty).Trim().Replace(',', '.');
            if (!float.TryParse(normalizedVal, NumberStyles.Float, CultureInfo.InvariantCulture, out float parsedVal) || !float.IsFinite(parsedVal))
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Invalid numeric value '{ParamValueText}' for parameter {name}.");
                return;
            }

            if (!ParamOp_Enabled)
                return;

            ParamOp_Enabled = false;
            try
            {
                ParamNameText = name;
                var res = await can.SetParamAsync(name, parsedVal, ParamSaveToFlash, 500);
                if (res.Ok)
                {
                    string confirmed = PidParameterItem.FormatFloat(res.Value);
                    ParamValueText = confirmed;
                    string mode = ParamSaveToFlash ? "saved to flash" : "RAM only";
                    MainWindowViewModel.Instance?.LogToControlBox($"Parameter {name} set to {confirmed} ({mode}).");

                    // Keep matching PID UI fields in sync if the user edited a PID parameter directly
                    foreach (var pid in _allPidParams)
                    {
                        if (string.Equals(pid.Name, name, StringComparison.OrdinalIgnoreCase))
                        {
                            pid.SetValue(res.Value);
                            break;
                        }
                    }

                    // Keep Speed Limit slider in sync if the user edited MOT_PWM_MIN / MOT_PWM_MAX directly
                    if (string.Equals(name, "MOT_PWM_MIN", StringComparison.OrdinalIgnoreCase) ||
                        string.Equals(name, "MOT_PWM_MAX", StringComparison.OrdinalIgnoreCase))
                    {
                        var minRes = string.Equals(name, "MOT_PWM_MIN", StringComparison.OrdinalIgnoreCase)
                            ? res
                            : await can.GetParamAsync("MOT_PWM_MIN", 400);
                        var maxRes = string.Equals(name, "MOT_PWM_MAX", StringComparison.OrdinalIgnoreCase)
                            ? res
                            : await can.GetParamAsync("MOT_PWM_MAX", 400);

                        if (minRes.Ok && maxRes.Ok)
                        {
                            SyncSpeedLimitFromPixhawk(ComputeSpeedLimitPercent(minRes.Value, maxRes.Value));
                        }
                    }

                    // Keep Thruster Config UI in sync if the user edited motor direction, ESC port, or axis gain params
                    App.Instance?.ControlParamterHandlerViewModelGetter?.SyncParameterFromPixhawk(name, res.Value);
                }
                else
                {
                    MainWindowViewModel.Instance?.LogToControlBox($"Failed to write parameter '{name}': {res.StatusMessage}.");
                }
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Write parameter error: {ex.Message}");
            }
            finally
            {
                ParamOp_Enabled = true;
            }
        }

        #endregion Generic Parameter Change Helpers

        #region PID Sync Helpers

        public async Task PullPidsFromPixhawkAsync()
        {
            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance?.LogToControlBox("Cannot pull PIDs: USB-CAN adapter not connected.");
                return;
            }

            if (!PidSync_Enabled)
                return;

            PidSync_Enabled = false;
            try
            {
                int okCount = 0;
                foreach (var item in _allPidParams)
                {
                    var res = await can.GetParamAsync(item.Name, 400);
                    if (res.Ok)
                    {
                        item.SetValue(res.Value);
                        okCount++;
                    }
                }

                if (okCount == _allPidParams.Length)
                    MainWindowViewModel.Instance?.LogToControlBox($"Pulled {okCount}/{_allPidParams.Length} PID parameters from Pixhawk.");
                else
                    MainWindowViewModel.Instance?.LogToControlBox($"PID pull incomplete ({okCount}/{_allPidParams.Length} received - check CAN link).");
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Pull PIDs error: {ex.Message}");
            }
            finally
            {
                PidSync_Enabled = true;
            }
        }

        public async Task ApplyPidsToPixhawkAsync()
        {
            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance?.LogToControlBox("Cannot apply PIDs: USB-CAN adapter not connected.");
                return;
            }

            if (!PidSync_Enabled)
                return;

            // Validate all fields first so we never write a partial/broken PID set
            var parsedValues = new float[_allPidParams.Length];
            for (int i = 0; i < _allPidParams.Length; i++)
            {
                var item = _allPidParams[i];
                if (!item.TryGetParsedValue(out parsedValues[i]))
                {
                    MainWindowViewModel.Instance?.LogToControlBox(
                        $"Invalid value for {item.Name}: '{item.ValueText}' (allowed range: {PidParameterItem.FormatFloat(item.MinValue)}-{PidParameterItem.FormatFloat(item.MaxValue)}).");
                    return;
                }
            }

            PidSync_Enabled = false;
            try
            {
                int okCount = 0;
                for (int i = 0; i < _allPidParams.Length; i++)
                {
                    var item = _allPidParams[i];
                    var res = await can.SetParamAsync(item.Name, parsedValues[i], saveToFlash: true, 400);
                    if (res.Ok)
                    {
                        item.SetValue(res.Value);
                        okCount++;
                    }
                }

                if (okCount == _allPidParams.Length)
                    MainWindowViewModel.Instance?.LogToControlBox($"Applied & saved {okCount}/{_allPidParams.Length} PID parameters to Pixhawk.");
                else
                    MainWindowViewModel.Instance?.LogToControlBox($"PID apply incomplete ({okCount}/{_allPidParams.Length} confirmed - check CAN link).");
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Apply PIDs error: {ex.Message}");
            }
            finally
            {
                PidSync_Enabled = true;
            }
        }

        private void ResetPidsToDefaults()
        {
            foreach (var item in _allPidParams)
                item.ResetToDefault();

            MainWindowViewModel.Instance?.LogToControlBox("PID fields reset to ArduSub defaults (click 'Apply to Pixhawk' to save).");
        }

        #endregion PID Sync Helpers
    }
}
