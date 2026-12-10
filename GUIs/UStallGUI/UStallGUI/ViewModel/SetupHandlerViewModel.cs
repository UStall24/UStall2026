using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using Microsoft.Win32;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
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
            set => SetProperty(ref _valueText, value);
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

        public float? LastSyncedValue { get; private set; }

        public static string FormatFloat(float value) =>
            value.ToString("0.####", CultureInfo.InvariantCulture);

        public void SetValue(float value)
        {
            ValueText = FormatFloat(value);
        }

        public void SetSyncedValue(float value)
        {
            LastSyncedValue = value;
            ValueText = FormatFloat(value);
        }

        public void ClearSynced()
        {
            LastSyncedValue = null;
        }

        public bool MatchesSynced(float value) =>
            LastSyncedValue.HasValue && MathF.Abs(LastSyncedValue.Value - value) <= 1e-5f;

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
            OnPropertyChanged(nameof(CanConnect));
            OnPropertyChanged(nameof(CanArm));
            OnPropertyChanged(nameof(CanDisarm));
            ConnectToPixhawk_Command?.NotifyCanExecuteChanged();
            ArmThrusters_Command?.NotifyCanExecuteChanged();
            DisarmThrusters_Command?.NotifyCanExecuteChanged();
        }

        private ConfigGUI currentConfig;

        private UsbCANWrapper can;

        public string ComPort
        {
            get => _comPort;
            set => SetProperty(ref _comPort, value);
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
                    OnPropertyChanged(nameof(IsArmed));
                    OnPropertyChanged(nameof(ArmedStatusText));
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

        private void OnPixhawkTelemetryReceived(bool isArmed, byte arduSubMode)
        {
            string modeText = FlightModeExtensions.FormatArduSubMode(arduSubMode);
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
                    OnPropertyChanged(nameof(IsArmed));
                    OnPropertyChanged(nameof(ArmedStatusText));
                }

                var dispatcher = Application.Current?.Dispatcher;
                if (dispatcher != null && !dispatcher.CheckAccess())
                    dispatcher.BeginInvoke(Notify);
                else
                    Notify();
            }
        }

        private void SyncSelectedFlightModeSilently(FlightMode mode)
        {
            if (_selectedFlightMode == mode)
                return;

            _selectedFlightMode = mode;
            currentConfig.FlightMode = mode;
            UpdateConfig();
            OnPropertyChanged(nameof(SelectedFlightMode));
            OnPropertyChanged(nameof(SelectedFlightModeIndex));
        }

        /// <summary>
        /// 0 = Off, 1 = Controller
        /// </summary>
        public int ControlType
        {
            get => _controlType;
            set
            {
                if (!SetProperty(ref _controlType, value))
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
                OnPropertyChanged(nameof(ControlType));
            }
        }

        public RelayCommand ConnectToPixhawk_Command { get; }
        public RelayCommand ArmThrusters_Command { get; }
        public RelayCommand DisarmThrusters_Command { get; }
        public RelayCommand HealthCommand { get; }

        #endregion Pixhawk Setup

        #region PID Parameters (Attitude & Depth Hold)

        private bool _pidSync_Enabled = true;
        public bool PidSync_Enabled
        {
            get => _pidSync_Enabled;
            private set
            {
                if (SetProperty(ref _pidSync_Enabled, value))
                {
                    PullPids_Command?.NotifyCanExecuteChanged();
                    ApplyPids_Command?.NotifyCanExecuteChanged();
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
            set => SetProperty(ref _paramNameText, value);
        }

        private string _paramValueText = string.Empty;
        public string ParamValueText
        {
            get => _paramValueText;
            set => SetProperty(ref _paramValueText, value);
        }

        private bool _paramSaveToFlash = true;
        public bool ParamSaveToFlash
        {
            get => _paramSaveToFlash;
            set => SetProperty(ref _paramSaveToFlash, value);
        }

        private bool _paramOp_Enabled = true;
        public bool ParamOp_Enabled
        {
            get => _paramOp_Enabled;
            private set
            {
                if (SetProperty(ref _paramOp_Enabled, value))
                {
                    ReadParam_Command?.NotifyCanExecuteChanged();
                    WriteParam_Command?.NotifyCanExecuteChanged();
                    DownloadParamsFile_Command?.NotifyCanExecuteChanged();
                    UploadParamsFile_Command?.NotifyCanExecuteChanged();
                }
            }
        }

        private bool _isParamTransferProgressVisible;
        public bool IsParamTransferProgressVisible
        {
            get => _isParamTransferProgressVisible;
            private set => SetProperty(ref _isParamTransferProgressVisible, value);
        }

        private int _paramTransferCurrent;
        public int ParamTransferCurrent
        {
            get => _paramTransferCurrent;
            private set => SetProperty(ref _paramTransferCurrent, value);
        }

        private int _paramTransferTotal = 1;
        public int ParamTransferTotal
        {
            get => _paramTransferTotal;
            private set => SetProperty(ref _paramTransferTotal, Math.Max(1, value));
        }

        private string _paramTransferStatusText = string.Empty;
        public string ParamTransferStatusText
        {
            get => _paramTransferStatusText;
            private set => SetProperty(ref _paramTransferStatusText, value);
        }

        private CancellationTokenSource? _paramTransferCts;

        public RelayCommand ReadParam_Command { get; }
        public RelayCommand WriteParam_Command { get; }
        public RelayCommand DownloadParamsFile_Command { get; }
        public RelayCommand UploadParamsFile_Command { get; }
        public RelayCommand CancelParamTransfer_Command { get; }

        #endregion Generic Parameter Change

        #region Flight Mode Options

        private FlightMode _selectedFlightMode;

        public FlightMode SelectedFlightMode
        {
            get => _selectedFlightMode;
            set
            {
                if (!SetProperty(ref _selectedFlightMode, value))
                    return;

                currentConfig.FlightMode = value;
                UpdateConfig();
                OnPropertyChanged(nameof(SelectedFlightModeIndex));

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
                if (!SetProperty(ref _maxThrusterSpeedPercent, clamped))
                    return;

                currentConfig.MaxThrusterSpeedPercent = clamped;
                UpdateConfig();
                _ = DebouncedSendSpeedLimitAsync(clamped);
            }
        }

        public void SyncSpeedLimitFromPixhawk(int percent)
        {
            // Cancel any pending slider debounce so a stale drag cannot overwrite the freshly pulled value
            _speedLimitDebounceCts?.Cancel();

            int clamped = Math.Clamp(percent, 0, 100);
            _lastSyncedSpeedLimitPercent = clamped;
            if (_maxThrusterSpeedPercent == clamped)
                return;

            _maxThrusterSpeedPercent = clamped;
            currentConfig.MaxThrusterSpeedPercent = clamped;
            UpdateConfig();
            OnPropertyChanged(nameof(MaxThrusterSpeedPercent));
        }

        private async Task DebouncedSendSpeedLimitAsync(int percent)
        {
            _speedLimitDebounceCts?.Cancel();
            _speedLimitDebounceCts?.Dispose();
            var cts = new CancellationTokenSource();
            _speedLimitDebounceCts = cts;

            try
            {
                await Task.Delay(350, cts.Token);
                if (_lastSyncedSpeedLimitPercent != percent)
                {
                    await SendSpeedLimitAsync(percent);
                }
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
            can = new UsbCANWrapper(autoConnect: false);
            can.TelemetryReceived += OnPixhawkTelemetryReceived;
            ComPort = "Not Connected";

            // Probe/open the USB-CAN adapter in the background so WMI enumeration never blocks UI startup
            _ = Task.Run(() =>
            {
                if (can.ConnectToCanAdapter())
                {
                    string port = !string.IsNullOrEmpty(can.ComPort) ? can.ComPort : "Not Connected";
                    var dispatcher = Application.Current?.Dispatcher;
                    if (dispatcher != null && !dispatcher.CheckAccess())
                        dispatcher.BeginInvoke(() => ComPort = port);
                    else
                        ComPort = port;
                }
            });

            ConfigLoader.CurrentConfig ??= ConfigLoader.LoadConfigGUI();
            currentConfig = ConfigLoader.CurrentConfig;
            _selectedFlightMode = currentConfig.FlightMode;
            _maxThrusterSpeedPercent = Math.Clamp(currentConfig.MaxThrusterSpeedPercent, 0, 100);

            ArmThrusters_Command = new RelayCommand(() => _ = ArmThrustersAsync(), () => CanArm);
            DisarmThrusters_Command = new RelayCommand(() => _ = DisarmThrustersAsync(), () => CanDisarm);
            ConnectToPixhawk_Command = new RelayCommand(() => _ = ConnectToPixhawkAsync(), () => CanConnect);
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
            DownloadParamsFile_Command = new RelayCommand(() => _ = DownloadParamsFileAsync(), () => ParamOp_Enabled);
            UploadParamsFile_Command = new RelayCommand(() => _ = UploadParamsFileAsync(), () => ParamOp_Enabled);
            CancelParamTransfer_Command = new RelayCommand(CancelParamTransfer, () => _paramTransferCts != null);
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

        private bool EnsureCanOpen(bool forceReopen = false)
        {
            if (can == null)
            {
                can = new UsbCANWrapper();
                can.TelemetryReceived += OnPixhawkTelemetryReceived;
            }
            else if (forceReopen || !can.IsOpen)
            {
                can.ConnectToCanAdapter(force: forceReopen);
            }

            ComPort = !string.IsNullOrEmpty(can.ComPort) ? can.ComPort : "Not Connected";
            return can.IsOpen;
        }

        public async Task ConnectToPixhawkAsync()
        {
            if (_isConnecting || _isArming)
                return;

            _isConnecting = true;
            NotifyActionBusyChanged();
            try
            {
                bool wasAlreadyOpen = can != null && can.IsOpen;
                if (!EnsureCanOpen())
                {
                    MainWindowViewModel.Instance.LogToControlBox("USB serial CAN adapter not connected.");
                    MainWindowViewModel.Instance.UpdateConnectionStatusLCE(LceConnectionStatus.ErrorConnecting);
                    return;
                }

                MainWindowViewModel.Instance.UpdateConnectionStatusLCE(LceConnectionStatus.Connecting);

                // Single Health probe (ID 40 -> 41) verifies link AND syncs armed state + active mode
                bool ok = await can.TestConnectionAsync(500);

                // If the port was already open (e.g. wedged CH340 USB-serial adapter) and didn't reply, force-reopen once
                if (!ok && wasAlreadyOpen)
                {
                    MainWindowViewModel.Instance.LogToControlBox("No reply on open port — reopening USB-CAN adapter...");
                    if (EnsureCanOpen(forceReopen: true))
                    {
                        ok = await can.TestConnectionAsync(500);
                    }
                }

                if (ok)
                {
                    MainWindowViewModel.Instance.UpdateConnectionStatusLCE(LceConnectionStatus.Connected);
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
                        if (activeMode.HasValue && FlightModeExtensions.TryFromArduSubMode(activeMode.Value) is FlightMode mapped)
                        {
                            SyncSelectedFlightModeSilently(mapped);
                        }
                    }
                    // Pull persisted motor config, axis gains, speed limit, and PIDs from Pixhawk
                    if (App.Instance?.ControlParameterHandlerViewModelGetter != null)
                    {
                        await App.Instance.ControlParameterHandlerViewModelGetter.PullFromPixhawkAsync();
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

        public void DisconnectFromPixhawk()
        {
            CancelParamTransfer();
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
            foreach (var pid in _allPidParams)
                pid.ClearSynced();
            App.Instance?.ControlParameterHandlerViewModelGetter?.ClearSyncedCache();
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
                if (!EnsureCanOpen())
                {
                    MainWindowViewModel.Instance.LogToControlBox("Cannot arm thrusters: USB-CAN adapter not connected.");
                    return;
                }

                if (_lastSyncedSpeedLimitPercent != MaxThrusterSpeedPercent)
                {
                    await SendSpeedLimitAsync(MaxThrusterSpeedPercent);
                }

                var modePayload = new byte[] { SelectedFlightMode.ToArduSubMode() };
                var response = await can.SendAndWaitForResponseAsync(
                    (ushort)SendAddressesControlUnit.ArmThrusters,
                    (ushort)ReceiveAddressesControlUnit.ArmThrusters,
                    modePayload,
                    500);

                if (response.Length > 0 && response[0] == 1)
                {
                    byte actualMode = response.Length >= 2 ? response[1] : modePayload[0];
                    OnPixhawkTelemetryReceived(true, actualMode);
                    MainWindowViewModel.Instance.UpdateConnectionStatusLCE(LceConnectionStatus.Connected);
                    if (actualMode != modePayload[0])
                    {
                        if (FlightModeExtensions.TryFromArduSubMode(actualMode) is FlightMode mapped)
                        {
                            SyncSelectedFlightModeSilently(mapped);
                        }
                        MainWindowViewModel.Instance.LogToControlBox(
                            $"Thrusters ARMED in {FlightModeExtensions.FormatArduSubMode(actualMode)} (requested {FlightModeExtensions.FormatArduSubMode(modePayload[0])} was not accepted — check depth sensor / mode requirements).");
                    }
                    else
                    {
                        MainWindowViewModel.Instance.LogToControlBox($"Thrusters ARMED successfully ({FlightModeExtensions.FormatArduSubMode(actualMode)}).");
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

                var response = await can.SendAndWaitForResponseAsync(
                    (ushort)SendAddressesControlUnit.DisarmThrusters,
                    (ushort)ReceiveAddressesControlUnit.DisarmThrusters,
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

        #region Flight Mode & Speed Limit Helpers

        private void SendFlightModeFrame(FlightMode mode)
        {
            if (can == null || !can.IsOpen)
                return;

            // 0-byte frame switches flight mode without injecting a neutral-stick glitch
            can.SendFrame((ushort)mode.ToDriveCanId(), Array.Empty<byte>());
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
                var maxRes = minRes.Ok
                    ? await can.SetParamAsync("MOT_PWM_MAX", 1500 + halfSpan, saveToFlash: true, 400)
                    : default;

                if (minRes.Ok && maxRes.Ok)
                {
                    int actualPct = ComputeSpeedLimitPercent(minRes.Value, maxRes.Value);
                    _lastSyncedSpeedLimitPercent = actualPct;
                    MainWindowViewModel.Instance?.LogToControlBox($"Pixhawk max thruster speed set to {actualPct}%.");
                }
                else
                {
                    // If MOT_PWM_MIN succeeded but MOT_PWM_MAX failed, re-sync MOT_PWM_MIN to match existing MOT_PWM_MAX
                    if (minRes.Ok && !maxRes.Ok)
                    {
                        var existingMax = await can.GetParamAsync("MOT_PWM_MAX", 400);
                        if (existingMax.Ok)
                        {
                            float symMin = Math.Clamp(3000f - existingMax.Value, 1100f, 1499f);
                            await can.SetParamAsync("MOT_PWM_MIN", symMin, saveToFlash: true, 400);
                        }
                    }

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

                    // Keep matching PID, Speed Limit, and Thruster Config UI fields in sync
                    SyncSingleParamToLocalUi(name, res.Value);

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

        private void SyncSingleParamToLocalUi(string name, float value)
        {
            foreach (var pid in _allPidParams)
            {
                if (string.Equals(pid.Name, name, StringComparison.OrdinalIgnoreCase))
                {
                    pid.SetSyncedValue(value);
                    break;
                }
            }

            App.Instance?.ControlParameterHandlerViewModelGetter?.SyncParameterFromPixhawk(name, value);
        }

        private void CancelParamTransfer()
        {
            try
            {
                _paramTransferCts?.Cancel();
            }
            catch (ObjectDisposedException)
            {
                // Transfer already finished
            }
        }

        private void UpdateParamTransferProgress(string verb, int current, int total)
        {
            int pct = total > 0 ? Math.Clamp((int)Math.Round((current * 100.0) / total), 0, 100) : 0;
            ParamTransferCurrent = current;
            ParamTransferStatusText = $"{verb}... {current} / {total} ({pct}%)";
        }

        public async Task DownloadParamsFileAsync()
        {
            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance?.LogToControlBox("Cannot download parameters: USB-CAN adapter not connected.");
                return;
            }

            if (!ParamOp_Enabled)
                return;

            var catalog = PixhawkParamsFileHelper.LoadDefaultParameterCatalog();
            if (catalog.Count == 0)
            {
                MainWindowViewModel.Instance?.LogToControlBox("Cannot download parameters: embedded ArduSub parameter catalog is empty.");
                return;
            }

            var dialog = new SaveFileDialog
            {
                Title = "Save Pixhawk Parameters",
                Filter = "Pixhawk Parameter Files (*.params;*.param)|*.params;*.param|All Files (*.*)|*.*",
                DefaultExt = ".params",
                FileName = $"pixhawk_params_{DateTime.Now:yyyyMMdd_HHmmss}.params",
                AddExtension = true
            };
            string? initialDir = PixhawkParamsFileHelper.TryFindFirmwareDirectory();
            if (!string.IsNullOrEmpty(initialDir))
                dialog.InitialDirectory = initialDir;

            if (dialog.ShowDialog() != true)
                return;

            string filePath = dialog.FileName;
            string fileName = Path.GetFileName(filePath);

            ParamOp_Enabled = false;
            var cts = new CancellationTokenSource();
            _paramTransferCts = cts;
            CancelParamTransfer_Command.NotifyCanExecuteChanged();

            ParamTransferTotal = catalog.Count;
            UpdateParamTransferProgress("Downloading parameters", 0, catalog.Count);
            IsParamTransferProgressVisible = true;

            var sw = Stopwatch.StartNew();
            var downloaded = new List<PixhawkParamEntry>(catalog.Count);
            int notFoundCount = 0;
            int errorCount = 0;
            int consecutiveLinkErrors = 0;
            bool abortedOnLinkError = false;
            const int maxConsecutiveLinkErrors = 5;
            long lastUiUpdateMs = 0;

            MainWindowViewModel.Instance?.LogToControlBox($"Downloading Pixhawk parameters ({catalog.Count} known ArduSub parameters)...");

            try
            {
                for (int i = 0; i < catalog.Count; i++)
                {
                    cts.Token.ThrowIfCancellationRequested();

                    var item = catalog[i];
                    var res = await can.GetParamAsync(item.Name, 400, cts.Token);

                    if (res.Ok)
                    {
                        consecutiveLinkErrors = 0;
                        downloaded.Add(item with { Value = res.Value });
                    }
                    else if (res.Status == PixhawkParamStatus.NotFound)
                    {
                        consecutiveLinkErrors = 0;
                        notFoundCount++;
                    }
                    else
                    {
                        errorCount++;
                        consecutiveLinkErrors++;
                        if (res.Status == PixhawkParamStatus.NotConnected || consecutiveLinkErrors >= maxConsecutiveLinkErrors)
                        {
                            abortedOnLinkError = true;
                            break;
                        }
                    }

                    int done = i + 1;
                    long nowMs = sw.ElapsedMilliseconds;
                    if (done == catalog.Count || nowMs - lastUiUpdateMs >= 40)
                    {
                        lastUiUpdateMs = nowMs;
                        UpdateParamTransferProgress("Downloading parameters", done, catalog.Count);
                    }
                }

                sw.Stop();

                if (abortedOnLinkError)
                {
                    MainWindowViewModel.Instance?.LogToControlBox(
                        $"Parameter download aborted after {downloaded.Count}/{catalog.Count} parameters (CAN link lost or Pixhawk stopped responding).");
                    return;
                }

                if (downloaded.Count == 0)
                {
                    MainWindowViewModel.Instance?.LogToControlBox("Parameter download failed: no parameters were read from Pixhawk.");
                    return;
                }

                PixhawkParamsFileHelper.WriteFile(
                    filePath,
                    downloaded,
                    $"{downloaded.Count} parameters read from Pixhawk in {sw.Elapsed.TotalSeconds:0.1}s");

                var details = new List<string>();
                if (notFoundCount > 0)
                    details.Add($"{notFoundCount} not present on board");
                if (errorCount > 0)
                    details.Add($"{errorCount} read error(s)");

                string suffix = details.Count > 0 ? $" ({string.Join(", ", details)})" : string.Empty;
                MainWindowViewModel.Instance?.LogToControlBox(
                    $"Downloaded {downloaded.Count} parameters to '{fileName}' in {sw.Elapsed.TotalSeconds:0.1}s{suffix}.");
            }
            catch (OperationCanceledException)
            {
                MainWindowViewModel.Instance?.LogToControlBox(
                    $"Parameter download cancelled ({downloaded.Count}/{catalog.Count} read; no file written).");
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Download parameters error: {ex.Message}");
            }
            finally
            {
                IsParamTransferProgressVisible = false;
                _paramTransferCts = null;
                cts.Dispose();
                CancelParamTransfer_Command.NotifyCanExecuteChanged();
                ParamOp_Enabled = true;
            }
        }

        public async Task UploadParamsFileAsync()
        {
            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance?.LogToControlBox("Cannot upload parameters: USB-CAN adapter not connected.");
                return;
            }

            if (!ParamOp_Enabled)
                return;

            var dialog = new OpenFileDialog
            {
                Title = "Select Pixhawk Parameter File (.params)",
                Filter = "Pixhawk Parameter Files (*.params;*.param)|*.params;*.param|All Files (*.*)|*.*",
                CheckFileExists = true
            };
            string? initialDir = PixhawkParamsFileHelper.TryFindFirmwareDirectory();
            if (!string.IsNullOrEmpty(initialDir))
                dialog.InitialDirectory = initialDir;

            if (dialog.ShowDialog() != true)
                return;

            string filePath = dialog.FileName;
            string fileName = Path.GetFileName(filePath);

            PixhawkParamsParseResult parsed;
            try
            {
                parsed = PixhawkParamsFileHelper.ParseFile(filePath);
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Failed to read '{fileName}': {ex.Message}");
                return;
            }

            const int maxLoggedWarnings = 5;
            for (int i = 0; i < Math.Min(parsed.Warnings.Count, maxLoggedWarnings); i++)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"[{fileName}] {parsed.Warnings[i]}");
            }
            if (parsed.Warnings.Count > maxLoggedWarnings)
            {
                MainWindowViewModel.Instance?.LogToControlBox(
                    $"[{fileName}] ... and {parsed.Warnings.Count - maxLoggedWarnings} more parse warning(s).");
            }

            if (parsed.Entries.Count == 0)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"No valid parameters found in '{fileName}'.");
                return;
            }

            bool saveToFlash = ParamSaveToFlash;
            string modeText = saveToFlash ? "save to flash" : "RAM only";
            MainWindowViewModel.Instance?.LogToControlBox(
                $"Uploading {parsed.Entries.Count} parameter(s) from '{fileName}' ({modeText})...");
            if (IsArmed)
            {
                MainWindowViewModel.Instance?.LogToControlBox(
                    "Note: Pixhawk is ARMED — safety-protected parameters (motors, servos, frame, orientation) will require disarming.");
            }

            ParamOp_Enabled = false;
            var cts = new CancellationTokenSource();
            _paramTransferCts = cts;
            CancelParamTransfer_Command.NotifyCanExecuteChanged();

            ParamTransferTotal = parsed.Entries.Count;
            UpdateParamTransferProgress("Uploading parameters", 0, parsed.Entries.Count);
            IsParamTransferProgressVisible = true;

            var sw = Stopwatch.StartNew();
            int appliedCount = 0;
            int notFoundCount = 0;
            int disarmRequiredCount = 0;
            int failedCount = 0;
            int consecutiveLinkErrors = 0;
            bool abortedOnLinkError = false;
            const int maxConsecutiveLinkErrors = 5;
            long lastUiUpdateMs = 0;

            float? updatedMotPwmMin = null;
            float? updatedMotPwmMax = null;
            var issueSamples = new List<string>();
            const int maxIssueSamples = 6;

            try
            {
                for (int i = 0; i < parsed.Entries.Count; i++)
                {
                    cts.Token.ThrowIfCancellationRequested();

                    var entry = parsed.Entries[i];
                    var res = await can.SetParamAsync(entry.Name, entry.Value, saveToFlash, 500, cts.Token);

                    if (res.Ok)
                    {
                        consecutiveLinkErrors = 0;
                        appliedCount++;

                        SyncSingleParamToLocalUi(entry.Name, res.Value);

                        if (string.Equals(entry.Name, "MOT_PWM_MIN", StringComparison.OrdinalIgnoreCase))
                            updatedMotPwmMin = res.Value;
                        else if (string.Equals(entry.Name, "MOT_PWM_MAX", StringComparison.OrdinalIgnoreCase))
                            updatedMotPwmMax = res.Value;

                        if (string.Equals((ParamNameText ?? string.Empty).Trim(), entry.Name, StringComparison.OrdinalIgnoreCase))
                            ParamValueText = PidParameterItem.FormatFloat(res.Value);
                    }
                    else if (res.Status == PixhawkParamStatus.NotFound)
                    {
                        consecutiveLinkErrors = 0;
                        notFoundCount++;
                        if (issueSamples.Count < maxIssueSamples)
                            issueSamples.Add($"{entry.Name} (not found)");
                    }
                    else if (res.Status == PixhawkParamStatus.DisarmRequired)
                    {
                        consecutiveLinkErrors = 0;
                        disarmRequiredCount++;
                        if (issueSamples.Count < maxIssueSamples)
                            issueSamples.Add($"{entry.Name} (disarm required)");
                    }
                    else
                    {
                        failedCount++;
                        if (issueSamples.Count < maxIssueSamples)
                            issueSamples.Add($"{entry.Name} ({res.StatusMessage})");

                        if (res.Status == PixhawkParamStatus.Timeout || res.Status == PixhawkParamStatus.NotConnected)
                        {
                            consecutiveLinkErrors++;
                            if (res.Status == PixhawkParamStatus.NotConnected || consecutiveLinkErrors >= maxConsecutiveLinkErrors)
                            {
                                abortedOnLinkError = true;
                                break;
                            }
                        }
                        else
                        {
                            consecutiveLinkErrors = 0;
                        }
                    }

                    int done = i + 1;
                    long nowMs = sw.ElapsedMilliseconds;
                    if (done == parsed.Entries.Count || nowMs - lastUiUpdateMs >= 40)
                    {
                        lastUiUpdateMs = nowMs;
                        UpdateParamTransferProgress("Uploading parameters", done, parsed.Entries.Count);
                    }
                }

                // Keep Speed Limit slider in sync if MOT_PWM_MIN or MOT_PWM_MAX were modified by the file
                if (!abortedOnLinkError && (updatedMotPwmMin.HasValue || updatedMotPwmMax.HasValue))
                {
                    if (!updatedMotPwmMin.HasValue)
                    {
                        var minRes = await can.GetParamAsync("MOT_PWM_MIN", 400, cts.Token);
                        if (minRes.Ok) updatedMotPwmMin = minRes.Value;
                    }
                    if (!updatedMotPwmMax.HasValue)
                    {
                        var maxRes = await can.GetParamAsync("MOT_PWM_MAX", 400, cts.Token);
                        if (maxRes.Ok) updatedMotPwmMax = maxRes.Value;
                    }
                    if (updatedMotPwmMin.HasValue && updatedMotPwmMax.HasValue)
                    {
                        SyncSpeedLimitFromPixhawk(ComputeSpeedLimitPercent(updatedMotPwmMin.Value, updatedMotPwmMax.Value));
                    }
                }

                sw.Stop();

                if (abortedOnLinkError)
                {
                    MainWindowViewModel.Instance?.LogToControlBox(
                        $"Parameter upload aborted after {appliedCount}/{parsed.Entries.Count} applied (CAN link lost or Pixhawk stopped responding).");
                    return;
                }

                var issues = new List<string>();
                if (disarmRequiredCount > 0)
                    issues.Add($"{disarmRequiredCount} require disarm");
                if (notFoundCount > 0)
                    issues.Add($"{notFoundCount} not found");
                if (failedCount > 0)
                    issues.Add($"{failedCount} failed");

                string issueSuffix = issues.Count > 0 ? $" — skipped/failed: {string.Join(", ", issues)}" : string.Empty;
                MainWindowViewModel.Instance?.LogToControlBox(
                    $"Uploaded {appliedCount}/{parsed.Entries.Count} parameter(s) from '{fileName}' ({modeText}) in {sw.Elapsed.TotalSeconds:0.1}s{issueSuffix}.");

                if (issueSamples.Count > 0)
                {
                    int totalIssues = disarmRequiredCount + notFoundCount + failedCount;
                    string more = totalIssues > issueSamples.Count ? $", ... (+{totalIssues - issueSamples.Count} more)" : string.Empty;
                    MainWindowViewModel.Instance?.LogToControlBox($"Skipped/failed parameters: {string.Join(", ", issueSamples)}{more}.");
                }
            }
            catch (OperationCanceledException)
            {
                MainWindowViewModel.Instance?.LogToControlBox(
                    $"Parameter upload cancelled ({appliedCount}/{parsed.Entries.Count} already applied).");
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"Upload parameters error: {ex.Message}");
            }
            finally
            {
                IsParamTransferProgressVisible = false;
                _paramTransferCts = null;
                cts.Dispose();
                CancelParamTransfer_Command.NotifyCanExecuteChanged();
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
                        item.SetSyncedValue(res.Value);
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
                int changedCount = 0;
                int okCount = 0;
                for (int i = 0; i < _allPidParams.Length; i++)
                {
                    var item = _allPidParams[i];
                    if (item.MatchesSynced(parsedValues[i]))
                        continue;

                    changedCount++;
                    var res = await can.SetParamAsync(item.Name, parsedValues[i], saveToFlash: true, 400);
                    if (res.Ok)
                    {
                        item.SetSyncedValue(res.Value);
                        okCount++;
                    }
                }

                if (changedCount == 0)
                    MainWindowViewModel.Instance?.LogToControlBox("All PID parameters already match Pixhawk (nothing to write).");
                else if (okCount == changedCount)
                    MainWindowViewModel.Instance?.LogToControlBox($"Applied & saved {okCount} changed PID parameter(s) to Pixhawk.");
                else
                    MainWindowViewModel.Instance?.LogToControlBox($"PID apply incomplete ({okCount}/{changedCount} confirmed - check CAN link).");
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
