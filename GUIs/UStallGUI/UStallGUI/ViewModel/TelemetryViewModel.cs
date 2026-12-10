using GalaSoft.MvvmLight;
using GalaSoft.MvvmLight.Command;
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Threading;
using UStallGUI.Helpers;

namespace UStallGUI.ViewModel
{
    public class TelemetryViewModel : ObservableObject
    {
        public static TelemetryViewModel? Instance { get; private set; }

        private const byte ImuMaskAll = 7; // Attitude (1) | Gyro (2) | Accel (4); ID 185 Baro/Depth is broadcast directly by Jetson
        private const byte MaxRateHz = 50;
        private static readonly byte[] KeepAlivePayload = new byte[] { 2 }; // RX_HEALTH [2] refreshes bridge activity without echo

        private readonly UsbCANWrapper _can;
        private readonly object _dataLock = new();
        private readonly DispatcherTimer? _uiRefreshTimer;
        private readonly DispatcherTimer? _keepAliveTimer;
        private bool _attDirty;
        private bool _gyroDirty;
        private bool _accelDirty;
        private bool _baroDirty;

        private bool _isTabVisible;
        private bool _userPaused;
        private bool _isStreaming;
        private byte _selectedRateHz = 10;

        private bool _hasAttitude;
        private bool _ahrsHealthy;
        private double _rollDeg;
        private double _pitchDeg;
        private double _yawDeg;

        private bool _hasGyro;
        private double _gyroX;
        private double _gyroY;
        private double _gyroZ;

        private bool _hasAccel;
        private double _accelX;
        private double _accelY;
        private double _accelZ;

        private bool _hasBaro;
        private bool _baroHealthy;
        private bool _baroNearMaxRange;
        private double _depthMeters;
        private double _pressureMbar;
        private double _waterTempC;

        private long _frameCount;
        private string _lastUpdateText = "Waiting for Pixhawk...";

        public IReadOnlyList<byte> RateOptions { get; } = new byte[] { 5, 10, 15, 20, 25, 30, 40, 50 };

        public bool IsTabVisible => _isTabVisible;

        public bool IsStreaming
        {
            get => _isStreaming;
            private set
            {
                if (Set(ref _isStreaming, value))
                {
                    if (value)
                    {
                        _uiRefreshTimer?.Start();
                        _keepAliveTimer?.Start();
                    }
                    else
                    {
                        _uiRefreshTimer?.Stop();
                        _keepAliveTimer?.Stop();
                    }
                    RaisePropertyChanged(nameof(StreamButtonText));
                }
            }
        }

        public string StreamButtonText => IsStreaming ? "Stop Stream" : "Start Stream";

        public byte SelectedRateHz
        {
            get => _selectedRateHz;
            set
            {
                byte clamped = Math.Clamp(value, (byte)1, MaxRateHz);
                if (!Set(ref _selectedRateHz, clamped))
                    return;

                if (IsStreaming)
                {
                    _ = ApplyStreamConfigAsync(clamped, ImuMaskAll);
                }
            }
        }

        public bool HasAttitude { get { lock (_dataLock) return _hasAttitude; } }
        public bool AhrsHealthy { get { lock (_dataLock) return _ahrsHealthy; } }

        public string AhrsStatusText
        {
            get
            {
                lock (_dataLock)
                {
                    if (!_hasAttitude) return "NO DATA";
                    return _ahrsHealthy ? "AHRS HEALTHY" : "AHRS UNHEALTHY";
                }
            }
        }

        public string RollText { get { lock (_dataLock) return _hasAttitude ? FormatSigned(_rollDeg, "0.00", "°") : "--"; } }
        public string PitchText { get { lock (_dataLock) return _hasAttitude ? FormatSigned(_pitchDeg, "0.00", "°") : "--"; } }
        public string YawText { get { lock (_dataLock) return _hasAttitude ? FormatSigned(_yawDeg, "0.00", "°") : "--"; } }

        public string GyroXText { get { lock (_dataLock) return _hasGyro ? FormatSigned(_gyroX, "0.00", " °/s") : "--"; } }
        public string GyroYText { get { lock (_dataLock) return _hasGyro ? FormatSigned(_gyroY, "0.00", " °/s") : "--"; } }
        public string GyroZText { get { lock (_dataLock) return _hasGyro ? FormatSigned(_gyroZ, "0.00", " °/s") : "--"; } }

        public string AccelXText { get { lock (_dataLock) return _hasAccel ? FormatSigned(_accelX, "0.00", " m/s²") : "--"; } }
        public string AccelYText { get { lock (_dataLock) return _hasAccel ? FormatSigned(_accelY, "0.00", " m/s²") : "--"; } }
        public string AccelZText { get { lock (_dataLock) return _hasAccel ? FormatSigned(_accelZ, "0.00", " m/s²") : "--"; } }

        public string AccelNormText
        {
            get
            {
                lock (_dataLock)
                {
                    if (!_hasAccel) return "--";
                    double norm = Math.Sqrt(_accelX * _accelX + _accelY * _accelY + _accelZ * _accelZ);
                    double g = norm / 9.80665;
                    return $"{norm.ToString("0.00", CultureInfo.InvariantCulture)} m/s² ({g.ToString("0.00", CultureInfo.InvariantCulture)} g)";
                }
            }
        }

        public bool HasBaro { get { lock (_dataLock) return _hasBaro; } }
        public bool BaroHealthy { get { lock (_dataLock) return _baroHealthy; } }
        public bool BaroNearMaxRange { get { lock (_dataLock) return _baroNearMaxRange; } }

        public string BaroStatusText
        {
            get
            {
                lock (_dataLock)
                {
                    if (!_hasBaro) return "NO BARO DATA";
                    if (!_baroHealthy) return "DEPTH SENSOR UNHEALTHY";
                    return _baroNearMaxRange ? "NEAR 2 BAR LIMIT (~10 m)" : "DEPTH SENSOR OK";
                }
            }
        }

        public string DepthText { get { lock (_dataLock) return _hasBaro ? $"{_depthMeters.ToString("0.00", CultureInfo.InvariantCulture)} m" : "--"; } }
        public string PressureText { get { lock (_dataLock) return _hasBaro ? $"{_pressureMbar.ToString("0.0", CultureInfo.InvariantCulture)} mbar" : "--"; } }
        public string WaterTempText { get { lock (_dataLock) return _hasBaro ? $"{_waterTempC.ToString("0.00", CultureInfo.InvariantCulture)} °C" : "--"; } }

        public long FrameCount { get { lock (_dataLock) return _frameCount; } }
        public string LastUpdateText { get { lock (_dataLock) return _lastUpdateText; } }

        public RelayCommand ToggleStreamCommand { get; }

        public TelemetryViewModel(UsbCANWrapper can)
        {
            Instance = this;
            _can = can;

            _can.ImuAttitudeReceived += OnImuAttitudeReceived;
            _can.ImuGyroReceived += OnImuGyroReceived;
            _can.ImuAccelReceived += OnImuAccelReceived;
            _can.BaroDepthReceived += OnBaroDepthReceived;

            var dispatcher = Application.Current?.Dispatcher;
            if (dispatcher != null)
            {
                _uiRefreshTimer = new DispatcherTimer(
                    TimeSpan.FromMilliseconds(20),
                    DispatcherPriority.Background,
                    (_, _) => FlushPendingUiUpdates(),
                    dispatcher);

                // Keep Pixhawk's 15s IMU idle watchdog alive while viewing Telemetry disarmed with no controller active
                _keepAliveTimer = new DispatcherTimer(
                    TimeSpan.FromSeconds(5),
                    DispatcherPriority.Background,
                    (_, _) =>
                    {
                        if (_isStreaming && _isTabVisible && _can.IsOpen)
                        {
                            _can.SendFrame((ushort)SendAddressesControlUnit.Health, KeepAlivePayload);
                        }
                    },
                    dispatcher);
            }

            ToggleStreamCommand = new RelayCommand(() => _ = ToggleStreamAsync());
        }

        private static string FormatSigned(double value, string fmt, string unit)
        {
            string sign = value >= 0 ? "+" : string.Empty;
            return $"{sign}{value.ToString(fmt, CultureInfo.InvariantCulture)}{unit}";
        }

        private void FlushPendingUiUpdates()
        {
            bool att, gyro, accel, baro;
            lock (_dataLock)
            {
                att = _attDirty;
                gyro = _gyroDirty;
                accel = _accelDirty;
                baro = _baroDirty;
                _attDirty = false;
                _gyroDirty = false;
                _accelDirty = false;
                _baroDirty = false;
            }

            if (!att && !gyro && !accel && !baro)
                return;

            if (att)
            {
                RaisePropertyChanged(nameof(HasAttitude));
                RaisePropertyChanged(nameof(AhrsHealthy));
                RaisePropertyChanged(nameof(AhrsStatusText));
                RaisePropertyChanged(nameof(RollText));
                RaisePropertyChanged(nameof(PitchText));
                RaisePropertyChanged(nameof(YawText));
            }
            if (gyro)
            {
                RaisePropertyChanged(nameof(GyroXText));
                RaisePropertyChanged(nameof(GyroYText));
                RaisePropertyChanged(nameof(GyroZText));
            }
            if (accel)
            {
                RaisePropertyChanged(nameof(AccelXText));
                RaisePropertyChanged(nameof(AccelYText));
                RaisePropertyChanged(nameof(AccelZText));
                RaisePropertyChanged(nameof(AccelNormText));
            }
            if (baro)
            {
                RaisePropertyChanged(nameof(HasBaro));
                RaisePropertyChanged(nameof(BaroHealthy));
                RaisePropertyChanged(nameof(BaroNearMaxRange));
                RaisePropertyChanged(nameof(BaroStatusText));
                RaisePropertyChanged(nameof(DepthText));
                RaisePropertyChanged(nameof(PressureText));
                RaisePropertyChanged(nameof(WaterTempText));
            }
            RaisePropertyChanged(nameof(FrameCount));
            RaisePropertyChanged(nameof(LastUpdateText));
        }

        private void OnImuAttitudeReceived(ImuAttitudeSample sample)
        {
            lock (_dataLock)
            {
                _hasAttitude = true;
                _rollDeg = sample.RollDeg;
                _pitchDeg = sample.PitchDeg;
                _yawDeg = sample.YawDeg;
                _ahrsHealthy = sample.AhrsHealthy;
                _frameCount++;
                _lastUpdateText = DateTime.Now.ToString("HH:mm:ss.fff", CultureInfo.InvariantCulture);
                _attDirty = true;
            }
        }

        private void OnImuGyroReceived(ImuVectorSample sample)
        {
            lock (_dataLock)
            {
                _hasGyro = true;
                _gyroX = sample.X;
                _gyroY = sample.Y;
                _gyroZ = sample.Z;
                _frameCount++;
                _lastUpdateText = DateTime.Now.ToString("HH:mm:ss.fff", CultureInfo.InvariantCulture);
                _gyroDirty = true;
            }
        }

        private void OnImuAccelReceived(ImuVectorSample sample)
        {
            lock (_dataLock)
            {
                _hasAccel = true;
                _accelX = sample.X;
                _accelY = sample.Y;
                _accelZ = sample.Z;
                _frameCount++;
                _lastUpdateText = DateTime.Now.ToString("HH:mm:ss.fff", CultureInfo.InvariantCulture);
                _accelDirty = true;
            }
        }

        private void OnBaroDepthReceived(BaroDepthSample sample)
        {
            lock (_dataLock)
            {
                _hasBaro = true;
                _depthMeters = sample.DepthMeters;
                _pressureMbar = sample.PressureMbar;
                _waterTempC = sample.TemperatureC;
                _baroHealthy = sample.BaroHealthy;
                _baroNearMaxRange = sample.NearMaxRange;
                _frameCount++;
                _lastUpdateText = DateTime.Now.ToString("HH:mm:ss.fff", CultureInfo.InvariantCulture);
                _baroDirty = true;
            }
        }

        public void OnTabVisibilityChanged(bool isVisible)
        {
            _isTabVisible = isVisible;
            if (isVisible)
            {
                if (!_userPaused)
                {
                    IsStreaming = true;
                    _ = ApplyStreamConfigAsync(_selectedRateHz, ImuMaskAll);
                }
            }
            else
            {
                if (IsStreaming)
                {
                    IsStreaming = false;
                    if (_can.IsOpen)
                    {
                        _can.SendFrame((ushort)SendAddressesControlUnit.ImuConfig, new byte[] { 0, ImuMaskAll });
                    }
                }
            }
        }

        public void StopStreamImmediate()
        {
            // Keep _isTabVisible intact so SyncStreamIfOpenAsync() resumes automatically on reconnect
            IsStreaming = false;
            _uiRefreshTimer?.Stop();
            _keepAliveTimer?.Stop();
            if (_can.IsOpen)
            {
                _can.SendFrame((ushort)SendAddressesControlUnit.ImuConfig, new byte[] { 0, ImuMaskAll });
            }
        }

        public async Task SyncStreamIfOpenAsync()
        {
            if (_isTabVisible && !_userPaused)
            {
                IsStreaming = true;
                await ApplyStreamConfigAsync(_selectedRateHz, ImuMaskAll);
            }
        }

        private async Task ToggleStreamAsync()
        {
            if (IsStreaming)
            {
                _userPaused = true;
                IsStreaming = false;
                await ApplyStreamConfigAsync(0, ImuMaskAll);
            }
            else
            {
                _userPaused = false;
                IsStreaming = true;
                await ApplyStreamConfigAsync(_selectedRateHz, ImuMaskAll);
            }
        }

        private async Task ApplyStreamConfigAsync(byte rateHz, byte mask)
        {
            if (!_can.IsOpen)
                return;

            try
            {
                await _can.SendAndWaitForResponseAsync(
                    (ushort)SendAddressesControlUnit.ImuConfig,
                    (ushort)ReceiveAddressesControlUnit.ImuConfig,
                    new byte[] { rateHz, mask },
                    400);
            }
            catch (Exception ex)
            {
                MainWindowViewModel.Instance?.LogToControlBox($"IMU stream config error: {ex.Message}");
            }
        }
    }
}
