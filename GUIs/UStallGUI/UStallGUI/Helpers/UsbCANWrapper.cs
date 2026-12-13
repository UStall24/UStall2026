using System;
using System.Buffers;
using System.Buffers.Binary;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO.Ports;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace UStallGUI.Helpers
{
    public readonly record struct ImuAttitudeSample(double RollDeg, double PitchDeg, double YawDeg, bool AhrsHealthy);
    public readonly record struct ImuVectorSample(double X, double Y, double Z);
    public readonly record struct BaroDepthSample(double DepthMeters, double PressureMbar, double TemperatureC, bool BaroHealthy, bool NearMaxRange);

    public enum PixhawkParamStatus : byte
    {
        NotFound = 0,
        Ok = 1,
        InvalidValue = 2,
        WriteFailed = 3,
        DisarmRequired = 4,
        Incomplete = 5,
        Timeout = 254,
        NotConnected = 255
    }

    public readonly record struct PixhawkParamResult(bool Ok, float Value, PixhawkParamStatus Status)
    {
        public string StatusMessage => Status switch
        {
            PixhawkParamStatus.Ok => "OK",
            PixhawkParamStatus.NotFound => "parameter not found on Pixhawk",
            PixhawkParamStatus.InvalidValue => "invalid parameter name or float value",
            PixhawkParamStatus.WriteFailed => "Pixhawk rejected parameter write",
            PixhawkParamStatus.DisarmRequired => "disarm thrusters before changing this parameter",
            PixhawkParamStatus.Incomplete => "incomplete CAN parameter transfer",
            PixhawkParamStatus.Timeout => "timed out waiting for Pixhawk response",
            PixhawkParamStatus.NotConnected => "USB-CAN adapter not connected",
            _ => $"error code {(byte)Status}"
        };
    }

    public class UsbCANWrapper : IDisposable
    {
        private const CanusbSpeed Speed = CanusbSpeed.CANUSB_SPEED_125000;
        private const int MaxRxBufferBytes = 4096;
        // Waveshare USB-CAN-A (CH340 @ 2 Mbps UART -> 125 kbps CAN) has no UART flow control
        // and minimal internal TX buffering. A worst-case 8-byte 11-bit CAN frame takes ~1.1 ms
        // on a 125 kbps bus; pacing TX frames prevents adapter buffer overruns during
        // multi-frame bursts (such as chunked parameter transfers) and concurrent traffic.
        private const double MinTxFrameIntervalMs = 4.0;
        private static readonly long MinTxFrameIntervalTicks =
            (long)(Stopwatch.Frequency * (MinTxFrameIntervalMs / 1000.0));
        private static readonly byte[] HeartbeatAckPayload = new byte[] { 2 };

        private readonly object _connectLock = new();
        private readonly object _txLock = new();
        private readonly object _rxLock = new();
        private readonly object _cbLock = new();
        private readonly SemaphoreSlim _paramLock = new(1, 1);
        private byte _paramSeq = 0;
        private long _lastTxTimestamp = 0;

        // Reusable buffers to avoid per-frame GC churn on hot TX/RX paths
        private readonly byte[] _txFrameBuf = new byte[13];
        private readonly byte[] _rxBuf = new byte[MaxRxBufferBytes];
        private int _rxHead = 0;
        private int _rxTail = 0;
        private List<(ushort rxId, byte[] data)>? _spareRxFrames;

        // Copy-on-write callback arrays so TriggerCallback allocates nothing per frame
        private readonly Dictionary<ushort, Action<ushort, byte[]>[]> _callbacks = new();

        private volatile SerialPort? _sp;
        private volatile string? _comPort;

        public string? ComPort => _comPort;
        public bool DebugMode { get; set; } = false;
        public bool IsOpen => _sp is { IsOpen: true };

        /// <summary>
        /// Fired when Pixhawk sends a 3-byte health/telemetry frame on ID 41: (isArmed, arduSubMode).
        /// </summary>
        public event Action<bool, byte>? TelemetryReceived;

        /// <summary>
        /// Fired when Pixhawk sends AHRS Attitude (ID 182), Gyro (ID 183), Accel (ID 184), or Baro/Depth (ID 185) frames.
        /// </summary>
        public event Action<ImuAttitudeSample>? ImuAttitudeReceived;
        public event Action<ImuVectorSample>? ImuGyroReceived;
        public event Action<ImuVectorSample>? ImuAccelReceived;
        public event Action<BaroDepthSample>? BaroDepthReceived;

        public UsbCANWrapper(bool autoConnect = false)
        {
            RegisterCallback((ushort)ReceiveAddressesControlUnit.Health, OnHealthFrameReceived);
            RegisterCallback((ushort)ReceiveAddressesControlUnit.ImuAttitude, OnImuAttitudeFrameReceived);
            RegisterCallback((ushort)ReceiveAddressesControlUnit.ImuGyro, OnImuGyroFrameReceived);
            RegisterCallback((ushort)ReceiveAddressesControlUnit.ImuAccel, OnImuAccelFrameReceived);
            RegisterCallback((ushort)ReceiveAddressesControlUnit.BaroDepth, OnBaroDepthFrameReceived);
            if (autoConnect)
                ConnectToCanAdapter();
        }

        private void Log(string msg)
        {
            if (DebugMode)
                Console.WriteLine(msg);
        }

        private void OnHealthFrameReceived(ushort rxId, byte[] data)
        {
            if (data == null || data.Length == 0)
                return;

            // Bytes [1]=armed (0/1), [2]=ArduSub mode when 3-byte telemetry payload is present
            if (data.Length >= 3)
            {
                TelemetryReceived?.Invoke(data[1] == 1, data[2]);
            }

            // Payload [2, ...] indicates a Pixhawk-initiated periodic health ping -> reply with [2] on ID 40.
            // Dispatch off the SerialPort DataReceived thread so SendFrame never contends with Close().
            if (data[0] == 2 && IsOpen)
            {
                ThreadPool.QueueUserWorkItem(_ => SendFrame((ushort)SendAddressesControlUnit.Health, HeartbeatAckPayload));
            }
        }

        private void OnImuAttitudeFrameReceived(ushort rxId, byte[] data)
        {
            if (data == null || data.Length < 6)
                return;

            double rollDeg = BinaryPrimitives.ReadInt16LittleEndian(data.AsSpan(0, 2)) / 100.0;
            double pitchDeg = BinaryPrimitives.ReadInt16LittleEndian(data.AsSpan(2, 2)) / 100.0;
            double yawDeg = BinaryPrimitives.ReadInt16LittleEndian(data.AsSpan(4, 2)) / 100.0;
            bool healthy = data.Length >= 7 && (data[6] & 1) != 0;
            ImuAttitudeReceived?.Invoke(new ImuAttitudeSample(rollDeg, pitchDeg, yawDeg, healthy));
        }

        private static bool TryReadImuVector(byte[] data, out ImuVectorSample sample)
        {
            if (data == null || data.Length < 6)
            {
                sample = default;
                return false;
            }
            sample = new ImuVectorSample(
                BinaryPrimitives.ReadInt16LittleEndian(data.AsSpan(0, 2)) / 100.0,
                BinaryPrimitives.ReadInt16LittleEndian(data.AsSpan(2, 2)) / 100.0,
                BinaryPrimitives.ReadInt16LittleEndian(data.AsSpan(4, 2)) / 100.0);
            return true;
        }

        private void OnImuGyroFrameReceived(ushort rxId, byte[] data)
        {
            if (TryReadImuVector(data, out var sample))
                ImuGyroReceived?.Invoke(sample);
        }

        private void OnImuAccelFrameReceived(ushort rxId, byte[] data)
        {
            if (TryReadImuVector(data, out var sample))
                ImuAccelReceived?.Invoke(sample);
        }

        private void OnBaroDepthFrameReceived(ushort rxId, byte[] data)
        {
            if (data == null || data.Length < 6)
                return;

            double depthMeters = BinaryPrimitives.ReadInt16LittleEndian(data.AsSpan(0, 2)) / 100.0;
            double pressureMbar = BinaryPrimitives.ReadUInt16LittleEndian(data.AsSpan(2, 2)) / 10.0;
            double temperatureC = BinaryPrimitives.ReadInt16LittleEndian(data.AsSpan(4, 2)) / 100.0;
            byte status = data.Length >= 7 ? data[6] : (byte)0;
            bool healthy = (status & 1) != 0;
            bool nearMaxRange = (status & 2) != 0;
            BaroDepthReceived?.Invoke(new BaroDepthSample(depthMeters, pressureMbar, temperatureC, healthy, nearMaxRange));
        }

        public bool FindCanAdapter()
        {
            string? found = UsbCAN.FindComPortByName("USB-SERIAL CH340");
            _comPort = found;
            if (string.IsNullOrEmpty(found))
            {
                Log("USB-SERIAL CH340 not found.");
                return false;
            }

            Log($"Using port: {found}");
            return true;
        }

        public bool ConnectToCanAdapter(bool force = false)
        {
            // Serialize connect/disconnect transitions without holding _txLock during WMI or SerialPort.Close()
            lock (_connectLock)
            {
                if (!force && IsOpen)
                    return true;

                if (!FindCanAdapter() || string.IsNullOrEmpty(_comPort))
                    return false;

                string portName = _comPort;

                // Detach any existing port under _txLock, then close it outside _txLock to prevent DataReceived deadlocks
                SerialPort? oldPort;
                lock (_txLock)
                {
                    oldPort = _sp;
                    _sp = null;
                }
                ClosePort(oldPort);

                SerialPort? newPort = UsbCAN.AdapterInit(portName);
                if (newPort == null)
                {
                    Log("Failed to open serial port.");
                    return false;
                }

                lock (_rxLock)
                {
                    _rxHead = 0;
                    _rxTail = 0;
                }

                newPort.DataReceived += SerialPortDataReceivedEventHandler;

                lock (_txLock)
                {
                    _sp = newPort;
                    UsbCAN.CommandSettings(
                        newPort,
                        Speed,
                        CanusbMode.CANUSB_MODE_NORMAL,
                        CanusbFrameType.CANUSB_FRAME_STANDARD
                    );
                    _lastTxTimestamp = Stopwatch.GetTimestamp();
                }

                PrintSettings();
                return true;
            }
        }

        private void ClosePort(SerialPort? port)
        {
            if (port == null)
                return;

            try { port.DataReceived -= SerialPortDataReceivedEventHandler; } catch { }
            try { UsbCAN.AdapterClose(port); } catch (Exception ex) { Log("Error closing serial port: " + ex.Message); }
            try { port.Dispose(); } catch { }
        }

        public async Task<byte[]> SendAndWaitForResponseAsync(
            ushort sendId,
            ushort recvId,
            byte[]? payload = null,
            int timeoutMs = 400,
            Func<byte[], bool>? predicate = null,
            CancellationToken cancellationToken = default)
        {
            if (!IsOpen)
                return Array.Empty<byte>();

            var tcs = new TaskCompletionSource<byte[]>(TaskCreationOptions.RunContinuationsAsynchronously);
            void Handler(ushort id, byte[] data)
            {
                if (id != recvId)
                    return;

                var safeData = data ?? Array.Empty<byte>();
                if (predicate != null && !predicate(safeData))
                    return;

                tcs.TrySetResult(safeData);
            }

            RegisterCallback(recvId, Handler);
            try
            {
                if (!SendFrame(sendId, payload))
                    return Array.Empty<byte>();

                return await tcs.Task.WaitAsync(TimeSpan.FromMilliseconds(timeoutMs), cancellationToken);
            }
            catch (TimeoutException)
            {
                return Array.Empty<byte>();
            }
            finally
            {
                UnregisterCallback(recvId, Handler);
            }
        }

        /// <summary>
        /// Sends a Health request and waits up to <paramref name="timeoutMs"/> for the reply.
        /// </summary>
        public async Task<bool> TestConnectionAsync(int timeoutMs = 500)
        {
            var resp = await SendAndWaitForResponseAsync(
                (ushort)SendAddressesControlUnit.Health,
                (ushort)ReceiveAddressesControlUnit.Health,
                Array.Empty<byte>(),
                timeoutMs,
                data => data.Length > 0 && data[0] == 1);

            bool ok = resp.Length > 0;
            Log(ok ? "Health response received within timeout." : "Health response not received within timeout.");
            return ok;
        }

        /// <summary>
        /// Reads any ArduSub parameter by name (1..16 ASCII chars) over the unified CAN parameter protocol (ID 120 -> 121).
        /// </summary>
        public Task<PixhawkParamResult> GetParamAsync(string paramName, int timeoutMs = 400, CancellationToken cancellationToken = default) =>
            ExecuteParamAsync(paramName, isSet: false, value: 0f, saveToFlash: false, timeoutMs, cancellationToken);

        /// <summary>
        /// Writes any ArduSub parameter by name (1..16 ASCII chars) over the unified CAN parameter protocol (ID 120 -> 121)
        /// and returns whether it succeeded along with the confirmed live value from Pixhawk.
        /// </summary>
        public Task<PixhawkParamResult> SetParamAsync(string paramName, float value, bool saveToFlash = true, int timeoutMs = 400, CancellationToken cancellationToken = default) =>
            ExecuteParamAsync(paramName, isSet: true, value, saveToFlash, timeoutMs, cancellationToken);

        private Task<PixhawkParamResult> ExecuteParamAsync(
            string paramName,
            bool isSet,
            float value,
            bool saveToFlash,
            int timeoutMs,
            CancellationToken cancellationToken)
        {
            if (!IsOpen)
                return Task.FromResult(new PixhawkParamResult(false, 0f, PixhawkParamStatus.NotConnected));

            string normalized = (paramName ?? string.Empty).Trim().ToUpperInvariant();
            if (!PixhawkParamsFileHelper.IsValidParamName(normalized))
                return Task.FromResult(new PixhawkParamResult(false, 0f, PixhawkParamStatus.InvalidValue));

            if (isSet && !float.IsFinite(value))
                return Task.FromResult(new PixhawkParamResult(false, 0f, PixhawkParamStatus.InvalidValue));

            byte[] nameBytes = Encoding.ASCII.GetBytes(normalized);

            // Run off the caller's SynchronizationContext so TX pacing never blocks the WPF UI thread
            return Task.Run(
                () => ExecuteParamCoreAsync(nameBytes, isSet, value, saveToFlash, timeoutMs, cancellationToken),
                cancellationToken);
        }

        private async Task<PixhawkParamResult> ExecuteParamCoreAsync(
            byte[] nameBytes,
            bool isSet,
            float value,
            bool saveToFlash,
            int timeoutMs,
            CancellationToken cancellationToken)
        {
            await _paramLock.WaitAsync(cancellationToken).ConfigureAwait(false);
            try
            {
                const int maxAttempts = 3;
                PixhawkParamResult lastResult = new(false, 0f, PixhawkParamStatus.Timeout);

                for (int attempt = 0; attempt < maxAttempts; attempt++)
                {
                    cancellationToken.ThrowIfCancellationRequested();

                    if (!IsOpen)
                        return new PixhawkParamResult(false, 0f, PixhawkParamStatus.NotConnected);

                    byte seq = (byte)(_paramSeq++ & 0x0F);

                    // Send 1..3 name chunks (up to 7 ASCII bytes per CAN frame)
                    for (int offset = 0, chunkIdx = 0; offset < nameBytes.Length; offset += 7, chunkIdx++)
                    {
                        int len = Math.Min(7, nameBytes.Length - offset);
                        byte[] chunkFrame = new byte[1 + len];
                        chunkFrame[0] = (byte)((seq << 4) | chunkIdx);
                        Buffer.BlockCopy(nameBytes, offset, chunkFrame, 1, len);
                        if (!SendFrame((ushort)SendAddressesControlUnit.Param, chunkFrame))
                            return new PixhawkParamResult(false, 0f, PixhawkParamStatus.NotConnected);
                    }

                    // Send Execute frame (ftype = 3): GET = 2 B, SET = 7 B
                    byte[] execFrame;
                    if (isSet)
                    {
                        execFrame = new byte[7];
                        execFrame[0] = (byte)((seq << 4) | 0x03);
                        execFrame[1] = (byte)nameBytes.Length;
                        execFrame[2] = (byte)(saveToFlash ? 1 : 0);
                        BinaryPrimitives.WriteSingleLittleEndian(execFrame.AsSpan(3, 4), value);
                    }
                    else
                    {
                        execFrame = new byte[]
                        {
                            (byte)((seq << 4) | 0x03),
                            (byte)nameBytes.Length
                        };
                    }

                    byte[] resp = await SendAndWaitForResponseAsync(
                        (ushort)SendAddressesControlUnit.Param,
                        (ushort)ReceiveAddressesControlUnit.Param,
                        execFrame,
                        timeoutMs,
                        data => data.Length >= 6 && data[0] == seq,
                        cancellationToken).ConfigureAwait(false);

                    if (resp.Length < 6)
                    {
                        lastResult = new PixhawkParamResult(false, 0f, PixhawkParamStatus.Timeout);
                    }
                    else
                    {
                        var status = (PixhawkParamStatus)resp[1];
                        float confirmed = BinaryPrimitives.ReadSingleLittleEndian(resp.AsSpan(2, 4));
                        lastResult = new PixhawkParamResult(status == PixhawkParamStatus.Ok, confirmed, status);
                    }

                    // Retry on transient bus drops (Timeout or Incomplete chunk transfer)
                    if (lastResult.Ok ||
                        (lastResult.Status != PixhawkParamStatus.Timeout && lastResult.Status != PixhawkParamStatus.Incomplete))
                    {
                        return lastResult;
                    }

                    if (attempt + 1 < maxAttempts)
                        await Task.Delay(25, cancellationToken).ConfigureAwait(false);
                }

                return lastResult;
            }
            finally
            {
                _paramLock.Release();
            }
        }

        private void SerialPortDataReceivedEventHandler(object sender, SerialDataReceivedEventArgs e)
        {
            byte[]? rented = null;
            try
            {
                var port = _sp;
                if (port == null || !port.IsOpen)
                    return;

                int toRead = port.BytesToRead;
                if (toRead <= 0)
                    return;

                rented = ArrayPool<byte>.Shared.Rent(toRead);
                int read = port.Read(rented, 0, toRead);
                if (read <= 0)
                    return;

                List<(ushort rxId, byte[] data)>? frames = null;
                lock (_rxLock)
                {
                    AppendRxBytes(rented, read);
                    ProcessRxBuffer(ref frames);
                }

                if (frames != null)
                {
                    try
                    {
                        foreach (var (rxId, data) in frames)
                        {
                            if (DebugMode &&
                                rxId != (ushort)ReceiveAddressesControlUnit.ImuAttitude &&
                                rxId != (ushort)ReceiveAddressesControlUnit.ImuGyro &&
                                rxId != (ushort)ReceiveAddressesControlUnit.ImuAccel &&
                                rxId != (ushort)ReceiveAddressesControlUnit.BaroDepth)
                            {
                                Log($"[{DateTime.Now:HH:mm:ss}] RX ID {rxId} Data: {BitConverter.ToString(data)}");
                            }
                            TriggerCallback(rxId, data);
                        }
                    }
                    finally
                    {
                        frames.Clear();
                        Interlocked.Exchange(ref _spareRxFrames, frames);
                    }
                }
            }
            catch (Exception ex)
            {
                Log("SerialPortDataReceivedEventHandler error: " + ex.Message);
            }
            finally
            {
                if (rented != null)
                    ArrayPool<byte>.Shared.Return(rented);
            }
        }

        private void AppendRxBytes(byte[] src, int count)
        {
            if (count >= MaxRxBufferBytes)
            {
                Buffer.BlockCopy(src, count - MaxRxBufferBytes, _rxBuf, 0, MaxRxBufferBytes);
                _rxHead = 0;
                _rxTail = MaxRxBufferBytes;
                return;
            }

            if (_rxTail + count > MaxRxBufferBytes)
            {
                int unread = _rxTail - _rxHead;
                if (unread + count > MaxRxBufferBytes)
                {
                    // Drop oldest unread bytes to stay bounded
                    int keep = MaxRxBufferBytes - count;
                    Buffer.BlockCopy(_rxBuf, _rxTail - keep, _rxBuf, 0, keep);
                    _rxHead = 0;
                    _rxTail = keep;
                }
                else
                {
                    if (unread > 0)
                        Buffer.BlockCopy(_rxBuf, _rxHead, _rxBuf, 0, unread);
                    _rxHead = 0;
                    _rxTail = unread;
                }
            }

            Buffer.BlockCopy(src, 0, _rxBuf, _rxTail, count);
            _rxTail += count;
        }

        private void ProcessRxBuffer(ref List<(ushort rxId, byte[] data)>? frames)
        {
            while (_rxTail - _rxHead >= 5)
            {
                // Sync to 0xAA start byte
                if (_rxBuf[_rxHead] != 0xAA)
                {
                    _rxHead++;
                    continue;
                }

                byte header = _rxBuf[_rxHead + 1];
                int frameType = header >> 4;
                int dlc = header & 0x0F;
                int available = _rxTail - _rxHead;

                // Skip 29-bit extended CAN frames (0xE0..0xE8: AA + header + 4-byte ID + data(dlc) + 0x55)
                if (frameType == 0x0E && dlc <= 8)
                {
                    int extFrameLen = dlc + 7;
                    if (available < extFrameLen)
                        break;

                    if (_rxBuf[_rxHead + extFrameLen - 1] == 0x55)
                        _rxHead += extFrameLen;
                    else
                        _rxHead++;
                    continue;
                }

                // Check for standard CAN data frame: high nibble == 0xC and valid DLC (0..8)
                if (frameType != 0x0C || dlc > 8)
                {
                    _rxHead++;
                    continue;
                }

                int frameLen = dlc + 5; // AA + header + ID_L + ID_H + data(dlc) + 0x55
                if (available < frameLen)
                    break;

                if (_rxBuf[_rxHead + frameLen - 1] != 0x55)
                {
                    _rxHead++;
                    continue;
                }

                ushort rxId = (ushort)((_rxBuf[_rxHead + 3] << 8) | _rxBuf[_rxHead + 2]);
                var data = dlc > 0 ? new byte[dlc] : Array.Empty<byte>();
                if (dlc > 0)
                    Buffer.BlockCopy(_rxBuf, _rxHead + 4, data, 0, dlc);

                _rxHead += frameLen;

                frames ??= Interlocked.Exchange(ref _spareRxFrames, null) ?? new List<(ushort rxId, byte[] data)>(16);
                frames.Add((rxId, data));
            }

            if (_rxHead == _rxTail)
            {
                _rxHead = 0;
                _rxTail = 0;
            }
        }

        public void Dispose()
        {
            Close();
            _paramLock.Dispose();
            GC.SuppressFinalize(this);
        }

        public bool RegisterCallback(ushort rxId, Action<ushort, byte[]> action)
        {
            if (action == null)
                return false;

            lock (_cbLock)
            {
                if (_callbacks.TryGetValue(rxId, out var existing))
                {
                    if (Array.IndexOf(existing, action) >= 0)
                        return false;

                    var updated = new Action<ushort, byte[]>[existing.Length + 1];
                    Array.Copy(existing, updated, existing.Length);
                    updated[^1] = action;
                    _callbacks[rxId] = updated;
                }
                else
                {
                    _callbacks[rxId] = new[] { action };
                }
                return true;
            }
        }

        public bool UnregisterCallback(ushort rxId, Action<ushort, byte[]> action)
        {
            if (action == null)
                return false;

            lock (_cbLock)
            {
                if (!_callbacks.TryGetValue(rxId, out var existing))
                    return false;

                int idx = Array.IndexOf(existing, action);
                if (idx < 0)
                    return false;

                if (existing.Length == 1)
                {
                    _callbacks.Remove(rxId);
                }
                else
                {
                    var updated = new Action<ushort, byte[]>[existing.Length - 1];
                    if (idx > 0)
                        Array.Copy(existing, 0, updated, 0, idx);
                    if (idx < existing.Length - 1)
                        Array.Copy(existing, idx + 1, updated, idx, existing.Length - idx - 1);
                    _callbacks[rxId] = updated;
                }
                return true;
            }
        }

        private void TriggerCallback(ushort rxId, byte[] data)
        {
            Action<ushort, byte[]>[]? snapshot;
            lock (_cbLock)
            {
                _callbacks.TryGetValue(rxId, out snapshot);
            }
            if (snapshot == null)
                return;

            for (int i = 0; i < snapshot.Length; i++)
            {
                try
                {
                    snapshot[i](rxId, data);
                }
                catch (Exception ex)
                {
                    Log($"CAN callback error (ID {rxId}): {ex.Message}");
                }
            }
        }

        private void WaitForTxPacing()
        {
            long last = _lastTxTimestamp;
            if (last == 0)
                return;

            long target = last + MinTxFrameIntervalTicks;
            if (Stopwatch.GetTimestamp() >= target)
                return;

            var spinner = new SpinWait();
            while (Stopwatch.GetTimestamp() < target)
            {
                spinner.SpinOnce();
            }
        }

        public bool SendFrame(ushort txId, byte[]? data = null)
        {
            data ??= Array.Empty<byte>();
            byte idLsb = (byte)(txId & 0xFF);
            byte idMsb = (byte)((txId >> 8) & 0xFF);

            lock (_txLock)
            {
                var port = _sp;
                if (port == null || !port.IsOpen)
                    return false;

                WaitForTxPacing();
                bool ok = UsbCAN.SendDataFrame(port, CanusbFrameType.CANUSB_FRAME_STANDARD, idLsb, idMsb, data, data.Length, _txFrameBuf) == 0;
                if (ok)
                    _lastTxTimestamp = Stopwatch.GetTimestamp();
                return ok;
            }
        }

        public bool Close()
        {
            lock (_connectLock)
            {
                SerialPort? oldPort;
                lock (_txLock)
                {
                    oldPort = _sp;
                    _sp = null;
                }
                ClosePort(oldPort);
            }
            return true;
        }

        public void PrintSettings()
        {
            var port = _sp;
            Console.WriteLine("=== USB CAN Adapter Settings ===");
            Console.WriteLine($"COM Port      : {_comPort}");
            Console.WriteLine($"Is Open       : {port?.IsOpen}");
            Console.WriteLine($"Baudrate      : {port?.BaudRate}");
            Console.WriteLine($"Data Bits     : {port?.DataBits}");
            Console.WriteLine($"Parity        : {port?.Parity}");
            Console.WriteLine($"Stop Bits     : {port?.StopBits}");
            Console.WriteLine($"Handshake     : {port?.Handshake}");
            Console.WriteLine($"Debug Mode    : {DebugMode}");
            Console.WriteLine("================================");
        }
    }
}
