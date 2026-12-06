using System;
using System.Buffers.Binary;
using System.Collections.Generic;
using System.IO.Ports;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace UStallGUI.Helpers
{
    public readonly record struct ImuAttitudeSample(double RollDeg, double PitchDeg, double YawDeg, bool AhrsHealthy);
    public readonly record struct ImuVectorSample(double X, double Y, double Z);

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

    public class UsbCANWrapper
    {
        private const CanusbSpeed Speed = CanusbSpeed.CANUSB_SPEED_125000;
        private const int MaxParamNameLength = 16;
        private const int MaxRxBufferBytes = 4096;
        private static readonly byte[] HeartbeatAckPayload = new byte[] { 2 };

        private readonly object _txLock = new();
        private readonly object _rxLock = new();
        private readonly object _cbLock = new();
        private readonly SemaphoreSlim _paramLock = new(1, 1);
        private byte _paramSeq = 0;
        private readonly byte[] _rxBuf = new byte[MaxRxBufferBytes];
        private int _rxHead = 0;
        private int _rxTail = 0;
        private readonly Dictionary<ushort, Action<ushort, byte[]>> _callbacks = new();

        private SerialPort sp;
        private string comPort;

        public string ComPort => comPort;
        public bool DebugMode { get; set; } = false;
        public bool IsOpen => sp != null && sp.IsOpen;

        /// <summary>
        /// Fired when Pixhawk sends a 3-byte health/telemetry frame on ID 41: (isArmed, arduSubMode).
        /// </summary>
        public event Action<bool, byte>? TelemetryReceived;

        /// <summary>
        /// Fired when Pixhawk sends AHRS Attitude (ID 182), Gyro (ID 183), or Accel (ID 184) frames.
        /// </summary>
        public event Action<ImuAttitudeSample>? ImuAttitudeReceived;
        public event Action<ImuVectorSample>? ImuGyroReceived;
        public event Action<ImuVectorSample>? ImuAccelReceived;

        public UsbCANWrapper()
        {
            RegisterCallback((ushort)RecieveAddressesControlUnit.Health, OnHealthFrameReceived);
            RegisterCallback((ushort)RecieveAddressesControlUnit.ImuAttitude, OnImuAttitudeFrameReceived);
            RegisterCallback((ushort)RecieveAddressesControlUnit.ImuGyro, OnImuGyroFrameReceived);
            RegisterCallback((ushort)RecieveAddressesControlUnit.ImuAccel, OnImuAccelFrameReceived);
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

            // Payload [2, ...] indicates a Pixhawk-initiated periodic health ping -> reply with [2] on ID 40
            if (data[0] == 2 && IsOpen)
            {
                SendFrame((ushort)SendAddressesControlUnit.Health, HeartbeatAckPayload);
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

        public bool FindCanAdapter()
        {
            comPort = UsbCAN.FindComPortByName("USB-SERIAL CH340");
            if (string.IsNullOrEmpty(comPort))
            {
                Log("USB-SERIAL CH340 not found.");
                return false;
            }

            Log($"Using port: {comPort}");
            return true;
        }

        public bool ConnectToCanAdapter(bool force = false)
        {
            lock (_txLock)
            {
                if (sp != null && sp.IsOpen && !force)
                    return true;

                if (!FindCanAdapter())
                    return false;

                ClosePortLocked();

                sp = UsbCAN.AdapterInit(comPort);
                if (sp == null)
                {
                    Log("Failed to open serial port.");
                    return false;
                }

                lock (_rxLock)
                {
                    _rxHead = 0;
                    _rxTail = 0;
                }

                sp.DataReceived += SerialPortDataRecievedEventHandler;

                UsbCAN.CommandSettings(
                    sp,
                    Speed,
                    CanusbMode.CANUSB_MODE_NORMAL,
                    CanusbFrameType.CANUSB_FRAME_STANDARD
                );
                PrintSettings();
                return true;
            }
        }

        private void ClosePortLocked()
        {
            if (sp == null)
                return;

            try { sp.DataReceived -= SerialPortDataRecievedEventHandler; } catch { }
            try { UsbCAN.AdapterClose(sp); } catch (Exception ex) { Log("Error closing serial port: " + ex.Message); }
            try { sp.Dispose(); } catch { }
            sp = null;
        }

        public async Task<byte[]> SendAndWaitForResponseAsync(
            ushort sendId,
            ushort recvId,
            byte[]? payload = null,
            int timeoutMs = 400,
            Func<byte[], bool>? predicate = null)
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

                return await tcs.Task.WaitAsync(TimeSpan.FromMilliseconds(timeoutMs));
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
                (ushort)RecieveAddressesControlUnit.Health,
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
        public Task<PixhawkParamResult> GetParamAsync(string paramName, int timeoutMs = 400) =>
            ExecuteParamAsync(paramName, isSet: false, value: 0f, saveToFlash: false, timeoutMs);

        /// <summary>
        /// Writes any ArduSub parameter by name (1..16 ASCII chars) over the unified CAN parameter protocol (ID 120 -> 121)
        /// and returns whether it succeeded along with the confirmed live value from Pixhawk.
        /// </summary>
        public Task<PixhawkParamResult> SetParamAsync(string paramName, float value, bool saveToFlash = true, int timeoutMs = 400) =>
            ExecuteParamAsync(paramName, isSet: true, value, saveToFlash, timeoutMs);

        private async Task<PixhawkParamResult> ExecuteParamAsync(
            string paramName,
            bool isSet,
            float value,
            bool saveToFlash,
            int timeoutMs)
        {
            if (!IsOpen)
                return new PixhawkParamResult(false, 0f, PixhawkParamStatus.NotConnected);

            string normalized = (paramName ?? string.Empty).Trim().ToUpperInvariant();
            if (normalized.Length == 0 || normalized.Length > MaxParamNameLength)
                return new PixhawkParamResult(false, 0f, PixhawkParamStatus.InvalidValue);

            foreach (char c in normalized)
            {
                if (c < 0x20 || c > 0x7E)
                    return new PixhawkParamResult(false, 0f, PixhawkParamStatus.InvalidValue);
            }

            if (isSet && !float.IsFinite(value))
                return new PixhawkParamResult(false, 0f, PixhawkParamStatus.InvalidValue);

            byte[] nameBytes = Encoding.ASCII.GetBytes(normalized);

            await _paramLock.WaitAsync();
            try
            {
                const int maxAttempts = 2;
                PixhawkParamResult lastResult = new(false, 0f, PixhawkParamStatus.Timeout);

                for (int attempt = 0; attempt < maxAttempts; attempt++)
                {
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
                        (ushort)RecieveAddressesControlUnit.Param,
                        execFrame,
                        timeoutMs,
                        data => data.Length >= 6 && data[0] == seq);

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

                    // Retry once on transient bus drops (Timeout or Incomplete chunk transfer)
                    if (lastResult.Ok ||
                        (lastResult.Status != PixhawkParamStatus.Timeout && lastResult.Status != PixhawkParamStatus.Incomplete))
                    {
                        return lastResult;
                    }

                    if (attempt + 1 < maxAttempts)
                        await Task.Delay(20);
                }

                return lastResult;
            }
            finally
            {
                _paramLock.Release();
            }
        }

        private void SerialPortDataRecievedEventHandler(object sender, SerialDataReceivedEventArgs e)
        {
            try
            {
                var port = sp;
                if (port == null || !port.IsOpen)
                    return;

                int toRead = port.BytesToRead;
                if (toRead <= 0)
                    return;

                var tmp = new byte[toRead];
                int read = port.Read(tmp, 0, toRead);
                if (read <= 0)
                    return;

                List<(ushort rxId, byte[] data)>? frames = null;
                lock (_rxLock)
                {
                    AppendRxBytes(tmp, read);
                    ProcessRxBuffer(ref frames);
                }

                if (frames != null)
                {
                    foreach (var (rxId, data) in frames)
                    {
                        if (DebugMode &&
                            rxId != (ushort)RecieveAddressesControlUnit.ImuAttitude &&
                            rxId != (ushort)RecieveAddressesControlUnit.ImuGyro &&
                            rxId != (ushort)RecieveAddressesControlUnit.ImuAccel)
                        {
                            Log($"[{DateTime.Now:HH:mm:ss}] RX ID {rxId} Data: {BitConverter.ToString(data)}");
                        }
                        TriggerCallback(rxId, data);
                    }
                }
            }
            catch (Exception ex)
            {
                Log("SerialPortDataRecievedEventHandler error: " + ex.Message);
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

                frames ??= new List<(ushort rxId, byte[] data)>();
                frames.Add((rxId, data));
            }

            if (_rxHead == _rxTail)
            {
                _rxHead = 0;
                _rxTail = 0;
            }
        }

        ~UsbCANWrapper()
        {
            Close();
        }

        public bool RegisterCallback(ushort rxId, Action<ushort, byte[]> action)
        {
            if (action == null)
                return false;

            lock (_cbLock)
            {
                if (_callbacks.TryGetValue(rxId, out var existing) && existing != null)
                {
                    foreach (var del in existing.GetInvocationList())
                    {
                        if (del.Equals(action))
                            return false;
                    }
                    _callbacks[rxId] = existing + action;
                }
                else
                {
                    _callbacks[rxId] = action;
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
                if (!_callbacks.TryGetValue(rxId, out var existing) || existing == null)
                    return false;

                var updated = existing - action;
                if (updated == null)
                    _callbacks.Remove(rxId);
                else
                    _callbacks[rxId] = updated;
                return true;
            }
        }

        private void TriggerCallback(ushort rxId, byte[] data)
        {
            Action<ushort, byte[]>? handler;
            lock (_cbLock)
            {
                _callbacks.TryGetValue(rxId, out handler);
            }
            if (handler == null)
                return;

            foreach (Action<ushort, byte[]> sub in handler.GetInvocationList())
            {
                try
                {
                    sub(rxId, data);
                }
                catch (Exception ex)
                {
                    Log($"CAN callback error (ID {rxId}): {ex.Message}");
                }
            }
        }

        public bool SendFrame(ushort txId, byte[] data = null)
        {
            data ??= Array.Empty<byte>();
            byte idLsb = (byte)(txId & 0xFF);
            byte idMsb = (byte)((txId >> 8) & 0xFF);

            lock (_txLock)
            {
                if (sp == null || !sp.IsOpen)
                    return false;

                return UsbCAN.SendDataFrame(sp, CanusbFrameType.CANUSB_FRAME_STANDARD, idLsb, idMsb, data, data.Length) == 0;
            }
        }

        public bool Close()
        {
            lock (_txLock)
            {
                ClosePortLocked();
            }
            return true;
        }

        public void PrintSettings()
        {
            Console.WriteLine("=== USB CAN Adapter Settings ===");
            Console.WriteLine($"COM Port      : {comPort}");
            Console.WriteLine($"Is Open       : {sp?.IsOpen}");
            Console.WriteLine($"Baudrate      : {sp?.BaudRate}");
            Console.WriteLine($"Data Bits     : {sp?.DataBits}");
            Console.WriteLine($"Parity        : {sp?.Parity}");
            Console.WriteLine($"Stop Bits     : {sp?.StopBits}");
            Console.WriteLine($"Handshake     : {sp?.Handshake}");
            Console.WriteLine($"Debug Mode    : {DebugMode}");
            Console.WriteLine("================================");
        }
    }
}
