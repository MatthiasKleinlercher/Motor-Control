using Com_ELF.Models;
using Com_ELF.Services;
using System;
using System.Globalization;
using System.Threading;
using System.Threading.Tasks;

namespace MotorPanel.MotorPanel.Services
{
    public sealed class MotorDataService : IDisposable
    {
        private readonly JLinkCommanderSettings _settings;
        private readonly MotorSymbolMap _symbolMap;

        private CancellationTokenSource? _cts;
        private Task? _workerTask;
        private readonly object _sync = new();

        private readonly SemaphoreSlim _ioLock = new(1, 1);
        private readonly JLinkCommanderClient _client;

        private MotorDataSnapshot _latest = new()
        {
            IsConnected = false,
            StatusMessage = "Noch keine Daten gelesen."
        };

        public event EventHandler<MotorDataSnapshot>? DataUpdated;
        public event EventHandler<string>? ConnectionLost;
        public event EventHandler? ConnectionRestored;

        public MotorDataSnapshot Latest
        {
            get
            {
                lock (_sync)
                {
                    return _latest;
                }
            }
        }

        public MotorDataService(JLinkCommanderSettings settings, string elfPath)
        {
            _settings = settings ?? throw new ArgumentNullException(nameof(settings));
            _symbolMap = new MotorSymbolMap(elfPath);
            _client = new JLinkCommanderClient(_settings);
        }

        public Task StartAsync()
        {
            if (_workerTask != null && !_workerTask.IsCompleted)
                return Task.CompletedTask;

            _cts = new CancellationTokenSource();
            _workerTask = RunAsync(_cts.Token);
            return Task.CompletedTask;
        }

        public async Task StopAsync()
        {
            if (_cts == null)
                return;

            _cts.Cancel();

            if (_workerTask != null)
            {
                try
                {
                    await _workerTask;
                }
                catch (OperationCanceledException)
                {
                }
            }

            _cts.Dispose();
            _cts = null;
            _workerTask = null;
        }

        private async Task RunAsync(CancellationToken token)
        {
            bool lastConnected = false;

            while (!token.IsCancellationRequested)
            {
                try
                {
                    var client = new JLinkCommanderClient(_settings);

                    byte[] block;
                    await _ioLock.WaitAsync(token);
                    try
                    {
                        block = await _client.ReadMemoryAsync(_symbolMap.ReadBlockBaseAddress, _symbolMap.ReadBlockSize);
                    }
                    finally
                    {
                        _ioLock.Release();
                    }

                    var snapshot = CreateSnapshot(block, true, "Connected");

                    lock (_sync)
                    {
                        _latest = snapshot;
                    }

                    DataUpdated?.Invoke(this, snapshot);

                    if (!lastConnected)
                    {
                        lastConnected = true;
                        ConnectionRestored?.Invoke(this, EventArgs.Empty);
                    }

                    await Task.Delay(20, token);
                }
                catch (JLinkConnectionException ex)
                {
                    string message = ex.Message;

                    var snapshot = new MotorDataSnapshot
                    {
                        TimestampUtc = DateTime.UtcNow,
                        IsConnected = false,
                        StatusMessage = message
                    };

                    lock (_sync)
                    {
                        _latest = snapshot;
                    }

                    DataUpdated?.Invoke(this, snapshot);

                    bool wasConnected = lastConnected;
                    lastConnected = false;

                    if (wasConnected)
                    {
                        ConnectionLost?.Invoke(this, message);
                    }

                    await Task.Delay(250, token);
                }
                catch (OperationCanceledException)
                {
                    throw;
                }
                catch (Exception ex)
                {
                    string message = "Read error: " + ex.Message;

                    var snapshot = new MotorDataSnapshot
                    {
                        TimestampUtc = DateTime.UtcNow,
                        IsConnected = false,
                        StatusMessage = message
                    };

                    lock (_sync)
                    {
                        _latest = snapshot;
                    }

                    DataUpdated?.Invoke(this, snapshot);

                    bool wasConnected = lastConnected;
                    lastConnected = false;

                    if (wasConnected)
                    {
                        ConnectionLost?.Invoke(this, message);
                    }

                    await Task.Delay(250, token);
                }
            }
        }

        private MotorDataSnapshot CreateSnapshot(byte[] block, bool isConnected, string status)
        {
            return new MotorDataSnapshot
            {
                TimestampUtc = DateTime.UtcNow,
                IsConnected = isConnected,
                StatusMessage = status,

                WeRef = ReadFloat(block, "We_ref"),
                We = ReadFloat(block, "We"),
                IqRef = ReadFloat(block, "Iq_ref"),
                Iq = ReadFloat(block, "Iq"),
                Id = ReadFloat(block, "Id"),
                Vd = ReadFloat(block, "Vd"),
                Vq = ReadFloat(block, "Vq"),
                Duty = ReadFloat(block, "Duty"),
                PcbTemp = ReadFloat(block, "PCB_Temp"),
                BldcTemp = ReadFloat(block, "BLDC_Temp"),
                IBus = ReadFloat(block, "I_Bus"),
                VBus = ReadFloat(block, "V_Bus"),

                Enable = ReadUInt8(block, "Enable"),
                Start = ReadUInt8(block, "Start"),
                DirectionCw = ReadUInt8(block, "Direction_CW"),
                Foc = ReadUInt8(block, "FOC"),
                TorqueControlled = ReadUInt8(block, "Torque_Controlled"),
                Sensored = ReadUInt8(block, "Sensored"),

                SystemState = ReadUInt32(block, "system_state"),
                FocType = ReadUInt32(block, "foc_type"),
                FocControllerType = ReadUInt32(block, "foc_controller_type")
            };
        }

        private float ReadFloat(byte[] block, string name)
        {
            if (!_symbolMap.TryGetField(name, out var field))
                return 0f;

            if (field.Offset + 4 > block.Length)
                return 0f;

            return BitConverter.ToSingle(block, field.Offset);
        }

        private byte ReadUInt8(byte[] block, string name)
        {
            if (!_symbolMap.TryGetField(name, out var field))
                return 0;

            if (field.Offset + 1 > block.Length)
                return 0;

            return block[field.Offset];
        }

        private uint ReadUInt32(byte[] block, string name)
        {
            if (!_symbolMap.TryGetField(name, out var field))
                return 0;

            if (field.Offset + 4 > block.Length)
                return 0;

            return BitConverter.ToUInt32(block, field.Offset);
        }

        private async Task WriteFloatAsync(string symbolName, float value)
        {
            if (!_symbolMap.TryGetSymbol(symbolName, out var symbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbolName}");

            var client = new JLinkCommanderClient(_settings);
            byte[] raw = ValueCodec.ParseValue(value.ToString(CultureInfo.InvariantCulture), WatchDataType.Float);

            await _ioLock.WaitAsync();
            try
            {
                await _client.WriteScalarAsync(symbol.Address, raw);
            }
            finally
            {
                _ioLock.Release();
            }
        }

        private async Task WriteUInt8Async(string symbolName, byte value)
        {
            if (!_symbolMap.TryGetSymbol(symbolName, out var symbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbolName}");

            byte[] raw = ValueCodec.ParseValue(value.ToString(CultureInfo.InvariantCulture), WatchDataType.UInt8);

            await _ioLock.WaitAsync();
            try
            {
                await _client.WriteScalarAsync(symbol.Address, raw);
            }
            finally
            {
                _ioLock.Release();
            }
        }


        private async Task WriteUInt32Async(string symbolName, uint value)
        {
            if (!_symbolMap.TryGetSymbol(symbolName, out var symbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbolName}");

            var client = new JLinkCommanderClient(_settings);
            byte[] raw = ValueCodec.ParseValue(value.ToString(CultureInfo.InvariantCulture), WatchDataType.UInt32);

            await _ioLock.WaitAsync();
            try
            {
                await _client.WriteScalarAsync(symbol.Address, raw);
            }
            finally
            {
                _ioLock.Release();
            }
        }

        public Task SetEnableAsync(bool on) => WriteUInt8Async("Enable", on ? (byte)1 : (byte)0);
        public Task SetStartAsync(bool on) => WriteUInt8Async("Start", on ? (byte)1 : (byte)0);
        public Task SetDirectionAsync(bool cw) => WriteUInt8Async("Direction_CW", cw ? (byte)1 : (byte)0);
        public Task SetFocAsync(bool focOn) => WriteUInt8Async("FOC", focOn ? (byte)1 : (byte)0);
        public Task SetSpeedReferenceAsync(float speed) => WriteFloatAsync("We_ref", speed);
        public Task SetTorqueReferenceAsync(float iqRef) => WriteFloatAsync("Iq_ref", iqRef);
        public Task SetTorqueControlledAsync(bool torqueMode) => WriteUInt8Async("Torque_Controlled", torqueMode ? (byte)1 : (byte)0);
        public Task SetSensoredAsync(bool sensored) => WriteUInt8Async("Sensored", sensored ? (byte)1 : (byte)0);
        public Task SetFocControllerTypeAsync(uint value) => WriteUInt32Async("foc_controller_type", value);

        public void Dispose()
        {
            _cts?.Cancel();
            _cts?.Dispose();
        }
    }
}