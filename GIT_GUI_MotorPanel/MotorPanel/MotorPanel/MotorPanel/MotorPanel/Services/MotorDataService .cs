using Com_ELF.Models;
using MotorPanel.MotorPanel.Services;
using System;
using System.Globalization;
using System.Threading;
using System.Threading.Tasks;

namespace Com_ELF.Services
{
    public sealed class MotorDataService : IDisposable
    {
        private readonly JLinkCommanderSettings _settings;
        private readonly MotorSymbolMap _symbolMap;
        private readonly TimeSpan _connectedInterval;
        private readonly TimeSpan _disconnectedInterval;

        private CancellationTokenSource? _cts;
        private Task? _workerTask;
        private readonly object _sync = new();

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

        public bool IsRunning => _workerTask != null && !_workerTask.IsCompleted;

        public MotorDataService(
            JLinkCommanderSettings settings,
            string elfPath,
            TimeSpan? connectedInterval = null,
            TimeSpan? disconnectedInterval = null)
        {
            _settings = settings ?? throw new ArgumentNullException(nameof(settings));
            _symbolMap = new MotorSymbolMap(elfPath);

            _connectedInterval = connectedInterval ?? TimeSpan.FromMilliseconds(5);
            _disconnectedInterval = disconnectedInterval ?? TimeSpan.FromMilliseconds(250);
        }

        public Task StartAsync()
        {
            if (IsRunning)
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

        public async Task WriteFloatAsync(string symbolName, float value)
        {
            if (!_symbolMap.TryGetSymbol(symbolName, out var symbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbolName}");

            var client = new JLinkCommanderClient(_settings);
            byte[] raw = ValueCodec.ParseValue(value.ToString(CultureInfo.InvariantCulture), WatchDataType.Float);
            await client.WriteScalarAsync(symbol.Address, raw);
        }

        public async Task WriteUInt8Async(string symbolName, byte value)
        {
            if (!_symbolMap.TryGetSymbol(symbolName, out var symbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbolName}");

            var client = new JLinkCommanderClient(_settings);
            byte[] raw = ValueCodec.ParseValue(value.ToString(CultureInfo.InvariantCulture), WatchDataType.UInt8);
            await client.WriteScalarAsync(symbol.Address, raw);
        }

        public async Task WriteUInt32Async(string symbolName, uint value)
        {
            if (!_symbolMap.TryGetSymbol(symbolName, out var symbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbolName}");

            var client = new JLinkCommanderClient(_settings);
            byte[] raw = ValueCodec.ParseValue(value.ToString(CultureInfo.InvariantCulture), WatchDataType.UInt32);
            await client.WriteScalarAsync(symbol.Address, raw);
        }

        private async Task RunAsync(CancellationToken token)
        {
            bool lastConnected = false;

            while (!token.IsCancellationRequested)
            {
                try
                {
                    var client = new JLinkCommanderClient(_settings);
                    byte[] block = await client.ReadMemoryAsync(_symbolMap.ReadBlockBaseAddress, _symbolMap.ReadBlockSize);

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

                    await Task.Delay(_connectedInterval, token);
                }
                catch (JLinkConnectionException ex)
                {
                    var snapshot = new MotorDataSnapshot
                    {
                        TimestampUtc = DateTime.UtcNow,
                        IsConnected = false,
                        StatusMessage = ex.Message
                    };

                    lock (_sync)
                    {
                        _latest = snapshot;
                    }

                    DataUpdated?.Invoke(this, snapshot);

                    if (lastConnected)
                    {
                        lastConnected = false;
                        ConnectionLost?.Invoke(this, ex.Message);
                    }

                    await Task.Delay(_disconnectedInterval, token);
                }
                catch (OperationCanceledException)
                {
                    throw;
                }
                catch (Exception ex)
                {
                    var snapshot = new MotorDataSnapshot
                    {
                        TimestampUtc = DateTime.UtcNow,
                        IsConnected = false,
                        StatusMessage = "Read error: " + ex.Message
                    };

                    lock (_sync)
                    {
                        _latest = snapshot;
                    }

                    DataUpdated?.Invoke(this, snapshot);
                    await Task.Delay(_disconnectedInterval, token);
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
                FocControllerType = ReadUInt32(block, "foc_controller_type"),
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

        public void Dispose()
        {
            _cts?.Cancel();
            _cts?.Dispose();
        }
    }
}