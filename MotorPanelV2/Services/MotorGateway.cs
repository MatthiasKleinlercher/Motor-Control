using MotorPanelV2.Models;
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace MotorPanelV2.Services
{
    public sealed class MotorGateway
    {
        private readonly JLinkCommanderSettings _settings;
        private readonly JLinkCommanderClient _client;
        private readonly SemaphoreSlim _ioLock = new(1, 1);

        private readonly Dictionary<string, ElfSymbol> _symbols;
        private readonly Dictionary<string, (WatchDataType Type, uint Address)> _map = new();

        private readonly uint _readBase;
        private readonly int _readSize;

        public MotorGateway(JLinkCommanderSettings settings, string elfPath)
        {
            _settings = settings ?? throw new ArgumentNullException(nameof(settings));
            _client = new JLinkCommanderClient(_settings);

            if (string.IsNullOrWhiteSpace(elfPath) || !File.Exists(elfPath))
                throw new FileNotFoundException("ELF file not found.", elfPath);

            _symbols = ElfSymbolReader.ReadObjectSymbols(elfPath)
                                      .GroupBy(s => s.Name)
                                      .Select(g => g.First())
                                      .ToDictionary(s => s.Name, s => s);

            var defs = new Dictionary<string, WatchDataType>
            {
                [AppSymbols.WeRef] = WatchDataType.Float,
                [AppSymbols.We] = WatchDataType.Float,
                [AppSymbols.IqRef] = WatchDataType.Float,
                [AppSymbols.Iq] = WatchDataType.Float,
                [AppSymbols.Id] = WatchDataType.Float,
                [AppSymbols.Vd] = WatchDataType.Float,
                [AppSymbols.Vq] = WatchDataType.Float,
                [AppSymbols.Duty] = WatchDataType.Float,
                [AppSymbols.PcbTemp] = WatchDataType.Float,
                [AppSymbols.BldcTemp] = WatchDataType.Float,
                [AppSymbols.IBus] = WatchDataType.Float,
                [AppSymbols.VBus] = WatchDataType.Float,

                [AppSymbols.Enable] = WatchDataType.UInt8,
                [AppSymbols.Start] = WatchDataType.UInt8,
                [AppSymbols.DirectionCw] = WatchDataType.UInt8,
                [AppSymbols.Foc] = WatchDataType.UInt8,
                [AppSymbols.TorqueControlled] = WatchDataType.UInt8,
                [AppSymbols.Sensored] = WatchDataType.UInt8,

                [AppSymbols.SystemState] = WatchDataType.UInt32,
                [AppSymbols.FocType] = WatchDataType.UInt32,
                [AppSymbols.FocControllerType] = WatchDataType.UInt32,

                [AppSymbols.PhaseVoltageA] = WatchDataType.Float,
                [AppSymbols.PhaseVoltageB] = WatchDataType.Float,
                [AppSymbols.PhaseVoltageC] = WatchDataType.Float,
                [AppSymbols.PhaseCurrentA] = WatchDataType.Float,
                [AppSymbols.PhaseCurrentB] = WatchDataType.Float,
                [AppSymbols.PhaseCurrentC] = WatchDataType.Float
            };

            var present = new List<(string Name, uint Address, int Size)>();

            foreach (var def in defs)
            {
                if (_symbols.TryGetValue(def.Key, out var symbol))
                {
                    _map[def.Key] = (def.Value, symbol.Address);
                    present.Add((def.Key, symbol.Address, ValueCodec.GetByteCount(def.Value)));
                }
            }

            if (present.Count == 0)
                throw new InvalidOperationException("No expected symbols found in ELF.");

            _readBase = present.Min(x => x.Address);
            uint maxEnd = present.Max(x => x.Address + (uint)x.Size);
            _readSize = checked((int)(maxEnd - _readBase));
        }

        public async Task<MotorSnapshot> ReadSnapshotAsync(CancellationToken token)
        {
            await _ioLock.WaitAsync(token);
            try
            {
                byte[] block = await _client.ReadMemoryAsync(_readBase, _readSize);

                return new MotorSnapshot
                {
                    IsConnected = true,
                    StatusMessage = "Connected",

                    WeRef = ReadFloat(block, AppSymbols.WeRef) * (float)2.3873,
                    We = ReadFloat(block, AppSymbols.We) * (float)2.3873,
                    IqRef = ReadFloat(block, AppSymbols.IqRef),
                    Iq = ReadFloat(block, AppSymbols.Iq),
                    Id = ReadFloat(block, AppSymbols.Id),
                    Vd = ReadFloat(block, AppSymbols.Vd),
                    Vq = ReadFloat(block, AppSymbols.Vq),
                    Duty = ReadFloat(block, AppSymbols.Duty),
                    PcbTemp = ReadFloat(block, AppSymbols.PcbTemp),
                    BldcTemp = ReadFloat(block, AppSymbols.BldcTemp),
                    IBus = ReadFloat(block, AppSymbols.IBus),
                    VBus = ReadFloat(block, AppSymbols.VBus),

                    Enable = ReadByte(block, AppSymbols.Enable),
                    Start = ReadByte(block, AppSymbols.Start),
                    DirectionCw = ReadByte(block, AppSymbols.DirectionCw),
                    Foc = ReadByte(block, AppSymbols.Foc),
                    TorqueControlled = ReadByte(block, AppSymbols.TorqueControlled),
                    Sensored = ReadByte(block, AppSymbols.Sensored),

                    SystemState = ReadUInt32(block, AppSymbols.SystemState),
                    FocType = ReadUInt32(block, AppSymbols.FocType),
                    FocControllerType = ReadUInt32(block, AppSymbols.FocControllerType),

                    Ua = ReadFloat(block, AppSymbols.PhaseVoltageA),
                    Ub = ReadFloat(block, AppSymbols.PhaseVoltageB),
                    Uc = ReadFloat(block, AppSymbols.PhaseVoltageC),

                    Ia = ReadFloat(block, AppSymbols.PhaseCurrentA),
                    Ib = ReadFloat(block, AppSymbols.PhaseCurrentB),
                    Ic = ReadFloat(block, AppSymbols.PhaseCurrentC)
                };
            }
            finally
            {
                _ioLock.Release();
            }
        }

        public async Task<OscilloscopeFrame?> TryReadOscilloscopeFrameAsync(
            uint lastSequence,
            CancellationToken token)
        {
            uint ready = await ReadUInt32SymbolAsync(AppSymbols.ScopeReady, token);
            if (ready == 0)
                return null;

            uint sequence = await ReadUInt32SymbolAsync(AppSymbols.ScopeSequence, token);
            if (sequence == lastSequence)
                return null;

            uint sampleCountRaw = await ReadUInt32SymbolAsync(AppSymbols.ScopeSampleCount, token);
            uint targetSamplesRaw = await ReadUInt32SymbolAsync(AppSymbols.ScopeTargetSamples, token);
            float freqHz = await ReadFloatSymbolAsync(AppSymbols.ScopeFreqHz, token);

            int sampleCount = checked((int)sampleCountRaw);
            if (sampleCount <= 0)
                return null;

            float[] va = await ReadFloatArrayAsync(AppSymbols.ScopeVa, sampleCount, token);
            float[] vb = await ReadFloatArrayAsync(AppSymbols.ScopeVb, sampleCount, token);
            float[] vc = await ReadFloatArrayAsync(AppSymbols.ScopeVc, sampleCount, token);
            float[] ia = await ReadFloatArrayAsync(AppSymbols.ScopeIa, sampleCount, token);
            float[] ib = await ReadFloatArrayAsync(AppSymbols.ScopeIb, sampleCount, token);
            float[] ic = await ReadFloatArrayAsync(AppSymbols.ScopeIc, sampleCount, token);

            return new OscilloscopeFrame
            {
                Sequence = sequence,
                SampleCount = sampleCount,
                FrequencyHz = freqHz,
                Va = va,
                Vb = vb,
                Vc = vc,
                Ia = ia,
                Ib = ib,
                Ic = ic
            };
        }

        private async Task<uint> ReadUInt32SymbolAsync(string symbol, CancellationToken token)
        {
            if (!_symbols.TryGetValue(symbol, out var elfSymbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbol}");

            await _ioLock.WaitAsync(token);
            try
            {
                byte[] raw = await _client.ReadMemoryAsync(elfSymbol.Address, 4);
                return BitConverter.ToUInt32(raw, 0);
            }
            finally
            {
                _ioLock.Release();
            }
        }

        private async Task<float> ReadFloatSymbolAsync(string symbol, CancellationToken token)
        {
            if (!_symbols.TryGetValue(symbol, out var elfSymbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbol}");

            await _ioLock.WaitAsync(token);
            try
            {
                byte[] raw = await _client.ReadMemoryAsync(elfSymbol.Address, 4);
                return BitConverter.ToSingle(raw, 0);
            }
            finally
            {
                _ioLock.Release();
            }
        }

        private async Task<float[]> ReadFloatArrayAsync(string symbol, int count, CancellationToken token)
        {
            if (!_symbols.TryGetValue(symbol, out var elfSymbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbol}");

            int byteCount = checked(count * 4);
            float[] result = new float[count];

            await _ioLock.WaitAsync(token);
            try
            {
                byte[] raw = await _client.ReadMemoryAsync(elfSymbol.Address, byteCount);

                for (int i = 0; i < count; i++)
                {
                    result[i] = BitConverter.ToSingle(raw, i * 4);
                }
            }
            finally
            {
                _ioLock.Release();
            }

            return result;
        }

        public Task SetEnableAsync(bool on, CancellationToken token = default) =>
            WriteUInt8Async(AppSymbols.Enable, on ? (byte)1 : (byte)0, token);

        public Task SetStartAsync(bool on, CancellationToken token = default) =>
            WriteUInt8Async(AppSymbols.Start, on ? (byte)1 : (byte)0, token);

        public Task SetDirectionAsync(bool cw, CancellationToken token = default) =>
            WriteUInt8Async(AppSymbols.DirectionCw, cw ? (byte)1 : (byte)0, token);

        public Task SetFocAsync(bool focOn, CancellationToken token = default) =>
            WriteUInt8Async(AppSymbols.Foc, focOn ? (byte)1 : (byte)0, token);

        public Task SetSpeedReferenceAsync(float value, CancellationToken token = default) =>
            WriteFloatAsync(AppSymbols.WeRef, value, token);

        public Task SetTorqueReferenceAsync(float value, CancellationToken token = default) =>
            WriteFloatAsync(AppSymbols.IqRef, value, token);

        public Task SetTorqueControlledAsync(bool torqueMode, CancellationToken token = default) =>
            WriteUInt8Async(AppSymbols.TorqueControlled, torqueMode ? (byte)1 : (byte)0, token);

        public Task SetSensoredAsync(bool sensored, CancellationToken token = default) =>
            WriteUInt8Async(AppSymbols.Sensored, sensored ? (byte)1 : (byte)0, token);

        public Task SetFocControllerTypeAsync(uint value, CancellationToken token = default) =>
            WriteUInt32Async(AppSymbols.FocControllerType, value, token);

        private async Task WriteFloatAsync(string symbol, float value, CancellationToken token)
        {
            if (!_map.TryGetValue(symbol, out var entry))
                throw new InvalidOperationException($"ELF symbol not found: {symbol}");

            byte[] raw = ValueCodec.ParseValue(value.ToString(CultureInfo.InvariantCulture), WatchDataType.Float);

            await _ioLock.WaitAsync(token);
            try
            {
                await _client.WriteScalarAsync(entry.Address, raw);
            }
            finally
            {
                _ioLock.Release();
            }
        }

        private async Task WriteUInt8Async(string symbol, byte value, CancellationToken token)
        {
            if (!_map.TryGetValue(symbol, out var entry))
                throw new InvalidOperationException($"ELF symbol not found: {symbol}");

            byte[] raw = ValueCodec.ParseValue(value.ToString(CultureInfo.InvariantCulture), WatchDataType.UInt8);

            await _ioLock.WaitAsync(token);
            try
            {
                await _client.WriteScalarAsync(entry.Address, raw);
            }
            finally
            {
                _ioLock.Release();
            }
        }

        private async Task WriteUInt32Async(string symbol, uint value, CancellationToken token)
        {
            if (!_map.TryGetValue(symbol, out var entry))
                throw new InvalidOperationException($"ELF symbol not found: {symbol}");

            byte[] raw = ValueCodec.ParseValue(value.ToString(CultureInfo.InvariantCulture), WatchDataType.UInt32);

            await _ioLock.WaitAsync(token);
            try
            {
                await _client.WriteScalarAsync(entry.Address, raw);
            }
            finally
            {
                _ioLock.Release();
            }
        }

        private float ReadFloat(byte[] block, string symbol)
        {
            if (!_map.TryGetValue(symbol, out var entry))
                return 0f;

            int offset = checked((int)(entry.Address - _readBase));
            return offset + 4 <= block.Length ? BitConverter.ToSingle(block, offset) : 0f;
        }

        private byte ReadByte(byte[] block, string symbol)
        {
            if (!_map.TryGetValue(symbol, out var entry))
                return 0;

            int offset = checked((int)(entry.Address - _readBase));
            return offset + 1 <= block.Length ? block[offset] : (byte)0;
        }

        private uint ReadUInt32(byte[] block, string symbol)
        {
            if (!_map.TryGetValue(symbol, out var entry))
                return 0;

            int offset = checked((int)(entry.Address - _readBase));
            return offset + 4 <= block.Length ? BitConverter.ToUInt32(block, offset) : 0u;
        }
    }
}
