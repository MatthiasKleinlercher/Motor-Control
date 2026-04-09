using Com_ELF.Models;
using Com_ELF.Services;
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

namespace MotorPanel.MotorPanel.Services
{
    public sealed class MotorSymbolMap
    {
        public sealed class FieldInfo
        {
            public required string Name { get; init; }
            public required WatchDataType DataType { get; init; }
            public required uint Address { get; init; }
            public required int Offset { get; init; }
            public required int ByteCount { get; init; }
        }

        private readonly Dictionary<string, ElfSymbol> _symbols;
        private readonly Dictionary<string, FieldInfo> _fields = new();

        public uint ReadBlockBaseAddress { get; private set; }
        public int ReadBlockSize { get; private set; }

        public MotorSymbolMap(string elfPath)
        {
            if (string.IsNullOrWhiteSpace(elfPath) || !File.Exists(elfPath))
                throw new FileNotFoundException("ELF file not found.", elfPath);

            _symbols = ElfSymbolReader.ReadObjectSymbols(elfPath)
                                      .GroupBy(s => s.Name)
                                      .Select(g => g.First())
                                      .ToDictionary(s => s.Name, s => s);

            BuildLayout();
        }

        public bool TryGetField(string name, out FieldInfo field) =>
            _fields.TryGetValue(name, out field!);

        public bool TryGetSymbol(string name, out ElfSymbol symbol) =>
            _symbols.TryGetValue(name, out symbol!);

        private void BuildLayout()
        {
            var definitions = new Dictionary<string, WatchDataType>
            {
                ["We_ref"] = WatchDataType.Float,
                ["We"] = WatchDataType.Float,
                ["Iq_ref"] = WatchDataType.Float,
                ["Iq"] = WatchDataType.Float,
                ["Id"] = WatchDataType.Float,
                ["Vd"] = WatchDataType.Float,
                ["Vq"] = WatchDataType.Float,
                ["Duty"] = WatchDataType.Float,
                ["PCB_Temp"] = WatchDataType.Float,
                ["BLDC_Temp"] = WatchDataType.Float,
                ["I_Bus"] = WatchDataType.Float,
                ["V_Bus"] = WatchDataType.Float,

                ["Enable"] = WatchDataType.UInt8,
                ["Start"] = WatchDataType.UInt8,
                ["Direction_CW"] = WatchDataType.UInt8,
                ["FOC"] = WatchDataType.UInt8,
                ["Torque_Controlled"] = WatchDataType.UInt8,
                ["Sensored"] = WatchDataType.UInt8,

                ["system_state"] = WatchDataType.UInt32,
                ["foc_type"] = WatchDataType.UInt32,
                ["foc_controller_type"] = WatchDataType.UInt32,
            };

            var present = new List<(string Name, ElfSymbol Symbol, WatchDataType Type, int ByteCount)>();

            foreach (var def in definitions)
            {
                if (_symbols.TryGetValue(def.Key, out var symbol))
                {
                    int byteCount = ValueCodec.GetByteCount(def.Value);
                    present.Add((def.Key, symbol, def.Value, byteCount));
                }
            }

            if (present.Count == 0)
                throw new InvalidOperationException("No expected GUI symbols found in ELF.");

            ReadBlockBaseAddress = present.Min(x => x.Symbol.Address);
            uint maxEnd = present.Max(x => x.Symbol.Address + (uint)x.ByteCount);
            ReadBlockSize = checked((int)(maxEnd - ReadBlockBaseAddress));

            foreach (var item in present)
            {
                _fields[item.Name] = new FieldInfo
                {
                    Name = item.Name,
                    DataType = item.Type,
                    Address = item.Symbol.Address,
                    Offset = checked((int)(item.Symbol.Address - ReadBlockBaseAddress)),
                    ByteCount = item.ByteCount
                };
            }
        }
    }
}
