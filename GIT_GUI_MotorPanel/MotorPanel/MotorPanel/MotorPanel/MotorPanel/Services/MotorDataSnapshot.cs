using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace MotorPanel.MotorPanel.Services
{
    internal class MotorDataSnapshot
    {
        public DateTime TimestampUtc { get; init; } = DateTime.UtcNow;

        public float WeRef { get; init; }
        public float We { get; init; }
        public float IqRef { get; init; }
        public float Iq { get; init; }
        public float Id { get; init; }
        public float Vd { get; init; }
        public float Vq { get; init; }
        public float Duty { get; init; }
        public float PcbTemp { get; init; }
        public float BldcTemp { get; init; }
        public float IBus { get; init; }
        public float VBus { get; init; }

        public byte Enable { get; init; }
        public byte Start { get; init; }
        public byte DirectionCw { get; init; }
        public byte Foc { get; init; }
        public byte TorqueControlled { get; init; }
        public byte Sensored { get; init; }

        public uint SystemState { get; init; }
        public uint FocType { get; init; }
        public uint FocControllerType { get; init; }

        public bool IsConnected { get; init; }
        public string? StatusMessage { get; init; }
    }
}
