using System;
using System.Collections.Generic;
using System.Text;

namespace MotorPanelV2.Models
{
    public sealed class MotorSnapshot
    {
        public DateTime TimestampUtc { get; init; } = DateTime.UtcNow;
        public bool IsConnected { get; init; }
        public string? StatusMessage { get; init; }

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

        public float Ua { get; init; }
        public float Ub { get; init; }
        public float Uc { get; init; }

        public float Ia { get; init; }
        public float Ib { get; init; }
        public float Ic { get; init; }
    }
}
