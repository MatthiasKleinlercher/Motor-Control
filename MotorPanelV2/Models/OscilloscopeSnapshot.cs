using System;
using System.Collections.Generic;
using System.Text;

namespace MotorPanelV2.Models
{
    public sealed class OscilloscopeSnapshot
    {
        public IReadOnlyList<double> Ua { get; init; } = new List<double>();
        public IReadOnlyList<double> Ub { get; init; } = new List<double>();
        public IReadOnlyList<double> Uc { get; init; } = new List<double>();

        public IReadOnlyList<double> Ia { get; init; } = new List<double>();
        public IReadOnlyList<double> Ib { get; init; } = new List<double>();
        public IReadOnlyList<double> Ic { get; init; } = new List<double>();

        public PhaseMetrics PhaseA { get; init; } = new();
        public PhaseMetrics PhaseB { get; init; } = new();
        public PhaseMetrics PhaseC { get; init; } = new();
    }
}
