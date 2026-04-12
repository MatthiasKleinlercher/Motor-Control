using System;
using System.Collections.Generic;
using System.Text;

namespace MotorPanelV2.Models
{
    public sealed class PhaseMetrics
    {
        public double Vrms { get; init; }
        public double Irms { get; init; }
        public double VPeak { get; init; }
        public double IPeak { get; init; }

        public double ActivePower { get; init; }
        public double ReactivePower { get; init; }
        public double ApparentPower { get; init; }
        public double DistortionReactivePower { get; init; }
    }
}
