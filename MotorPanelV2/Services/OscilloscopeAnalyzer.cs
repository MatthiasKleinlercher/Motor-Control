using MotorPanelV2.Models;
using System;
using System.Collections.Generic;
using System.Linq;

namespace MotorPanelV2.Services
{
    public sealed class OscilloscopeAnalyzer
    {
        public PhaseMetrics Analyze(IReadOnlyList<double> voltage, IReadOnlyList<double> current)
        {
            int n = Math.Min(voltage.Count, current.Count);
            if (n == 0)
                return new PhaseMetrics();

            double vrms = Math.Sqrt(voltage.Take(n).Average(x => x * x));
            double irms = Math.Sqrt(current.Take(n).Average(x => x * x));

            double vpeak = voltage.Take(n).Select(Math.Abs).DefaultIfEmpty(0).Max();
            double ipeak = current.Take(n).Select(Math.Abs).DefaultIfEmpty(0).Max();

            double p = 0.0;
            for (int i = 0; i < n; i++)
                p += voltage[i] * current[i];
            p /= n;

            double s = vrms * irms;
            double q = Math.Sqrt(Math.Max(0.0, s * s - p * p));

            // Vereinfachte Oberwellenblindleistung:
            // Differenz zwischen Gesamtblindanteil und geschätztem Grundschwingungsanteil
            double distortionQ = 0.0;
            if (n >= 16)
            {
                double fundamentalV = EstimateFundamentalRms(voltage);
                double fundamentalI = EstimateFundamentalRms(current);
                double fundamentalS = fundamentalV * fundamentalI;
                distortionQ = Math.Sqrt(Math.Max(0.0, s * s - fundamentalS * fundamentalS));
            }

            return new PhaseMetrics
            {
                Vrms = vrms,
                Irms = irms,
                VPeak = vpeak,
                IPeak = ipeak,
                ActivePower = p,
                ReactivePower = q,
                ApparentPower = s,
                DistortionReactivePower = distortionQ
            };
        }

        private static double EstimateFundamentalRms(IReadOnlyList<double> samples)
        {
            int n = samples.Count;
            if (n < 8)
                return 0.0;

            // Einfache DFT für k=1
            double re = 0.0;
            double im = 0.0;
            for (int i = 0; i < n; i++)
            {
                double angle = 2.0 * Math.PI * i / n;
                re += samples[i] * Math.Cos(angle);
                im -= samples[i] * Math.Sin(angle);
            }

            double amplitude = 2.0 * Math.Sqrt(re * re + im * im) / n;
            return amplitude / Math.Sqrt(2.0);
        }
    }
}
