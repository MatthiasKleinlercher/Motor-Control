using MotorPanelV2.Models;
using System.Collections.ObjectModel;
using System.Windows.Threading;

namespace MotorPanelV2.ViewModels
{
    public sealed class OscilloscopeViewModel : ViewModelBase
    {
        private readonly MotorPanelViewModel _motorVm;
        private readonly DispatcherTimer _timer = new();

        private OscilloscopeSnapshot _snapshot = new();
        public OscilloscopeSnapshot Snapshot
        {
            get => _snapshot;
            private set
            {
                _snapshot = value;
                Raise();
            }
        }

        public ObservableCollection<ChartPoint> UaSeries { get; } = new();
        public ObservableCollection<ChartPoint> UbSeries { get; } = new();
        public ObservableCollection<ChartPoint> UcSeries { get; } = new();

        public ObservableCollection<ChartPoint> IaSeries { get; } = new();
        public ObservableCollection<ChartPoint> IbSeries { get; } = new();
        public ObservableCollection<ChartPoint> IcSeries { get; } = new();

        public OscilloscopeViewModel(MotorPanelViewModel motorVm)
        {
            _motorVm = motorVm;
            _timer.Interval = System.TimeSpan.FromMilliseconds(100);
            _timer.Tick += (_, __) => RefreshSnapshot();
        }

        public void Start()
        {
            RefreshSnapshot();
            _timer.Start();
        }

        public void Stop() => _timer.Stop();

        private void RefreshSnapshot()
        {
            Snapshot = _motorVm.GetOscilloscopeSnapshot();

            UpdateSeries(UaSeries, Snapshot.Ua);
            UpdateSeries(UbSeries, Snapshot.Ub);
            UpdateSeries(UcSeries, Snapshot.Uc);

            UpdateSeries(IaSeries, Snapshot.Ia);
            UpdateSeries(IbSeries, Snapshot.Ib);
            UpdateSeries(IcSeries, Snapshot.Ic);
        }

        private static void UpdateSeries(
            ObservableCollection<ChartPoint> target,
            IReadOnlyList<double> source)
        {
            target.Clear();

            const double samplePeriodMs = 1000.0 / 25000.0;

            for (int i = 0; i < source.Count; i++)
            {
                target.Add(new ChartPoint
                {
                    X = i * samplePeriodMs,
                    Y = source[i]
                });
            }
        }
    }
}