using MotorPanelV2.Models;
using MotorPanelV2.Services;
using System;
using System.Collections.ObjectModel;
using System.Threading.Tasks;

namespace MotorPanelV2.ViewModels
{
    public sealed class MotorPanelViewModel : ViewModelBase
    {
        private readonly MotorPollingService _service;

        private bool _showOverlay = true;
        private string _overlayText = "Verbinde zum Mikrocontroller...";
        private MotorSnapshot _snapshot = new();

        public bool ShowOverlay { get => _showOverlay; set => Set(ref _showOverlay, value); }
        public string OverlayText { get => _overlayText; set => Set(ref _overlayText, value); }

        public MotorSnapshot Snapshot
        {
            get => _snapshot;
            private set
            {
                _snapshot = value;
                Raise();
                Raise(nameof(We));
                Raise(nameof(WeRef));
                Raise(nameof(Iq));
                Raise(nameof(IqRef));
                Raise(nameof(Id));
                Raise(nameof(Vd));
                Raise(nameof(Vq));
                Raise(nameof(Duty));
                Raise(nameof(IBus));
                Raise(nameof(VBus));
                Raise(nameof(PcbTemp));
                Raise(nameof(BldcTemp));
                Raise(nameof(Start));
                Raise(nameof(DirectionCw));
            }
        }

        public float We => Snapshot.We;
        public float WeRef => Snapshot.WeRef;
        public float Iq => Snapshot.Iq;
        public float IqRef => Snapshot.IqRef;
        public float Id => Snapshot.Id;
        public float Vd => Snapshot.Vd;
        public float Vq => Snapshot.Vq;
        public float Duty => Snapshot.Duty;
        public float IBus => Snapshot.IBus;
        public float VBus => Snapshot.VBus;
        public float PcbTemp => Snapshot.PcbTemp;
        public float BldcTemp => Snapshot.BldcTemp;
        public bool Start => Snapshot.Start != 0;
        public bool DirectionCw => Snapshot.DirectionCw != 0;

        public ObservableCollection<ChartPoint> IdSeries { get; } = new();
        public ObservableCollection<ChartPoint> IqSeries { get; } = new();
        public ObservableCollection<ChartPoint> VdSeries { get; } = new();
        public ObservableCollection<ChartPoint> VqSeries { get; } = new();
        public ObservableCollection<ChartPoint> DutySeries { get; } = new();

        public MotorPanelViewModel(MotorPollingService service)
        {
            _service = service;
            _service.SnapshotUpdated += Service_SnapshotUpdated;
            _service.ConnectionLost += (_, msg) =>
            {
                OverlayText = msg;
                ShowOverlay = true;
            };
            _service.ConnectionRestored += (_, __) =>
            {
                OverlayText = "Verbunden";
                ShowOverlay = false;
            };
        }

        private void Service_SnapshotUpdated(object? sender, MotorSnapshot e)
        {
            Snapshot = e;
            ShowOverlay = !e.IsConnected;
            OverlayText = e.StatusMessage ?? "Keine Verbindung";
        }

        public Task StartServiceAsync() => _service.StartAsync();
        public Task StopServiceAsync() => _service.StopAsync();

        public Task SetEnableAsync(bool on) => _service.SetEnableAsync(on);
        public Task SetStartAsync(bool on) => _service.SetStartAsync(on);
        public Task SetDirectionAsync(bool cw) => _service.SetDirectionAsync(cw);
        public Task SetFocAsync(bool on) => _service.SetFocAsync(on);
        public Task SetSpeedReferenceAsync(float value) => _service.SetSpeedReferenceAsync(value);
        public Task SetTorqueReferenceAsync(float value) => _service.SetTorqueReferenceAsync(value);
        public Task SetTorqueControlledAsync(bool on) => _service.SetTorqueControlledAsync(on);
        public Task SetSensoredAsync(bool on) => _service.SetSensoredAsync(on);
        public Task SetFocControllerTypeAsync(uint value) => _service.SetFocControllerTypeAsync(value);

        public OscilloscopeSnapshot GetOscilloscopeSnapshot() => _service.GetOscilloscopeSnapshot();

        // Charts
        public void AddFocChartPoints(double timeSeconds)
        {
            AddPoint(IdSeries, timeSeconds, Snapshot.Id);
            AddPoint(IqSeries, timeSeconds, Snapshot.Iq);
            AddPoint(VdSeries, timeSeconds, Snapshot.Vd);
            AddPoint(VqSeries, timeSeconds, Snapshot.Vq);
        }

        public void AddBlockChartPoint(double timeSeconds)
        {
            AddPoint(DutySeries, timeSeconds, Snapshot.Duty);
        }

        public void TrimCharts(double windowSeconds)
        {
            TrimSeries(IdSeries, windowSeconds);
            TrimSeries(IqSeries, windowSeconds);
            TrimSeries(VdSeries, windowSeconds);
            TrimSeries(VqSeries, windowSeconds);
            TrimSeries(DutySeries, windowSeconds);
        }

        private static void AddPoint(ObservableCollection<ChartPoint> series, double timeSeconds, double value)
        {
            series.Add(new ChartPoint
            {
                X = timeSeconds,
                Y = value
            });
        }

        private static void TrimSeries(ObservableCollection<ChartPoint> series, double windowSeconds)
        {
            if (series.Count == 0)
                return;

            double maxX = series[^1].X;
            double minX = Math.Max(0.0, maxX - windowSeconds);

            while (series.Count > 0 && series[0].X < minX)
            {
                series.RemoveAt(0);
            }
        }
    }
}
