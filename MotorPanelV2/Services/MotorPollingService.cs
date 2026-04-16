using MotorPanelV2.Models;
using System;
using System.Threading;
using System.Threading.Tasks;

namespace MotorPanelV2.Services
{
    public sealed class MotorPollingService : IDisposable
    {
        private readonly MotorGateway _gateway;
        private readonly OscilloscopeAnalyzer _analyzer = new();

        private OscilloscopeSnapshot _latestOscilloscopeSnapshot = new();
        private uint _lastScopeSequence = 0;

        private readonly CircularBuffer<double> _ua = new(2048);
        private readonly CircularBuffer<double> _ub = new(2048);
        private readonly CircularBuffer<double> _uc = new(2048);
        private readonly CircularBuffer<double> _ia = new(2048);
        private readonly CircularBuffer<double> _ib = new(2048);
        private readonly CircularBuffer<double> _ic = new(2048);

        private readonly object _sync = new();
        private CancellationTokenSource? _cts;
        private Task? _worker;

        public MotorSnapshot Latest { get; private set; } = new() { IsConnected = false, StatusMessage = "Noch keine Daten." };

        public event EventHandler<MotorSnapshot>? SnapshotUpdated;
        public event EventHandler<string>? ConnectionLost;
        public event EventHandler? ConnectionRestored;

        public MotorPollingService(JLinkCommanderSettings settings, string elfPath)
        {
            _gateway = new MotorGateway(settings, elfPath);
        }

        public Task StartAsync()
        {
            if (_worker != null && !_worker.IsCompleted)
                return Task.CompletedTask;

            _cts = new CancellationTokenSource();
            _worker = RunAsync(_cts.Token);
            return Task.CompletedTask;
        }

        public async Task StopAsync()
        {
            if (_cts == null)
                return;

            _cts.Cancel();

            if (_worker != null)
            {
                try { await _worker; }
                catch (OperationCanceledException) { }
            }

            _cts.Dispose();
            _cts = null;
            _worker = null;
        }

        private async Task RunAsync(CancellationToken token)
        {
            bool connected = false;

            while (!token.IsCancellationRequested)
            {
                try
                {
                    var snapshot = await _gateway.ReadSnapshotAsync(token);

                    var frame = await _gateway.TryReadOscilloscopeFrameAsync(_lastScopeSequence, token);
                    if (frame != null)
                    {
                        _lastScopeSequence = frame.Sequence;
                        _latestOscilloscopeSnapshot = BuildOscilloscopeSnapshot(frame);
                    }

                    lock (_sync)
                    {
                        Latest = snapshot;
                        _ua.Add(snapshot.Ua);
                        _ub.Add(snapshot.Ub);
                        _uc.Add(snapshot.Uc);
                        _ia.Add(snapshot.Ia);
                        _ib.Add(snapshot.Ib);
                        _ic.Add(snapshot.Ic);
                    }

                    SnapshotUpdated?.Invoke(this, snapshot);

                    if (!connected)
                    {
                        connected = true;
                        ConnectionRestored?.Invoke(this, EventArgs.Empty);
                    }

                    await Task.Delay(10, token);
                }
                catch (JLinkConnectionException ex)
                {
                    connected = false;
                    Latest = new MotorSnapshot
                    {
                        TimestampUtc = DateTime.UtcNow,
                        IsConnected = false,
                        StatusMessage = ex.Message
                    };

                    SnapshotUpdated?.Invoke(this, Latest);
                    ConnectionLost?.Invoke(this, ex.Message);
                    await Task.Delay(500, token);
                }
                catch (Exception ex)
                {
                    connected = false;
                    Latest = new MotorSnapshot
                    {
                        TimestampUtc = DateTime.UtcNow,
                        IsConnected = false,
                        StatusMessage = "Read error: " + ex.Message
                    };

                    SnapshotUpdated?.Invoke(this, Latest);
                    ConnectionLost?.Invoke(this, ex.Message);
                    await Task.Delay(500, token);
                }
            }
        }


        private OscilloscopeSnapshot BuildOscilloscopeSnapshot(OscilloscopeFrame frame)
        {
            var ua = Array.ConvertAll(frame.Va, x => (double)x);
            var ub = Array.ConvertAll(frame.Vb, x => (double)x);
            var uc = Array.ConvertAll(frame.Vc, x => (double)x);

            var ia = Array.ConvertAll(frame.Ia, x => (double)x);
            var ib = Array.ConvertAll(frame.Ib, x => (double)x);
            var ic = Array.ConvertAll(frame.Ic, x => (double)x);

            var phaseA = _analyzer.Analyze(ua, ia);
            var phaseB = _analyzer.Analyze(ub, ib);
            var phaseC = _analyzer.Analyze(uc, ic);

            return new OscilloscopeSnapshot
            {
                Ua = ua,
                Ub = ub,
                Uc = uc,
                Ia = ia,
                Ib = ib,
                Ic = ic,

                PhaseA = phaseA,
                PhaseB = phaseB,
                PhaseC = phaseC,

                TotalActivePower = phaseA.ActivePower + phaseB.ActivePower + phaseC.ActivePower,
                TotalReactivePower = phaseA.ReactivePower + phaseB.ReactivePower + phaseC.ReactivePower,
                TotalApparentPower = phaseA.ApparentPower + phaseB.ApparentPower + phaseC.ApparentPower,
                TotalDistortionReactivePower = phaseA.DistortionReactivePower + phaseB.DistortionReactivePower + phaseC.DistortionReactivePower,

                SamplesPerPeriod = frame.SampleCount
            };
        }

        public OscilloscopeSnapshot GetOscilloscopeSnapshot()
        {
            lock (_sync)
            {
                return _latestOscilloscopeSnapshot;
            }
        }

        public Task SetEnableAsync(bool on) => _gateway.SetEnableAsync(on);
        public Task SetStartAsync(bool on) => _gateway.SetStartAsync(on);
        public Task SetDirectionAsync(bool cw) => _gateway.SetDirectionAsync(cw);
        public Task SetFocAsync(bool on) => _gateway.SetFocAsync(on);
        public Task SetSpeedReferenceAsync(float value) => _gateway.SetSpeedReferenceAsync(value);
        public Task SetTorqueReferenceAsync(float value) => _gateway.SetTorqueReferenceAsync(value);
        public Task SetTorqueControlledAsync(bool on) => _gateway.SetTorqueControlledAsync(on);
        public Task SetSensoredAsync(bool on) => _gateway.SetSensoredAsync(on);
        public Task SetFocControllerTypeAsync(uint value) => _gateway.SetFocControllerTypeAsync(value);

        public void Dispose()
        {
            _cts?.Cancel();
            _cts?.Dispose();
        }
    }
}
