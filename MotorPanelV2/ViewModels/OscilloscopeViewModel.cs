using MotorPanelV2.Models;
using System.Windows.Threading;

namespace MotorPanelV2.ViewModels
{
    public sealed class OscilloscopeViewModel : ViewModelBase
    {
        private readonly MotorPanelViewModel _motorVm;
        private readonly DispatcherTimer _timer = new();

        private OscilloscopeSnapshot _snapshot = new();
        public OscilloscopeSnapshot Snapshot { get => _snapshot; private set { _snapshot = value; Raise(); } }

        public OscilloscopeViewModel(MotorPanelViewModel motorVm)
        {
            _motorVm = motorVm;
            _timer.Interval = System.TimeSpan.FromMilliseconds(100);
            _timer.Tick += (_, __) => Snapshot = _motorVm.GetOscilloscopeSnapshot();
        }

        public void Start() => _timer.Start();
        public void Stop() => _timer.Stop();
    }
}
