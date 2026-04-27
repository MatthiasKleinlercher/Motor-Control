using MotorPanelV2.Services;
using MotorPanelV2.ViewModels;
using System;
using System.ComponentModel;
using System.Globalization;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Threading;

namespace MotorPanelV2.Views
{
    /// <summary>
    /// Interaction logic for MotorPanelFOC.xaml
    /// </summary>
    public partial class MotorPanelFOC : Window
    {
        private double _chartWindowSeconds = 10.0;

        private readonly MotorPanelViewModel _vm;
        private readonly DispatcherTimer _uiTimer = new();
        private readonly System.Diagnostics.Stopwatch _sw = new();

        private uint? _lastSystemState;
        private uint? _lastFocType;
        private uint? _lastFocControllerType;

        private const int NeedleAverageWindow = 50;

        private readonly Queue<double> _speedValues = new();
        private readonly Queue<double> _torqueValues = new();
        private readonly Queue<double> _ibusValues = new();

        private double _speedSum = 0.0;
        private double _torqueSum = 0.0;
        private double _ibusSum = 0.0;

        public MotorPanelFOC(MotorPollingService service)
        {
            InitializeComponent();
            _vm = new MotorPanelViewModel(service);
            DataContext = _vm;

            _uiTimer.Interval = TimeSpan.FromMilliseconds(40);
            _uiTimer.Tick += UiTimer_Tick;
            Closing += MotorPanelFOC_Closing;
        }

        public async Task InitializeAsync()
        {
            ShowConnectionOverlay("Verbinde zum Mikrocontroller...");
            await _vm.StartServiceAsync();
            _sw.Start();
            _uiTimer.Start();

            try
            {
                await _vm.SetEnableAsync(true);
                await _vm.SetFocAsync(true);
            }
            catch (Exception ex)
            {
                ShowConnectionOverlay(ex.Message);
            }
        }

        private async void Window_Loaded(object sender, RoutedEventArgs e)
        {
            await InitializeAsync();
        }

        private void UiTimer_Tick(object? sender, EventArgs e)
        {
            if (_vm.ShowOverlay)
            {
                ShowConnectionOverlay(_vm.OverlayText);
                return;
            }

            HideConnectionOverlay();

            PointerSpeed.Value = _vm.WeRef;
            PointerTorque.Value = _vm.IqRef;
            NeedleVBus.Value = _vm.VBus;
            PointerPCBTemp.Value = _vm.PcbTemp;
            BarPCBTemp.Value = _vm.PcbTemp;
            PointerWindingTemp.Value = _vm.BldcTemp;
            BarWindingTemp.Value = _vm.BldcTemp;

            double avgSpeed = UpdateMovingAverage(_speedValues, ref _speedSum, _vm.We, NeedleAverageWindow);
            double avgTorque = UpdateMovingAverage(_torqueValues, ref _torqueSum, _vm.Iq, NeedleAverageWindow);
            double avgIBus = UpdateMovingAverage(_ibusValues, ref _ibusSum, _vm.IBus, NeedleAverageWindow);

            NeedleSpeed.Value = avgSpeed;
            NeedleTorque.Value = avgTorque;
            NeedleIBus.Value = avgIBus;

            double t = _sw.Elapsed.TotalSeconds;

            _vm.AddFocChartPoints(t);
            _vm.TrimCharts(_chartWindowSeconds);

            CurrentChart.InvalidateVisual();
            VoltageChart.InvalidateVisual();

            ApplySystemState(_vm.Snapshot.SystemState);
            ApplyFocType(_vm.Snapshot.FocType);
            ApplyFocControllerType(_vm.Snapshot.FocControllerType);
        }

        private static double UpdateMovingAverage(Queue<double> values, ref double sum, double newValue, int windowSize)
        {
            values.Enqueue(newValue);
            sum += newValue;

            if (values.Count > windowSize)
            {
                sum -= values.Dequeue();
            }

            return sum / values.Count;
        }

        private async void BtnApplyTarget_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                if (float.TryParse(txtbTargetSpeed.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var speed))
                {
                    await _vm.SetSpeedReferenceAsync(speed);
                }

                if (float.TryParse(txtbTargetIq.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var iq))
                    await _vm.SetTorqueReferenceAsync(iq);

                LogEvent($"target speed written = {speed}");
                LogEvent($"target torque written = {iq}");
            }
            catch (Exception ex)
            {
                ShowConnectionOverlay(ex.Message);
            }
        }

        private void txtbTargetSpeed_TextChanged(object sender, TextChangedEventArgs e)
        {
            if (string.IsNullOrWhiteSpace(txtbTargetSpeed.Text))
                return;

            if (double.TryParse(txtbTargetSpeed.Text, out double speed))
                PointerSpeed.Value = speed / 2.3873;
        }

        private void txtbTargetIq_TextChanged(object sender, TextChangedEventArgs e)
        {
            if (string.IsNullOrWhiteSpace(txtbTargetIq.Text))
                return;

            if (double.TryParse(txtbTargetIq.Text, out double iq))
                PointerTorque.Value = iq;
        }

        private void sldChartWindow_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            _chartWindowSeconds = Math.Round(e.NewValue, 2);

            if (TxtChartWindowValue != null)
                TxtChartWindowValue.Text = $"{_chartWindowSeconds:F2} s";
        }

        private void help_Click(object sender, RoutedEventArgs e)
        {
            MessageBox.Show("Controls read and write directly through J-Link and ELF symbols.",
                            "Help",
                            MessageBoxButton.OK,
                            MessageBoxImage.Information);
        }


        private async void SwitchStartStop_Click(object sender, RoutedEventArgs e)
        {
            bool on = SwitchStartStop.IsChecked == true;
            await _vm.SetStartAsync(on);
            LogEvent(on ? "Start = 1" : "Start = 0");
        }

        private async void SwitchDirection_Click(object sender, RoutedEventArgs e)
        {
            bool cw = SwitchDirection.IsChecked == true;
            await _vm.SetDirectionAsync(cw);
            LogEvent(cw ? "Direction_CW = 1" : "Direction_CW = 0");
        }

        private async void SwitchControlMode_Click(object sender, RoutedEventArgs e)
        {
            bool torqueMode = SwitchControlMode.IsChecked == true;
            await _vm.SetTorqueControlledAsync(torqueMode);
            await _vm.SetFocControllerTypeAsync(torqueMode ? 0u : 1u);

            LogEvent(torqueMode ? "torque control selected" : "speed control selected");
        }

        private async void SwitchSensor_Click(object sender, RoutedEventArgs e)
        {
            bool sensored = SwitchSensor.IsChecked == true;
            await _vm.SetSensoredAsync(sensored);
            LogEvent(sensored ? "Sensored = 1" : "Sensored = 0");
        }

        private void OpenOscilloscope_Click(object sender, RoutedEventArgs e)
        {
            var scope = new OscilloscopeWindow(_vm);
            scope.Show();
        }

        private async void BackToSetupWindow_Click(object sender, RoutedEventArgs e)
        {
            _uiTimer.Stop();
            await _vm.SetEnableAsync(false);
            await _vm.StopServiceAsync();

            var setup = new SetupWindow();
            setup.Show();
            Close();
        }

        private async void MotorPanelFOC_Closing(object? sender, CancelEventArgs e)
        {
            _uiTimer.Stop();
            await _vm.StopServiceAsync();
        }

        private void ShowConnectionOverlay(string message)
        {
            ConnectionOverlay.Visibility = Visibility.Visible;
            ConnectionStatusText.Text = message;
        }

        private void HideConnectionOverlay()
        {
            ConnectionOverlay.Visibility = Visibility.Collapsed;
        }

        private void LogEvent(string message)
        {
            string timestamp = DateTime.Now.ToString("HH:mm:ss");
            string logEntry = $"[{timestamp}] {message}";

            EventLogListBox.Items.Insert(0, logEntry);

            if (EventLogListBox.Items.Count > 200)
                EventLogListBox.Items.RemoveAt(EventLogListBox.Items.Count - 1);

            EventLogListBox.ScrollIntoView(EventLogListBox.Items[0]);
        }

        private void UpdateCurrentSystemState(uint state)
        {
            string timestamp = DateTime.Now.ToString("HH:mm:ss");
            string stateName = GetSystemStateName(state);
            string entry = $"[{timestamp}] {stateName} ({state})";

            SystemSateLogListBox.Items.Clear();
            SystemSateLogListBox.Items.Add(entry);
        }

        private void ApplySystemState(uint state)
        {
            UpdateCurrentSystemState(state);

            if (_lastSystemState != state)
            {
                _lastSystemState = state;
                LogEvent($"system_state changed -> {GetSystemStateName(state)} ({state})");
            }

            bool isFault = state == 14;
            bool isTransition = state is 1 or 2 or 4 or 5 or 7 or 8 or 9 or 11 or 12 or 13;

            LedError.Fill = isFault ? Brushes.Red : Brushes.WhiteSmoke;
            LedWarning.Fill = (!isFault && isTransition) ? Brushes.Orange : Brushes.WhiteSmoke;
        }

        private void ApplyFocType(uint focType)
        {
            string text = focType == 0 ? "FOC_SENSORED" : "FOC_SENSORLESS";

            if (_lastFocType != focType)
            {
                _lastFocType = focType;
                LogEvent($"foc_type = {text} ({focType})");
            }
        }

        private void ApplyFocControllerType(uint controllerType)
        {
            string text = controllerType == 0 ? "FOC_IQ_CONTROLLED" : "FOC_SPEED_CONTROLLED";

            if (_lastFocControllerType != controllerType)
            {
                _lastFocControllerType = controllerType;
                LogEvent($"foc_controller_type = {text} ({controllerType})");
            }
        }

        private static string GetSystemStateName(uint state) => state switch
        {
            0 => "SYSTEM_OFF",
            1 => "SYSTEM_INIT",
            2 => "SYSTEM_ENABLE",
            3 => "SYSTEM_READY",
            4 => "SYSTEM_STARTUP_FOC_PREALIGN",
            5 => "SYSTEM_STARTUP_FOC_OPENLOOP",
            6 => "SYSTEM_RUN_FOC",
            7 => "SYSTEM_SHUTDOWN_FOC_CMD",
            8 => "SYSTEM_SHUTDOWN_FOC",
            9 => "SYSTEM_STARTUP_BLOCK",
            10 => "SYSTEM_RUN_BLOCK",
            11 => "SYSTEM_SHUTDOWN_BLOCK_CMD",
            12 => "SYSTEM_SHUTDOWN_BLOCK",
            13 => "SYSTEM_DISABLE",
            14 => "SYSTEM_FAULT",
            _ => "UNKNOWN"
        };
    }
}
