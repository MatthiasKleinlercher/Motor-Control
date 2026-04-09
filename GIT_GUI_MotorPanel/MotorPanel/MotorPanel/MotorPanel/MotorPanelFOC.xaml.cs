using Com_ELF.Models;
using Com_ELF.Services;
using MotorPanel.MotorPanel.Services;
using Syncfusion.UI.Xaml.Gauges;
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.ComponentModel;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Data;
using System.Windows.Documents;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Animation;
using System.Windows.Media.Imaging;
using System.Windows.Shapes;
using System.Windows.Threading;

///

namespace MotorPanel
{
    /// <summary>
    /// Interaction logic for MotorPanelFOC.xaml
    /// </summary>
    public partial class MotorPanelFOC : Window
    {
        private readonly JLinkCommanderSettings _jlinkSettings;
        private readonly string _elfPath;

        private readonly ObservableCollection<ChartPoint> idData = new();
        private readonly ObservableCollection<ChartPoint> iqData = new();
        private readonly ObservableCollection<ChartPoint> vdData = new();
        private readonly ObservableCollection<ChartPoint> vqData = new();

        private Stopwatch? stopwatch;
        private double _chartWindowSeconds = 10.0;

        private uint? _lastSystemState;
        private uint? _lastFocType;
        private uint? _lastFocControllerType;

        private MotorDataService? _dataService;

        public MotorPanelFOC() : this(new JLinkCommanderSettings(), string.Empty)
        {
        }

        public MotorPanelFOC(JLinkCommanderSettings settings, string elfPath)
        {
            InitializeComponent();

            this.Closing += Window_Closing;
        }

        public class ChartPoint
        {
            public double X { get; set; }
            public double Y { get; set; }
        }

        private bool TryParseUserDouble(string text, out double value)
        {
            value = 0.0;
            if (string.IsNullOrWhiteSpace(text))
                return false;

            if (double.TryParse(text, NumberStyles.Float, CultureInfo.CurrentCulture, out value))
                return true;

            if (double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out value))
                return true;

            string alt = text.Replace(',', '.');
            if (double.TryParse(alt, NumberStyles.Float, CultureInfo.InvariantCulture, out value))
                return true;

            alt = text.Replace('.', ',');
            if (double.TryParse(alt, NumberStyles.Float, CultureInfo.CurrentCulture, out value))
                return true;

            return false;
        }

        private async void Window_Loaded(object sender, RoutedEventArgs e)
        {
            LogEvent("motor-panel opened");
            await StartupSelfTest();

            stopwatch = Stopwatch.StartNew();

            IdSeries.ItemsSource = idData;
            IdSeries.XBindingPath = "X";
            IdSeries.YBindingPath = "Y";

            IqSeries.ItemsSource = iqData;
            IqSeries.XBindingPath = "X";
            IqSeries.YBindingPath = "Y";

            vdSeries.ItemsSource = vdData;
            vdSeries.XBindingPath = "X";
            vdSeries.YBindingPath = "Y";

            vqSeries.ItemsSource = vqData;
            vqSeries.XBindingPath = "X";
            vqSeries.YBindingPath = "Y";

            ShowConnectionOverlay("Verbinde zum Mikrocontroller...");

            _dataService = new MotorDataService(_jlinkSettings, _elfPath);
            _dataService.DataUpdated += DataService_DataUpdated;
            _dataService.ConnectionLost += DataService_ConnectionLost;
            _dataService.ConnectionRestored += DataService_ConnectionRestored;

            await _dataService.StartAsync();

            try
            {
                await _dataService.SetEnableAsync(true);
                await _dataService.SetFocAsync(true);
            }
            catch (Exception ex)
            {
                LogEvent("startup write error: " + ex.Message);
            }
        }

        private async void Window_Closing(object sender, CancelEventArgs e)
        {
            if (_dataService != null)
            {
                await _dataService.StopAsync();
                _dataService.Dispose();
            }
        }

        private void DataService_DataUpdated(object? sender, MotorDataSnapshot data)
        {
            Dispatcher.Invoke(() =>
            {
                if (!data.IsConnected)
                {
                    ShowConnectionOverlay(data.StatusMessage ?? "Keine Verbindung");
                    return;
                }

                HideConnectionOverlay();

                double t = stopwatch?.Elapsed.TotalSeconds ?? 0.0;

                NeedleSpeed.BeginAnimation(CircularPointer.ValueProperty, null);
                NeedleSpeed.Value = data.We;

                PointerSpeed.BeginAnimation(CircularPointer.ValueProperty, null);
                PointerSpeed.Value = data.WeRef;

                NeedleTorque.BeginAnimation(CircularPointer.ValueProperty, null);
                NeedleTorque.Value = data.Iq;

                PointerTorque.BeginAnimation(CircularPointer.ValueProperty, null);
                PointerTorque.Value = data.IqRef;

                NeedleIBus.BeginAnimation(CircularPointer.ValueProperty, null);
                NeedleIBus.Value = data.IBus;

                NeedleVBus.BeginAnimation(CircularPointer.ValueProperty, null);
                NeedleVBus.Value = data.VBus;

                PointerPCBTemp.Value = data.PcbTemp;
                BarPCBTemp.Value = data.PcbTemp;

                PointerWindingTemp.Value = data.BldcTemp;
                BarWindingTemp.Value = data.BldcTemp;

                AddChartPoint(idData, t, data.Id);
                AddChartPoint(iqData, t, data.Iq);
                AddChartPoint(vdData, t, data.Vd);
                AddChartPoint(vqData, t, data.Vq);

                UpdateChartTimeAxis(t);

                ApplySystemState(data.SystemState);
                ApplyFocType(data.FocType);
                ApplyFocControllerType(data.FocControllerType);

                CurrentChart.InvalidateVisual();
                VoltageChart.InvalidateVisual();
            });
        }

        private void DataService_ConnectionLost(object? sender, string message)
        {
            Dispatcher.Invoke(() =>
            {
                ShowConnectionOverlay(message);
            });
        }

        private void DataService_ConnectionRestored(object? sender, EventArgs e)
        {
            Dispatcher.Invoke(() =>
            {
                HideConnectionOverlay();
            });
        }
        

        private async Task StartupSelfTest()
        {
            LedError.Fill = Brushes.Red;
            LedWarning.Fill = Brushes.Orange;
            LedEnabled.Fill = Brushes.Green;
            LedConnected.Fill = Brushes.Green;

            Ellipse[] leds = { LedError, LedWarning, LedEnabled, LedConnected };
            for (int i = 0; i < 3; i++)
            {
                foreach (var led in leds) led.Visibility = Visibility.Visible;
                await Task.Delay(200);
                foreach (var led in leds) led.Visibility = Visibility.Hidden;
                await Task.Delay(200);
            }

            LedError.Visibility = Visibility.Visible;
            LedWarning.Visibility = Visibility.Visible;
            LedEnabled.Visibility = Visibility.Visible;
            LedConnected.Visibility = Visibility.Visible;

            LedError.Fill = Brushes.WhiteSmoke;
            LedWarning.Fill = Brushes.WhiteSmoke;
            LedEnabled.Fill = Brushes.WhiteSmoke;
            LedConnected.Fill = Brushes.WhiteSmoke;

            AnimatePointer(NeedleSpeed, 2000);
            AnimatePointer(PointerSpeed, 2000);
            AnimatePointer(NeedleTorque, 2.5);
            AnimatePointer(PointerTorque, 2.5);
            AnimatePointer(NeedleIBus, 40);
            AnimatePointer(NeedleVBus, 50);

            await Task.Delay(500);

            await Task.WhenAll(
                AnimateLinearPointer(PointerPCBTemp, 80),
                AnimateLinearPointer(BarPCBTemp, 80),
                AnimateLinearPointer(PointerWindingTemp, 80),
                AnimateLinearPointer(BarWindingTemp, 80)
            );

            await Task.Delay(500);

            AnimatePointer(NeedleSpeed, 0);
            AnimatePointer(PointerSpeed, 0);
            AnimatePointer(NeedleTorque, 0);
            AnimatePointer(PointerTorque, 0);
            AnimatePointer(NeedleIBus, 0);
            AnimatePointer(NeedleVBus, 0);

            await Task.WhenAll(
                AnimateLinearPointer(PointerPCBTemp, 0),
                AnimateLinearPointer(BarPCBTemp, 0),
                AnimateLinearPointer(PointerWindingTemp, 0),
                AnimateLinearPointer(BarWindingTemp, 0)
            );

            LogEvent("startup self-test done");
        }

        private async void MenuItemSelfTest_Click(object sender, RoutedEventArgs e)
        {
            LogEvent("self-test started");
            await StartupSelfTest();
            LogEvent("self-test finished");
        }

        private void AnimatePointer(CircularPointer pointer, double toValue)
        {
            DoubleAnimation anim = new()
            {
                From = pointer.Value,
                To = toValue,
                Duration = TimeSpan.FromMilliseconds(400)
            };
            pointer.BeginAnimation(CircularPointer.ValueProperty, anim);
        }

        private async Task AnimateLinearPointer(LinearPointer pointer, double target, int steps = 20, int delayMs = 20)
        {
            double start = pointer.Value;
            double delta = (target - start) / steps;

            for (int i = 0; i < steps; i++)
            {
                pointer.Value += delta;
                await Task.Delay(delayMs);
            }
        }

        private readonly List<string> _pendingEventLogs = new();

        private void FlushPendingEventLogs()
        {
            if (EventLogListBox == null || _pendingEventLogs.Count == 0)
                return;

            // Insert buffered entries so newest are on top
            for (int i = _pendingEventLogs.Count - 1; i >= 0; i--)
                EventLogListBox.Items.Insert(0, _pendingEventLogs[i]);

            EventLogListBox.ScrollIntoView(EventLogListBox.Items[0]);
            _pendingEventLogs.Clear();
        }

        private void LogEvent(string message)
        {
            string timestamp = DateTime.Now.ToString("HH:mm:ss");
            string logEntry = $"[{timestamp}] {message}";

            if (EventLogListBox == null)
            {
                _pendingEventLogs.Add(logEntry);
                return;
            }

            if (_pendingEventLogs.Count > 0)
            {
                for (int i = _pendingEventLogs.Count - 1; i >= 0; i--)
                    EventLogListBox.Items.Insert(0, _pendingEventLogs[i]);
                _pendingEventLogs.Clear();
            }

            EventLogListBox.Items.Insert(0, logEntry);
            EventLogListBox.ScrollIntoView(EventLogListBox.Items[0]);
        }

        private void LogSystemstateChange(uint state)
        {
            string stateName = GetSystemStateName(state);
            string timestamp = DateTime.Now.ToString("HH:mm:ss");
            string logEntry = $"[{timestamp}] {stateName}";

            EventLogListBox.Items.Insert(0, logEntry);
            EventLogListBox.ScrollIntoView(EventLogListBox.Items[0]);
        }


        private void UpdateChartTimeAxis(double currentTime)
        {
            double minTime = Math.Max(0.0, currentTime - _chartWindowSeconds);
            double maxTime = Math.Max(_chartWindowSeconds, currentTime);

            if (CurrentChart.PrimaryAxis is Syncfusion.UI.Xaml.Charts.NumericalAxis currentAxis)
            {
                currentAxis.Minimum = minTime;
                currentAxis.Maximum = maxTime;
                currentAxis.Header = "time [s]";
            }

            if (VoltageChart.PrimaryAxis is Syncfusion.UI.Xaml.Charts.NumericalAxis voltageAxis)
            {
                voltageAxis.Minimum = minTime;
                voltageAxis.Maximum = maxTime;
                voltageAxis.Header = "time [s]";
            }
        }

        private void AddChartPoint(ObservableCollection<ChartPoint> series, double timeSeconds, double value)
        {
            series.Add(new ChartPoint { X = timeSeconds, Y = value });

            double minTime = Math.Max(0.0, timeSeconds - _chartWindowSeconds);

            while (series.Count > 0 && series[0].X < minTime)
            {
                series.RemoveAt(0);
            }
        }

        
        private void sldChartWindow_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            // round to 2 decimals
            _chartWindowSeconds = Math.Round(e.NewValue, 2);

            // update UI only if control exists
            if (TxtChartWindowValue != null)
                TxtChartWindowValue.Text = $"{_chartWindowSeconds:F2} s";

            // update chart axes immediately if charts exist
            try
            {
                double currentTime = stopwatch?.Elapsed.TotalSeconds ?? 0.0;
                UpdateChartTimeAxis(currentTime);
                CurrentChart?.InvalidateVisual();
                VoltageChart?.InvalidateVisual();
            }
            catch
            {
                // ignore UI update errors
            }
        }

        private void ApplySystemState(uint state)
        {
            string stateName = GetSystemStateName(state);

            //TxtSystemState.Text = $"{stateName} ({state})";

            // Always show the current system_state in the small system-state box
            try
            {
                string timestamp = DateTime.Now.ToString("HH:mm:ss");
                string currentEntry = $"[{timestamp}] {stateName} ({state})";
                SystemSateLogListBox.Items.Clear();
                SystemSateLogListBox.Items.Add(currentEntry);
                SystemSateLogListBox.ScrollIntoView(SystemSateLogListBox.Items[0]);
            }
            catch
            {
                // ignore UI update errors
            }

            if (_lastSystemState != state)
            {
                _lastSystemState = state;
                LogEvent($"system_state = {stateName} ({state})");
                LogSystemstateChange(state);
            }

            bool isFault = state == 14;
            bool isTransition = state is 1 or 2 or 4 or 5 or 7 or 8 or 9 or 11 or 12 or 13;

            LedError.Fill = isFault ? Brushes.Red : Brushes.WhiteSmoke;
            LedWarning.Fill = (!isFault && isTransition) ? Brushes.Orange : Brushes.WhiteSmoke;
            /*
            if (isFault)
                TxtSystemState.Foreground = Brushes.Red;
            else if (isTransition)
                TxtSystemState.Foreground = Brushes.DarkOrange;
            else
                TxtSystemState.Foreground = Brushes.DarkGreen;
            */
        }

        private void ApplyFocType(uint focType)
        {
            string text = focType == 0 ? "FOC_SENSORED" : "FOC_SENSORLESS";
            //TxtFocType.Text = $"{text} ({focType})";

            if (_lastFocType != focType)
            {
                _lastFocType = focType;
                LogEvent($"foc_type = {text} ({focType})");
            }

            SwitchSensor.IsChecked = focType != 0;
        }

        private void ApplyFocControllerType(uint controllerType)
        {
            string text = controllerType == 0 ? "FOC_IQ_CONTROLLED" : "FOC_SPEED_CONTROLLED";
            //TxtControlType.Text = $"{text} ({controllerType})";

            if (_lastFocControllerType != controllerType)
            {
                _lastFocControllerType = controllerType;
                LogEvent($"foc_controller_type = {text} ({controllerType})");
            }

            bool torqueMode = controllerType == 0;
            SwitchControlMode.IsChecked = torqueMode;
            txtbTargetSpeed.IsEnabled = !torqueMode;
            txtbTargetIq.IsEnabled = torqueMode;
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

        private async void BtnApplyTarget_Click(object sender, RoutedEventArgs e)
        {
            if (_dataService == null)
                return;

            try
            {
                if (TryParseUserDouble(txtbTargetSpeed.Text, out double speed))
                {
                    await _dataService.SetSpeedReferenceAsync((float)speed);
                    LogEvent($"wrote We_ref = {speed}");
                }

                if (TryParseUserDouble(txtbTargetIq.Text, out double torque))
                {
                    await _dataService.SetTorqueReferenceAsync((float)torque);
                    LogEvent($"wrote Iq_ref = {torque}");
                }
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }



        private async Task SwitchEnableMotorOnAsync()
        {
            if (_dataService == null)
                return;

            try
            {
                await _dataService.SetEnableAsync(true);
                LogEvent("System enabled");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async Task SwitchEnableMotorOffAsync()
        {
            if (_dataService == null)
                return;

            try
            {
                await _dataService.SetEnableAsync(false);
                LogEvent("System disabled");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async void SwitchStartStop_Click(object sender, RoutedEventArgs e)
        {
            if (_dataService == null)
                return;

            bool on = SwitchStartStop.IsChecked == true;

            try
            {
                await _dataService.SetStartAsync(on);
                LogEvent(on ? "Start = 1" : "Start = 0");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async void SwitchDirection_Click(object sender, RoutedEventArgs e)
        {
            if (_dataService == null)
                return;

            bool cw = SwitchDirection.IsChecked == true;

            try
            {
                await _dataService.SetDirectionAsync(cw);
                LogEvent(cw ? "Direction_CW = 1" : "Direction_CW = 0");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async Task SwitchBlockFocOnAsync()
        {
            if (_dataService == null)
                return;

            try
            {
                await _dataService.SetFocAsync(true);
                LogEvent("FOC On");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async void SwitchControlMode_Click(object sender, RoutedEventArgs e)
        {
            if (_dataService == null)
                return;

            bool torqueMode = SwitchControlMode.IsChecked == true;

            try
            {
                await _dataService.SetTorqueControlledAsync(torqueMode);
                await _dataService.SetFocControllerTypeAsync(torqueMode ? 0u : 1u);

                txtbTargetSpeed.IsEnabled = !torqueMode;
                txtbTargetIq.IsEnabled = torqueMode;

                LogEvent(torqueMode ? "torque control selected" : "speed control selected");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async void SwitchSensor_Click(object sender, RoutedEventArgs e)
        {
            if (_dataService == null)
                return;

            bool sensored = SwitchSensor.IsChecked == true;

            try
            {
                await _dataService.SetSensoredAsync(sensored);
                LogEvent(sensored ? "Sensored = 1" : "Sensored = 0");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private void txtbTargetSpeed_TextChanged(object sender, TextChangedEventArgs e)
        {
            if (string.IsNullOrWhiteSpace(txtbTargetSpeed.Text))
            {
                AnimatePointer(PointerSpeed, 0);
                return;
            }

            if (TryParseUserDouble(txtbTargetSpeed.Text, out double speed))
            {
                PointerSpeed.BeginAnimation(CircularPointer.ValueProperty, null);
                PointerSpeed.Value = speed;
            }
        }

        private void txtbTargetIq_TextChanged(object sender, TextChangedEventArgs e)
        {
            if (string.IsNullOrWhiteSpace(txtbTargetIq.Text))
            {
                AnimatePointer(PointerTorque, 0);
                return;
            }

            if (TryParseUserDouble(txtbTargetIq.Text, out double iq))
            {
                PointerTorque.BeginAnimation(CircularPointer.ValueProperty, null);
                PointerTorque.Value = iq;
            }
        }

        private void ShowConnectionOverlay(string message)
        {
            ConnectionOverlay.Visibility = Visibility.Visible;
            ConnectionStatusText.Text = message;
            LedConnected.Fill = Brushes.WhiteSmoke;
        }

        private void HideConnectionOverlay()
        {
            ConnectionOverlay.Visibility = Visibility.Collapsed;
            LedConnected.Fill = Brushes.Green;
        }

        private void info_Click(object sender, RoutedEventArgs e)
        {
            MessageBox.Show("ELF + J-Link mode active.", "info", MessageBoxButton.OK, MessageBoxImage.Information);
        }

        private void help_Click(object sender, RoutedEventArgs e)
        {
            MessageBox.Show("Controls now read and write directly through ELF symbol addresses via J-Link.", "help", MessageBoxButton.OK, MessageBoxImage.Information);
        }

        private async void BackToSetupWindow_Click(object sender, RoutedEventArgs e)
        {
            await SwitchEnableMotorOffAsync();

            var setupWindow = new SetupWindow();
            setupWindow.Show();
            Close();
        }
    }
}
