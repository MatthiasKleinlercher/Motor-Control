using Com_ELF.Models;
using Com_ELF.Services;
using MotorPanel.MotorPanel.Services;
using Syncfusion.UI.Xaml.Charts;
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

namespace MotorPanel
{
    public partial class MotorPanelBlock : Window
    {
        private readonly JLinkCommanderSettings _jlinkSettings;
        private readonly string _elfPath;

        private readonly ObservableCollection<ChartPoint> dutycycleData = new();

        private Stopwatch? stopwatch;
        private double baseTime = 0.0;
        private const int MaxPoints = 2000;

        private uint? _lastSystemState;
        private uint? _lastFocType;
        private uint? _lastFocControllerType;

        private MotorDataService? _dataService;

        // 1) Feld
        private double _chartWindowSeconds = 10.0;

        public MotorPanelBlock() : this(new JLinkCommanderSettings(), string.Empty)
        {
        }

        // 2) Konstruktor: poll every 1 ms
        public MotorPanelBlock(JLinkCommanderSettings settings, string elfPath)
        {
            InitializeComponent();

            _jlinkSettings = settings;
            _elfPath = elfPath;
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

            DutycycleSeries.ItemsSource = dutycycleData;
            DutycycleSeries.XBindingPath = "X";
            DutycycleSeries.YBindingPath = "Y";

            ShowConnectionOverlay("Verbinde zum Mikrocontroller...");

            _dataService = new MotorDataService(_jlinkSettings, _elfPath);
            _dataService.DataUpdated += DataService_DataUpdated;
            _dataService.ConnectionLost += DataService_ConnectionLost;
            _dataService.ConnectionRestored += DataService_ConnectionRestored;

            await _dataService.StartAsync();

            try
            {
                await _dataService.SetEnableAsync(true);
                await _dataService.SetFocAsync(false);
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
                    ConnectionOverlay.Visibility = Visibility.Visible;
                    ConnectionStatusText.Text = data.StatusMessage ?? "Keine Verbindung";
                    return;
                }

                ConnectionOverlay.Visibility = Visibility.Collapsed;

                NeedleSpeed.Value = data.We;
                PointerSpeed.Value = data.WeRef;
                NeedleIBus.Value = data.IBus;
                NeedleVBus.Value = data.VBus;

                PointerPCBTemp.Value = data.PcbTemp;
                BarPCBTemp.Value = data.PcbTemp;

                PointerWindingTemp.Value = data.BldcTemp;
                BarWindingTemp.Value = data.BldcTemp;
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

        private void LogEvent(string message)
        {
            string timestamp = DateTime.Now.ToString("HH:mm:ss");
            string logEntry = $"[{timestamp}] {message}";

            EventLogListBox.Items.Insert(0, logEntry);
            EventLogListBox.ScrollIntoView(EventLogListBox.Items[0]);
        }

        private void LogSystemstateChange(uint state)
        {
            string stateName = GetSystemStateName(state);
            string timestamp = DateTime.Now.ToString("HH:mm:ss");
            string logEntry = $"[{timestamp}] {stateName} ({state})";

            EventLogListBox.Items.Insert(0, logEntry);
            EventLogListBox.ScrollIntoView(EventLogListBox.Items[0]);
        }

        private void TrimCollectionsIfNeeded()
        {
            while (dutycycleData.Count > MaxPoints)
            {
                double oldestX = double.MaxValue;
                if (dutycycleData.Count > 0) oldestX = Math.Min(oldestX, dutycycleData[0].X);

                if (oldestX == double.MaxValue)
                    break;

                if (dutycycleData.Count > 0 && dutycycleData[0].X == oldestX) dutycycleData.RemoveAt(0);

                foreach (var p in dutycycleData) p.X -= oldestX;

                baseTime += oldestX;
            }
        }

        // 4) Slider-Handler
        private void sldChartWindowBlock_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            _chartWindowSeconds = Math.Round(e.NewValue, 2);
            TxtChartWindowValueBlock.Text = $"{_chartWindowSeconds:F2} s";
            LogEvent($"Chart window set to {_chartWindowSeconds:F2} s");
        }

        

        private void ApplySystemState(uint state)
        {
            string stateName = GetSystemStateName(state);

            TxtSystemState.Text = $"{stateName} ({state})";

            // Always show the current system_state in the small system-state box (same behavior as MotorPanelFOC)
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

            if (isFault)
                TxtSystemState.Foreground = Brushes.Red;
            else if (isTransition)
                TxtSystemState.Foreground = Brushes.DarkOrange;
            else
                TxtSystemState.Foreground = Brushes.DarkGreen;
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

        private async Task SwitchBlockFocOffAsync()
        {
            if (_dataService == null)
                return;

            try
            {
                await _dataService.SetFocAsync(false);
                LogEvent("Block mode active");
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
    }
}
