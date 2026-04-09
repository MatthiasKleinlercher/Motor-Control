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
using System.Windows.Shapes;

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
        private readonly DispatcherTimer _pollTimer = new();

        private Dictionary<string, ElfSymbol> _symbols = new();
        private readonly Dictionary<string, ReadField> _readFields = new();
        private readonly HashSet<string> _missingSymbolsLogged = new();

        private uint _readBlockBaseAddress;
        private int _readBlockSize;
        private bool _readLayoutReady;

        private readonly ObservableCollection<ChartPoint> idData = new();
        private readonly ObservableCollection<ChartPoint> iqData = new();
        private readonly ObservableCollection<ChartPoint> vdData = new();
        private readonly ObservableCollection<ChartPoint> vqData = new();

        private Stopwatch? stopwatch;
        private double _chartWindowSeconds = 10.0;

        private uint? _lastSystemState;
        private uint? _lastFocType;
        private uint? _lastFocControllerType;

        private bool _isJLinkConnected;
        private bool _connectionErrorLogged;

        private MotorDataService? _dataService;

        // ===== Symbol names from your µC =====
        private const string SymWeRef = "We_ref";
        private const string SymWe = "We";
        private const string SymIqRef = "Iq_ref";
        private const string SymIq = "Iq";
        private const string SymId = "Id";
        private const string SymVd = "Vd";
        private const string SymVq = "Vq";
        private const string SymPcbTemp = "PCB_Temp";
        private const string SymBldcTemp = "BLDC_Temp";
        private const string SymIBUS = "I_Bus";
        private const string SymVBUS = "V_Bus";
        private const string SymStart = "Start";
        private const string SymEnable = "Enable";
        private const string SymDirectionCw = "Direction_CW";
        private const string SymFoc = "FOC";
        private const string SymTorqueControlled = "Torque_Controlled";
        private const string SymSensored = "Sensored";

        private const string SymSystemState = "system_state";
        private const string SymFocType = "foc_type";
        private const string SymFocControllerType = "foc_controller_type";

        public MotorPanelFOC() : this(new JLinkCommanderSettings(), string.Empty)
        {
        }

        public MotorPanelFOC(JLinkCommanderSettings settings, string elfPath)
        {
            InitializeComponent();

            _jlinkSettings = settings;
            _elfPath = elfPath;

            // use a less aggressive poll interval to avoid stressing the probe
            _pollTimer.Interval = TimeSpan.FromMilliseconds(5);
            _pollTimer.Tick += PollTimer_Tick;

            // single shared client for this window
            _client = new JLinkCommanderClient(_jlinkSettings);

            // ensure we stop polling when the window is closing
            this.Closing += Window_Closing;
        }

        private sealed class ReadField
        {
            public required string Name { get; init; }
            public required WatchDataType DataType { get; init; }
            public required uint Address { get; init; }
            public required int Offset { get; init; }
            public required int ByteCount { get; init; }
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
            _dataService = new MotorDataService(_jlinkSettings, _elfPath);

            _dataService.DataUpdated += DataService_DataUpdated;
            _dataService.ConnectionLost += DataService_ConnectionLost;
            _dataService.ConnectionRestored += DataService_ConnectionRestored;

            await _dataService.StartAsync();
        }

        private async void Window_Closing(object sender, System.ComponentModel.CancelEventArgs e)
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
                ConnectionOverlay.Visibility = Visibility.Visible;
                ConnectionStatusText.Text = message;
            });
        }

        private void DataService_ConnectionRestored(object? sender, EventArgs e)
        {
            Dispatcher.Invoke(() =>
            {
                ConnectionOverlay.Visibility = Visibility.Collapsed;
            });
        }

        private void ReloadSymbolsAndBuildReadLayout()
        {
            if (string.IsNullOrWhiteSpace(_elfPath) || !File.Exists(_elfPath))
                throw new FileNotFoundException("ELF file not found.", _elfPath);

            _symbols = ElfSymbolReader.ReadObjectSymbols(_elfPath)
                                      .GroupBy(s => s.Name)
                                      .Select(g => g.First())
                                      .ToDictionary(s => s.Name, s => s);

            LogEvent($"Loaded {_symbols.Count} ELF symbols.");

            BuildReadLayout();
        }

        private void BuildReadLayout()
        {
            _readFields.Clear();
            _missingSymbolsLogged.Clear();

            var definitions = new Dictionary<string, WatchDataType>
            {
                [SymWeRef] = WatchDataType.Float,
                [SymWe] = WatchDataType.Float,
                [SymIqRef] = WatchDataType.Float,
                [SymIq] = WatchDataType.Float,
                [SymId] = WatchDataType.Float,
                [SymVd] = WatchDataType.Float,
                [SymVq] = WatchDataType.Float,
                [SymPcbTemp] = WatchDataType.Float,
                [SymBldcTemp] = WatchDataType.Float,
                [SymIBUS] = WatchDataType.Float,
                [SymVBUS] = WatchDataType.Float,

                [SymEnable] = WatchDataType.UInt8,
                [SymDirectionCw] = WatchDataType.UInt8,
                [SymFoc] = WatchDataType.UInt8,
                [SymSensored] = WatchDataType.UInt8,
                [SymTorqueControlled] = WatchDataType.UInt8,
                [SymStart] = WatchDataType.UInt8,

                [SymSystemState] = WatchDataType.UInt32,
                [SymFocType] = WatchDataType.UInt32,
                [SymFocControllerType] = WatchDataType.UInt32
            };

            var present = new List<(string Name, ElfSymbol Symbol, WatchDataType Type, int ByteCount)>();

            foreach (var def in definitions)
            {
                if (_symbols.TryGetValue(def.Key, out var symbol))
                {
                    int byteCount = ValueCodec.GetByteCount(def.Value);
                    present.Add((def.Key, symbol, def.Value, byteCount));
                }
                else
                {
                    LogMissingSymbolOnce(def.Key);
                }
            }

            if (present.Count == 0)
                throw new InvalidOperationException("None of the expected GUI symbols were found in the ELF.");

            _readBlockBaseAddress = present.Min(p => p.Symbol.Address);
            uint maxEnd = present.Max(p => p.Symbol.Address + (uint)p.ByteCount);
            _readBlockSize = checked((int)(maxEnd - _readBlockBaseAddress));

            foreach (var item in present)
            {
                _readFields[item.Name] = new ReadField
                {
                    Name = item.Name,
                    DataType = item.Type,
                    Address = item.Symbol.Address,
                    Offset = checked((int)(item.Symbol.Address - _readBlockBaseAddress)),
                    ByteCount = item.ByteCount
                };
            }

            _readLayoutReady = true;

            LogEvent($"Prepared J-Link read block: 0x{_readBlockBaseAddress:X8} .. 0x{maxEnd - 1:X8} ({_readBlockSize} bytes)");
        }

        private void LogMissingSymbolOnce(string name)
        {
            if (_missingSymbolsLogged.Add(name))
                LogEvent($"ELF symbol not found: {name}");
        }

        private bool TryGetField(string symbolName, out ReadField field)
        {
            if (_readFields.TryGetValue(symbolName, out field!))
                return true;

            LogMissingSymbolOnce(symbolName);
            return false;
        }

        private bool TryReadFloatFromBlock(byte[] block, string symbolName, out float value)
        {
            value = 0.0f;

            if (!TryGetField(symbolName, out var field))
                return false;

            if (field.DataType != WatchDataType.Float)
                return false;

            if (field.Offset + 4 > block.Length)
                return false;

            value = BitConverter.ToSingle(block, field.Offset);
            return true;
        }

        private bool TryReadUInt8FromBlock(byte[] block, string symbolName, out byte value)
        {
            value = 0;

            if (!TryGetField(symbolName, out var field))
                return false;

            if (field.DataType != WatchDataType.UInt8)
                return false;

            if (field.Offset + 1 > block.Length)
                return false;

            value = block[field.Offset];
            return true;
        }

        private bool TryReadUInt32FromBlock(byte[] block, string symbolName, out uint value)
        {
            value = 0;

            if (!TryGetField(symbolName, out var field))
                return false;

            if (field.DataType != WatchDataType.UInt32)
                return false;

            if (field.Offset + 4 > block.Length)
                return false;

            value = BitConverter.ToUInt32(block, field.Offset);
            return true;
        }

        private async Task WriteFloatAsync(string symbolName, float value)
        {
            if (!_symbols.TryGetValue(symbolName, out var symbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbolName}");

            var client = new JLinkCommanderClient(_jlinkSettings);
            byte[] raw = ValueCodec.ParseValue(value.ToString(CultureInfo.InvariantCulture), WatchDataType.Float);
            await client.WriteScalarAsync(symbol.Address, raw);
        }

        private async Task WriteUInt8Async(string symbolName, byte value)
        {
            if (!_symbols.TryGetValue(symbolName, out var symbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbolName}");

            var client = new JLinkCommanderClient(_jlinkSettings);
            byte[] raw = ValueCodec.ParseValue(value.ToString(), WatchDataType.UInt8);
            await client.WriteScalarAsync(symbol.Address, raw);
        }

        private async Task WriteUInt32Async(string symbolName, uint value)
        {
            if (!_symbols.TryGetValue(symbolName, out var symbol))
                throw new InvalidOperationException($"ELF symbol not found: {symbolName}");

            var client = new JLinkCommanderClient(_jlinkSettings);
            byte[] raw = ValueCodec.ParseValue(value.ToString(), WatchDataType.UInt32);
            await client.WriteScalarAsync(symbol.Address, raw);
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

        private async void PollTimer_Tick(object? sender, EventArgs e)
        {
            if (!_readLayoutReady || _isClosing)
                return;

            _pollTimer.Stop();

            await _pollSemaphore.WaitAsync();
            try
            {
                if (_isClosing)
                    return;

                // reuse shared client instance
                var client = _client ??= new JLinkCommanderClient(_jlinkSettings);
                byte[] block = await client.ReadMemoryAsync(_readBlockBaseAddress, _readBlockSize);

                double t = stopwatch?.Elapsed.TotalSeconds ?? 0.0;

                // Wenn die eingestellte Chart-Zeit erreicht/exceeded wurde -> reset
                if (_chartWindowSeconds > 0.0 && t >= _chartWindowSeconds)
                {
                    idData.Clear();
                    iqData.Clear();
                    vdData.Clear();
                    vqData.Clear();

                    stopwatch?.Restart();
                    t = 0.0;
                }

                if (TryReadFloatFromBlock(block, SymWe, out float we))
                {
                    NeedleSpeed.BeginAnimation(CircularPointer.ValueProperty, null);
                    NeedleSpeed.Value = we;
                }

                // We_ref -> target speed
                if (TryReadFloatFromBlock(block, SymWeRef, out float weRef))
                {
                    PointerSpeed.BeginAnimation(CircularPointer.ValueProperty, null);
                    PointerSpeed.Value = weRef;
                }

                // Iq -> actual torque/current
                if (TryReadFloatFromBlock(block, SymIq, out float iq))
                {
                    NeedleTorque.BeginAnimation(CircularPointer.ValueProperty, null);
                    NeedleTorque.Value = iq;
                    AddChartPoint(iqData, t, iq);
                }

                // Iq_ref -> target torque/current
                if (TryReadFloatFromBlock(block, SymIqRef, out float iqRef))
                {
                    PointerTorque.BeginAnimation(CircularPointer.ValueProperty, null);
                    PointerTorque.Value = iqRef;
                }

                // Id -> chart
                if (TryReadFloatFromBlock(block, SymId, out float id))
                {
                    AddChartPoint(idData, t, id);
                }

                // Vd -> chart
                if (TryReadFloatFromBlock(block, SymVd, out float vd))
                {
                    AddChartPoint(vdData, t, vd);
                }

                // Vq -> chart
                if (TryReadFloatFromBlock(block, SymVq, out float vq))
                {
                    AddChartPoint(vqData, t, vq);
                }

                // PCB temperature
                if (TryReadFloatFromBlock(block, SymPcbTemp, out float pcbTemp))
                {
                    PointerPCBTemp.Value = pcbTemp;
                    BarPCBTemp.Value = pcbTemp;
                }

                // BLDC / winding temperature
                if (TryReadFloatFromBlock(block, SymBldcTemp, out float bldcTemp))
                {
                    PointerWindingTemp.Value = bldcTemp;
                    BarWindingTemp.Value = bldcTemp;
                }

                // I_Bus
                if (TryReadFloatFromBlock(block, SymIBUS, out float ibus))
                {
                    NeedleIBus.BeginAnimation(CircularPointer.ValueProperty, null);
                    NeedleIBus.Value = ibus;
                }

                // V_Bus
                if (TryReadFloatFromBlock(block, SymVBUS, out float vbus))
                {
                    NeedleVBus.BeginAnimation(CircularPointer.ValueProperty, null);
                    NeedleVBus.Value = vbus;
                }

                if (TryReadUInt8FromBlock(block, SymDirectionCw, out byte directionCw))
                {
                    SwitchDirection.IsChecked = directionCw != 0;
                }

                if (TryReadUInt8FromBlock(block, SymTorqueControlled, out byte torqueControlled))
                {
                    bool torqueMode = torqueControlled != 0;
                    SwitchControlMode.IsChecked = torqueMode;
                    txtbTargetSpeed.IsEnabled = !torqueMode;
                    txtbTargetIq.IsEnabled = torqueMode;
                }

                if (TryReadUInt8FromBlock(block, SymStart, out byte start))
                {
                    SwitchStartStop.IsChecked = start != 0;
                }

                // Enum values
                if (TryReadUInt32FromBlock(block, SymSystemState, out uint systemState))
                {
                    ApplySystemState(systemState);
                }

                if (TryReadUInt32FromBlock(block, SymFocType, out uint focType))
                {
                    ApplyFocType(focType);
                }

                if (TryReadUInt32FromBlock(block, SymFocControllerType, out uint focControllerType))
                {
                    ApplyFocControllerType(focControllerType);
                }

                UpdateChartTimeAxis(t);

                CurrentChart.InvalidateVisual();
                VoltageChart.InvalidateVisual();
            }
            catch (JLinkConnectionException)
            {
                SetJLinkDisconnected("Keine Verbindung zum Mikrocontroller. Warte auf J-Link...");
            }
            finally
            {
                _pollSemaphore.Release();
                if (!_isClosing)
                    _pollTimer.Start();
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
            try
            {
                if (TryParseUserDouble(txtbTargetSpeed.Text, out double speed))
                {
                    await WriteFloatAsync(SymWeRef, (float)speed);
                    LogEvent($"wrote {SymWeRef} = {speed}");
                }

                if (TryParseUserDouble(txtbTargetIq.Text, out double torque))
                {
                    await WriteFloatAsync(SymIqRef, (float)torque);
                    LogEvent($"wrote {SymIqRef} = {torque}");
                }
            }
            catch (Exception ex)
            {
                MessageBox.Show("Write error: " + ex.Message,
                                "J-Link write",
                                MessageBoxButton.OK,
                                MessageBoxImage.Error);
                LogEvent("write error: " + ex.Message);
            }
        }



        private async Task SwitchEnableMotorOnAsync()
        {
            try
            {
                await WriteUInt8Async(SymEnable, 1);
                LogEvent("System enabled");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async Task SwitchEnableMotorOffAsync()
        {
            try
            {
                await WriteUInt8Async(SymEnable, 0);
                LogEvent("System disabled");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async void SwitchStartStop_Click(object sender, RoutedEventArgs e)
        {
            bool on = SwitchStartStop.IsChecked == true;
            try
            {
                await WriteUInt8Async(SymStart, on ? (byte)1 : (byte)0);
                LogEvent(on ? "Start = 1" : "Start = 0");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async void SwitchDirection_Click(object sender, RoutedEventArgs e)
        {
            bool cw = SwitchDirection.IsChecked == true;
            try
            {
                await WriteUInt8Async(SymDirectionCw, cw ? (byte)1 : (byte)0);
                LogEvent(cw ? "Direction_CW = 1" : "Direction_CW = 0");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async Task SwitchBlockFocOnAsync()
        {
            try
            {
                await WriteUInt8Async(SymFoc, 1);
                LogEvent("FOC On");
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async void SwitchControlMode_Click(object sender, RoutedEventArgs e)
        {
            bool torqueMode = SwitchControlMode.IsChecked == true;

            try
            {
                // uint8 flags
                await WriteUInt8Async(SymTorqueControlled, torqueMode ? (byte)1 : (byte)0);

                // enum mirror: 0 = torque controlled, 1 = speed controlled
                await WriteUInt32Async(SymFocControllerType, torqueMode ? 0u : 1u);

                if (torqueMode)
                {
                    LogEvent("torque control selected");
                    txtbTargetSpeed.IsEnabled = false;
                    txtbTargetIq.IsEnabled = true;
                }
                else
                {
                    LogEvent("speed control selected");
                    txtbTargetSpeed.IsEnabled = true;
                    txtbTargetIq.IsEnabled = false;
                }
            }
            catch (Exception ex)
            {
                LogEvent("write error: " + ex.Message);
            }
        }

        private async void SwitchSensor_Click(object sender, RoutedEventArgs e)
        {
            bool sensored = SwitchSensor.IsChecked == true;

            try
            {
                await WriteUInt8Async(SymSensored, sensored ? (byte)1 : (byte)0);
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
            // prevent new polls and wait for any in-flight poll to finish
            _pollTimer.Stop();
            await _pollSemaphore.WaitAsync();
            try
            {
                await SwitchEnableMotorOffAsync();
            }
            finally
            {
                _pollSemaphore.Release();
            }

            var setupWindow = new SetupWindow();
            setupWindow.Show();
            Close();
        }

        private readonly SemaphoreSlim _pollSemaphore = new(1, 1);
        private JLinkCommanderClient? _client;
        private volatile bool _isClosing;

        private Window? _connectionOverlay;
        private CancellationTokenSource? _reconnectCts;
        private bool _reconnectRunning;

        private void Window_Closing(object? sender, CancelEventArgs e)
        {
            _isClosing = true;
            _pollTimer.Stop();

            // Wait for an in-progress poll to finish before allowing the window to close.
            // This is synchronous because Closing handler is sync.
            try
            {
                _pollSemaphore.Wait();
            }
            finally
            {
                // restore the semaphore state for safety
                _pollSemaphore.Release();
            }
        }

        private void ShowConnectionOverlay(string message)
        {
            Dispatcher.Invoke(() =>
            {
                if (_connectionOverlay != null)
                    return;

                var overlay = new Window
                {
                    Owner = this,
                    WindowStyle = WindowStyle.None,
                    AllowsTransparency = true,
                    Background = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromArgb(180, 0, 0, 0)),
                    ShowInTaskbar = false,
                    Topmost = true,
                    ResizeMode = ResizeMode.NoResize,
                    Width = this.ActualWidth,
                    Height = this.ActualHeight,
                    WindowStartupLocation = WindowStartupLocation.CenterOwner,
                    Content = new Grid
                    {
                        HorizontalAlignment = HorizontalAlignment.Stretch,
                        VerticalAlignment = VerticalAlignment.Stretch,
                        Children =
                        {
                            new Border
                            {
                                Width = 360,
                                Height = 140,
                                CornerRadius = new CornerRadius(8),
                                Background = System.Windows.Media.Brushes.White,
                                HorizontalAlignment = HorizontalAlignment.Center,
                                VerticalAlignment = VerticalAlignment.Center,
                                Child = new StackPanel
                                {
                                    Margin = new Thickness(12),
                                    Children =
                                    {
                                        new TextBlock
                                        {
                                            Text = message,
                                            FontSize = 18,
                                            TextAlignment = TextAlignment.Center,
                                            Margin = new Thickness(0,6,0,6),
                                            Foreground = System.Windows.Media.Brushes.Black
                                        },
                                        new TextBlock
                                        {
                                            Text = "Warte auf J-Link Verbindung...",
                                            FontSize = 12,
                                            TextAlignment = TextAlignment.Center,
                                            Foreground = System.Windows.Media.Brushes.Gray
                                        }
                                    }
                                }
                            }
                        }
                    }
                };

                // position overlay over owner
                overlay.Left = this.Left;
                overlay.Top = this.Top;
                overlay.Owner = this;
                _connectionOverlay = overlay;
                overlay.Show();
            });
        }

        private void HideConnectionOverlay()
        {
            Dispatcher.Invoke(() =>
            {
                try
                {
                    _connectionOverlay?.Close();
                }
                catch { }
                finally
                {
                    _connectionOverlay = null;
                }
            });
        }

        private async Task StartReconnectLoopAsync()
        {
            if (_reconnectRunning || _isClosing)
                return;

            _reconnectRunning = true;
            _reconnectCts?.Cancel();
            _reconnectCts = new CancellationTokenSource();
            var token = _reconnectCts.Token;

            // show overlay on UI thread
            ShowConnectionOverlay("Bitte USB-Kabel einstecke");

            // ensure polling is stopped while reconnecting
            _pollTimer.Stop();

            try
            {
                // reuse existing client if present, otherwise create one
                _client ??= new JLinkCommanderClient(_jlinkSettings);

                while (!token.IsCancellationRequested)
                {
                    try
                    {
                        // small delay before attempt to avoid busy-loop
                        await Task.Delay(800, token);

                        // send a simple test command; TestConnectionAsync calls ExecuteCommand("q")
                        await _client.TestConnectionAsync(token);

                        // if we get here, connection succeeded
                        HideConnectionOverlay();

                        // restart polling (only if not closing)
                        if (!_isClosing)
                            _pollTimer.Start();

                        return;
                    }
                    catch (OperationCanceledException)
                    {
                        return;
                    }
                    catch
                    {
                        // keep trying; wait a bit before next attempt
                        try { await Task.Delay(1000, token); } catch { return; }
                    }
                }
            }
            finally
            {
                _reconnectRunning = false;
            }
        }

        private static bool IsConnectionLostException(Exception ex)
        {
            if (ex == null) return false;
            string msg = ex.Message ?? string.Empty;
            if (msg.Contains("Cannot connect to J-Link", StringComparison.OrdinalIgnoreCase) ||
                msg.Contains("Cannot connect", StringComparison.OrdinalIgnoreCase) ||
                msg.Contains("FAILED: Cannot connect", StringComparison.OrdinalIgnoreCase) ||
                msg.Contains("Out of sync", StringComparison.OrdinalIgnoreCase) ||
                msg.Contains("connection not established", StringComparison.OrdinalIgnoreCase) ||
                msg.Contains("Cannot connect to J-Link", StringComparison.OrdinalIgnoreCase) ||
                msg.Contains("FAILED: Cannot connect to J-Link", StringComparison.OrdinalIgnoreCase))
                return true;

            return ex.InnerException != null && IsConnectionLostException(ex.InnerException);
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

        private void SetJLinkDisconnected(string message)
        {
            _isJLinkConnected = false;
            ShowConnectionOverlay(message);

            if (!_connectionErrorLogged)
            {
                LogEvent(message);
                _connectionErrorLogged = true;
            }
        }

        private void SetJLinkConnected()
        {
            bool wasDisconnected = !_isJLinkConnected;

            _isJLinkConnected = true;
            _connectionErrorLogged = false;
            HideConnectionOverlay();

            if (wasDisconnected)
                LogEvent("J-Link connection restored.");
        }
    }
}
