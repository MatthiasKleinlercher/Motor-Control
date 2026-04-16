using MotorPanelV2.Services;
using MotorPanelV2.ViewModels;
using System;
using System.ComponentModel;
using System.Globalization;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Threading;

namespace MotorPanelV2.Views
{
    /// <summary>
    /// Interaction logic for MotorPanelBlock.xaml
    /// </summary>
    public partial class MotorPanelBlock : Window
    {
        private double _chartWindowSeconds = 10.0;

        private readonly MotorPanelViewModel _vm;
        private readonly DispatcherTimer _uiTimer = new();
        private readonly System.Diagnostics.Stopwatch _sw = new();

        public MotorPanelBlock(MotorPollingService service)
        {
            InitializeComponent();
            _vm = new MotorPanelViewModel(service);
            DataContext = _vm;

            _uiTimer.Interval = TimeSpan.FromMilliseconds(40);
            _uiTimer.Tick += UiTimer_Tick;
            Closing += MotorPanelBlock_Closing;
        }

        public async Task InitializeAsync()
        {
            ShowConnectionOverlay("Verbinde zum Mikrocontroller...");
            await _vm.StartServiceAsync();
            _uiTimer.Start();
            _sw.Start();

            try
            {
                await _vm.SetEnableAsync(true);
                await _vm.SetFocAsync(false);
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

            NeedleSpeed.Value = _vm.We;
            PointerSpeed.Value = _vm.WeRef;
            NeedleIBus.Value = _vm.IBus;
            NeedleVBus.Value = _vm.VBus;
            PointerPCBTemp.Value = _vm.PcbTemp;
            BarPCBTemp.Value = _vm.PcbTemp;
            PointerWindingTemp.Value = _vm.BldcTemp;
            BarWindingTemp.Value = _vm.BldcTemp;

            double t = _sw.Elapsed.TotalSeconds;

            _vm.AddBlockChartPoint(t);
            _vm.TrimCharts(_chartWindowSeconds);

            DutycycleChart.InvalidateVisual();
        }

        private async void BtnApplyTarget_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                if (float.TryParse(txtbTargetSpeed.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var speed))
                    await _vm.SetSpeedReferenceAsync(speed);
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
                PointerSpeed.Value = speed;
        }

        private void sldChartWindowBlock_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            _chartWindowSeconds = Math.Round(e.NewValue, 2);

            if (TxtChartWindowValueBlock != null)
                TxtChartWindowValueBlock.Text = $"{_chartWindowSeconds:F2} s";
        }

        private void info_Click(object sender, RoutedEventArgs e)
        {
            MessageBox.Show("Block commutation panel using J-Link + ELF communication.",
                            "Info",
                            MessageBoxButton.OK,
                            MessageBoxImage.Information);
        }

        private async void SwitchStartStop_Click(object sender, RoutedEventArgs e) =>
            await _vm.SetStartAsync(SwitchStartStop.IsChecked == true);

        private async void SwitchDirection_Click(object sender, RoutedEventArgs e) =>
            await _vm.SetDirectionAsync(SwitchDirection.IsChecked == true);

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

        private async void MotorPanelBlock_Closing(object? sender, CancelEventArgs e)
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
    }
}
