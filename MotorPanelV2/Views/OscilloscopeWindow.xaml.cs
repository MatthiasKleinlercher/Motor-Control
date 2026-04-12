using MotorPanelV2.ViewModels;
using System;
using System.Windows;

namespace MotorPanelV2.Views
{
    /// <summary>
    /// Interaction logic for OscilloscopeWindow.xaml
    /// </summary>
    public partial class OscilloscopeWindow : Window
    {
        private readonly OscilloscopeViewModel _vm;

        public OscilloscopeWindow(MotorPanelViewModel motorVm)
        {
            InitializeComponent();
            _vm = new OscilloscopeViewModel(motorVm);
            DataContext = _vm;

            Loaded += (_, __) => _vm.Start();
            Closing += (_, __) => _vm.Stop();
        }
    }
}
