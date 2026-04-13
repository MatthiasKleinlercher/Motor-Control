using System.Configuration;
using System.Data;
using Syncfusion.Licensing;
using System;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Threading;

namespace MotorPanelV2
{
    public partial class App : Application
    {
        public App()
        {
            SyncfusionLicenseProvider.RegisterLicense("Ngo9BigBOggjHTQxAR8/V1JHaF5cWWdCf1FpRmJGdld5fUVHYVZUTXxaS00DNHVRdkdlWXxccXVWQ2RfVUV+WkZWYEo=");
            //SyncfusionLicenseProvider.RegisterLicense("Ngo9BigBOggjHTQxAR8/V1JHaF5cWWdCe0x3R3xbf1x2ZF1MZFxbQH5PMyBoS35RcEVnWH1eeHBdQ2RUU01wVEFe");
            System.Diagnostics.Debug.WriteLine("Syncfusion license registered.");
        }

        protected override void OnStartup(StartupEventArgs e)
        {
            DispatcherUnhandledException += App_DispatcherUnhandledException;
            AppDomain.CurrentDomain.UnhandledException += CurrentDomain_UnhandledException;
            TaskScheduler.UnobservedTaskException += TaskScheduler_UnobservedTaskException;
            base.OnStartup(e);
        }

        private void App_DispatcherUnhandledException(object sender, DispatcherUnhandledExceptionEventArgs e)
        {
            MessageBox.Show(
                "Ein unerwarteter Fehler ist aufgetreten. Die Oberfläche bleibt geöffnet.\n\n" + e.Exception.Message,
                "MotorPanel",
                MessageBoxButton.OK,
                MessageBoxImage.Warning);

            e.Handled = true;
        }

        private void CurrentDomain_UnhandledException(object sender, UnhandledExceptionEventArgs e)
        {
            MessageBox.Show(
                "Ein schwerer Hintergrundfehler ist aufgetreten.\n\n" + e.ExceptionObject,
                "MotorPanel",
                MessageBoxButton.OK,
                MessageBoxImage.Warning);
        }

        private void TaskScheduler_UnobservedTaskException(object? sender, UnobservedTaskExceptionEventArgs e)
        {
            e.SetObserved();
            MessageBox.Show(
                "Ein Hintergrundfehler wurde abgefangen.\n\n" + e.Exception.Message,
                "MotorPanel",
                MessageBoxButton.OK,
                MessageBoxImage.Warning);
        }
    }
}
