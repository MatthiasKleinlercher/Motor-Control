using Com_ELF.Services;
using Microsoft.Win32;
using MotorPanelV2.Services;
using System;
using System.IO;
using System.Windows;

namespace MotorPanelV2
{
    /// <summary>
    /// Interaction logic for MainWindow.xaml
    /// </summary>
    public partial class SetupWindow : Window
    {
        public SetupWindow()
        {
            InitializeComponent();

            TbElfPath.Text = @"C:\Path\to\firmware.elf";
            TbJLinkPath.Text = @"C:\Program Files\SEGGER\JLink\JLink.exe";
            TbDevice.Text = "PSC3XXF_TM";
            TbSpeed.Text = "4000";
        }

        private void BrowseElf_Click(object sender, RoutedEventArgs e)
        {
            var dlg = new OpenFileDialog { Filter = "ELF files (*.elf)|*.elf|All files (*.*)|*.*" };
            if (dlg.ShowDialog() == true)
                TbElfPath.Text = dlg.FileName;
        }

        private void BrowseJLink_Click(object sender, RoutedEventArgs e)
        {
            var dlg = new OpenFileDialog { Filter = "Executable (*.exe)|*.exe|All files (*.*)|*.*" };
            if (dlg.ShowDialog() == true)
                TbJLinkPath.Text = dlg.FileName;
        }

        private async void OpenMotorPanelFOC_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                var settings = BuildSettings();
                var service = new MotorPollingService(settings, TbElfPath.Text);

                var panel = new MotorPanelFOC(service);
                panel.Show();
                Close();

                await panel.InitializeAsync();
            }
            catch (Exception ex)
            {
                MessageBox.Show(ex.Message, "Setup error", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        private async void OpenMotorPanelBLOCK_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                var settings = BuildSettings();
                var service = new MotorPollingService(settings, TbElfPath.Text);

                var panel = new MotorPanelBlock(service);
                panel.Show();
                Close();

                await panel.InitializeAsync();
            }
            catch (Exception ex)
            {
                MessageBox.Show(ex.Message, "Setup error", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        private JLinkCommanderSettings BuildSettings()
        {
            if (!File.Exists(TbElfPath.Text))
                throw new FileNotFoundException("ELF file not found.");

            if (!File.Exists(TbJLinkPath.Text))
                throw new FileNotFoundException("JLink.exe not found.");

            if (!int.TryParse(TbSpeed.Text, out int speed) || speed <= 0)
                throw new InvalidOperationException("Speed must be a positive integer.");

            return new JLinkCommanderSettings
            {
                JLinkExePath = TbJLinkPath.Text,
                DeviceName = TbDevice.Text,
                InterfaceName = "SWD",
                SpeedKHz = speed,
                HaltBeforeAccess = true,
                ResumeAfterAccess = false
            };
        }
    }
}