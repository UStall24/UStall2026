using System;
using System.Diagnostics;
using System.Windows;
using UStallGUI.Model;
using UStallGUI.ViewModel;
using System.Windows.Interop;
using System.Runtime.InteropServices;

namespace UStallGUI
{
    public partial class MainWindow : Window
    {
        public MainWindow()
        {
            // Ensure console is shown (optional, only needed if not already visible)
            AllocConsole();

            // Load config before window is initialized
            ConfigLoader.CurrentConfig = ConfigLoader.LoadConfigGUI();

            InitializeComponent();
            var mainVm = App.Instance.MainWindowViewModelGetter;
            DataContext = mainVm;

            mainVm.PropertyChanged += (s, e) =>
            {
                if (e.PropertyName == nameof(MainWindowViewModel.ControlBoxConsoleText))
                {
                    ConsoleScrollViewer.ScrollToEnd();
                }
            };

            this.Closing += (s, e) =>
            {
                var setupVm = App.Instance.SetupHandlerViewModelGetter;
                if (setupVm != null && setupVm.IsArmed)
                {
                    var result = MessageBox.Show(
                        "Thrusters are currently ARMED.\n\n" +
                        "Yes: Disarm thrusters safely and close.\n" +
                        "No: Close without disarming (Pixhawk auto-surface failsafe will engage after 4–6 s).\n" +
                        "Cancel: Keep the control station open.",
                        "Thrusters Armed",
                        MessageBoxButton.YesNoCancel,
                        MessageBoxImage.Warning);

                    if (result == MessageBoxResult.Cancel)
                    {
                        e.Cancel = true;
                        return;
                    }

                    if (result == MessageBoxResult.Yes)
                    {
                        setupVm.DisarmBeforeClose();
                    }
                }
            };

            this.Closed += (s, e) =>
            {
                App.Instance.ControllerHandlerViewModelGetter?.StopPolling();
                App.Instance.TelemetryViewModelGetter?.StopStreamImmediate();
                App.Instance.CameraStreamViewModelGetter?.Cleanup(); // Stop current running capturing tasks of the camera feed
                App.Instance.SetupHandlerViewModelGetter?.DisconnectFromLCE();
            };

            // Position the window in the right half of the screen
            PositionWindowInRightHalf();
        }

        private void PositionWindowInRightHalf()
        {
            Rect workArea = SystemParameters.WorkArea;

            double targetWidth = Math.Max(this.MinWidth, Math.Min(workArea.Width, workArea.Width / 2));
            double targetHeight = Math.Max(this.MinHeight, workArea.Height);

            this.Width = Math.Min(targetWidth, workArea.Width);
            this.Height = Math.Min(targetHeight, workArea.Height);
            this.Left = Math.Max(workArea.Left, workArea.Right - this.Width);
            this.Top = workArea.Top;
        }

        // Import to attach console if needed
        [DllImport("kernel32.dll", SetLastError = true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool AllocConsole();
    }
}