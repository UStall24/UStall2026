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
            ConfigLoader.CurrentConfig ??= ConfigLoader.LoadConfigGUI();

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
                        App.Instance.ControllerHandlerViewModelGetter?.StopPolling();
                        setupVm.DisarmBeforeClose();
                    }
                }

                SaveWindowConfig();
            };

            this.Closed += (s, e) =>
            {
                App.Instance.ControllerHandlerViewModelGetter?.StopPolling();
                App.Instance.TelemetryViewModelGetter?.StopStreamImmediate();
                App.Instance.CameraStreamViewModelGetter?.Cleanup(); // Stop current running capturing tasks of the camera feed
                App.Instance.SetupHandlerViewModelGetter?.DisconnectFromPixhawk();
            };

            // Restore last saved window position, size, and state
            RestoreWindowConfig();
        }

        private void RestoreWindowConfig()
        {
            var config = ConfigLoader.CurrentConfig;
            Rect workArea = SystemParameters.WorkArea;

            if (config != null &&
                config.WindowLeft is double left && double.IsFinite(left) &&
                config.WindowTop is double top && double.IsFinite(top) &&
                config.WindowWidth is double width && double.IsFinite(width) && width > 0 &&
                config.WindowHeight is double height && double.IsFinite(height) && height > 0)
            {
                width = Math.Max(this.MinWidth, width);
                height = Math.Max(this.MinHeight, height);

                Rect virtualScreen = new Rect(
                    SystemParameters.VirtualScreenLeft,
                    SystemParameters.VirtualScreenTop,
                    SystemParameters.VirtualScreenWidth,
                    SystemParameters.VirtualScreenHeight);

                Rect savedRect = new Rect(left, top, width, height);
                Rect intersection = Rect.Intersect(savedRect, virtualScreen);

                bool isVisibleOnScreen =
                    !intersection.IsEmpty &&
                    intersection.Width >= 100 &&
                    intersection.Height >= 50 &&
                    top >= virtualScreen.Top - 10 &&
                    top <= virtualScreen.Bottom - 40;

                this.WindowStartupLocation = WindowStartupLocation.Manual;
                if (isVisibleOnScreen)
                {
                    this.Left = left;
                    this.Top = top;
                    this.Width = width;
                    this.Height = height;
                }
                else
                {
                    // Saved monitor is no longer available; fit and center on primary work area
                    this.Width = Math.Max(this.MinWidth, Math.Min(width, workArea.Width));
                    this.Height = Math.Max(this.MinHeight, Math.Min(height, workArea.Height));
                    this.Left = workArea.Left + Math.Max(0, (workArea.Width - this.Width) / 2);
                    this.Top = workArea.Top + Math.Max(0, (workArea.Height - this.Height) / 2);
                }
            }
            else
            {
                // First launch default: 80% of primary work area, centered
                this.WindowStartupLocation = WindowStartupLocation.Manual;
                this.Width = Math.Min(workArea.Width, Math.Max(this.MinWidth, workArea.Width * 0.8));
                this.Height = Math.Min(workArea.Height, Math.Max(this.MinHeight, workArea.Height * 0.8));
                this.Left = workArea.Left + Math.Max(0, (workArea.Width - this.Width) / 2);
                this.Top = workArea.Top + Math.Max(0, (workArea.Height - this.Height) / 2);
            }

            if (config?.WindowMaximized == true)
            {
                // Apply maximized state once the window handle exists so it maximizes on the saved monitor
                this.SourceInitialized += (_, _) => this.WindowState = WindowState.Maximized;
            }
        }

        private void SaveWindowConfig()
        {
            var config = ConfigLoader.CurrentConfig ??= ConfigLoader.LoadConfigGUI();

            Rect bounds = this.WindowState == WindowState.Normal
                ? new Rect(this.Left, this.Top, this.Width, this.Height)
                : this.RestoreBounds;

            if (bounds != Rect.Empty &&
                double.IsFinite(bounds.Left) &&
                double.IsFinite(bounds.Top) &&
                double.IsFinite(bounds.Width) && bounds.Width > 0 &&
                double.IsFinite(bounds.Height) && bounds.Height > 0)
            {
                config.WindowLeft = bounds.Left;
                config.WindowTop = bounds.Top;
                config.WindowWidth = bounds.Width;
                config.WindowHeight = bounds.Height;
            }

            if (this.WindowState == WindowState.Maximized)
            {
                config.WindowMaximized = true;
            }
            else if (this.WindowState == WindowState.Normal)
            {
                config.WindowMaximized = false;
            }

            ConfigLoader.UpdateConfigGUI();
        }

        // Import to attach console if needed
        [DllImport("kernel32.dll", SetLastError = true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool AllocConsole();
    }
}