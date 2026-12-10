using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using System.ComponentModel;

namespace UStallGUI.ViewModel
{
    public class QuickSetupViewModel : ObservableObject
    {
        public static QuickSetupViewModel? Instance { get; private set; }

        public RelayCommand ConnectToPixhawk_Command { get; }
        public RelayCommand ArmThrusters_Command { get; }
        public RelayCommand DisarmThrusters_Command { get; }
        public RelayCommand CheckConnection_Command { get; }
        public RelayCommand ConnectToController_Command { get; }

        public bool IsArmed => SetupHandlerViewModel.Instance?.IsArmed ?? false;

        public string ArmedStatusText => SetupHandlerViewModel.Instance?.ArmedStatusText ?? "DISARMED";

        public int SelectedFlightModeIndex
        {
            get => SetupHandlerViewModel.Instance?.SelectedFlightModeIndex ?? 1;
            set
            {
                if (SetupHandlerViewModel.Instance != null)
                {
                    SetupHandlerViewModel.Instance.SelectedFlightModeIndex = value;
                }
            }
        }

        public int MaxThrusterSpeedPercent
        {
            get => SetupHandlerViewModel.Instance?.MaxThrusterSpeedPercent ?? 100;
            set
            {
                if (SetupHandlerViewModel.Instance != null)
                {
                    SetupHandlerViewModel.Instance.MaxThrusterSpeedPercent = value;
                }
            }
        }

        public QuickSetupViewModel()
        {
            Instance = this;

            ConnectToPixhawk_Command = new RelayCommand(
                () => _ = SetupHandlerViewModel.Instance?.ConnectToPixhawkAsync(),
                () => SetupHandlerViewModel.Instance?.CanConnect ?? true);
            ArmThrusters_Command = new RelayCommand(
                () => _ = SetupHandlerViewModel.Instance?.ArmThrustersAsync(),
                () => SetupHandlerViewModel.Instance?.CanArm ?? true);
            DisarmThrusters_Command = new RelayCommand(
                () => _ = SetupHandlerViewModel.Instance?.DisarmThrustersAsync(),
                () => SetupHandlerViewModel.Instance?.CanDisarm ?? true);
            CheckConnection_Command = new RelayCommand(
                () => _ = SetupHandlerViewModel.Instance?.SendHealthMessageAsync());
            ConnectToController_Command = new RelayCommand(
                () => ControllerHandlerViewModel.Instance?.SetController(0));

            if (SetupHandlerViewModel.Instance != null)
            {
                SetupHandlerViewModel.Instance.PropertyChanged += OnSetupPropertyChanged;
            }
        }

        private void OnSetupPropertyChanged(object? sender, PropertyChangedEventArgs e)
        {
            switch (e.PropertyName)
            {
                case nameof(SetupHandlerViewModel.IsArmed):
                    OnPropertyChanged(nameof(IsArmed));
                    break;
                case nameof(SetupHandlerViewModel.ArmedStatusText):
                    OnPropertyChanged(nameof(ArmedStatusText));
                    break;
                case nameof(SetupHandlerViewModel.SelectedFlightModeIndex):
                    OnPropertyChanged(nameof(SelectedFlightModeIndex));
                    break;
                case nameof(SetupHandlerViewModel.MaxThrusterSpeedPercent):
                    OnPropertyChanged(nameof(MaxThrusterSpeedPercent));
                    break;
                case nameof(SetupHandlerViewModel.CanConnect):
                    ConnectToPixhawk_Command.NotifyCanExecuteChanged();
                    break;
                case nameof(SetupHandlerViewModel.CanArm):
                    ArmThrusters_Command.NotifyCanExecuteChanged();
                    break;
                case nameof(SetupHandlerViewModel.CanDisarm):
                    DisarmThrusters_Command.NotifyCanExecuteChanged();
                    break;
            }
        }
    }
}
