using System.Windows.Controls;
using System.Windows.Input; // NEU: nötig für MouseEventArgs
using UStallGUI.ViewModel;

namespace UStallGUI.View
{
    /// <summary>
    /// Interaction logic for AccessoryBoxSetupView.xaml
    /// </summary>
    public partial class MechProAView : UserControl
    {
        public MechProAView()
        {
            InitializeComponent();
            DataContext = App.Instance.AccessoryBoxViewModelGetter;
        }

        // NEU: Mehtode, die aufgerufen wird, wenn die Maustaste losgelassen wird, um den HOLD-Befehl zu stoppen
        private void ServoButton_LostMouseCapture(object sender, MouseEventArgs e)
        {
            if (DataContext is MechProAViewModel vm)
            {
                vm.GripperCommand.Execute("Servo01_HOLD");
            }
        }

    }
}