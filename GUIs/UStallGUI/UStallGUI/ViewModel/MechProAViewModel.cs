using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using System;
using System.Linq;
using UStallGUI.Helpers;

namespace UStallGUI.ViewModel
{
    public class MechProAViewModel : ObservableObject
    {
        private readonly UsbCANWrapper can;

        // ================= CAN IDs =================
    // ENTFERNT: GRIPPER_J2_ID_SEND (0x302), GRIPPER_J3_ID_SEND (0x303), GRIPPER_J2_J3_ID_RECV (0x4B2)
        private const ushort GRIPPER_Servo01_ID_SEND = 0x301;
        private const ushort GRIPPER_Servo01_ID_RECV = 0x4B1;



//
    //
        //
    //WICHTIG: UNBEDINGT NOCH ÄNDERN, SONST KANN ES ZU GEHÄUSEKOLLISIONEN KOMMEN!


        // NEU: Software-Endanschläge (< 180° Gesamtweg gegen Gehäuse-Kollision; bei Montage feinjustieren)
        private const int MIN_ANGLE_DEG = -40;
        private const int MAX_ANGLE_DEG = 40;

        // Ausschwing-/Bremszeit in ms nach Loslassen, bevor die Ruheposition fixiert wird
        // (wird als Bytes 4..5 in 0x301 an den RP2350 übergeben; bei Montage ggf. anpassen)
        private const ushort HOLD_SETTLE_MS = 300;


     //WICHTIG: UNBEDINGT NOCH ÄNDERN, SONST KANN ES ZU GEHÄUSEKOLLISIONEN KOMMEN!
        //
    //
//




        // NEU: Steuer-Modi für Byte 3 im CAN-Frame an den RP2350
        private const byte MODE_MOVE = 0x00; // Move to target position
        private const byte MODE_HOLD = 0x01; // Hold current position
        private const byte STATUS_FLAG_OVERCURRENT = 0x01; // Status-Flag aus Byte 3 von 0x4B1 (Bit 0 = Kraftabschaltung ausgelöst)


        // NEU: Status-Merker für Loslass-Erkennung und Start-Synchronisation ohne Referenzfahrt
        private bool _isMovingManually      = false;
        private bool _isMovingAutomatically = false;
        private bool _isPositionInitialized = false;
        private bool _syncTargetWithActual  = false;
        private bool _wasOvercurrentTripped = false; // Verhindert mehrfaches Loggen derselben Überstrom-Abschaltung

        // NEU: Merker für letzte manuell gesendete Geschwindigkeit (verhindert CAN-/Log-Spam beim Halten)
        private int _lastManualVelPct = -1;

        private int _servo01Position = 0;
        public int Servo01Position
        {
            get => _servo01Position;
            set => SetProperty(ref _servo01Position, value);
        }

    // NEU: Betriebsart aus Dropdown: 0 = Handbetrieb (Standard), 1 = Automatikbetrieb
        private int _servo01OperationModeIndex = 0;
        public int Servo01OperationModeIndex
        {
            get => _servo01OperationModeIndex;
            set
            {
                int clamped = Math.Clamp(value, 0, 1);
                if (SetProperty(ref _servo01OperationModeIndex, clamped))
                {
                    OnPropertyChanged(nameof(IsAutomaticMode));

                    // Sicherheithalt beim Umschalten (z.B. zurück in Handbetrieb)
                    if (_isMovingManually || _isMovingAutomatically)
                    {
                        _isMovingManually = false;
                        _isMovingAutomatically = false;
                        _syncTargetWithActual = true;
                        _lastManualVelPct = -1;
                        Servo01Position = ActualServo01Position;
                        SendGripper(GRIPPER_Servo01_ID_SEND, Servo01Position, MODE_HOLD);
                    }
                }
            }
        }

        public bool IsAutomaticMode => Servo01OperationModeIndex == 1;

    // GEÄNDERT: Umbenannt von Joint1Speed auf Servo01VelPct (wird als 'vel' in Byte 2 über CAN gesendet)
        private int _servo01VelPct = 100;
        public int Servo01VelPct
        {
            get => _servo01VelPct;
            set
            {
                int clamped = Math.Clamp(value, 0, 100);
                if (SetProperty(ref _servo01VelPct, clamped) && (_isMovingManually || _isMovingAutomatically))
                {
                    _lastManualVelPct = clamped;
                    SendGripper(GRIPPER_Servo01_ID_SEND, Servo01Position, MODE_MOVE);
                }
            }
        }

        // 1. separates Drehmomentlimit: ÖFFNEN (0..100 %, wird als Byte 6 gesendet)
        private int _servo01TorqueLimitOpenPct = 100;
        public int Servo01TorqueLimitOpenPct
        {
            get => _servo01TorqueLimitOpenPct;
            set
            {
                int clamped = Math.Clamp(value, 0, 100);
                if (SetProperty(ref _servo01TorqueLimitOpenPct, clamped) && (_isMovingManually || _isMovingAutomatically))
                {
                    SendGripper(GRIPPER_Servo01_ID_SEND, Servo01Position, MODE_MOVE);
                }
            }
        }

        // 2. separates Drehmomentlimit: SCHLIESSEN (0..100 %, wird als Byte 7 gesendet)
        private int _servo01TorqueLimitClosePct = 100;
        public int Servo01TorqueLimitClosePct
        {
            get => _servo01TorqueLimitClosePct;
            set
            {
                int clamped = Math.Clamp(value, 0, 100);
                if (SetProperty(ref _servo01TorqueLimitClosePct, clamped) && (_isMovingManually || _isMovingAutomatically))
                {
                    SendGripper(GRIPPER_Servo01_ID_SEND, Servo01Position, MODE_MOVE);
                }
            }
        }

        // ================= HARDWARE FEEDBACK (J1 NEU) =================
        private int _actualServo01Position = 0;

        public int ActualServo01Position
        {
            get => _actualServo01Position;
            set => SetProperty(ref _actualServo01Position, value);
        }

        // Live-Anzeige der aktuellen Motorlast in % vom Maximaldrehmoment (aus Byte 2 von 0x4B1)
        private int _actualServo01TorquePct = 0;
        public int ActualServo01TorquePct
        {
            get => _actualServo01TorquePct;
            set => SetProperty(ref _actualServo01TorquePct, value);
        }

        // Statustext für die GUI (z. B. "OK" oder "Kraftlimit erreicht (...) eingefroren")
        private string _servo01StatusText = "OK";
        public string Servo01StatusText
        {
            get => _servo01StatusText;
            set => SetProperty(ref _servo01StatusText, value);
        }

        public MechProAViewModel(UsbCANWrapper can)
        {
            this.can = can;
            GripperCommand = new RelayCommand<string>(ExecuteGripperCommand);

            if (this.can != null)
            {
    // ENTFERNT: Registrierung für GRIPPER_J2_J3_ID_RECV
                // Register the single feedback ID that contains data for both joints
                this.can.RegisterCallback(GRIPPER_Servo01_ID_RECV, ProcessIncomingCanMessage);
            }
        }

        // ================= COMMAND =================
        public RelayCommand<string> GripperCommand { get; }

    // ENTFERNT: Alle UI- und Feedback-Properties für Joint 2 und Joint 3


        // ================= CAN RECEIVE LOGIC =================

        private void ProcessIncomingCanMessage(ushort rxId, byte[] payload)
        {
            // ENTFERNT: Auswertung für GRIPPER_J2_J3_ID_RECV
            if (rxId == GRIPPER_Servo01_ID_RECV && payload.Length >= 2)
            {
                int CurrentDeg = (short)((payload[0] << 8) | payload[1]);
                ActualServo01Position = CurrentDeg;

                // NEU: Beim allerersten empfangenen Istwert Soll- und Ist-Position angleichen,
                // damit der Greifer nach dem Einschalten beim ersten Klick nicht ruckartig auf 0° springt
                if (!_isPositionInitialized || _syncTargetWithActual)
                {
                    Servo01Position = ActualServo01Position;
                    _isPositionInitialized = true;
                }

                // Byte 2 (aktuelle Last in %) und Byte 3 (Überstrom-Statusflag) auswerten
                if (payload.Length >= 4)
                {
                    ActualServo01TorquePct = Math.Clamp((int)payload[2], 0, 100);
                    bool overcurrentTripped = (payload[3] & STATUS_FLAG_OVERCURRENT) != 0;

                    if (overcurrentTripped)
                    {
                        Servo01StatusText = $"Kraftlimit erreicht ({CurrentDeg}° eingefroren)";
                        if (!_wasOvercurrentTripped)
                        {
                            _isMovingManually = false;
                            _isMovingAutomatically = false;
                            _syncTargetWithActual = true;
                            Servo01Position = CurrentDeg;
                            MainWindowViewModel.Instance?.LogToControlBox(
                                $"[SCHUTZ] Servo 01 Kraftabschaltung bei {CurrentDeg}° (Last: {ActualServo01TorquePct} %)");
                        }
                    }
                    else
                    {
                        Servo01StatusText = "OK";
                    }

                    _wasOvercurrentTripped = overcurrentTripped;
                }
            }
        }



        // ================= COMMAND LOGIC =================

        private void ExecuteGripperCommand(string? cmd)
        {
            switch (cmd)
            {

                // GEÄNDERT
                case "Servo01_INC":
                    if (IsAutomaticMode)
                    {
                        _isMovingManually = false;
                        _isMovingAutomatically = true;
                        _syncTargetWithActual = false;
                        _lastManualVelPct = -1;
                        Servo01Position = MIN_ANGLE_DEG;
                        SendGripper(GRIPPER_Servo01_ID_SEND, Servo01Position, MODE_MOVE);
                    }
                    else if (!_isMovingManually || Servo01Position != MIN_ANGLE_DEG || Servo01VelPct != _lastManualVelPct)
                    {
                        _isMovingManually = true;
                        _isMovingAutomatically = false;
                        _syncTargetWithActual = false;
                        _lastManualVelPct = Servo01VelPct;
                        Servo01Position = MIN_ANGLE_DEG;
                        SendGripper(GRIPPER_Servo01_ID_SEND, Servo01Position, MODE_MOVE);
                    }
                    break;

                case "Servo01_DEC":
                    if (IsAutomaticMode)
                    {
                        _isMovingManually = false;
                        _isMovingAutomatically = true;
                        _syncTargetWithActual = false;
                        _lastManualVelPct = -1;
                        Servo01Position = MAX_ANGLE_DEG;
                        SendGripper(GRIPPER_Servo01_ID_SEND, Servo01Position, MODE_MOVE);
                    }
                    else if (!_isMovingManually || Servo01Position != MAX_ANGLE_DEG || Servo01VelPct != _lastManualVelPct)
                    {
                        _isMovingManually = true;
                        _isMovingAutomatically = false;
                        _syncTargetWithActual = false;
                        _lastManualVelPct = Servo01VelPct;
                        Servo01Position = MAX_ANGLE_DEG;
                        SendGripper(GRIPPER_Servo01_ID_SEND, Servo01Position, MODE_MOVE);
                    }
                    break;


                // ENTFERNT: J1_HOLD, J2_INC, J2_DEC, J3_INC, J3_DEC

                // GEÄNDERT
                case "Servo01_HOLD":
                    if (_isMovingManually)
                    {
                        _isMovingManually = false;
                        _syncTargetWithActual = true;
                        _lastManualVelPct = -1;
                        Servo01Position = ActualServo01Position;
                        SendGripper(GRIPPER_Servo01_ID_SEND, Servo01Position, MODE_HOLD);
                    }
                    break;

                // NEU: Sofort-Stopp für den Stopp-Taster im Automatikbetrieb
                case "Servo01_STOP":
                    _isMovingManually = false;
                    _isMovingAutomatically = false;
                    _syncTargetWithActual = true;
                    _lastManualVelPct = -1;
                    Servo01Position = ActualServo01Position;
                    SendGripper(GRIPPER_Servo01_ID_SEND, Servo01Position, MODE_HOLD);
                    break;

                // NEU: Fährt den Greifer direkt zurück auf die Mittelstellung (0°)
                case "Servo01_CENTER":
                    _isMovingManually = false;
                    _isMovingAutomatically = IsAutomaticMode;
                    _syncTargetWithActual = false;
                    _lastManualVelPct = -1;
                    _isPositionInitialized = true; // Damit die Mittelstellung nicht wieder auf die aktuelle Ist-Position springt
                    Servo01Position = 0;
                    SendGripper(GRIPPER_Servo01_ID_SEND, 0, MODE_MOVE);
                    break;
            }
        }

        // ================= CAN PACKING =================

    // Wandelt 0..100 % Geschwindigkeit in ST3215 velByte um (100 % -> 0 = Max, 0 % -> 1 = Min)
        private static byte VelocityPctToServoByte(int velPct)
        {
            int clamped = Math.Clamp(velPct, 0, 100);
            if (clamped >= 100) return 0; // ST3215: 0 = ungedrosselte Maximalgeschwindigkeit
            if (clamped <= 0)   return 1; // ST3215: 1 = langsamste Stufe (12 Steps/s)
            return (byte)Math.Clamp((int)Math.Round(clamped * 255.0 / 100.0), 1, 254);
        }

    // GEÄNDERT: Parameter 'byte mode' ergänzt (0x00 = MOVE, 0x01 = HOLD)
        private void SendGripper(ushort canId, int targetPosition, byte mode)
        {
    //GEÄNDERT: Kollisionsschutz-Grenzen für die Greifer-Position (Servo01) eingefügt, damit der Greifer nicht über die Gehäusekante hinaus fährt
            targetPosition = Math.Clamp(targetPosition, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
            if (canId == GRIPPER_Servo01_ID_SEND) Servo01Position = targetPosition;

    //NEU: Prüfung auf geöffnete CAN-Verbindung mit Konsolen-Log
            if (can == null || !can.IsOpen)
            {
                MainWindowViewModel.Instance?.LogToControlBox("CAN-Interface nicht verbunden.");
                return;
            }

    // ENTFERNT: Auswertung für GRIPPER_J2_ID_SEND und GRIPPER_J3_ID_SEND

            // Cast to short (Int16) so negative numbers pack correctly into bytes
            short signedPos = (short)targetPosition;

            byte high = (byte)((signedPos >> 8) & 0xFF);
            byte low = (byte)(signedPos & 0xFF);

            // GEÄNDERT: Sendet den eingestellten 'vel'-Wert statt fest 0x00
            byte vel = VelocityPctToServoByte(Servo01VelPct);

            // NEU: Hold-Delay (16-Bit ms, Big-Endian) für Bytes 4 und 5 verpacken
            byte delayHi = (byte)((HOLD_SETTLE_MS >> 8) & 0xFF);
            byte delayLo = (byte)(HOLD_SETTLE_MS & 0xFF);

            // NEU: Beide separaten Drehmomentlimits für Bytes 6 und 7 verpacken
            byte limitOpenPct   = (byte)Math.Clamp(Servo01TorqueLimitOpenPct, 0, 100);
            byte limitClosePct  = (byte)Math.Clamp(Servo01TorqueLimitClosePct, 0, 100);

    // GEÄNDERT: Auf 8 Bytes erweitert
            byte[] payload = new byte[8]
            {
                high,
                low,
                vel,
                mode,
                delayHi,
                delayLo,
                limitOpenPct,
                limitClosePct
            };

            can.SendFrame(canId, payload);

            // NEU: Ausgabe zusätzlich in das Konsolenfenster der GUI
            string modeText = (mode == MODE_HOLD) ? "HOLD" : "MOVE";
            string logMsg = $"[CAN-TX] Servo 01 (0x{canId:X3}) [{modeText}] -> Soll: {targetPosition}° | Vel: {Servo01VelPct}% (Byte:{vel}) | LimOpen: {limitOpenPct}% | LimClose: {limitClosePct}% | Bytes: {string.Join(" ", payload.Select(b => b.ToString("X2")))}";
            Console.WriteLine(logMsg);
            MainWindowViewModel.Instance?.LogToControlBox(logMsg);
        }
    }
}