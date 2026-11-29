using System.Collections.Generic;
using System;

namespace UStallGUI.Helpers
{
    public class ConsoleLog
    {
        private readonly object _lock = new();
        private readonly Queue<string> recentMessages = new();
        private readonly List<string> fullHistory = new();
        private int counter = 1;

        public string CurrentText { get; private set; } = string.Empty;

        public string Add(string message)
        {
            lock (_lock)
            {
                string entry = $"[{counter++}] - {message}";
                recentMessages.Enqueue(entry);
                fullHistory.Add(entry);

                if (recentMessages.Count > 50)
                    recentMessages.Dequeue();

                CurrentText = string.Join(Environment.NewLine, recentMessages);
                return CurrentText;
            }
        }

        public IEnumerable<string> GetFullHistory()
        {
            lock (_lock)
            {
                return new List<string>(fullHistory);
            }
        }
    }

}
