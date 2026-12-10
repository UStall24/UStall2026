using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;

namespace UStallGUI.Helpers
{
    public readonly record struct PixhawkParamEntry(
        string Name,
        float Value,
        int QgcType = 9,
        int VehicleId = 1,
        int ComponentId = 1);

    public sealed record PixhawkParamsParseResult(
        IReadOnlyList<PixhawkParamEntry> Entries,
        IReadOnlyList<string> Warnings);

    /// <summary>
    /// Parses and writes ArduPilot / QGroundControl <c>.params</c> files (as well as
    /// Mission Planner <c>NAME,VALUE</c> files) and loads the embedded ArduSub parameter
    /// catalog used for full Pixhawk parameter downloads over CAN.
    /// </summary>
    public static class PixhawkParamsFileHelper
    {
        public const int MaxParamNameLength = 16;

        // MAV_PARAM_TYPE values used by QGroundControl .params files
        public const int QgcTypeInt8 = 2;
        public const int QgcTypeInt16 = 4;
        public const int QgcTypeInt32 = 6;
        public const int QgcTypeReal32 = 9;

        private const string DefaultParamsResourceName = "UStallGUI.Resources.default.params";
        private const string OverlayParamsResourceName = "UStallGUI.Resources.ustall_overlay.params";

        // Parameters that are only exposed by ArduSub when optional features (e.g. CUST_ROT_ENABLE=1)
        // are enabled and therefore may not appear in a stock default.params export.
        private static readonly (string Name, int QgcType)[] ExtraKnownParameters =
        {
            ("CUST_ROT1_ROLL", QgcTypeReal32),
            ("CUST_ROT1_PITCH", QgcTypeReal32),
            ("CUST_ROT1_YAW", QgcTypeReal32),
            ("CUST_ROT2_ROLL", QgcTypeReal32),
            ("CUST_ROT2_PITCH", QgcTypeReal32),
            ("CUST_ROT2_YAW", QgcTypeReal32),
        };

        /// <summary>
        /// Loads the sorted catalog of all known ArduSub parameter names and their QGC types
        /// from the embedded <c>default.params</c> and <c>ustall_overlay.params</c> resources.
        /// </summary>
        public static IReadOnlyList<PixhawkParamEntry> LoadDefaultParameterCatalog()
        {
            var catalog = new Dictionary<string, PixhawkParamEntry>(StringComparer.OrdinalIgnoreCase);

            MergeEmbeddedResource(catalog, DefaultParamsResourceName);
            MergeEmbeddedResource(catalog, OverlayParamsResourceName);

            foreach (var (name, qgcType) in ExtraKnownParameters)
            {
                if (!catalog.ContainsKey(name))
                {
                    catalog[name] = new PixhawkParamEntry(name, 0f, qgcType);
                }
            }

            return catalog.Values
                .OrderBy(e => e.Name, StringComparer.Ordinal)
                .ToList();
        }

        private static void MergeEmbeddedResource(Dictionary<string, PixhawkParamEntry> catalog, string resourceName)
        {
            var assembly = Assembly.GetExecutingAssembly();
            using Stream? stream = assembly.GetManifestResourceStream(resourceName);
            if (stream == null)
                return;

            using var reader = new StreamReader(stream, Encoding.UTF8);
            var parsed = ParseLines(ReadAllLines(reader));
            foreach (var entry in parsed.Entries)
            {
                catalog[entry.Name] = entry;
            }
        }

        private static IEnumerable<string> ReadAllLines(TextReader reader)
        {
            string? line;
            while ((line = reader.ReadLine()) != null)
            {
                yield return line;
            }
        }

        public static PixhawkParamsParseResult ParseFile(string filePath)
        {
            if (string.IsNullOrWhiteSpace(filePath))
                throw new ArgumentException("File path is empty.", nameof(filePath));

            return ParseLines(File.ReadLines(filePath, Encoding.UTF8));
        }

        /// <summary>
        /// Parses QGroundControl <c>.params</c> lines (<c>VehicleId ComponentId Name Value [Type]</c>)
        /// and Mission Planner lines (<c>Name,Value</c> or <c>Name Value</c>).
        /// Blank lines and <c>#</c> comment lines are ignored. Duplicate parameter names use the last value.
        /// </summary>
        public static PixhawkParamsParseResult ParseLines(IEnumerable<string> lines)
        {
            var orderedNames = new List<string>();
            var entriesByName = new Dictionary<string, PixhawkParamEntry>(StringComparer.OrdinalIgnoreCase);
            var warnings = new List<string>();

            int lineNum = 0;
            foreach (string rawLine in lines)
            {
                lineNum++;
                if (string.IsNullOrWhiteSpace(rawLine))
                    continue;

                string trimmed = rawLine.Trim();
                if (trimmed.StartsWith('#') || trimmed.StartsWith("//", StringComparison.Ordinal))
                    continue;

                if (!TryParseLine(trimmed, out var entry, out string? error))
                {
                    warnings.Add($"Line {lineNum}: {error}");
                    continue;
                }

                if (entriesByName.ContainsKey(entry.Name))
                {
                    warnings.Add($"Line {lineNum}: duplicate parameter '{entry.Name}' (using latest value).");
                }
                else
                {
                    orderedNames.Add(entry.Name);
                }

                entriesByName[entry.Name] = entry;
            }

            var result = new List<PixhawkParamEntry>(orderedNames.Count);
            foreach (string name in orderedNames)
            {
                result.Add(entriesByName[name]);
            }

            return new PixhawkParamsParseResult(result, warnings);
        }

        private static bool TryParseLine(string line, out PixhawkParamEntry entry, out string? error)
        {
            entry = default;
            error = null;

            string rawName;
            string rawValue;
            int vehicleId = 1;
            int componentId = 1;
            int qgcType = QgcTypeReal32;

            // Check whitespace/tab-separated formats first (QGroundControl 4-5 columns or 2-column Name Value)
            string[] wsParts = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            if (wsParts.Length >= 4 &&
                int.TryParse(wsParts[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out int vid) &&
                int.TryParse(wsParts[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out int cid))
            {
                vehicleId = vid;
                componentId = cid;
                rawName = wsParts[2];
                rawValue = wsParts[3];
                if (wsParts.Length >= 5 &&
                    int.TryParse(wsParts[4], NumberStyles.Integer, CultureInfo.InvariantCulture, out int parsedType))
                {
                    qgcType = parsedType;
                }
            }
            else if (line.Contains(','))
            {
                // Mission Planner CSV format: NAME,VALUE (with optional inline # comment)
                string beforeComment = line.Split('#', 2)[0];
                string[] csvParts = beforeComment.Split(',', StringSplitOptions.TrimEntries);
                if (csvParts.Length < 2)
                {
                    error = "expected 'NAME,VALUE'";
                    return false;
                }
                rawName = csvParts[0];
                rawValue = csvParts[1];
            }
            else if (wsParts.Length >= 2)
            {
                // Simple 2-column format: NAME VALUE
                rawName = wsParts[0];
                rawValue = wsParts[1];
            }
            else
            {
                error = "unrecognized parameter line format";
                return false;
            }

            string normalizedName = rawName.Trim().ToUpperInvariant();
            if (!IsValidParamName(normalizedName))
            {
                error = $"invalid parameter name '{rawName}'";
                return false;
            }

            if (!float.TryParse(rawValue.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out float parsedVal) ||
                !float.IsFinite(parsedVal))
            {
                error = $"invalid numeric value '{rawValue}' for '{normalizedName}'";
                return false;
            }

            entry = new PixhawkParamEntry(normalizedName, parsedVal, qgcType, vehicleId, componentId);
            return true;
        }

        public static bool IsValidParamName(string name)
        {
            if (string.IsNullOrEmpty(name) || name.Length > MaxParamNameLength)
                return false;

            foreach (char c in name)
            {
                if (c < 0x20 || c > 0x7E)
                    return false;
            }
            return true;
        }

        public static void WriteFile(string filePath, IEnumerable<PixhawkParamEntry> entries, string? note = null)
        {
            if (string.IsNullOrWhiteSpace(filePath))
                throw new ArgumentException("File path is empty.", nameof(filePath));

            var sorted = entries
                .OrderBy(e => e.Name, StringComparer.Ordinal)
                .ToList();

            var sb = new StringBuilder(sorted.Count * 42 + 256);
            sb.AppendLine("# Onboard parameters for Vehicle 1");
            sb.AppendLine("#");
            sb.AppendLine("# Stack: ArduPilot");
            sb.AppendLine("# Vehicle: Sub");
            sb.AppendLine("# Exported by: UStall GUI (CAN Bridge)");
            sb.AppendLine($"# Exported UTC: {DateTime.UtcNow:yyyy-MM-ddTHH:mm:ssZ}");
            if (!string.IsNullOrWhiteSpace(note))
                sb.AppendLine($"# Note: {note}");
            sb.AppendLine("#");
            sb.AppendLine("# Vehicle-Id Component-Id Name Value Type");

            foreach (var entry in sorted)
            {
                string formattedValue = FormatQgcValue(entry.Value, entry.QgcType);
                sb.Append(entry.VehicleId.ToString(CultureInfo.InvariantCulture));
                sb.Append('\t');
                sb.Append(entry.ComponentId.ToString(CultureInfo.InvariantCulture));
                sb.Append('\t');
                sb.Append(entry.Name);
                sb.Append('\t');
                sb.Append(formattedValue);
                sb.Append('\t');
                sb.AppendLine(entry.QgcType.ToString(CultureInfo.InvariantCulture));
            }

            File.WriteAllText(filePath, sb.ToString(), new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
        }

        private static string FormatQgcValue(float value, int qgcType)
        {
            // MAV_PARAM_TYPE 1..6 are integer types (UINT8..INT32); 9 is REAL32
            bool isIntegerType = qgcType >= 1 && qgcType <= 6;
            if (isIntegerType && value >= int.MinValue && value <= int.MaxValue && MathF.Truncate(value) == value)
            {
                return ((int)value).ToString(CultureInfo.InvariantCulture);
            }

            return ((double)value).ToString("F18", CultureInfo.InvariantCulture);
        }

        /// <summary>
        /// Attempts to locate the repository's <c>ROV\pixhawk\firmware</c> folder as a convenient
        /// initial directory for Open/Save file dialogs.
        /// </summary>
        public static string? TryFindFirmwareDirectory()
        {
            string? dir = AppContext.BaseDirectory;
            for (int depth = 0; depth < 8 && !string.IsNullOrEmpty(dir); depth++)
            {
                string candidate = Path.Combine(dir, "ROV", "pixhawk", "firmware");
                if (Directory.Exists(candidate))
                    return candidate;

                dir = Directory.GetParent(dir)?.FullName;
            }

            return null;
        }
    }
}
