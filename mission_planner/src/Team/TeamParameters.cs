// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    internal static class TeamParameters
    {
        // The complete parameter list of a disarmed aircraft in Mission Planner's own format, else null.
        internal static string Read(MAVLinkInterface connection)
        {
            var vehicle = connection?.BaseStream?.IsOpen == true ? connection.MAV : null;
            var list = vehicle?.param;
            if (list == null || vehicle.cs.armed || list.TotalReported <= 0 || list.Count < list.TotalReported)
            { return null; }
            return Format(list.Keys.ToDictionary(name => name, name => list[name].Value));
        }

        // One "name: team → aircraft" line for each parameter that is not the same.
        internal static List<string> Differences(string team, string aircraft)
        {
            var old = Lines(team); var now = Lines(aircraft);
            return old.Keys.Union(now.Keys).OrderBy(name => name, System.StringComparer.Ordinal)
                .Select(name => new { name, from = old.TryGetValue(name, out string a) ? a : "not there",
                    to = now.TryGetValue(name, out string b) ? b : "not there" })
                .Where(item => item.from != item.to)
                .Select(item => item.name + ": " + item.from + " → " + item.to).ToList();
        }

        // If a name is there two times, the last value wins, as in Mission Planner.
        private static Dictionary<string, string> Lines(string text) =>
            text.Split('\n').Select(line => line.Trim().Split(','))
            .Where(parts => parts.Length == 2).GroupBy(parts => parts[0])
            .ToDictionary(group => group.Key, group => group.Last()[1]);

        // Sorted, so that two versions are easy to compare. STAT_ values are counters, not settings.
        internal static string Format(IEnumerable<KeyValuePair<string, double>> values)
        {
            var text = new StringBuilder();
            foreach (var item in values.Where(item => !item.Key.StartsWith("STAT_"))
                .OrderBy(item => item.Key, System.StringComparer.Ordinal))
            {
                text.Append(item.Key).Append(',')
                    .Append(((float)item.Value).ToString("R", CultureInfo.InvariantCulture)).Append('\n');
            }
            return text.ToString();
        }
    }
}
