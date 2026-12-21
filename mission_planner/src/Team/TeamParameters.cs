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
            if (list == null || vehicle.cs.armed || list.TotalReported <= 0 || list.Count < list.TotalReported) { return null; }
            return Format(list.Keys.ToDictionary(name => name, name => list[name].Value));
        }

        // Sorted, so that two versions are easy to compare. STAT_ values are counters, not settings.
        internal static string Format(IEnumerable<KeyValuePair<string, double>> values)
        {
            var text = new StringBuilder();
            foreach (var item in values.Where(item => !item.Key.StartsWith("STAT_")).OrderBy(item => item.Key, System.StringComparer.Ordinal))
            { text.Append(item.Key).Append(',').Append(((float)item.Value).ToString("R", CultureInfo.InvariantCulture)).Append('\n'); }
            return text.ToString();
        }
    }
}
