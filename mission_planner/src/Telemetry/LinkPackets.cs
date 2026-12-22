// SPDX-License-Identifier: Apache-2.0
using System;
using System.Runtime.CompilerServices;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // Each packet that Mission Planner receives, on its reader thread. Mission Planner stores the values of a packet before the
    // next packet comes, but possibly after a reader here got it. Use this in place of MAVLinkInterface.OnPacketReceived: that
    // event has no lock, and Mission Planner also subscribes when it finds an aircraft.
    // Two subscriptions at the same moment can lose one of them, and then the values of Mission Planner stop. So NOMAD
    // subscribes one time to each link object, as early as possible, and never ends it.
    internal static class LinkPackets
    {
        private static readonly ConditionalWeakTable<MAVLinkInterface, object> _watched =
            new ConditionalWeakTable<MAVLinkInterface, object>();

        // It is safe to add and remove a reader on each thread. A removed reader can get one more packet.
        internal static event Action<MAVLinkInterface, MAVLink.MAVLinkMessage> Received;

        // Call this before the link opens, if possible.
        internal static void Watch(MAVLinkInterface link)
        {
            if (link == null) { return; }
            lock (_watched)
            {
                if (_watched.TryGetValue(link, out _)) { return; }
                _watched.Add(link, new object());
                link.OnPacketReceived += Receive;
            }
        }

        private static void Receive(object sender, MAVLink.MAVLinkMessage message)
        {
            var readers = Received;
            if (readers == null) { return; }
            // A failed reader must not stop the other readers or Mission Planner.
            foreach (Action<MAVLinkInterface, MAVLink.MAVLinkMessage> reader in readers.GetInvocationList())
            { Guard.Try("Packet reader", () => reader((MAVLinkInterface)sender, message), Guard.Notify); }
        }
    }
}
