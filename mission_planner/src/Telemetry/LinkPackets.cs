// SPDX-License-Identifier: Apache-2.0
using System;
using System.Runtime.CompilerServices;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // Each packet that Mission Planner receives, on its reader thread. Mission Planner stores the values of a packet before the
    // next packet comes, but possibly after a reader here got it. Use this in place of MAVLinkInterface.OnPacketReceived and
    // OnPacketSent: these events have no lock, and Mission Planner also subscribes, for example when it finds an aircraft.
    // Two subscriptions at the same moment can lose one of them, and then the values of Mission Planner stop. NOMAD tells the
    // loss of its own subscription (Flight Alerts Off), but it cannot detect the loss of one of Mission Planner. So NOMAD
    // subscribes one time to each link object, as early as possible, and never ends it.
    internal static class LinkPackets
    {
        private static readonly ConditionalWeakTable<MAVLinkInterface, object> _watched =
            new ConditionalWeakTable<MAVLinkInterface, object>();

        // It is safe to add and remove a reader on each thread. A removed reader can get one more packet.
        internal static event Action<MAVLinkInterface, MAVLink.MAVLinkMessage> Received;

        // Each packet that this computer sent, on the thread of the sender, after the write. Not after a write that failed,
        // but also when the link closed before the write.
        internal static event Action<MAVLinkInterface, MAVLink.MAVLinkMessage> Sent;

        // Call this before the link opens, if possible.
        internal static void Watch(MAVLinkInterface link)
        {
            if (link == null) { return; }
            lock (_watched)
            {
                if (_watched.TryGetValue(link, out _)) { return; }
                _watched.Add(link, new object());
                link.OnPacketReceived += (sender, message) => Raise(Received, sender, message);
                // Not a static method: Mission Planner reads the target object of this handler and throws without one.
                link.OnPacketSent += (sender, message) => Raise(Sent, sender, message);
            }
        }

        private static void Raise(Action<MAVLinkInterface, MAVLink.MAVLinkMessage> readers, object sender,
            MAVLink.MAVLinkMessage message)
        {
            if (readers == null) { return; }
            // A failed reader must not stop the other readers or Mission Planner.
            foreach (Action<MAVLinkInterface, MAVLink.MAVLinkMessage> reader in readers.GetInvocationList())
            { Guard.Try("Packet reader", () => reader((MAVLinkInterface)sender, message), Guard.Notify); }
        }
    }
}
