// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
using System.Reflection;
using System.Reflection.Emit;
using System.Threading;
using MissionPlanner;
using PacketHandler = System.EventHandler<MAVLink.MAVLinkMessage>;

namespace NOMAD.MissionPlanner
{
    // Each packet that Mission Planner receives, on its reader thread. Mission Planner stores the values of a packet before the
    // next packet comes, but possibly after a reader here got it. Use this in place of MAVLinkInterface.OnPacketReceived and
    // OnPacketSent: these events have no lock, and Mission Planner also subscribes, for example when it finds an aircraft.
    // Two subscriptions at the same moment can lose one of them. So NOMAD adds its handler in one atomic step, which cannot
    // lose a handler of Mission Planner. Mission Planner can still lose the handler of NOMAD, so each Watch adds it again
    // if it is missing. NOMAD never removes it.
    internal static class LinkPackets
    {
        // The event field of a link, a new value and the expected value. It returns the value from before.
        private delegate PacketHandler Exchange(MAVLinkInterface link, PacketHandler value, PacketHandler expected);
        private static readonly Exchange _received = ExchangeOf("_OnPacketReceived"), _sent = ExchangeOf("_OnPacketSent");
        // Not static methods: Mission Planner reads the target object of these handlers and throws without one.
        private static readonly PacketHandler _raiseReceived = (sender, message) => Raise(Received, sender, message),
            _raiseSent = (sender, message) => Raise(Sent, sender, message);

        // It is safe to add and remove a reader on each thread. A removed reader can get one more packet.
        internal static event Action<MAVLinkInterface, MAVLink.MAVLinkMessage> Received;

        // Each packet that this computer sent, on the thread of the sender, after the write. Not after a write that failed,
        // but also when the link closed before the write.
        internal static event Action<MAVLinkInterface, MAVLink.MAVLinkMessage> Sent;

        // Call this before the link opens, if possible, and again while NOMAD uses the link.
        internal static void Watch(MAVLinkInterface link)
        {
            if (link == null) { return; }
            Add(link, _received, _raiseReceived);
            Add(link, _sent, _raiseSent);
        }

        private static void Add(MAVLinkInterface link, Exchange exchange, PacketHandler handler)
        {
            var present = exchange(link, null, null);
            while (present?.GetInvocationList().Contains(handler) != true)
            {
                var before = exchange(link, (PacketHandler)Delegate.Combine(present, handler), present);
                if (ReferenceEquals(before, present)) { return; }
                present = before;
            }
        }

        // Interlocked.CompareExchange on a private field of Mission Planner. Reflection has no atomic write.
        private static Exchange ExchangeOf(string name)
        {
            var field = typeof(MAVLinkInterface).GetField(name, BindingFlags.Instance | BindingFlags.NonPublic);
            if (field?.FieldType != typeof(PacketHandler))
            { throw new MissingFieldException("This Mission Planner has no " + name + ": NOMAD cannot read its packets."); }
            var method = new DynamicMethod("Exchange" + name, typeof(PacketHandler),
                new[] { typeof(MAVLinkInterface), typeof(PacketHandler), typeof(PacketHandler) }, typeof(MAVLinkInterface), true);
            var code = method.GetILGenerator();
            code.Emit(OpCodes.Ldarg_0); code.Emit(OpCodes.Ldflda, field); code.Emit(OpCodes.Ldarg_1); code.Emit(OpCodes.Ldarg_2);
            code.Emit(OpCodes.Call, typeof(Interlocked).GetMethods().Single(item => item.Name == "CompareExchange" &&
                item.IsGenericMethodDefinition).MakeGenericMethod(typeof(PacketHandler)));
            code.Emit(OpCodes.Ret);
            return (Exchange)method.CreateDelegate(typeof(Exchange));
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
