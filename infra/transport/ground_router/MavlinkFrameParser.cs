// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
namespace NOMAD.MissionPlanner
{
    internal class MavlinkFrameParser
    {
        // The frames with a wrong checksum. The search for the next frame continues in the bytes of the wrong one.
        public long ResyncCount;
        public long FramesEmitted;

        private const byte STX_V1 = 0xFE;
        private const byte STX_V2 = 0xFD;
        private const int MAX_FRAME = 280; // v2 + signature

        private readonly byte[] _buf = new byte[MAX_FRAME];
        private int _len;

        public void Push(byte[] data, int length, Action<MavlinkFrame> onFrame)
        {
            for (int i = 0; i < length; i++)
            {
                if (_len == 0 && !IsStart(data[i])) { continue; }
                _buf[_len++] = data[i];
                // A wrong frame can hold more than one good frame.
                while (_len >= 3 && _len >= FrameLength())
                {
                    int frameLength = FrameLength();
                    if (ChecksumMatches())
                    {
                        EmitFrame(frameLength, onFrame);
                        KeepFromNextStart(frameLength);
                    }
                    else
                    {
                        ResyncCount++;
                        KeepFromNextStart(1);
                    }
                }
            }
        }

        private static bool IsStart(byte value) => value == STX_V1 || value == STX_V2;

        // Header, payload and checksum. The third byte of a v2 frame has the flag for a signature of 13 bytes.
        private int FrameLength() =>
            _buf[0] == STX_V1 ? 6 + _buf[1] + 2 : 10 + _buf[1] + 2 + ((_buf[2] & 0x01) != 0 ? 13 : 0);

        private void KeepFromNextStart(int from)
        {
            while (from < _len && !IsStart(_buf[from])) { from++; }
            _len -= from;
            Buffer.BlockCopy(_buf, from, _buf, 0, _len);
        }

        private bool ChecksumMatches()
        {
            bool v2 = _buf[0] == STX_V2;
            int end = (v2 ? 10 : 6) + _buf[1];
            uint msgid = v2 ? (uint)(_buf[7] | (_buf[8] << 8) | (_buf[9] << 16)) : _buf[5];
            ushort crc = MavlinkChecksum.Of(_buf, end);
            ushort received = (ushort)(_buf[end] | (_buf[end + 1] << 8));
            byte? extra = MavlinkChecksum.Extra(msgid);
            return extra.HasValue
                ? MavlinkChecksum.Add(crc, extra.Value) == received
                : MavlinkChecksum.SomeExtraGives(crc, received);
        }

        private void EmitFrame(int length, Action<MavlinkFrame> onFrame)
        {
            FramesEmitted++;
            bool v2 = _buf[0] == STX_V2;
            byte payloadLen = _buf[1];

            byte seq, sysid, compid;
            uint msgid;
            int payloadOffset;

            if (v2)
            {
                seq = _buf[4];
                sysid = _buf[5];
                compid = _buf[6];
                msgid = (uint)(_buf[7] | (_buf[8] << 8) | (_buf[9] << 16));
                payloadOffset = 10;
            }
            else
            {
                seq = _buf[2];
                sysid = _buf[3];
                compid = _buf[4];
                msgid = _buf[5];
                payloadOffset = 6;
            }

            // We have to copy the raw frame because the parser reuses _buf.
            var raw = new byte[length];
            Buffer.BlockCopy(_buf, 0, raw, 0, length);

            onFrame(new MavlinkFrame
            {
                Raw = raw,
                RawLength = length,
                IsV2 = v2,
                Sysid = sysid,
                Compid = compid,
                Msgid = msgid,
                Seq = seq,
                PayloadOffset = payloadOffset,
                PayloadLength = payloadLen,
            });
        }
    }

    // The checksum of MAVLink is CRC-16/MCRF4XX of the frame after its start byte, then of one more byte (CRC_EXTRA) that
    // the definition of the message gives.
    internal static class MavlinkChecksum
    {
        // The messages that the router reads.
        public static byte? Extra(uint msgid)
        {
            switch (msgid)
            {
                case 0: return 50; // HEARTBEAT
                case 20: return 214; // PARAM_REQUEST_READ
                case 21: return 159; // PARAM_REQUEST_LIST
                case 22: return 220; // PARAM_VALUE
                case 109: return 185; // RADIO_STATUS
                default: return null;
            }
        }

        public static ushort Of(byte[] frame, int end)
        {
            ushort crc = 0xFFFF;
            for (int index = 1; index < end; index++) { crc = Add(crc, frame[index]); }
            return crc;
        }

        public static ushort Add(ushort crc, byte value)
        {
            byte part = (byte)(value ^ (byte)crc);
            part ^= (byte)(part << 4);
            return (ushort)((crc >> 8) ^ (part << 8) ^ (part << 3) ^ (part >> 4));
        }

        // The router passes on messages that it has no definition of. One of 256 values of CRC_EXTRA must give the received
        // checksum, so 255 of 256 damaged frames fail here. This solves Add() for its last byte.
        public static bool SomeExtraGives(ushort crc, ushort received)
        {
            int change = received ^ (crc >> 8);
            int high = change >> 8;
            int part = high ^ (high >> 5);
            return (byte)change == (byte)((part << 3) ^ (part >> 4));
        }
    }

    internal struct MavlinkFrame
    {
        public byte[] Raw;
        public int RawLength;
        public bool IsV2;
        public byte Sysid;
        public byte Compid;
        public uint Msgid;
        public byte Seq;
        public int PayloadOffset;
        public int PayloadLength;

        public bool IsHeartbeat => Msgid == 0; // MAVLINK_MSG_ID_HEARTBEAT
        // A ground station, a companion computer and a gimbal send heartbeats too, but they are not the aircraft.
        // Component 1 is MAV_COMP_ID_AUTOPILOT1, type 6 is MAV_TYPE_GCS, autopilot 8 is MAV_AUTOPILOT_INVALID.
        public bool IsAircraftHeartbeat => IsHeartbeat && PayloadByte(4) != 6 && (Compid == 1 || PayloadByte(5) != 8);
        public bool IsRadioStatus => Msgid == 109; // RADIO_STATUS
        public bool IsParamRequest => Msgid == 20 || Msgid == 21; // PARAM_REQUEST_READ / PARAM_REQUEST_LIST
        public bool IsParamValue => Msgid == 22; // PARAM_VALUE

        // This heartbeat of a station with a different system ID and without a signature. ArduPilot counts only the heartbeats
        // of its own station for the ground station failsafe, so this one cannot stop or repeat that failsafe.
        public byte[] AsOtherStation()
        {
            int end = PayloadOffset + PayloadLength;
            var bytes = new byte[end + 2];
            Buffer.BlockCopy(Raw, 0, bytes, 0, end);
            if (IsV2) { bytes[2] = 0; }
            bytes[IsV2 ? 5 : 3] = (byte)(Sysid == OtherStation ? OtherStation - 1 : OtherStation);
            ushort crc = MavlinkChecksum.Add(MavlinkChecksum.Of(bytes, end), MavlinkChecksum.Extra(0).Value);
            bytes[end] = (byte)crc; bytes[end + 1] = (byte)(crc >> 8);
            return bytes;
        }
        private const byte OtherStation = 254;

        // MAVLink 2 cuts the zero bytes at the end of a payload.
        private byte PayloadByte(int index) => index < PayloadLength ? Raw[PayloadOffset + index] : (byte)0;
    }
}
