//
// Counts the frames that the nodes attached to one CAN hub transmit.
// Renode-side test instrument only: it is loaded with "include @tests/renode/models/OamrCanBusMonitor.cs"
// and is never part of the firmware image. Not a model of any device.
//
// Use, from a .resc or a Robot test:
//   include @tests/renode/models/OamrCanBusMonitor.cs
//   emulation CreateCANHub "can1hub"
//   connector Connect sysbus.fdcan1 can1hub
//   emulation CreateOamrCanBusMonitor "can1mon" can1hub
//   can1mon FrameCount      -> number of frames any node has transmitted on the hub since the last Clear
//   can1mon History         -> "virtual-time-us:frame;" for each of them
//   can1mon IdCounts        -> "id:count;" for every identifier seen since the last Clear (decimal), over the whole run (History keeps only the first 4096 characters)
//
using System;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.CAN;
using Antmicro.Renode.Peripherals.CAN;
using Antmicro.Renode.Tools.Network;

namespace Antmicro.Renode.Tools.Network
{
    public static class OamrCanBusMonitorExtensions
    {
        public static void CreateOamrCanBusMonitor(this Emulation emulation, string name, CANHub hub)
        {
            emulation.ExternalsManager.AddExternal(new OamrCanBusMonitor(hub), name);
        }
    }

    public sealed class OamrCanBusMonitor : IExternal
    {
        public OamrCanBusMonitor(CANHub hub)
        {
            hub.FrameReceived += OnFrame;
        }

        public uint FrameCount
        {
            get
            {
                lock(sync)
                {
                    return count;
                }
            }
        }

        public string History
        {
            get
            {
                lock(sync)
                {
                    return history.ToString();
                }
            }
        }

        public string IdCounts
        {
            get
            {
                lock(sync)
                {
                    var text = new StringBuilder();
                    foreach(var pair in idCounts)
                    {
                        text.Append(pair.Key).Append(':').Append(pair.Value).Append(';');
                    }
                    return text.ToString();
                }
            }
        }

        public void Clear()
        {
            lock(sync)
            {
                count = 0;
                history.Clear();
                idCounts.Clear();
            }
        }

        private void OnFrame(IExternal hub, ICAN sender, CANMessageFrame frame)
        {
            lock(sync)
            {
                count++;
                uint seen;
                idCounts.TryGetValue(frame.Id, out seen);
                idCounts[frame.Id] = seen + 1;
                if(history.Length < 4096)
                {
                    history.Append(frame.ToString()).Append(';');
                }
            }
        }

        private uint count;
        private readonly System.Collections.Generic.SortedDictionary<uint, uint> idCounts = new System.Collections.Generic.SortedDictionary<uint, uint>();
        private readonly StringBuilder history = new StringBuilder();
        private readonly object sync = new object();
    }
}
