//
// A model of the Daly BMS DL-R10K-FTJ on a CAN bus for Renode 1.17.1: a test instrument for the base controller's FDCAN2 path, not a model of
// a battery. It is loaded with "include @tests/renode/models/OamrDalyModel.cs", declared in the board's platform as
// "daly: Miscellaneous.OamrDalyModel @ sysbus" and attached to the bus with "connector Connect sysbus.daly can2hub". It is never part of the
// firmware image. Nothing in the firmware knows about it.
//
// What it does: it ANSWERS ONLY WHEN QUERIED. A query is the extended frame 0x0400FF80 with eight zero bytes ("KVMS internal network CAN
// protocol, customer version 2026" of Daly, sheet "real-time information", row "query frame"). One tick (1 ms) after the query it sends the
// frames of the reply set, one frame per tick (an 8-byte frame is about 0.5 ms on a 250 kbit/s bus; the spacing keeps the receive FIFO of the
// controller from overrunning), with the identifiers 0x04 | data ID | 0x80 | board number and the layouts of the sheet (big-endian fields,
// current raw = 30000 + 0.1 A, temperature raw = 40 + degrees Celsius). It sends nothing at any other time: no streaming, no heartbeat.
//
// What it assumes (nothing here is measured on a BMS; each is a TODO(Evans) for the first power-up, docs/hardware/stm32h723/daly-bms-can.md):
//   - request-response: one query makes the BMS send the reply set once (the sheet gives periods of 200 ms to 1 s for the frames; whether
//     the real BMS streams after a query is an open question);
//   - the reply set: data IDs 00, 01, 02, 04, 05, 06, 07, 08, 09 and 0E (both fault frames; which one the DL-R10K-FTJ sends is open), the
//     multi-frame IDs 00 and 01 as many frames as the cells and sensors need, 0E as pages 1 and 2; SetReplySet changes it;
//   - the cell and sensor numbers of the statistics are 1-based (the sheet does not say);
//   - the coding of the MOS states is not given by the sheet: the default is 1 for charge and discharge and 0 for the others;
//   - the Life counter (Data6 of ID 02) counts up by one in every reply, rolling from 255 to 0; FreezeLife stops it;
//   - a reply takes one tick after the query, and the frames follow one per tick.
//
// Use from a Robot test or the Renode monitor (numbers in hex or decimal, the getters print hex):
//   daly SetPackMillivolts 22400          the pack voltage (rounded to the 0.1 V of the frame)
//   daly SetCurrentDeciAmps -150          the current in 0.1 A (raw = 30000 + this)
//   daly SetSocDeci 875                   SOC in 0.1 %
//   daly SetCells "3321 3300 3280"        cell voltages in mV (up to 33); the statistics (ID 04) follow from them
//   daly SetTemperatures "31 24 28"       sensor temperatures in degrees Celsius (up to 28); the statistics (ID 05) follow from them
//   daly SetMos 1 1 0 0 0                 the five MOS state bytes (ID 06), raw
//   daly SetStatus1 2 0 1 5 9             BatState, ChgDetect, LoadDetect, DOState, DIState (ID 07)
//   daly SetStatus2 8 3 50000 123         cell count, NTC count, remaining capacity in mAh, cycles (ID 08); 0 0 ... follows the cells
//   daly SetFaults09 "10 20 04 08 00 40 00 03"   the eight flag bytes of ID 09
//   daly SetFaultPage 1 "6B 11 00 00 20 00 00"   the seven bytes after the page number of ID 0E
//   daly SetReplySet "02 04 0E"           the data IDs sent per query, in this order
//   daly Inject 0x040A8001 "01 02" true   a frame as if the BMS had sent it (identifier, hexadecimal bytes, extended): for the bad-frame tests
//   daly FreezeLife true | false          the Life counter stops counting (the BMS answers with the same Life every time)
//   daly Silence true | false             the BMS stops answering (queries are still counted)
//   daly SetLatencyMs 1                   milliseconds between a query and the first frame of its reply
//   daly Reset  /  daly ClearLog          the model state at power-up / the query log
//   counters:    QueriesReceived MalformedQueries OtherFramesReceived FramesSent Replies Life NowMs LastQueryMs
//                QueryTimesMs   (the receive time in ms of every query, "t;t;...", the first 512)
//
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.CAN;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.CAN;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public sealed class OamrDalyModel : ICAN
    {
        public OamrDalyModel(IMachine machine, byte boardNumber = 1)
        {
            this.machine = machine;
            this.boardNumber = boardNumber;
            tick = new LimitTimer(machine.ClockSource, 1000000, this, "daly-tick", limit: 1000, direction: Direction.Ascending,
                                  enabled: true, workMode: WorkMode.Periodic, eventEnabled: true);
            tick.LimitReached += OnTick;
            PowerUp();
        }

        public event Action<CANMessageFrame> FrameSent;

        public const uint QueryId = 0x0400FF80;

        // ---- ICAN / IPeripheral ----------------------------------------------------------------------------------------------

        public void Reset()
        {
            lock(sync)
            {
                PowerUp();
            }
        }

        public void OnFrameReceived(CANMessageFrame message)
        {
            lock(sync)
            {
                if(message.RemoteFrame || !message.ExtendedFormat || message.Id != QueryId)
                {
                    otherFrames++;
                    return;
                }
                queries++;
                lastQueryMs = nowMs;
                if(queryTimes.Count < 512)
                {
                    queryTimes.Add(nowMs);
                }
                if(message.Data.Length != 8 || message.Data.Any(b => b != 0))
                {
                    malformedQueries++;
                    return;
                }
                if(silenced)
                {
                    return;
                }
                replies++;
                foreach(var frame in BuildReply())
                {
                    pending.Enqueue(new Pending { Frame = frame, NotBeforeMs = nowMs + latencyMs });
                }
            }
        }

        // ---- settings (monitor commands) -------------------------------------------------------------------------------------

        public void SetPackMillivolts(uint millivolts)
        {
            lock(sync)
            {
                packDeciVolts = (ushort)((millivolts + 50) / 100);
            }
        }

        public void SetCurrentDeciAmps(int deciAmps)
        {
            lock(sync)
            {
                currentRaw = (ushort)(30000 + deciAmps);
            }
        }

        public void SetSocDeci(ushort deciPercent)
        {
            lock(sync)
            {
                soc = deciPercent;
            }
        }

        public void SetCells(string millivolts)
        {
            var values = Parse(millivolts, 33);
            lock(sync)
            {
                cells = values.Select(v => (ushort)v).ToArray();
                cellCount = (byte)cells.Length;
            }
        }

        public void SetTemperatures(string celsius)
        {
            var values = celsius.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries)
                                .Select(s => int.Parse(s, CultureInfo.InvariantCulture)).ToArray();
            if(values.Length < 1 || values.Length > 28 || values.Any(v => v < -40 || v > 215))
            {
                throw new RecoverableException("1 to 28 temperatures between -40 and 215 degrees");
            }
            lock(sync)
            {
                temperatures = values;
                ntcCount = (byte)values.Length;
            }
        }

        public void SetMos(byte charge, byte discharge, byte precharge, byte heater, byte fan)
        {
            lock(sync)
            {
                mos = new[] { charge, discharge, precharge, heater, fan };
            }
        }

        public void SetStatus1(byte batState, byte chargerDetect, byte loadDetect, byte doState, byte diState)
        {
            lock(sync)
            {
                status1 = new[] { batState, chargerDetect, loadDetect, doState, diState };
            }
        }

        public void SetStatus2(byte cellNumber, byte ntcNumber, uint remainingMah, ushort cycles)
        {
            lock(sync)
            {
                cellCount = cellNumber;
                ntcCount = ntcNumber;
                this.remainingMah = remainingMah;
                this.cycles = cycles;
            }
        }

        public void SetFaults09(string hexBytes)
        {
            var values = ParseHex(hexBytes, 8, 8);
            lock(sync)
            {
                faults09 = values;
            }
        }

        public void SetFaultPage(byte page, string hexBytes)
        {
            if(page < 1 || page > 4)
            {
                throw new RecoverableException("the page is 1 to 4");
            }
            var values = ParseHex(hexBytes, 7, 7);
            lock(sync)
            {
                faultPages[page - 1] = values;
            }
        }

        public void SetReplySet(string hexIds)
        {
            var ids = ParseHex(hexIds, 0, 32);
            lock(sync)
            {
                replySet = ids;
            }
        }

        public void Inject(uint id, string hexBytes, bool extended)
        {
            var data = ParseHex(hexBytes, 0, 8);
            lock(sync)
            {
                pending.Enqueue(new Pending { Frame = new CANMessageFrame(id, data, extendedFormat: extended), NotBeforeMs = nowMs + 1 });
            }
        }

        public void FreezeLife(bool frozen)
        {
            lock(sync)
            {
                lifeFrozen = frozen;
            }
        }

        public void Silence(bool silent)
        {
            lock(sync)
            {
                silenced = silent;
                if(silent)
                {
                    pending.Clear();
                }
            }
        }

        public void SetLatencyMs(uint ms)
        {
            lock(sync)
            {
                latencyMs = ms;
            }
        }

        public void ClearLog()
        {
            lock(sync)
            {
                queryTimes.Clear();
            }
        }

        public uint QueriesReceived { get { lock(sync) { return queries; } } }
        public uint MalformedQueries { get { lock(sync) { return malformedQueries; } } }
        public uint OtherFramesReceived { get { lock(sync) { return otherFrames; } } }
        public uint FramesSent { get { lock(sync) { return framesSent; } } }
        public uint Replies { get { lock(sync) { return replies; } } }
        public byte Life { get { lock(sync) { return life; } } }
        public ulong NowMs { get { lock(sync) { return nowMs; } } }
        public ulong LastQueryMs { get { lock(sync) { return lastQueryMs; } } }
        public string QueryTimesMs { get { lock(sync) { return string.Join(";", queryTimes.Select(t => t.ToString(CultureInfo.InvariantCulture))); } } }

        // ---- the frames ------------------------------------------------------------------------------------------------------

        private List<CANMessageFrame> BuildReply()
        {
            var frames = new List<CANMessageFrame>();
            foreach(var dataId in replySet)
            {
                switch(dataId)
                {
                    case 0x00:
                        for(int n = 0; n * 3 < cells.Length; n++)
                        {
                            var d = new byte[7];
                            d[0] = (byte)(n + 1);
                            for(int k = 0; k < 3; k++)
                            {
                                int i = n * 3 + k;
                                ushort mv = i < cells.Length ? cells[i] : (ushort)0;
                                d[1 + 2 * k] = (byte)(mv >> 8);
                                d[2 + 2 * k] = (byte)mv;
                            }
                            frames.Add(Frame(0x00, d));
                        }
                        break;
                    case 0x01:
                        for(int n = 0; n * 7 < temperatures.Length; n++)
                        {
                            var d = new byte[8];
                            d[0] = (byte)(n + 1);
                            for(int k = 0; k < 7; k++)
                            {
                                int i = n * 7 + k;
                                d[1 + k] = i < temperatures.Length ? (byte)(temperatures[i] + 40) : (byte)0;
                            }
                            frames.Add(Frame(0x01, d));
                        }
                        break;
                    case 0x02:
                        if(!lifeFrozen)
                        {
                            life++;
                        }
                        frames.Add(Frame(0x02, new byte[] { (byte)(packDeciVolts >> 8), (byte)packDeciVolts, (byte)(currentRaw >> 8), (byte)currentRaw,
                                                            (byte)(soc >> 8), (byte)soc, life, 0 }));
                        break;
                    case 0x04:
                    {
                        int max = 0, min = 0;
                        for(int i = 1; i < cells.Length; i++)
                        {
                            if(cells[i] > cells[max]) { max = i; }
                            if(cells[i] < cells[min]) { min = i; }
                        }
                        ushort maxV = cells.Length > 0 ? cells[max] : (ushort)0;
                        ushort minV = cells.Length > 0 ? cells[min] : (ushort)0;
                        ushort diff = (ushort)(maxV - minV);
                        frames.Add(Frame(0x04, new byte[] { (byte)(maxV >> 8), (byte)maxV, (byte)(max + 1), (byte)(minV >> 8), (byte)minV, (byte)(min + 1),
                                                            (byte)(diff >> 8), (byte)diff }));
                        break;
                    }
                    case 0x05:
                    {
                        int max = 0, min = 0;
                        for(int i = 1; i < temperatures.Length; i++)
                        {
                            if(temperatures[i] > temperatures[max]) { max = i; }
                            if(temperatures[i] < temperatures[min]) { min = i; }
                        }
                        frames.Add(Frame(0x05, new byte[] { (byte)(temperatures[max] + 40), (byte)(max + 1), (byte)(temperatures[min] + 40), (byte)(min + 1),
                                                            (byte)(temperatures[max] - temperatures[min]), 0, 0, 0 }));
                        break;
                    }
                    case 0x06:
                        frames.Add(Frame(0x06, new byte[] { mos[0], mos[1], mos[2], mos[3], mos[4], 0, 0, 0 }));
                        break;
                    case 0x07:
                        frames.Add(Frame(0x07, new byte[] { status1[0], status1[1], status1[2], status1[3], status1[4], 0, 0, 0 }));
                        break;
                    case 0x08:
                        frames.Add(Frame(0x08, new byte[] { cellCount, ntcCount, (byte)(remainingMah >> 24), (byte)(remainingMah >> 16), (byte)(remainingMah >> 8),
                                                            (byte)remainingMah, (byte)(cycles >> 8), (byte)cycles }));
                        break;
                    case 0x09:
                        frames.Add(Frame(0x09, (byte[])faults09.Clone()));
                        break;
                    case 0x0E:
                        for(int p = 0; p < 2; p++)
                        {
                            var d = new byte[8];
                            d[0] = (byte)(p + 1);
                            Array.Copy(faultPages[p], 0, d, 1, 7);
                            frames.Add(Frame(0x0E, d));
                        }
                        break;
                    default:
                        throw new RecoverableException(string.Format("the model has no frame for data ID 0x{0:X2}", dataId));
                }
            }
            return frames;
        }

        private CANMessageFrame Frame(byte dataId, byte[] data)
        {
            uint id = (0x04u << 24) | ((uint)dataId << 16) | (0x80u << 8) | boardNumber;
            return new CANMessageFrame(id, data, extendedFormat: true);
        }

        // ---- time ------------------------------------------------------------------------------------------------------------

        private void OnTick()
        {
            CANMessageFrame toSend = null;
            lock(sync)
            {
                nowMs++;
                if(!silenced && pending.Count > 0 && pending.Peek().NotBeforeMs <= nowMs)
                {
                    toSend = pending.Dequeue().Frame;
                    framesSent++;
                }
            }
            // Sent outside the lock: the hub may answer into OnFrameReceived of another node at once.
            var handler = FrameSent;
            if(toSend != null && handler != null)
            {
                handler(toSend);
            }
        }

        private void PowerUp()
        {
            queries = 0;
            malformedQueries = 0;
            otherFrames = 0;
            framesSent = 0;
            replies = 0;
            lastQueryMs = 0;
            queryTimes.Clear();
            pending.Clear();
            silenced = false;
            lifeFrozen = false;
            life = 0;
            latencyMs = 1;
            packDeciVolts = 256;
            currentRaw = 30000;
            soc = 800;
            cells = new ushort[] { 3200, 3200, 3200, 3200, 3200, 3200, 3200, 3200 };
            temperatures = new[] { 25, 25, 25 };
            cellCount = 8;
            ntcCount = 3;
            mos = new byte[] { 1, 1, 0, 0, 0 };
            status1 = new byte[] { 0, 0, 1, 0, 0 };
            remainingMah = 50000;
            cycles = 0;
            faults09 = new byte[8];
            faultPages = new[] { new byte[7], new byte[7], new byte[7], new byte[7] };
            replySet = new byte[] { 0x00, 0x01, 0x02, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0E };
        }

        private static uint[] Parse(string text, int max)
        {
            var values = text.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries)
                             .Select(s => uint.Parse(s, CultureInfo.InvariantCulture)).ToArray();
            if(values.Length < 1 || values.Length > max || values.Any(v => v > 65535))
            {
                throw new RecoverableException(string.Format("1 to {0} values of 0 to 65535", max));
            }
            return values;
        }

        private static byte[] ParseHex(string text, int min, int max)
        {
            var values = text.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries)
                             .Select(s => byte.Parse(s, NumberStyles.HexNumber, CultureInfo.InvariantCulture)).ToArray();
            if(values.Length < min || values.Length > max)
            {
                throw new RecoverableException(string.Format("{0} to {1} hexadecimal bytes", min, max));
            }
            return values;
        }

        private sealed class Pending
        {
            public CANMessageFrame Frame;
            public ulong NotBeforeMs;
        }

        private readonly IMachine machine;
        private readonly byte boardNumber;
        private readonly LimitTimer tick;
        private readonly object sync = new object();
        private readonly Queue<Pending> pending = new Queue<Pending>();
        private readonly List<ulong> queryTimes = new List<ulong>();
        private ulong nowMs;
        private ulong lastQueryMs;
        private uint latencyMs;
        private bool silenced;
        private bool lifeFrozen;
        private byte life;
        private uint queries, malformedQueries, otherFrames, framesSent, replies;
        private ushort packDeciVolts;
        private ushort currentRaw;
        private ushort soc;
        private ushort[] cells;
        private int[] temperatures;
        private byte cellCount, ntcCount;
        private byte[] mos;
        private byte[] status1;
        private uint remainingMah;
        private ushort cycles;
        private byte[] faults09;
        private byte[][] faultPages;
        private byte[] replySet;
    }
}
