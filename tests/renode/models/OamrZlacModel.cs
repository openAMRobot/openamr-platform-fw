//
// A model of one ZLAC8015D V4.2 CANopen node for Renode 1.17.1: a test instrument for the base controller's CAN1 path, not a model
// of the drive's electronics, motor or encoder. It is loaded with "include @tests/renode/models/OamrZlacModel.cs", declared in the
// board's platform as  "zlac: Miscellaneous.OamrZlacModel @ sysbus"  and attached to the bus with  "connector Connect sysbus.zlac can1hub".
// It is never part of the firmware image. Nothing in the firmware knows about it.
//
// What it does, and only what the base controller's backend (firmware/drive/zltech_canopen) uses:
//   - NMT slave (start 0x01, stop 0x02, pre-operational 0x80, reset node 0x81/0x82; node id and 0 = all), boot-up message, heartbeat
//     producer on 1017h (ms), the NMT state in the heartbeat;
//   - SDO server, expedited transfers only (upload 0x40; download 0x2F, 0x2B, 0x23 and the e/s variants), an object dictionary with
//     settable initial values ("wrong" values), read-only and write-only objects, an abort that can be injected per object, a write that
//     is accepted and not kept, an object that is never answered;
//   - the CiA 402 state machine on 6040h/6041h (shutdown 06h, switch on 07h, enable operation 0Fh, disable voltage, quick stop, fault
//     reset 80h) with the statusword patterns of CiA 402;
//   - PDOs as mapped by the master through 1601h and 1A00h to 1A02h: the velocity command RPDO (0x300 + node, 60FFh:01/:02), the feedback
//     TPDOs (0x180 + node positions 6064h, 0x280 + node velocities 606Ch, 0x380 + node statusword 6041h) sent every event timer ms
//     (1800h to 1802h :05) while the node is operational;
//   - a velocity ramp (6083h/6084h) and 2000h (communication power-down protection: no frame for that long, the target is forced to 0);
//   - 2010h (store): any write is counted; a write of 1 copies the persistent objects, power cycling restores them.
//
// Port of the know-how of the SIL emulator of the platform repository (tools/can_sil/zlac8015d_emulator.py and canopen_common.py on the
// branch fw/can-sil-clock-hook, python-can on SocketCAN): the object list, the reduced controlword, the ramp, 2000h as link loss, 2010h
// saving 2000h, 1017h and the ramp times, the power-up in NMT operational, the abort codes. What is different: the clock is Renode's
// virtual time (a 1 ms tick), frames go through the CAN hub, and the CiA 402 state machine, the PDOs and the injections are added.
//
// What it assumes (nothing here is measured on a drive; each is a TODO(Evans) to settle on the real V4.2 drive):
//   - object sizes: 2000h, 1017h, 2026h:xx, 2027h:xx, 2030h:xx, 6040h, 6041h are 2 bytes; 6060h 1; 6064h, 606Ch, 60FFh, 603Fh 4;
//   - the power-up NMT state is operational (fw6 emulator); property PowerUpNmtOperational = false makes it pre-operational;
//   - the factory PDO mapping is empty (routine V1.07 p.28 to p.30) and the drive's default heartbeat is 100 ms; the value of 1017h, 2000h
//     and the PDO objects are volatile (RAM) and only 2010h = 1 stores them;
//   - an SDO download whose size differs from the object's size is aborted with 0x06070010; a write to a PDO mapping entry while the
//     count is not 0, or to a PDO object outside pre-operational, is aborted with 0x08000022 (CiA 301 rules, switchable by
//     StrictPdoRules);
//   - encoder counts per revolution (CountsPerRev, 4096): only the feedback position uses it;
//   - the response to a frame takes one tick (1 ms) of virtual time; arbitration and bit timing of the bus are not modelled.
//
// Use from a Robot test or the Renode monitor (numbers in hex or decimal, the getters print hex):
//   zlac SetObject 0x2030 8 5            the value of an object (the drive "holds a wrong value")
//   zlac AddObject 0x2F00 0 2 1 rw       a new object (size, value, rw|ro|wo)
//   zlac InjectAbort 0x2026 3 0x06090030 an SDO abort for every access (read or write) of the object, until ClearAbort
//   zlac InjectNoAnswer 0x2026 3         the object never answers (SDO timeout), until ClearNoAnswer
//   zlac LoseReadReplies 0x2030 7 3      the next 3 replies for the object are lost on the bus (the request is acted on); LoseWriteReplies: replies to downloads
//   zlac SetObjectSize 0x2000 0 4        the object has (and states) another data size
//   zlac IgnoreWrites 0x2027 3           the write is acknowledged and the old value stays
//   zlac Silence true | false            the drive sends nothing and receives nothing (powered off, bus cut)
//   zlac HeartbeatOff true | false       the drive stops its heartbeat (everything else works)
//   zlac PowerCycle                      volatile objects back to power-up, persistent ones restored, boot-up sent
//   zlac InjectFault 0x4                 603Fh fault bits, CiA 402 fault state
//   zlac WriteObject 0x6040 0 0x0F       a write as an SDO download does it, without a frame (drives the CiA 402 state machine)
//   zlac SendFrame 0x301 "64 00 00 00 9C FF FF FF"   a frame as if the master had sent it (the velocity RPDO: left 100, right -100 r/min)
//   zlac SdoLog  /  ClearSdoLog          "R2000.0;W2000.0=FA;" in the order of the accesses (first 8192 characters)
//   zlac MasterLog / ClearMasterLog      "t_us:id:hex;" for every frame the master sent (the SDO read requests of the poll excluded), t_us the virtual time
//                                        of the model's machine at the receipt of the frame; the last 512 frames. NowUs is the same clock.
//   zlac BrakeReleased                   1 while the model is in operation enabled (an assumption of the model about J3, see the getter)
//   zlac IgnoreMasterRpdo true           velocity RPDOs from the master are not applied (the ones of SendFrame are)
//   counters:    RpdoNonZeroFrames (velocity RPDOs with a non-zero target), SdoReads SdoWrites SdoAborts Writes2010 ControlwordWrites Rpdo1Frames NmtStarts NmtPreOps HeartbeatsSent
//                TpdoFrames FramesReceived FramesSent LastControlword NmtState Cia402State Statusword TargetLeft TargetRight
//                SpeedLeftTenth SpeedRightTenth LastHeartbeatMs NowMs
//   zlac GetObject 0x2000 0              the value of an object as the drive holds it
//   zlac SetPowerUpObject 0x1017 0 0     the object's value at the next power-up (then PowerCycle)
//
using System;
using System.Collections.Generic;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.CAN;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CAN;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public sealed class OamrZlacModel : ICAN
    {
        public OamrZlacModel(IMachine machine, byte nodeId = 1)
        {
            this.machine = machine;
            this.nodeId = nodeId;
            PowerUpNmtOperational = true;
            StrictPdoRules = true;
            CountsPerRev = 4096;
            BuildObjectDictionary();
            tick = new LimitTimer(machine.ClockSource, 1000000, this, "zlac-tick", limit: 1000, direction: Direction.Ascending,
                                  enabled: true, workMode: WorkMode.Periodic, eventEnabled: true);
            tick.LimitReached += OnTick;
            PowerUp(true);
        }

        public event Action<CANMessageFrame> FrameSent;

        public bool PowerUpNmtOperational { get; set; }
        public bool StrictPdoRules { get; set; }
        public uint CountsPerRev { get; set; }

        // ---- ICAN / IPeripheral ----------------------------------------------------------------------------------------------

        public void Reset()
        {
            lock(sync)
            {
                PowerUp(true);
            }
        }

        public void OnFrameReceived(CANMessageFrame message)
        {
            lock(sync)
            {
                if(!message.ExtendedFormat && !message.RemoteFrame)
                {
                    LogMaster(message);
                }
                if(silenced || message.ExtendedFormat || message.RemoteFrame)
                {
                    return;
                }
                framesReceived++;
                var id = message.Id;
                var data = message.Data;
                if(id == 0x000)
                {
                    if(data.Length >= 2 && (data[1] == 0 || data[1] == nodeId))
                    {
                        Nmt(data[0]);
                    }
                    return;
                }
                if(id == 0x600u + nodeId)
                {
                    lastMasterFrameMs = nowMs;
                    sdoQueue.Enqueue(new SdoRequest { Data = data, RxMs = nowMs });
                    return;
                }
                if(id == 0x300u + nodeId)
                {
                    lastMasterFrameMs = nowMs;
                    foreach(var b in data)
                    {
                        if(b != 0)
                        {
                            rpdoNonZero++;
                            break;
                        }
                    }
                    if(ignoreMasterRpdo && !injecting)
                    {
                        return;
                    }
                    Rpdo(data);
                    return;
                }
                if(id == 0x080)
                {
                    lastMasterFrameMs = nowMs;
                }
            }
        }

        // What the master put on the bus, with the virtual time at which the model received it, in microseconds: "t_us:id:hex;" per frame,
        // the last 512 frames. The read requests of the read-back poll (SDO upload requests) are not logged: they come about every 10 ms and
        // carry no decision of the controller. A frame is logged when it arrives at the model, in the virtual time of the machine.
        private void LogMaster(CANMessageFrame message)
        {
            var data = message.Data;
            if(message.Id == 0x600u + nodeId && data.Length > 0 && data[0] == 0x40)
            {
                return;
            }
            var hex = new StringBuilder();
            foreach(var b in data)
            {
                hex.Append(b.ToString("X2"));
            }
            masterLog.Enqueue(string.Format("{0}:{1:X}:{2};", NowUs, message.Id, hex));
            while(masterLog.Count > 512)
            {
                masterLog.Dequeue();
            }
        }

        public ulong NowUs { get { return (ulong)machine.LocalTimeSource.ElapsedVirtualTime.TotalMicroseconds; } }
        public string MasterLog { get { lock(sync) { return string.Concat(masterLog); } } }
        public void ClearMasterLog()
        {
            lock(sync)
            {
                masterLog.Clear();
            }
        }
        public uint RpdoNonZeroFrames { get { lock(sync) { return rpdoNonZero; } } }

        // ---- the objects -------------------------------------------------------------------------------------------------------

        public void SetObject(uint index, uint sub, uint value)
        {
            lock(sync)
            {
                Obj o;
                if(!od.TryGetValue(Key(index, sub), out o))
                {
                    throw new RecoverableException(string.Format("no object {0:X}h:{1}", index, sub));
                }
                o.Value = value & Mask(o.Size);
                if(!powerUpValues.ContainsKey(Key(index, sub)))
                {
                    powerUpValues[Key(index, sub)] = o.Value;
                }
            }
        }

        // The value the object has at the next power-up and the next PowerCycle (the factory value of this test).
        public void SetPowerUpObject(uint index, uint sub, uint value)
        {
            lock(sync)
            {
                SetObject(index, sub, value);
                var key = Key(index, sub);
                powerUpValues[key] = value & Mask(od[key].Size);
                if(od[key].Persistent)
                {
                    persistentSaved[key] = powerUpValues[key]; // what the drive "stored" before: the power-up value of this test
                }
            }
        }

        public uint GetObject(uint index, uint sub)
        {
            lock(sync)
            {
                Obj o;
                if(!od.TryGetValue(Key(index, sub), out o))
                {
                    throw new RecoverableException(string.Format("no object {0:X}h:{1}", index, sub));
                }
                return o.Value;
            }
        }

        public void AddObject(uint index, uint sub, uint size, uint value, string rw)
        {
            lock(sync)
            {
                Add(index, sub, size, value, rw == "ro" ? Access.ReadOnly : rw == "wo" ? Access.WriteOnly : Access.ReadWrite, false);
                powerUpValues[Key(index, sub)] = value;
            }
        }

        public void RemoveObject(uint index, uint sub)
        {
            lock(sync)
            {
                od.Remove(Key(index, sub));
            }
        }

        public void InjectAbort(uint index, uint sub, uint code)
        {
            lock(sync)
            {
                aborts[Key(index, sub)] = code;
            }
        }

        public void ClearAbort(uint index, uint sub)
        {
            lock(sync)
            {
                aborts.Remove(Key(index, sub));
            }
        }

        public void InjectNoAnswer(uint index, uint sub)
        {
            lock(sync)
            {
                noAnswer.Add(Key(index, sub));
            }
        }

        // The next count replies for the object are lost on the bus (the request is acted on): the replies to uploads (reads) or to downloads (writes).
        public void LoseReadReplies(uint index, uint sub, uint count)
        {
            lock(sync)
            {
                loseReplies[Key(index, sub)] = new LoseRule { Count = count, Writes = false };
            }
        }

        public void LoseWriteReplies(uint index, uint sub, uint count)
        {
            lock(sync)
            {
                loseReplies[Key(index, sub)] = new LoseRule { Count = count, Writes = true };
            }
        }

        // The data size the object has (and states in its upload answers): a "wrong size" drive.
        public void SetObjectSize(uint index, uint sub, uint size)
        {
            lock(sync)
            {
                Obj o;
                if(!od.TryGetValue(Key(index, sub), out o))
                {
                    throw new RecoverableException(string.Format("no object {0:X}h:{1}", index, sub));
                }
                o.Size = size;
                o.Value &= Mask(size);
            }
        }

        public void ClearNoAnswer(uint index, uint sub)
        {
            lock(sync)
            {
                noAnswer.Remove(Key(index, sub));
            }
        }

        public void IgnoreWrites(uint index, uint sub)
        {
            lock(sync)
            {
                ignoreWrites.Add(Key(index, sub));
            }
        }

        public void Silence(bool on)
        {
            lock(sync)
            {
                silenced = on;
                sdoQueue.Clear();
                if(on)
                {
                    outQueue.Clear();
                }
            }
        }

        // An EMCY of the drive (COB-ID 0x80 + node, 8 bytes: the error code, the error register, five manufacturer bytes). The code 0 is "error reset". The drive's state machine is not changed.
        public void EmitEmcy(uint code, uint errorRegister)
        {
            lock(sync)
            {
                Queue(0x80u + nodeId, new byte[] { (byte)(code & 0xFFu), (byte)((code >> 8) & 0xFFu), (byte)errorRegister, 0, 0, 0, 0, 0 });
            }
        }

        public void HeartbeatOff(bool off)
        {
            lock(sync)
            {
                heartbeatOff = off;
            }
        }

        public void PowerCycle()
        {
            lock(sync)
            {
                PowerUp(false);
            }
        }

        public void InjectFault(uint bits)
        {
            lock(sync)
            {
                faults |= bits;
                od[Key(0x603F, 0)].Value = faults;
                cia = Cia.Fault;
                targetLeft = 0;
                targetRight = 0;
            }
        }

        // Test hooks that bypass the bus. WriteObject runs the same write as an SDO download (the controlword state machine, the targets, the
        // counters of 6040h and 2010h) without a frame and without an answer on the bus, so that a test can drive the drive while the firmware's own
        // SDO traffic goes on. SendFrame puts a frame on the model's receive path as if the master had sent it (for an RPDO: "0x301 64 00 00 00 9C FF FF FF").
        public void WriteObject(uint index, uint sub, uint value)
        {
            lock(sync)
            {
                Obj o;
                if(!od.TryGetValue(Key(index, sub), out o))
                {
                    throw new RecoverableException(string.Format("no object {0:X}h:{1}", index, sub));
                }
                if(index == 0x2010)
                {
                    writes2010++;
                }
                if(index == 0x6040)
                {
                    controlwordWrites++;
                    lastControlword = value;
                }
                Write(index, sub, o, value & Mask(o.Size));
            }
        }

        public void SendFrame(uint id, string hex)
        {
            var bytes = new List<byte>();
            foreach(var token in hex.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                bytes.Add(Convert.ToByte(token, 16));
            }
            injecting = true;
            try
            {
                OnFrameReceived(new CANMessageFrame(id, bytes.ToArray()));
            }
            finally
            {
                injecting = false;
            }
        }

        // The velocity RPDOs that the master (the firmware) sends are counted and logged but not applied; the ones injected with SendFrame are.
        // For checks of the model itself while the firmware's zero-target frames go on every 20 ms.
        public void IgnoreMasterRpdo(bool on)
        {
            lock(sync)
            {
                ignoreMasterRpdo = on;
            }
        }

        public void ClearSdoLog()
        {
            lock(sync)
            {
                sdoLog.Clear();
            }
        }

        public string SdoLog { get { lock(sync) { return sdoLog.ToString(); } } }
        public uint SdoReads { get { lock(sync) { return sdoReads; } } }
        public uint SdoWrites { get { lock(sync) { return sdoWrites; } } }
        public uint SdoAborts { get { lock(sync) { return sdoAborts; } } }
        public uint Writes2010 { get { lock(sync) { return writes2010; } } }
        public uint ControlwordWrites { get { lock(sync) { return controlwordWrites; } } }
        public uint Rpdo1Frames { get { lock(sync) { return rpdoFrames; } } }
        public uint NmtStarts { get { lock(sync) { return nmtStarts; } } }
        public uint NmtPreOps { get { lock(sync) { return nmtPreOps; } } }
        // Virtual milliseconds of the last heartbeat the drive produced, and the model's own virtual time (1 ms ticks from creation).
        public uint LastHeartbeatMs { get { lock(sync) { return (uint)lastHeartbeatProducedMs; } } }
        public uint NowMs { get { lock(sync) { return (uint)nowMs; } } }
        public uint HeartbeatsSent { get { lock(sync) { return heartbeatsSent; } } }
        public uint TpdoFrames { get { lock(sync) { return tpdoFrames; } } }
        public uint FramesReceived { get { lock(sync) { return framesReceived; } } }
        public uint FramesSent { get { lock(sync) { return framesSent; } } }
        public uint LastControlword { get { lock(sync) { return lastControlword; } } }
        public uint NmtState { get { lock(sync) { return nmt; } } }
        // The brake output J3 of the drive (2030h:07 and :08 configure it; the placeholders of the firmware leave it unconfigured). The model
        // assumes the usual meaning of a brake-release output: released while the drive is in operation enabled and nothing else. What the real
        // output does is a bench item; the tests use this only to show that a stopped drive is not in the state that releases the brakes.
        public uint BrakeReleased { get { lock(sync) { return (cia == Cia.OperationEnabled && !quickStop && faults == 0) ? 1u : 0u; } } }
        public uint Cia402State { get { lock(sync) { return (uint)cia; } } }
        public uint Statusword { get { lock(sync) { return Status(); } } }
        public int TargetLeft { get { lock(sync) { return targetLeft; } } }
        public int TargetRight { get { lock(sync) { return targetRight; } } }
        public int SpeedLeftTenth { get { lock(sync) { return (int)Math.Round(speed[0] * 10.0); } } }
        public int SpeedRightTenth { get { lock(sync) { return (int)Math.Round(speed[1] * 10.0); } } }

        // ---- internals -----------------------------------------------------------------------------------------------------------

        private enum Access { ReadWrite, ReadOnly, WriteOnly }

        // CiA 402 states, numbered for the tests: 0 not ready, 1 switch on disabled, 2 ready to switch on, 3 switched on,
        // 4 operation enabled, 5 quick stop active, 6 fault.
        private enum Cia { NotReady = 0, SwitchOnDisabled = 1, ReadyToSwitchOn = 2, SwitchedOn = 3, OperationEnabled = 4, QuickStop = 5, Fault = 6 }

        private sealed class Obj
        {
            public uint Size;
            public uint Value;
            public Access Access;
            public bool Persistent;
        }

        private const uint AbortNoObject = 0x06020000;
        private const uint AbortNoSubindex = 0x06090011;
        private const uint AbortReadOnly = 0x06010002;
        private const uint AbortWriteOnly = 0x06010001;
        private const uint AbortBadSize = 0x06070010;
        private const uint AbortBadValue = 0x06090030;
        private const uint AbortDeviceState = 0x08000022;
        private const double MaxRpm = 1000.0;

        private static ulong Key(uint index, uint sub)
        {
            return ((ulong)index << 8) | sub;
        }

        private static uint Mask(uint size)
        {
            return size >= 4 ? 0xFFFFFFFFu : (1u << (int)(8 * size)) - 1u;
        }

        private void Add(uint index, uint sub, uint size, uint value, Access access, bool persistent)
        {
            od[Key(index, sub)] = new Obj { Size = size, Value = value & Mask(size), Access = access, Persistent = persistent };
        }

        private void BuildObjectDictionary()
        {
            // Identity and state (read-only).
            Add(0x1000, 0, 4, 0, Access.ReadOnly, false);
            Add(0x1018, 1, 4, 0x00000100, Access.ReadOnly, false);
            Add(0x6040, 0, 2, 0, Access.ReadWrite, false);
            Add(0x6041, 0, 2, 0, Access.ReadOnly, false);
            Add(0x6060, 0, 1, 3, Access.ReadWrite, false);
            Add(0x6061, 0, 1, 3, Access.ReadOnly, false);
            Add(0x603F, 0, 4, 0, Access.ReadOnly, false);
            Add(0x6085, 0, 4, 10, Access.ReadWrite, false);
            Add(0x1017, 0, 2, 100, Access.ReadWrite, true);
            for(uint sub = 1; sub <= 2; sub++)
            {
                Add(0x60FF, sub, 4, 0, Access.ReadWrite, false);
                Add(0x606C, sub, 4, 0, Access.ReadOnly, false);
                Add(0x6064, sub, 4, 0, Access.ReadOnly, false);
                Add(0x6083, sub, 4, 500, Access.ReadWrite, true);
                Add(0x6084, sub, 4, 500, Access.ReadWrite, true);
            }
            // The objects of the board's boot configuration.
            Add(0x2000, 0, 2, 0, Access.ReadWrite, true);
            Add(0x2010, 0, 2, 0, Access.WriteOnly, false);
            Add(0x2026, 3, 2, 0, Access.ReadWrite, false);
            Add(0x2026, 5, 2, 1, Access.ReadOnly, false);
            Add(0x2026, 6, 2, 0, Access.ReadWrite, false);
            Add(0x2027, 3, 2, 0, Access.ReadWrite, false);
            Add(0x2027, 4, 2, 0, Access.ReadWrite, false);
            Add(0x2030, 2, 2, 0, Access.ReadWrite, false);
            Add(0x2030, 7, 2, 0, Access.ReadWrite, false);
            Add(0x2030, 8, 2, 0, Access.ReadWrite, false);
            // PDO communication and mapping objects: the factory drive has them unmapped.
            Add(0x1401, 2, 1, 0xFF, Access.ReadWrite, false);
            Add(0x1601, 0, 1, 0, Access.ReadWrite, false);
            Add(0x1601, 1, 4, 0, Access.ReadWrite, false);
            Add(0x1601, 2, 4, 0, Access.ReadWrite, false);
            for(uint t = 0; t <= 2; t++)
            {
                Add(0x1A00 + t, 0, 1, 0, Access.ReadWrite, false);
                Add(0x1A00 + t, 1, 4, 0, Access.ReadWrite, false);
                if(t < 2)
                {
                    Add(0x1A00 + t, 2, 4, 0, Access.ReadWrite, false);
                }
                Add(0x1800 + t, 5, 2, 0, Access.ReadWrite, false);
            }
            foreach(var o in od)
            {
                powerUpValues[o.Key] = o.Value.Value;
            }
            persistentSaved = new Dictionary<ulong, uint>();
            foreach(var o in od)
            {
                if(o.Value.Persistent)
                {
                    persistentSaved[o.Key] = o.Value.Value;
                }
            }
        }

        // Power-up: every object takes its power-up value (volatile objects included: nothing is stored unless 2010h was written),
        // the persistent ones take what was stored.
        private void PowerUp(bool first)
        {
            foreach(var o in od)
            {
                uint v;
                if(powerUpValues.TryGetValue(o.Key, out v))
                {
                    o.Value.Value = v;
                }
            }
            if(!first)
            {
                foreach(var p in persistentSaved)
                {
                    od[p.Key].Value = p.Value;
                }
            }
            faults = 0;
            od[Key(0x603F, 0)].Value = 0;
            cia = Cia.SwitchOnDisabled;
            nmt = PowerUpNmtOperational ? (byte)0x05 : (byte)0x7F;
            targetLeft = 0;
            targetRight = 0;
            speed[0] = 0;
            speed[1] = 0;
            sdoQueue.Clear();
            outQueue.Clear();
            lastMasterFrameMs = nowMs;
            lastHeartbeatMs = nowMs;
            linkLost = false;
            quickStop = false;
            for(int i = 0; i < 3; i++)
            {
                lastTpdoMs[i] = nowMs;
            }
            Queue(0x700u + nodeId, new byte[] { 0x00 }); // boot-up
        }

        private void Queue(uint id, byte[] data)
        {
            if(dropReply && id == 0x580u + nodeId)
            {
                dropReply = false; // the reply is lost on the bus
                return;
            }
            outQueue.Enqueue(new CANMessageFrame(id, data));
        }

        private void Nmt(byte command)
        {
            switch(command)
            {
                case 0x01:
                    nmt = 0x05;
                    nmtStarts++;
                    break;
                case 0x02:
                    nmt = 0x04;
                    break;
                case 0x80:
                    nmt = 0x7F;
                    nmtPreOps++;
                    break;
                case 0x81:
                case 0x82:
                    PowerUp(false);
                    break;
            }
        }

        private void OnTick()
        {
            List<CANMessageFrame> toSend = new List<CANMessageFrame>();
            lock(sync)
            {
                nowMs++;
                if(silenced)
                {
                    return;
                }
                // One SDO request is answered per tick, never sooner than one millisecond after it arrived (the drive's answer time: more than
                // 1 ms and at most 2 ms here; the late guard of the read-back, 500 us, is shorter than the fastest answer).
                if(sdoQueue.Count > 0 && sdoQueue.Peek().RxMs + 2 <= nowMs)
                {
                    Sdo(sdoQueue.Dequeue().Data);
                }
                Motion();
                // Heartbeat.
                uint hb = od[Key(0x1017, 0)].Value;
                if(!heartbeatOff && hb > 0 && nowMs - lastHeartbeatMs >= hb)
                {
                    lastHeartbeatMs = nowMs;
                    lastHeartbeatProducedMs = nowMs;
                    heartbeatsSent++;
                    Queue(0x700u + nodeId, new byte[] { nmt });
                }
                // Feedback PDOs.
                if(nmt == 0x05)
                {
                    for(int i = 0; i < 3; i++)
                    {
                        uint timer = od[Key(0x1800u + (uint)i, 5)].Value;
                        if(timer > 0 && nowMs - lastTpdoMs[i] >= timer)
                        {
                            lastTpdoMs[i] = nowMs;
                            BuildTpdo(i);
                        }
                    }
                }
                while(outQueue.Count > 0)
                {
                    toSend.Add(outQueue.Dequeue());
                }
                framesSent += (uint)toSend.Count;
            }
            // Sent outside the lock: the hub may answer into OnFrameReceived of another node at once.
            var handler = FrameSent;
            if(handler != null)
            {
                foreach(var f in toSend)
                {
                    handler(f);
                }
            }
        }

        // ---- SDO -----------------------------------------------------------------------------------------------------------------

        private void Sdo(byte[] request)
        {
            if(request.Length < 8)
            {
                return;
            }
            byte cs = request[0];
            uint index = (uint)(request[1] | (request[2] << 8));
            uint sub = request[3];
            ulong key = Key(index, sub);
            if(noAnswer.Contains(key))
            {
                return;
            }
            LoseRule lose;
            if(loseReplies.TryGetValue(key, out lose) && lose.Count > 0 && lose.Writes == (cs != 0x40))
            {
                lose.Count--;
                dropReply = true; // the request is acted on and its reply is lost
            }
            uint abort;
            if(aborts.TryGetValue(key, out abort))
            {
                SdoAbort(index, sub, abort);
                return;
            }
            Obj o;
            bool exists = od.TryGetValue(key, out o);
            if(cs == 0x40)
            {
                sdoReads++;
                Log("R", index, sub, null);
                if(!exists)
                {
                    SdoAbort(index, sub, HasIndex(index) ? AbortNoSubindex : AbortNoObject);
                    return;
                }
                if(o.Access == Access.WriteOnly)
                {
                    SdoAbort(index, sub, AbortWriteOnly);
                    return;
                }
                uint value = Read(index, sub, o);
                byte[] r = new byte[8];
                r[0] = (byte)(0x43 | ((4 - (int)o.Size) << 2));
                r[1] = request[1];
                r[2] = request[2];
                r[3] = request[3];
                for(int i = 0; i < 4; i++)
                {
                    r[4 + i] = (byte)(value >> (8 * i));
                }
                Queue(0x580u + nodeId, r);
                return;
            }
            if((cs & 0xE3) == 0x23)
            {
                uint size = 4u - (uint)((cs >> 2) & 3);
                uint value = 0;
                for(int i = 0; i < 4; i++)
                {
                    value |= (uint)request[4 + i] << (8 * i);
                }
                value &= Mask(size);
                sdoWrites++;
                Log("W", index, sub, value);
                if(index == 0x2010)
                {
                    writes2010++;
                }
                if(index == 0x6040)
                {
                    controlwordWrites++;
                    lastControlword = value;
                }
                if(!exists)
                {
                    SdoAbort(index, sub, HasIndex(index) ? AbortNoSubindex : AbortNoObject);
                    return;
                }
                if(o.Access == Access.ReadOnly)
                {
                    SdoAbort(index, sub, AbortReadOnly);
                    return;
                }
                if(size != o.Size)
                {
                    SdoAbort(index, sub, AbortBadSize);
                    return;
                }
                if(StrictPdoRules && IsPdoObject(index) && nmt == 0x05)
                {
                    SdoAbort(index, sub, AbortDeviceState);
                    return;
                }
                if(StrictPdoRules && IsMappingEntry(index, sub) && od[Key(index, 0)].Value != 0)
                {
                    SdoAbort(index, sub, AbortDeviceState);
                    return;
                }
                uint bad = Validate(index, sub, value);
                if(bad != 0)
                {
                    SdoAbort(index, sub, bad);
                    return;
                }
                if(!ignoreWrites.Contains(key))
                {
                    Write(index, sub, o, value);
                }
                byte[] r = new byte[8];
                r[0] = 0x60;
                r[1] = request[1];
                r[2] = request[2];
                r[3] = request[3];
                Queue(0x580u + nodeId, r);
                return;
            }
            // Segmented transfers and every other command: not supported by this model.
            SdoAbort(index, sub, 0x05040001);
        }

        private bool HasIndex(uint index)
        {
            foreach(var k in od.Keys)
            {
                if((uint)(k >> 8) == index)
                {
                    return true;
                }
            }
            return false;
        }

        private static bool IsPdoObject(uint index)
        {
            return (index >= 0x1400 && index <= 0x1BFF);
        }

        private static bool IsMappingEntry(uint index, uint sub)
        {
            return sub >= 1 && ((index >= 0x1600 && index <= 0x17FF) || (index >= 0x1A00 && index <= 0x1BFF));
        }

        private uint Validate(uint index, uint sub, uint value)
        {
            if(index == 0x6060 && value != 3)
            {
                return AbortBadValue; // only profile velocity is modelled
            }
            if(index == 0x60FF)
            {
                int v = (int)value;
                if(v < -(int)MaxRpm || v > (int)MaxRpm)
                {
                    return AbortBadValue;
                }
            }
            return 0;
        }

        private uint Read(uint index, uint sub, Obj o)
        {
            if(index == 0x6041)
            {
                return Status();
            }
            return o.Value;
        }

        private void Write(uint index, uint sub, Obj o, uint value)
        {
            if(index == 0x6040)
            {
                Controlword(value);
                o.Value = value;
                return;
            }
            if(index == 0x60FF)
            {
                if(sub == 1)
                {
                    targetLeft = (int)value;
                }
                else
                {
                    targetRight = (int)value;
                }
                linkLost = false;
            }
            if(index == 0x2010)
            {
                if(value == 1)
                {
                    persistentSaved = new Dictionary<ulong, uint>();
                    foreach(var p in od)
                    {
                        if(p.Value.Persistent)
                        {
                            persistentSaved[p.Key] = p.Value.Value;
                        }
                    }
                }
                return;
            }
            o.Value = value;
            if(index == 0x1017)
            {
                lastHeartbeatMs = nowMs;
            }
        }

        private void SdoAbort(uint index, uint sub, uint code)
        {
            sdoAborts++;
            Log("A", index, sub, code);
            byte[] r = new byte[8];
            r[0] = 0x80;
            r[1] = (byte)index;
            r[2] = (byte)(index >> 8);
            r[3] = (byte)sub;
            for(int i = 0; i < 4; i++)
            {
                r[4 + i] = (byte)(code >> (8 * i));
            }
            Queue(0x580u + nodeId, r);
        }

        private void Log(string kind, uint index, uint sub, uint? value)
        {
            if(sdoLog.Length < 8192)
            {
                sdoLog.Append(kind).Append(index.ToString("X")).Append('.').Append(sub);
                if(value.HasValue)
                {
                    sdoLog.Append('=').Append(value.Value.ToString("X"));
                }
                sdoLog.Append(';');
            }
        }

        // ---- CiA 402 ---------------------------------------------------------------------------------------------------------------

        private void Controlword(uint cw)
        {
            if(cia == Cia.Fault)
            {
                if((cw & 0x80) != 0)
                {
                    faults = 0;
                    od[Key(0x603F, 0)].Value = 0;
                    cia = Cia.SwitchOnDisabled;
                }
                return;
            }
            bool disableVoltage = (cw & 0x02) == 0;
            bool quickStopCmd = (cw & 0x06) == 0x02;
            uint cmd = cw & 0x0F;
            switch(cia)
            {
                case Cia.SwitchOnDisabled:
                    if((cw & 0x87) == 0x06)
                    {
                        cia = Cia.ReadyToSwitchOn;
                    }
                    break;
                case Cia.ReadyToSwitchOn:
                    if(disableVoltage || quickStopCmd)
                    {
                        cia = Cia.SwitchOnDisabled;
                    }
                    else if(cmd == 0x07)
                    {
                        cia = Cia.SwitchedOn;
                    }
                    break;
                case Cia.SwitchedOn:
                    if(disableVoltage || quickStopCmd)
                    {
                        cia = Cia.SwitchOnDisabled;
                    }
                    else if(cmd == 0x06)
                    {
                        cia = Cia.ReadyToSwitchOn;
                    }
                    else if(cmd == 0x0F)
                    {
                        cia = Cia.OperationEnabled;
                    }
                    break;
                case Cia.OperationEnabled:
                    if(disableVoltage)
                    {
                        cia = Cia.SwitchOnDisabled;
                    }
                    else if(quickStopCmd)
                    {
                        cia = Cia.QuickStop;
                        quickStop = true;
                    }
                    else if(cmd == 0x06)
                    {
                        cia = Cia.ReadyToSwitchOn;
                    }
                    else if(cmd == 0x07)
                    {
                        cia = Cia.SwitchedOn;
                    }
                    break;
                case Cia.QuickStop:
                    if(disableVoltage)
                    {
                        cia = Cia.SwitchOnDisabled;
                        quickStop = false;
                    }
                    else if(cmd == 0x0F)
                    {
                        cia = Cia.OperationEnabled;
                        quickStop = false;
                    }
                    break;
            }
        }

        private uint Status()
        {
            switch(cia)
            {
                case Cia.SwitchOnDisabled:
                    return 0x0050;
                case Cia.ReadyToSwitchOn:
                    return 0x0031;
                case Cia.SwitchedOn:
                    return 0x0033;
                case Cia.OperationEnabled:
                    return 0x0037;
                case Cia.QuickStop:
                    return 0x0017;
                case Cia.Fault:
                    return 0x0018;
                default:
                    return 0x0000;
            }
        }

        // ---- motion and PDOs -----------------------------------------------------------------------------------------------------

        private void Motion()
        {
            uint loss = od[Key(0x2000, 0)].Value;
            if(loss > 0 && !linkLost && nowMs - lastMasterFrameMs > loss)
            {
                linkLost = true;
            }
            bool drive = cia == Cia.OperationEnabled && !quickStop && !linkLost && faults == 0;
            for(int i = 0; i < 2; i++)
            {
                double target = drive ? (i == 0 ? targetLeft : targetRight) : 0.0;
                uint rampMs = od[Key(Math.Abs(target) < Math.Abs(speed[i]) ? 0x6084u : 0x6083u, (uint)(i + 1))].Value;
                if(quickStop)
                {
                    rampMs = od[Key(0x6085, 0)].Value;
                }
                double step = MaxRpm * 0.001 * 1000.0 / Math.Max(1u, rampMs);
                double diff = target - speed[i];
                speed[i] += Math.Max(-step, Math.Min(step, diff));
                position[i] += speed[i] / 60.0 * 0.001 * CountsPerRev;
                od[Key(0x606C, (uint)(i + 1))].Value = (uint)(int)Math.Round(speed[i] * 10.0);
                od[Key(0x6064, (uint)(i + 1))].Value = (uint)(int)Math.Round(position[i]);
            }
        }

        private void Rpdo(byte[] data)
        {
            if(nmt != 0x05)
            {
                return;
            }
            rpdoFrames++;
            uint count = od[Key(0x1601, 0)].Value;
            int offset = 0;
            for(uint e = 1; e <= count && e <= 2; e++)
            {
                uint map = od[Key(0x1601, e)].Value;
                uint index = map >> 16;
                uint sub = (map >> 8) & 0xFF;
                int bytes = (int)(map & 0xFF) / 8;
                if(offset + bytes > data.Length || bytes > 4)
                {
                    return;
                }
                uint value = 0;
                for(int i = 0; i < bytes; i++)
                {
                    value |= (uint)data[offset + i] << (8 * i);
                }
                offset += bytes;
                if(index == 0x60FF && (sub == 1 || sub == 2))
                {
                    od[Key(index, sub)].Value = value;
                    if(sub == 1)
                    {
                        targetLeft = (int)value;
                    }
                    else
                    {
                        targetRight = (int)value;
                    }
                    linkLost = false;
                }
            }
        }

        private void BuildTpdo(int i)
        {
            uint mapIndex = 0x1A00u + (uint)i;
            uint count = od[Key(mapIndex, 0)].Value;
            if(count == 0)
            {
                return;
            }
            byte[] data = new byte[8];
            int offset = 0;
            for(uint e = 1; e <= count; e++)
            {
                Obj m;
                if(!od.TryGetValue(Key(mapIndex, e), out m))
                {
                    return;
                }
                uint map = m.Value;
                uint index = map >> 16;
                uint sub = (map >> 8) & 0xFF;
                int bytes = (int)(map & 0xFF) / 8;
                Obj src;
                if(offset + bytes > 8 || bytes < 1 || bytes > 4)
                {
                    return;
                }
                uint value = 0;
                if(od.TryGetValue(Key(index, sub), out src))
                {
                    value = Read(index, sub, src);
                }
                for(int b = 0; b < bytes; b++)
                {
                    data[offset + b] = (byte)(value >> (8 * b));
                }
                offset += bytes;
            }
            byte[] frame = new byte[offset];
            Array.Copy(data, frame, offset);
            tpdoFrames++;
            Queue(0x180u + 0x100u * (uint)i + nodeId, frame);
        }

        private readonly IMachine machine;
        private readonly byte nodeId;
        private readonly LimitTimer tick;
        private readonly object sync = new object();
        private readonly Dictionary<ulong, Obj> od = new Dictionary<ulong, Obj>();
        private readonly Dictionary<ulong, uint> powerUpValues = new Dictionary<ulong, uint>();
        private Dictionary<ulong, uint> persistentSaved;
        private readonly Dictionary<ulong, uint> aborts = new Dictionary<ulong, uint>();
        private readonly HashSet<ulong> noAnswer = new HashSet<ulong>();
        private readonly HashSet<ulong> ignoreWrites = new HashSet<ulong>();
        private sealed class SdoRequest
        {
            public byte[] Data;
            public ulong RxMs;
        }

        private sealed class LoseRule
        {
            public uint Count;
            public bool Writes;
        }

        private readonly Queue<SdoRequest> sdoQueue = new Queue<SdoRequest>();
        private readonly Dictionary<ulong, LoseRule> loseReplies = new Dictionary<ulong, LoseRule>();
        private bool dropReply;
        private readonly Queue<string> masterLog = new Queue<string>();
        private uint rpdoNonZero;
        private bool ignoreMasterRpdo;
        private bool injecting;
        private readonly Queue<CANMessageFrame> outQueue = new Queue<CANMessageFrame>();
        private readonly StringBuilder sdoLog = new StringBuilder();
        private readonly double[] speed = new double[2];
        private readonly double[] position = new double[2];
        private readonly ulong[] lastTpdoMs = new ulong[3];
        private ulong nowMs;
        private ulong lastHeartbeatMs;
        private ulong lastHeartbeatProducedMs;
        private ulong lastMasterFrameMs;
        private byte nmt;
        private Cia cia;
        private uint faults;
        private int targetLeft;
        private int targetRight;
        private bool linkLost;
        private bool quickStop;
        private bool silenced;
        private bool heartbeatOff;
        private uint sdoReads, sdoWrites, sdoAborts, writes2010, controlwordWrites, rpdoFrames, nmtStarts, nmtPreOps;
        private uint heartbeatsSent, tpdoFrames, framesReceived, framesSent, lastControlword;
    }
}
