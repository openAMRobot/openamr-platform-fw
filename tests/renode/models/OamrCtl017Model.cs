//
// A model of the CTL-017 lift node (CANopen node 0x10) for Renode 1.17.1: a test instrument for the base controller's FDCAN3 lift link and its lift permit, not a
// model of the lift's electronics, motor or sensors. It is loaded with "include @tests/renode/models/OamrCtl017Model.cs", declared in the board's platform as
// "ctl017: Miscellaneous.OamrCtl017Model @ sysbus" and attached to the bus with "connector Connect sysbus.ctl017 can3hub". It is never part of the firmware image.
// Nothing in the firmware knows about it.
//
// What it is a model OF. The contract of CTL-017, in the repository openAMRobot/openamr-upperbody-fw, on the branch night-shift/fw9-lift-motion-fix2-2026-12-16
// (head 5ad4996):
//   [C]  docs/ctl017_permit_contract.md  (blob 99ff07cb, last changed in commit 5352d52)    the permit object, the frame choices, the vectors P1 to P12
//   [OD] docs/ctl017_object_dictionary.md (blob 362c3a45, last changed in commit aa8485d)    identifiers, NMT, heartbeat, TPDO1, RPDO1, cmd_result
//   [LM] docs/safety/lift-motion.md       section 3 (commands, cmd_result 0x80 = no permit) and section 4 (the permit rules 1 to 11)
// Nothing here redefines them. Where the documents say nothing, the model says so below ("not defined").
//
// Behaviour, and where it comes from:
//   - NMT slave [OD 2]: the boot-up message 0x710 [0x00] at power-up, then PRE-OPERATIONAL; NMT start 0x01, stop 0x02, pre-operational 0x80, reset node 0x81 and reset
//     communication 0x82 (node 0 = all, or 0x10); PDOs run only in OPERATIONAL. Every NMT transition is a new epoch: the permit is not valid any more and its session
//     baseline is dropped ([C] 5, [LM] 4.2 rule 8).
//   - heartbeat producer 0x710 with the NMT state, every HeartbeatProducerMs (1017h, [OD 2]: proposal 100 ms).
//   - heartbeat consumer of the base controller on 0x701 [OD 2]: one byte with a valid NMT state, anything else is dropped and does not refresh; monitoring starts with the
//     first heartbeat; lost after HeartbeatConsumerMs (1016:01, 300 ms, D15): EMCY 0x090 with 0x8130 and error register bit 4 on the timeout, error reset 0x0000 on recovery;
//     while it is not alive MOVE_TO_STOP is refused with cmd_result 12 and a move in progress stops.
//   - TPDO1 LiftStatus 0x190, 8 bytes [OD 3]: state, flags, position, active_stop_id, last_seq, cmd_result, status_counter; in OPERATIONAL only, on a change of bytes 0 to 6
//     (inhibit StatusInhibitMs) and at least every StatusEventMs (1800:05, proposal 100 ms); status_counter +1 per frame, restarts at 0 at node start. TPDO2 LiftStatus2 0x290
//     every StatusEventMs (counted by the base controller, no decision rests on it).
//   - RPDO3, the permit, 0x410 [C 2, LM 4.1]: exactly 6 bytes, flag u8, producer boot identity u16, sequence u16, reason u8, little endian; OPERATIONAL only. The rules of
//     [LM 4.2], with the 200 ms stale time of 0x1402:05 (PermitStaleMs, "199 ms valid, 200 ms stale"), from the LOCAL receipt time of the model's clock:
//       1 no permit at boot, the first frame of a session is a baseline only; 2 forward = (seq - last) mod 2^16 in 1..32767; 3 a repeated sequence never refreshes, and a
//       repeat with a flag other than 1 withdraws; 4 a backwards sequence withdraws at once and becomes the new baseline; 5 any length but 6 withdraws; 6 any flag but 1
//       withdraws; 7 a boot identity change withdraws and starts a new session (baseline again); 8 an NMT transition withdraws and drops the baseline; 9 stale after
//       PermitStaleMs; 11 every grant after a loss is a new generation. The reason byte is copied (0x2104:02) and never interpreted. A heartbeat is not a permit [C 6, P12].
//   - RPDO1 LiftCommand 0x210, 3 bytes (seq, op, stop_id) [OD 5], OPERATIONAL only: op 0 STOP (never refused, discards the target) and op 1 MOVE_TO_STOP are modelled; any other
//     op answers cmd_result 9 (the two documents number START_HOMING and CLEAR_FAULT differently, [OD 5] 3 and 2, [LM 3] 2 and 3, and homing is not modelled). MOVE_TO_STOP is
//     checked in the order of [LM 3.2] (as far as the model has the state): stop id 1, busy 5, heartbeat stale 12, no permit 0x80, then accepted (0) and a move of MoveMs. Same
//     seq and identical content is a keep-alive (not executed again), same seq and different content is cmd_result 10. A move stops at once, target discarded, cmd_result 0x80
//     (the async result of [LM 4.5]), when the permit is lost or its generation changes, and a loss of the heartbeat of the base stops it too (F07). Nothing is ever resumed:
//     after a loss a new permit AND a new command (a new seq) are needed ([LM 3.5], P11).
//
// Test options (Renode monitor commands, all in virtual time):
//   ctl017 Silence true | false             the node sends nothing and receives nothing (powered off, bus cut)
//   ctl017 HeartbeatOff true | false        no heartbeat (everything else works)
//   ctl017 StopAnswering true | false       no TPDO1 and TPDO2 (the node is alive by heartbeat, silent in status, and does not answer commands)
//   ctl017 DropPermitFrames true | false    the permit frames of the base controller do not reach the node (a bus fault on that one identifier): the model sees "stale"
//   ctl017 PowerCycle                       a restart of the node: boot-up message, PRE-OPERATIONAL, new epoch, everything forgotten
//   ctl017 InjectFrame 0x210 "01 01 02"     a frame as if the base controller had sent it (a LiftCommand: seq 1, MOVE_TO_STOP, stop 2)
//   ctl017 InjectPermit 1 0x1234 7 0        a permit frame (flag, boot identity, sequence, reason) as if the producer had sent it
//   ctl017 InjectWrongSessionPermit         a permit frame of another boot identity than the last one seen (flag 1, the next sequence): a "wrong session"
//   ctl017 PermitStaleMs 200 | MoveMs 500 | HeartbeatProducerMs 100 | HeartbeatConsumerMs 300 | StatusEventMs 100 | StatusInhibitMs 10   (properties)
//   getters (printed in hex): PermitValid PermitGeneration PermitFrames PermitRefreshes PermitRepeats PermitBackwards PermitBootChanges PermitLenRejects PermitFlagRejects
//     PermitTimeouts PermitIgnored LastFlag LastBoot LastSeq ReasonCopy PermitAgeMs NmtState NmtEpoch NmtStarts BaseHbSeen BaseHbAlive HeartbeatsSent Tpdo1Frames Tpdo2Frames
//     LiftState CmdResult LastCmdSeq Moves MovesStopped Arrived EmcyFrames FramesReceived FramesSent NowMs NowUs; PermitLog "ms:flag:boot:seq:reason:ok;" (the last 2048
//     frames, ms of the model's own clock at the receipt), ClearPermitLog.
//
using System;
using System.Collections.Generic;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.CAN;
using Antmicro.Renode.Peripherals.CAN;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public sealed class OamrCtl017Model : ICAN
    {
        public OamrCtl017Model(IMachine machine, byte nodeId = 0x10)
        {
            this.machine = machine;
            this.nodeId = nodeId;
            HeartbeatProducerMs = 100;
            HeartbeatConsumerMs = 300;
            PermitStaleMs = 200;
            StatusEventMs = 100;
            StatusInhibitMs = 10;
            MoveMs = 500;
            tick = new LimitTimer(machine.ClockSource, 1000000, this, "ctl017-tick", limit: 1000, direction: Direction.Ascending,
                                  enabled: true, workMode: WorkMode.Periodic, eventEnabled: true);
            tick.LimitReached += OnTick;
            PowerUp();
        }

        public event Action<CANMessageFrame> FrameSent;

        public uint HeartbeatProducerMs { get; set; }
        public uint HeartbeatConsumerMs { get; set; }
        public uint PermitStaleMs { get; set; }
        public uint StatusEventMs { get; set; }
        public uint StatusInhibitMs { get; set; }
        public uint MoveMs { get; set; }

        // ---- ICAN / IPeripheral ----------------------------------------------------------------------------------------------

        // A reset of the machine of the base controller (a watchdog reset, Renode's Reset) is NOT a reset of this node: it is another board on the lift bus and keeps
        // its state, its heartbeat and its permit session. PowerCycle is the restart of the node.
        public void Reset()
        {
        }

        public void OnFrameReceived(CANMessageFrame message)
        {
            lock(sync)
            {
                if(silenced || message.ExtendedFormat || message.RemoteFrame)
                {
                    return;
                }
                framesReceived++;
                var id = message.Id;
                var data = message.Data;
                if(id == 0x000)
                {
                    if(data.Length == 2 && (data[1] == 0 || data[1] == nodeId))
                    {
                        Nmt(data[0]);
                    }
                    return;
                }
                if(id == 0x700u + 0x01u)
                {
                    BaseHeartbeat(data);
                    return;
                }
                if(id == 0x400u + nodeId)
                {
                    if(dropPermit)
                    {
                        return;
                    }
                    Permit(data);
                    return;
                }
                if(id == 0x200u + nodeId)
                {
                    Command(data);
                    return;
                }
            }
        }

        // ---- test options ------------------------------------------------------------------------------------------------------

        public void Silence(bool on)
        {
            lock(sync)
            {
                silenced = on;
                if(on)
                {
                    outQueue.Clear();
                }
            }
        }

        public void HeartbeatOff(bool off)
        {
            lock(sync)
            {
                heartbeatOff = off;
            }
        }

        public void StopAnswering(bool on)
        {
            lock(sync)
            {
                stopAnswering = on;
            }
        }

        public void DropPermitFrames(bool on)
        {
            lock(sync)
            {
                dropPermit = on;
            }
        }

        public void PowerCycle()
        {
            lock(sync)
            {
                PowerUp();
            }
        }

        public void InjectFrame(uint id, string hex)
        {
            var bytes = new List<byte>();
            foreach(var token in hex.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                bytes.Add(Convert.ToByte(token, 16));
            }
            OnFrameReceived(new CANMessageFrame(id, bytes.ToArray()));
        }

        public void InjectPermit(uint flag, uint boot, uint seq, uint reason)
        {
            InjectFrame(0x400u + nodeId, string.Format("{0:X2} {1:X2} {2:X2} {3:X2} {4:X2} {5:X2}", flag & 0xFF, boot & 0xFF, (boot >> 8) & 0xFF, seq & 0xFF, (seq >> 8) & 0xFF, reason & 0xFF));
        }

        public void InjectWrongSessionPermit()
        {
            uint boot;
            uint seq;
            lock(sync)
            {
                boot = (lastBoot ^ 0x5A5Au) & 0xFFFFu;
                seq = (lastSeq + 1u) & 0xFFFFu;
            }
            InjectPermit(1, boot, seq, 0);
        }

        public void ClearPermitLog()
        {
            lock(sync)
            {
                permitLog.Clear();
            }
        }

        // ---- getters -----------------------------------------------------------------------------------------------------------

        public uint PermitValid { get { lock(sync) { return permitValid ? 1u : 0u; } } }
        public uint PermitGeneration { get { lock(sync) { return generation; } } }
        public uint PermitFrames { get { lock(sync) { return permitFrames; } } }
        public uint PermitRefreshes { get { lock(sync) { return refreshes; } } }
        public uint PermitRepeats { get { lock(sync) { return repeats; } } }
        public uint PermitBackwards { get { lock(sync) { return backwards; } } }
        public uint PermitBootChanges { get { lock(sync) { return bootChanges; } } }
        public uint PermitLenRejects { get { lock(sync) { return lenRejects; } } }
        public uint PermitFlagRejects { get { lock(sync) { return flagRejects; } } }
        public uint PermitTimeouts { get { lock(sync) { return timeouts; } } }
        public uint PermitIgnored { get { lock(sync) { return ignoredNotOperational; } } }
        public uint LastFlag { get { lock(sync) { return lastFlag; } } }
        public uint LastBoot { get { lock(sync) { return lastBoot; } } }
        public uint LastSeq { get { lock(sync) { return lastSeq; } } }
        public uint ReasonCopy { get { lock(sync) { return reasonCopy; } } }
        public uint PermitAgeMs { get { lock(sync) { return permitFrames == 0 ? 0xFFFFFFFFu : (uint)(nowMs - refreshedMs); } } }
        public uint NmtState { get { lock(sync) { return nmt; } } }
        public uint NmtEpoch { get { lock(sync) { return epoch; } } }
        public uint NmtStarts { get { lock(sync) { return nmtStarts; } } }
        public uint BaseHbSeen { get { lock(sync) { return baseHbSeen ? 1u : 0u; } } }
        public uint BaseHbAlive { get { lock(sync) { return BaseAlive() ? 1u : 0u; } } }
        public uint HeartbeatsSent { get { lock(sync) { return heartbeatsSent; } } }
        public uint Tpdo1Frames { get { lock(sync) { return tpdo1Frames; } } }
        public uint Tpdo2Frames { get { lock(sync) { return tpdo2Frames; } } }
        public uint LiftState { get { lock(sync) { return liftState; } } }
        public uint CmdResult { get { lock(sync) { return cmdResult; } } }
        public uint LastCmdSeq { get { lock(sync) { return lastCmdSeq; } } }
        public uint Moves { get { lock(sync) { return moves; } } }
        public uint MovesStopped { get { lock(sync) { return movesStopped; } } }
        public uint Arrived { get { lock(sync) { return arrived; } } }
        public uint EmcyFrames { get { lock(sync) { return emcyFrames; } } }
        public uint FramesReceived { get { lock(sync) { return framesReceived; } } }
        public uint FramesSent { get { lock(sync) { return framesSent; } } }
        public uint NowMs { get { lock(sync) { return (uint)nowMs; } } }
        public ulong NowUs { get { return (ulong)machine.LocalTimeSource.ElapsedVirtualTime.TotalMicroseconds; } }
        public string PermitLog { get { lock(sync) { return string.Concat(permitLog); } } }

        // ---- power-up, NMT -----------------------------------------------------------------------------------------------------

        private void PowerUp()
        {
            nmt = 0x7F;
            epoch++;
            PermitReset();
            haveBoot = false;
            lastBoot = 0;
            lastSeq = 0;
            lastFlag = 0;
            reasonCopy = 0;
            liftState = 3; // IDLE: the model has no homing, it starts homed at the lower stop 0
            activeStop = 0;
            targetStop = 0xFF;
            lastCmdSeq = 0;
            haveCmd = false;
            lastCmdOp = 0;
            lastCmdStop = 0;
            cmdResult = 0xFF; // no command since start-up [OD 3]
            moveEndMs = 0;
            statusCounter = 0;
            lastStatus = null;
            lastTpdo1Ms = nowMs;
            lastTpdo2Ms = nowMs;
            lastHeartbeatMs = nowMs;
            baseHbSeen = false;
            baseLostReported = false;
            outQueue.Enqueue(new CANMessageFrame(0x700u + nodeId, new byte[] { 0x00 })); // boot-up message
        }

        private void Nmt(byte command)
        {
            switch(command)
            {
                case 0x01:
                    nmtStarts++;
                    if(nmt != 0x05)
                    {
                        nmt = 0x05;
                        NewEpoch();
                        statusCounter = 0; // restarts at 0 on node start [OD 3]
                        lastStatus = null;
                    }
                    break;
                case 0x02:
                    if(nmt != 0x04)
                    {
                        nmt = 0x04;
                        NewEpoch();
                    }
                    break;
                case 0x80:
                    if(nmt != 0x7F)
                    {
                        nmt = 0x7F;
                        NewEpoch();
                    }
                    break;
                case 0x81:
                case 0x82:
                    PowerUp();
                    break;
            }
        }

        // Every NMT transition: the lift halts at once (no RPDO can arrive any more), the permit and its baseline are dropped, [OD 2] and [LM 4.2 rule 8].
        private void NewEpoch()
        {
            epoch++;
            PermitReset();
            if(liftState == 4)
            {
                StopMove(false);
            }
        }

        private void PermitReset()
        {
            permitValid = false;
            haveBaseline = false;
        }

        // ---- heartbeat of the base controller ----------------------------------------------------------------------------------

        private void BaseHeartbeat(byte[] data)
        {
            if(data.Length != 1 || !(data[0] == 0x00 || data[0] == 0x04 || data[0] == 0x05 || data[0] == 0x7F))
            {
                return; // not exactly one byte with a valid NMT state: dropped, does not refresh the consumer [OD 2]
            }
            baseHbSeen = true;
            lastBaseHbMs = nowMs;
            if(baseLostReported)
            {
                baseLostReported = false;
                Emcy(0x0000, 0x00); // error reset on recovery
            }
        }

        private bool BaseAlive()
        {
            return baseHbSeen && HeartbeatConsumerMs > 0 && nowMs - lastBaseHbMs <= HeartbeatConsumerMs;
        }

        private void Emcy(ushort code, byte errorRegister)
        {
            emcyFrames++;
            Queue(0x080u + nodeId, new byte[] { (byte)(code & 0xFF), (byte)(code >> 8), errorRegister, 0, 0, 0, 0, 0 });
        }

        // ---- the permit --------------------------------------------------------------------------------------------------------

        private void Permit(byte[] data)
        {
            if(nmt != 0x05)
            {
                ignoredNotOperational++; // only OPERATIONAL frames count (the PDO rule)
                return;
            }
            permitFrames++;
            if(data.Length != 6)
            {
                lenRejects++;
                permitValid = false;
                LogPermit(data, false);
                return;
            }
            byte flag = data[0];
            ushort boot = (ushort)(data[1] | (data[2] << 8));
            ushort seq = (ushort)(data[3] | (data[4] << 8));
            lastFlag = flag;
            reasonCopy = data[5];
            if(haveBoot && boot != lastBoot)
            {
                bootChanges++;
                permitValid = false;
                haveBaseline = false;
            }
            haveBoot = true;
            lastBoot = boot;
            if(!haveBaseline)
            {
                haveBaseline = true;
                lastSeq = seq;
                if(flag != 1)
                {
                    flagRejects++;
                }
                LogPermit(data, false); // a baseline only, never a grant
                return;
            }
            ushort diff = (ushort)(seq - lastSeq);
            if(diff == 0)
            {
                repeats++;
                if(flag != 1)
                {
                    flagRejects++;
                    permitValid = false;
                }
                LogPermit(data, false);
                return;
            }
            lastSeq = seq;
            if(diff >= 0x8000)
            {
                backwards++;
                permitValid = false;
                LogPermit(data, false);
                return;
            }
            if(flag != 1)
            {
                flagRejects++;
                permitValid = false;
                LogPermit(data, false);
                return;
            }
            if(PermitStaleMs == 0)
            {
                permitValid = false;
                LogPermit(data, false);
                return;
            }
            if(!permitValid)
            {
                generation++;
                permitValid = true;
            }
            refreshedMs = nowMs;
            refreshes++;
            LogPermit(data, true);
        }

        private void LogPermit(byte[] data, bool refreshed)
        {
            if(data.Length < 6)
            {
                return;
            }
            permitLog.Enqueue(string.Format("{0}:{1}:{2}:{3}:{4}:{5};", nowMs, data[0], data[1] | (data[2] << 8), data[3] | (data[4] << 8), data[5], refreshed ? 1 : 0));
            while(permitLog.Count > 2048)
            {
                permitLog.Dequeue();
            }
        }

        // ---- the lift ----------------------------------------------------------------------------------------------------------

        private void Command(byte[] data)
        {
            if(nmt != 0x05 || data.Length < 3)
            {
                return;
            }
            byte seq = data[0];
            byte op = data[1];
            byte stop = data[2];
            if(haveCmd && seq == lastCmdSeq)
            {
                if(op != lastCmdOp || stop != lastCmdStop)
                {
                    cmdResult = 10; // sequence conflict: rejected, no state change
                }
                return; // same content: a keep-alive, not executed again
            }
            haveCmd = true;
            lastCmdSeq = seq;
            lastCmdOp = op;
            lastCmdStop = stop;
            if(op == 0)
            {
                StopMove(false); // STOP is never refused and discards the target
                cmdResult = 0;
                return;
            }
            if(op != 1)
            {
                cmdResult = 9; // the model has no homing and no fault clearing
                return;
            }
            if(stop > 2)
            {
                cmdResult = 1;
            }
            else if(liftState == 4)
            {
                cmdResult = 5;
            }
            else if(!BaseAlive())
            {
                cmdResult = 12;
            }
            else if(!permitValid)
            {
                cmdResult = 0x80;
            }
            else if(stop == activeStop)
            {
                cmdResult = 0; // already there: accepted, nothing moves
            }
            else
            {
                cmdResult = 0;
                liftState = 4;
                targetStop = stop;
                moveEndMs = nowMs + MoveMs;
                moveGeneration = generation;
                moves++;
            }
        }

        private void StopMove(bool permitLost)
        {
            if(liftState == 4)
            {
                movesStopped++;
            }
            liftState = 3;
            targetStop = 0xFF;
            moveEndMs = 0;
            if(permitLost)
            {
                cmdResult = 0x80; // the async result of a loss [LM 4.5]
            }
        }

        // ---- the tick ----------------------------------------------------------------------------------------------------------

        private void Queue(uint id, byte[] data)
        {
            outQueue.Enqueue(new CANMessageFrame(id, data));
        }

        private byte[] Status()
        {
            byte flags = (byte)(0x01 | (liftState == 4 ? 0x04 : 0x00) | (activeStop != 0xFF && liftState != 4 ? 0x02 : 0x00)); // position_valid, moving, at_stop
            ushort position = (ushort)(activeStop == 0xFF ? 0x0000 : activeStop * 0x0100);
            return new byte[] { (byte)liftState, flags, (byte)(position & 0xFF), (byte)(position >> 8), liftState == 4 ? (byte)0xFF : activeStop, lastCmdSeq, (byte)cmdResult };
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
                // The permit goes stale: PermitStaleMs or more since the last refresh [LM 4.2 rule 9].
                if(permitValid && nowMs - refreshedMs >= PermitStaleMs)
                {
                    timeouts++;
                    permitValid = false;
                }
                // The heartbeat of the base controller is lost [OD 2].
                if(baseHbSeen && !baseLostReported && !BaseAlive())
                {
                    baseLostReported = true;
                    Emcy(0x8130, 0x10);
                }
                // A move in progress.
                if(liftState == 4)
                {
                    if(!permitValid || generation != moveGeneration)
                    {
                        StopMove(true);
                    }
                    else if(baseLostReported)
                    {
                        StopMove(false); // F07: the core heartbeat is missing during a move
                    }
                    else if(nowMs >= moveEndMs)
                    {
                        activeStop = targetStop;
                        targetStop = 0xFF;
                        liftState = 3;
                        arrived++;
                    }
                }
                // Heartbeat producer.
                if(!heartbeatOff && HeartbeatProducerMs > 0 && nowMs - lastHeartbeatMs >= HeartbeatProducerMs)
                {
                    lastHeartbeatMs = nowMs;
                    heartbeatsSent++;
                    Queue(0x700u + nodeId, new byte[] { (byte)nmt });
                }
                // TPDOs: OPERATIONAL only [OD 2].
                if(nmt == 0x05 && !stopAnswering)
                {
                    byte[] now = Status();
                    bool changed = lastStatus == null || !SameBytes(now, lastStatus);
                    bool inhibited = lastStatus != null && nowMs - lastTpdo1Ms < StatusInhibitMs;
                    bool eventDue = lastStatus == null || (StatusEventMs > 0 && nowMs - lastTpdo1Ms >= StatusEventMs);
                    if((changed && !inhibited) || eventDue)
                    {
                        byte[] frame = new byte[8];
                        Array.Copy(now, frame, 7);
                        frame[7] = statusCounter++;
                        lastStatus = now;
                        lastTpdo1Ms = nowMs;
                        tpdo1Frames++;
                        Queue(0x180u + nodeId, frame);
                    }
                    if(StatusEventMs > 0 && nowMs - lastTpdo2Ms >= StatusEventMs)
                    {
                        lastTpdo2Ms = nowMs;
                        tpdo2Frames++;
                        Queue(0x280u + nodeId, new byte[8]);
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

        private static bool SameBytes(byte[] a, byte[] b)
        {
            if(a.Length != b.Length)
            {
                return false;
            }
            for(int i = 0; i < a.Length; i++)
            {
                if(a[i] != b[i])
                {
                    return false;
                }
            }
            return true;
        }

        private readonly IMachine machine;
        private readonly byte nodeId;
        private readonly LimitTimer tick;
        private readonly object sync = new object();
        private readonly Queue<CANMessageFrame> outQueue = new Queue<CANMessageFrame>();
        private readonly Queue<string> permitLog = new Queue<string>();
        private bool silenced;
        private bool heartbeatOff;
        private bool stopAnswering;
        private bool dropPermit;
        private ulong nowMs;
        private uint nmt;
        private uint epoch;
        private uint nmtStarts;
        private uint framesReceived;
        private uint framesSent;
        private uint heartbeatsSent;
        private ulong lastHeartbeatMs;
        private bool baseHbSeen;
        private bool baseLostReported;
        private ulong lastBaseHbMs;
        private uint emcyFrames;
        // permit
        private bool permitValid;
        private bool haveBaseline;
        private bool haveBoot;
        private uint lastBoot;
        private uint lastSeq;
        private uint lastFlag;
        private uint reasonCopy;
        private ulong refreshedMs;
        private uint generation;
        private uint permitFrames;
        private uint refreshes;
        private uint repeats;
        private uint backwards;
        private uint bootChanges;
        private uint lenRejects;
        private uint flagRejects;
        private uint timeouts;
        private uint ignoredNotOperational;
        // lift
        private uint liftState;
        private byte activeStop;
        private byte targetStop;
        private byte lastCmdSeq;
        private byte lastCmdOp;
        private byte lastCmdStop;
        private bool haveCmd;
        private uint cmdResult;
        private ulong moveEndMs;
        private uint moveGeneration;
        private uint moves;
        private uint movesStopped;
        private uint arrived;
        private byte statusCounter;
        private byte[] lastStatus;
        private ulong lastTpdo1Ms;
        private ulong lastTpdo2Ms;
        private uint tpdo1Frames;
        private uint tpdo2Frames;
    }
}
