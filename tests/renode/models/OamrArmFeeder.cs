//
// The ArmStatus feeder: a Renode test instrument that stands in for the micro-ROS adapter of step 2.4 and writes the ArmStatus host interface of the base controller
// (the RAM struct arm_status_if, firmware/lift_link/include/oamr/lift_permit.h, oamr_arm_status_if_t, 17 words) through the bus, as a message source would, with the
// odd / even generation protocol of that header: the generation (update_counter, the last word) is made ODD first, then the 16 payload words are written, then the
// generation is made EVEN again. A message is one even generation. It is loaded with "include @tests/renode/models/OamrArmFeeder.cs", declared in the board's platform as
// "arms: Miscellaneous.OamrArmFeeder @ sysbus" and never part of the firmware image. The firmware has no hook for it and nothing in the firmware knows about it.
//
// The schema is the placeholder of the firmware (every field a TODO(Evans) until it is agreed with manipulation): per arm identity, session, sequence, pose class
// (0 UNKNOWN, 1 STOWED, 2 CARRY, 3 OTHER), motion state (0 IDLE), health (0 OK), validity (1); the combined pose; session_current (the session the adapter has
// established); update_counter.
//
//   arms Start <address of arm_status_if> 50     one new message every 50 ms of virtual time, both arms STOWED, idle, healthy, session 7 (the defaults below)
//   arms Stop                                    no more messages: the last one goes stale (the firmware uses the local receipt time of the counter change)
//   arms SendOne                                 one message now (also while stopped)
//   arms Tear 6                                  the writer is paused in the middle of the NEXT message: the generation is made odd and the first 6 payload words are written; nothing
//                                                else is written (the ticks are suspended too) until arms Complete (an independent bus master that stops between two words)
//   arms Complete                                the paused writer goes on: the other payload words, then the even generation (the message is one whole message)
//   arms Torn                                    1 while a message is paused
//   arms LeftPose 2 | RightPose 2 | Bimanual 2 | LeftMotion 3 | RightMotion 3 | LeftHealth 1 | RightHealth 1 | Validity 0   (properties, used by the next message)
//   arms Session 7                               session_current, the session the adapter has established (0 = none)
//   arms ReportSession 6                         the session the reports carry (default: the same as Session); a different value is a "wrong session"
//   arms SequenceBackwards                       the next message carries a sequence that goes backwards
//   arms Messages | Running                      counters (printed in hex)
//   arms HostBeatStart <address of board_host_if> 100   the host heartbeat of the base controller (host_hb_seq, the word at byte 12 of the host interface): a new counter value every
//                                                100 ms of virtual time, as the host of step 2.4 will do; the 500 ms host heartbeat observer of the firmware sees a live host
//   arms HostBeatStop                            no more heartbeats: the observer calls the host lost 500 ms after the last one
//   arms HostBeats                               the number of heartbeats written
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public sealed class OamrArmFeeder : IPeripheral
    {
        public OamrArmFeeder(IMachine machine)
        {
            this.machine = machine;
            Session = 7;
            ReportSession = 0;
            LeftPose = 1;
            RightPose = 1;
            Bimanual = 1;
            Validity = 1;
            tick = new LimitTimer(machine.ClockSource, 1000000, this, "arms-tick", limit: 1000, direction: Direction.Ascending,
                                  enabled: true, workMode: WorkMode.Periodic, eventEnabled: true);
            tick.LimitReached += OnTick;
        }

        public void Reset()
        {
        }

        public uint Session { get; set; }
        public uint ReportSession { get; set; }
        public uint LeftPose { get; set; }
        public uint RightPose { get; set; }
        public uint Bimanual { get; set; }
        public uint LeftMotion { get; set; }
        public uint RightMotion { get; set; }
        public uint LeftHealth { get; set; }
        public uint RightHealth { get; set; }
        public uint Validity { get; set; }

        public uint Messages { get { lock(sync) { return messages; } } }
        public uint Torn { get { lock(sync) { return torn ? 1u : 0u; } } }
        public uint Running { get { lock(sync) { return running ? 1u : 0u; } } }
        public uint HostBeats { get { lock(sync) { return hostBeats; } } }

        public void HostBeatStart(ulong address, uint periodMs)
        {
            lock(sync)
            {
                hostAddress = address;
                hostPeriodMs = Math.Max(1u, periodMs);
                hostSinceMs = 0;
                hostRunning = true;
            }
        }

        public void HostBeatStop()
        {
            lock(sync)
            {
                hostRunning = false;
            }
        }

        public void Start(ulong address, uint periodMs)
        {
            lock(sync)
            {
                this.address = address;
                this.periodMs = Math.Max(1u, periodMs);
                sinceMs = 0;
                running = true;
            }
        }

        public void Stop()
        {
            lock(sync)
            {
                running = false;
            }
        }

        public void SendOne()
        {
            lock(sync)
            {
                Write();
            }
        }

        public void Tear(uint words)
        {
            lock(sync)
            {
                if(torn)
                {
                    return;
                }
                tornWords = Build();
                counter += 1;
                WriteWord(16, counter);
                tornNext = Math.Min(words, 16u);
                for(uint i = 0; i < tornNext; i++)
                {
                    WriteWord(i, tornWords[i]);
                }
                torn = true;
            }
        }

        public void Complete()
        {
            lock(sync)
            {
                if(!torn)
                {
                    return;
                }
                for(uint i = tornNext; i < 16; i++)
                {
                    WriteWord(i, tornWords[i]);
                }
                counter += 1;
                WriteWord(16, counter);
                messages++;
                torn = false;
            }
        }

        public void SequenceBackwards()
        {
            lock(sync)
            {
                sequence -= 5;
            }
        }

        private void OnTick()
        {
            lock(sync)
            {
                if(hostRunning)
                {
                    hostSinceMs++;
                    if(hostSinceMs >= hostPeriodMs)
                    {
                        hostSinceMs = 0;
                        hostCounter++;
                        hostBeats++;
                        machine.SystemBus.WriteDoubleWord(hostAddress + 12UL, hostCounter); // oamr_host_if_t.host_hb_seq
                    }
                }
                if(!running || torn)
                {
                    return;
                }
                sinceMs++;
                if(sinceMs >= periodMs)
                {
                    sinceMs = 0;
                    Write();
                }
            }
        }

        private uint[] Build()
        {
            uint session = ReportSession != 0 ? ReportSession : Session;
            sequence++;
            uint[] words = new uint[16];
            words[0] = Session;
            words[1] = 1; words[2] = session; words[3] = sequence; words[4] = LeftPose; words[5] = LeftMotion; words[6] = LeftHealth; words[7] = Validity;
            words[8] = 2; words[9] = session; words[10] = sequence; words[11] = RightPose; words[12] = RightMotion; words[13] = RightHealth; words[14] = Validity;
            words[15] = Bimanual;
            return words;
        }

        private void WriteWord(uint index, uint value)
        {
            machine.SystemBus.WriteDoubleWord(address + 4UL * (ulong)index, value);
        }

        // One message: the generation odd, the 16 payload words, the generation even (lift_permit.h).
        private void Write()
        {
            uint[] words = Build();
            counter += 1;
            WriteWord(16, counter);
            for(uint i = 0; i < 16; i++)
            {
                WriteWord(i, words[i]);
            }
            counter += 1;
            WriteWord(16, counter);
            messages++;
        }

        private readonly IMachine machine;
        private readonly LimitTimer tick;
        private readonly object sync = new object();
        private ulong address;
        private uint periodMs = 50;
        private uint sinceMs;
        private bool running;
        private bool hostRunning;
        private ulong hostAddress;
        private uint hostPeriodMs = 100;
        private uint hostSinceMs;
        private uint hostCounter = 5000;
        private uint hostBeats;
        private uint sequence = 100;
        private uint counter = 1000; // even: a complete generation
        private uint messages;
        private bool torn;
        private uint[] tornWords;
        private uint tornNext;
    }
}
