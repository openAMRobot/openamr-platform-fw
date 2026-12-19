//
// Records every change of the pins wired to it, with the virtual time of the change.
// Renode-side test instrument only: it is loaded with "include @tests/renode/models/OamrPinMonitor.cs"
// and is never part of the firmware image. Not a model of any device.
//
// Use: declare it in a .repl as  "name: Miscellaneous.OamrPinMonitor @ sysbus 0xF0000000"  with  "numberOfPins: N",
// connect a GPIO output to input i with  "gpioPortG: 0 -> name@i".  Pin i starts at level 0 (a GPIO port
// that is not yet driven reads as low in the model, and the board has external pull-downs / pull-ups that
// the model does not apply; see docs/guides/renode-h723.md).
//
using System;
using System.Collections.Generic;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class OamrPinMonitor : IGPIOReceiver, IDoubleWordPeripheral, IKnownSize
    {
        public OamrPinMonitor(IMachine machine, int numberOfPins = 16)
        {
            this.machine = machine;
            this.numberOfPins = numberOfPins;
            level = new bool[numberOfPins];
            risingEdges = new uint[numberOfPins];
            fallingEdges = new uint[numberOfPins];
            sync = new object();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= numberOfPins)
            {
                throw new ArgumentOutOfRangeException("number");
            }
            lock(sync)
            {
                if(level[number] == value)
                {
                    return;
                }
                level[number] = value;
                if(value)
                {
                    risingEdges[number]++;
                }
                else
                {
                    fallingEdges[number]++;
                }
                history.Append(string.Format("{0}:{1}={2};", machine.LocalTimeSource.ElapsedVirtualTime.TotalMicroseconds, number, value ? 1 : 0));
            }
        }

        // Register view, so that the monitor is a bus peripheral that the Renode monitor and Robot keywords
        // can address by name. Offset 0 reads the current levels (bit i = pin i); a write of any value to
        // offset 0 clears the record; offsets 0x10 to 0x1C are scratch words for test scripts. The address is
        // a test-only one outside the memory map of the device.
        public uint ReadDoubleWord(long offset)
        {
            if(offset >= ScratchOffset && offset < ScratchOffset + 4 * ScratchWords)
            {
                lock(sync)
                {
                    return scratch[(offset - ScratchOffset) / 4];
                }
            }
            uint levels = 0;
            lock(sync)
            {
                for(var i = 0; i < numberOfPins && i < 32; i++)
                {
                    if(level[i])
                    {
                        levels |= 1u << i;
                    }
                }
            }
            return offset == 0 ? levels : 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0)
            {
                ClearRecord();
            }
            else if(offset >= ScratchOffset && offset < ScratchOffset + 4 * ScratchWords)
            {
                lock(sync)
                {
                    scratch[(offset - ScratchOffset) / 4] = value;
                }
            }
        }

        public long Size => 0x100;

        // Machine resets (for example a watchdog reset) do not clear the record: the whole point is to
        // see what the pins did across it. Use ClearRecord to start a new window.
        public void Reset()
        {
        }

        public void ClearRecord()
        {
            lock(sync)
            {
                Array.Clear(risingEdges, 0, risingEdges.Length);
                Array.Clear(fallingEdges, 0, fallingEdges.Length);
                history.Clear();
            }
        }

        public uint Level(int pin)
        {
            lock(sync)
            {
                return level[pin] ? 1u : 0u;
            }
        }

        public uint RisingEdges(int pin)
        {
            lock(sync)
            {
                return risingEdges[pin];
            }
        }

        public uint FallingEdges(int pin)
        {
            lock(sync)
            {
                return fallingEdges[pin];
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

        // Four words that test scripts (for example a watchpoint hook) can write and a test can read back,
        // at offsets 0x10 to 0x1C. Not state of the device under test.
        private const long ScratchOffset = 0x10;
        private const int ScratchWords = 4;
        private readonly uint[] scratch = new uint[ScratchWords];
        private readonly IMachine machine;
        private readonly int numberOfPins;
        private readonly bool[] level;
        private readonly uint[] risingEdges;
        private readonly uint[] fallingEdges;
        private readonly StringBuilder history = new StringBuilder();
        private readonly object sync;
    }
}
