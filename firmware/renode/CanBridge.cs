// Connects the simulated CAN bus with a program outside of Renode, step by step.
// At every step: send all messages of the chip to the program, then wait for its new messages.
// While it waits, the time of the chip stands still. So the chip cannot run ahead of the car.
//
// Lines from here:  <time in microseconds> <ID in hex> <data in hex>,  then "step"
// Lines to here:    <delay in microseconds> <ID in hex> <data in hex>,  then "step"  (or "quit")
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net.Sockets;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.CAN;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.CAN
{
    public class CanBridge : ICAN, IDoubleWordPeripheral, IKnownSize
    {
        public CanBridge(IMachine machine)
        {
            this.machine = machine;
        }

        public void Connect(int port, uint firstStep, uint period)
        {
            var stream = new TcpClient("127.0.0.1", port) { NoDelay = true }.GetStream();
            input = new StreamReader(stream);
            output = new StreamWriter(stream) { NewLine = "\n" };
            periodUs = period;
            After(firstStep, Step);
        }

        public void OnFrameReceived(CANMessageFrame frame)
        {
            var now = (ulong)machine.ElapsedVirtualTime.TimeElapsed.TotalMicroseconds;
            lock(sent)
            {
                sent.Add($"{now} {frame.Id:X} {Convert.ToHexString(frame.Data)}");
            }
        }

        public uint ReadDoubleWord(long offset) => 0;
        public void WriteDoubleWord(long offset, uint value) { }
        public void Reset() { }

        public event Action<CANMessageFrame> FrameSent;
        public long Size => 0x100;

        private void Step()
        {
            lock(sent)
            {
                foreach(var line in sent)
                {
                    output.WriteLine(line);
                }
                sent.Clear();
            }
            output.WriteLine("step");
            output.Flush();
            for(var line = input.ReadLine(); line != "step"; line = input.ReadLine())
            {
                if(line == null || line == "quit")
                {
                    return; // no further step, the chip goes on alone until the simulator is closed
                }
                var part = line.Split(' ');
                var frame = new CANMessageFrame(uint.Parse(part[1], NumberStyles.HexNumber), Convert.FromHexString(part[2]));
                After(uint.Parse(part[0]), () => FrameSent?.Invoke(frame));
            }
            After(periodUs, Step);
        }

        private void After(uint microseconds, Action action)
        {
            machine.ScheduleAction(TimeInterval.FromMicroseconds(microseconds), _ => action());
        }

        private uint periodUs;
        private StreamReader input;
        private StreamWriter output;
        private readonly IMachine machine;
        private readonly List<string> sent = new List<string>();
    }
}
