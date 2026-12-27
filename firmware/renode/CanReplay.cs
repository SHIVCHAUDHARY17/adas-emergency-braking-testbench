// A second participant on the simulated CAN bus: plays recorded messages and writes down all answers.
// File format, one message per line: time in microseconds, ID in hex, data bytes in hex.
using System;
using System.Globalization;
using System.IO;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.CAN;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.CAN
{
    public class CanReplay : ICAN, IDoubleWordPeripheral, IKnownSize
    {
        public CanReplay(IMachine machine)
        {
            this.machine = machine;
        }

        public void Record(string path)
        {
            output = new StreamWriter(path) { AutoFlush = true };
        }

        public void Play(string path)
        {
            foreach(var line in File.ReadLines(path))
            {
                var part = line.Split(' ');
                var frame = new CANMessageFrame(uint.Parse(part[1], NumberStyles.HexNumber), Convert.FromHexString(part[2]));
                machine.ScheduleAction(TimeInterval.FromMicroseconds(ulong.Parse(part[0])), _ => FrameSent?.Invoke(frame));
            }
        }

        public void OnFrameReceived(CANMessageFrame frame)
        {
            var now = (ulong)machine.ElapsedVirtualTime.TimeElapsed.TotalMicroseconds;
            output?.WriteLine($"{now} {frame.Id:X} {Convert.ToHexString(frame.Data)}");
        }

        public uint ReadDoubleWord(long offset) => 0;
        public void WriteDoubleWord(long offset, uint value) { }
        public void Reset() { }

        public event Action<CANMessageFrame> FrameSent;
        public long Size => 0x100;

        private StreamWriter output;
        private readonly IMachine machine;
    }
}
