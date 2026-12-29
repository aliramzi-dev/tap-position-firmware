// Renode models of the TP-100 board: ADC fed by the tap chain, AT24C256 EEPROM, RCC with working LSE.
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals;

namespace Antmicro.Renode.Peripherals.Analog
{
    public class TP100_Adc : IDoubleWordPeripheral, IKnownSize
    {
        public TP100_Adc(IMachine machine) { this.machine = machine; Reset(); }
        public long Size { get { return 0x400; } }
        public void Reset() { isr = 0; cr = 0; chsel = 0; dr = 0; }
        public double Tap { get; set; }                  // 0 .. Taps-1, negative = wiper in the air
        public int Taps { get; set; } = 19;
        public double Step { get; set; } = 100;
        public bool HiWire { get; set; } = true;
        public bool ComWire { get; set; } = true;
        public bool LoWire { get; set; } = true;
        public int Short { get; set; }                   // COM wire shorted: 1 to ground, 2 to 3.3 V
        public double Supply { get; set; } = 5.0;
        public long Conversions { get; private set; }
        public uint ReadDoubleWord(long o)
        {
            switch(o) { case 0x00: return isr; case 0x08: return cr; case 0x28: return chsel; case 0x40: isr &= ~4u; return dr; default: return 0; }
        }
        public void WriteDoubleWord(long o, uint v)
        {
            if(o == 0x00) isr &= ~v;
            if(o == 0x28) { chsel = v; isr |= 1u << 13; }
            if(o == 0x08)
            {
                cr |= v;
                if((v & 1u << 31) != 0) cr &= ~(1u << 31);
                if((v & 1) != 0) isr |= 1;
                if((v & 4) != 0) { cr &= ~4u; dr = Convert(); isr |= 4 | 8; Conversions++; }
            }
        }
        private uint Convert()
        {
            uint amoder = machine.SystemBus.ReadDoubleWord(0x50000000), aodr = machine.SystemBus.ReadDoubleWord(0x50000014);
            uint dmoder = machine.SystemBus.ReadDoubleWord(0x50000C00), dodr = machine.SystemBus.ReadDoubleWord(0x50000C14);
            bool low = (amoder >> 30 & 3) == 1 && (aodr >> 15 & 1) == 1;
            int bias = (dmoder >> 6 & 3) == 1 ? (int)(dodr >> 3 & 1) : -1;
            double rret = low ? 97.9 : 4700, rc = Step * (Taps - 1), below = Step * Tap, vs = 2.68;
            bool loop = HiWire && LoWire;
            double i = loop ? vs / (100 + rc + rret) : 0, lo = i * rret, hi = loop ? vs - i * 100 : 2.95, com;
            if(ComWire && Tap >= 0)
            {
                double a = 100 + rc - below, b = rret + below, vw, r;
                if(loop) { vw = lo + i * below; r = a * b / (a + b); } else if(HiWire) { vw = hi; r = a; } else { vw = 0; r = b; }
                r += 10000;
                com = bias < 0 ? vw : (vw * 100000 + (bias == 1 ? 3.3 : 0) * r) / (100000 + r);
                held = com;
            }
            else if(bias < 0) com = held; else com = held = bias == 1 ? 3.28 : 0.02;
            if(Short != 0 && Tap >= 0)
            {
                com = Short == 1 ? 0 : 3.3;
                lo = com * rret / (rret + below);
                hi = com > vs ? com : vs - (vs - com) * 100 / (100 + rc - below);
                held = com;
            }
            double v = chsel == 1 ? hi : chsel == 2 ? com : chsel == 4 ? lo : Supply / 2;
            return (uint)Math.Max(0, Math.Min(65520, v / 3.3 * 65520 + random.Next(-25, 26)));
        }
        private uint isr, cr, chsel, dr;
        private double held;
        private readonly Random random = new Random(7);
        private readonly IMachine machine;
    }
}

namespace Antmicro.Renode.Peripherals.I2C
{
    public class TP100_Eeprom : II2CPeripheral
    {
        public TP100_Eeprom() { for(int i = 0; i < mem.Length; i++) mem[i] = 0xFF; }
        public void Write(byte[] data)
        {
            int k = 0;
            for(; k < data.Length && phase < 2; k++, phase++) address = (address << 8 | data[k]) & 0x7FFF;
            for(; k < data.Length; k++) { mem[address] = data[k]; address = (address & ~63) | (address + 1 & 63); Written++; }
        }
        public byte[] Read(int count = 1) { var r = new byte[count]; for(int i = 0; i < count; i++) { r[i] = mem[address]; address = address + 1 & 0x7FFF; } return r; }
        public void FinishTransmission() { phase = 0; }
        public void Reset() { phase = 0; }               // contents survive a reset
        public long Written { get; private set; }
        private int phase, address;
        private readonly byte[] mem = new byte[32768];
    }
}

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class TP100_Rcc : IDoubleWordPeripheral, IKnownSize
    {
        public TP100_Rcc() { Reset(); }
        public long Size { get { return 0x400; } }
        public void Reset() { r[0] = 0x500; r[2] = 0; }
        public uint ReadDoubleWord(long o) { return r[o / 4 & 63]; }
        public void WriteDoubleWord(long o, uint v)
        {
            if(o == 0x00) v = (v & ~(1u << 25)) | (v >> 24 & 1) << 25 | (v >> 8 & 1) << 10;
            if(o == 0x08) v = (v & ~0x38u) | (v & 7) << 3;
            if(o == 0x5C) v = (v & ~2u) | (v & 1) << 1;
            r[o / 4 & 63] = v;
        }
        private readonly uint[] r = new uint[64];
    }
}
