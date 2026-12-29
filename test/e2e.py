"""End-to-end test: the released firmware.elf runs in Renode on a model of the board; a Modbus master and the pins are checked.
python e2e.py            all groups, each in its own emulator, four at a time
python e2e.py <group>    one group in the foreground"""
import os, re, socket, struct, subprocess, sys, tempfile, time
from concurrent.futures import ThreadPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))
REN = os.path.join(HERE, '..', '..', 'tools', 'renode', 'renode_1.17.1-portable', 'renode.exe')
GROUPS = ['start', 'taps1', 'taps2', 'taps3', 'hi', 'com', 'lo', 'short', 'stuck', 'settings', 'restart', 'learn', 'keys']
if len(sys.argv) < 2:
    def one(g): return g, subprocess.run([sys.executable, __file__, g], capture_output=True, text=True)
    total = bad = 0
    with ThreadPoolExecutor(4) as ex:
        for g, r in ex.map(one, GROUPS):
            print(r.stdout.rstrip() + ('\n' + r.stderr[-600:] if r.returncode else ''), flush=True)
            m = re.search(r'(\d+) checks, (\d+) failures', r.stdout)
            total += int(m[1]) if m else 0
            bad += int(m[2]) if m and (r.returncode == 0 or m[2] != '0') else 1
    print(f'TOTAL {total} checks, {bad} failures in {len(GROUPS)} groups')
    sys.exit(bad != 0)
GROUP = sys.argv[1]
PORT = 34570 + 2 * GROUPS.index(GROUP)
T0 = time.time()
CFG = os.path.join(tempfile.mkdtemp(), 'config')           # own settings and history file: instances must not share them
open(CFG, 'w').write(f'[general]\nhistory-path = {CFG}.history\n')
proc = subprocess.Popen([REN, '--config', CFG, '--disable-xwt', '--plain', '-P', str(PORT)], cwd=HERE, stdout=open(os.path.join(HERE, f'renode_{GROUP}.log'), 'w'), stderr=subprocess.STDOUT)


def connect(port, tries=80):
    for _ in range(tries):
        try:
            s = socket.create_connection(('127.0.0.1', port), 2)
            return s
        except OSError:
            time.sleep(.25)
    raise SystemExit(f'no connection to {port}')


mon = connect(PORT)
mon.settimeout(60)


def cmd(c):
    mon.sendall((c + '\n').encode())
    b = b''
    while not re.search(rb'\((tp100|monitor)\) $', b) or b.count(c.encode()[:12]) < 1 or b.rstrip().endswith(c.encode()):
        b += mon.recv(65536)
    t = re.sub(rb'\x1b\[[0-9;]*m', b'', b).decode(errors='replace')
    return t.split(c, 1)[-1].rsplit('(', 1)[0].strip()


def num(c):
    m = re.findall(r'0x[0-9A-Fa-f]+|-?\d+', cmd(c))
    return int(m[-1], 0)


def run(s): cmd(f'emulation RunFor "{s}"')


checks = fails = 0


def ok(name, got, want):
    global checks, fails
    checks += 1
    good = want(got) if callable(want) else got == want
    if not good:
        fails += 1
        print('  FAIL', name, 'got', got, '' if callable(want) else f'want {want}')


def crc(b):
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8): c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return struct.pack('<H', c)


def ask(pdu, addr=1):
    bus.setblocking(False)
    try:
        while bus.recv(4096): pass
    except OSError: pass
    f = bytes([addr]) + pdu
    bus.sendall(f + crc(f))
    time.sleep(.03)
    r = b''
    for _ in range(12):
        run(.06)
        time.sleep(.01)
        try: r += bus.recv(4096)
        except OSError: pass
        if len(r) >= 5 and crc(r[:-2]) == r[-2:]: return r[1:-2]
    return r


def rd(fc, reg, n=1):
    r = ask(struct.pack('>BHH', fc, reg, n))
    ok(f'reply fc{fc} reg{reg}', len(r), 2 + 2 * n)
    return struct.unpack(f'>{n}H', r[2:]) if len(r) == 2 + 2 * n else (None,) * n


def wr(reg, v): return ask(struct.pack('>BHH', 6, reg, v & 0xFFFF))
s16 = lambda v: v - 65536 if v > 32767 else v
CCR = lambda: num('sysbus ReadDoubleWord 0x40012C34') & 0xFFFF
RELAY = lambda: num('sysbus ReadDoubleWord 0x50000C14') >> 2 & 1
nm = subprocess.run([os.path.expanduser('~/.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-nm'), os.path.join(HERE, '..', '.pio', 'build', 'tp100', 'firmware.elf')], capture_output=True, text=True).stdout
SHOWN = int(re.search(r'^(\w+) \w shown$', nm, re.M)[1], 16)
FONT = {0x3F: '0', 6: '1', 0x5B: '2', 0x4F: '3', 0x66: '4', 0x6D: '5', 0x7D: '6', 7: '7', 0x7F: '8', 0x6F: '9', 0x40: '-', 0x79: 'E', 0x38: 'L', 0x73: 'P', 0x50: 'r', 0: ' '}
def disp(): return ''.join(FONT.get(num(f'sysbus ReadByte {SHOWN + i}') & 0x7F, '?') for i in range(3)).strip()


def pins():
    """what the segment and digit pins really show during one multiplex cycle"""
    out = {}
    for _ in range(20):
        if len(out) == 3: break
        run(.001)
        a, b = num('sysbus ReadDoubleWord 0x50000014'), num('sysbus ReadDoubleWord 0x50000414')
        seg = sum((p >> n & 1) << i for i, (p, n) in enumerate(((b, 15), (b, 14), (a, 4), (a, 5), (a, 6), (a, 7), (b, 0), (b, 1))))
        on = [i for i, n in enumerate((12, 13, 11)) if b >> n & 1]
        ok('exactly one digit lit', len(on), 1)
        out[on[0]] = FONT.get(seg & 0x7F, '?')
    return ''.join(out.get(i, '?') for i in range(3)).strip()


def key(port, n, s):
    cmd(f'{port} OnGPIO {n} false'); run(s); cmd(f'{port} OnGPIO {n} true'); run(.08)


def duty(ma): return int(10584 + (ma * 1000 - 4000) * (52917 - 10584) / 16000 + .5)
def part(t): print(f'[{GROUP}] {t}')


def healthy(tap):
    v = rd(4, 0, 5)
    ok(f'healthy at {tap}', (s16(v[0]), v[2] & 3, v[3], RELAY()), (tap, 1, 0, 1))


def taps(a, b):
    """move from tap a to tap b, wiper open for 0.3 s at every change"""
    part(f'run from tap {a} to {b}')
    cmd(f'tap Tap {a - 1}'); run(2.5); healthy(a)
    ops0 = rd(4, 6)[0]
    for k in range(a, b):
        cmd('tap Tap -1'); run(.3); cmd(f'tap Tap {k}'); run(1.6)
        p, _, st, f, ua = rd(4, 0, 5)
        want = round(4000 + 16000 * k / 18)
        ok(f'tap {k + 1}', (p, st & 3, f), (k + 1, 1, 0)); ok(f'current {k + 1}', ua, lambda x: abs(x - want) <= 1); ok(f'duty {k + 1}', CCR(), lambda x: abs(x - duty(want / 1000)) <= 2)
        ok(f'display {k + 1}', disp(), str(k + 1))
    ok('operations counted', rd(4, 6)[0] - ops0, b - a)


def wire(w, code):
    part(f'{w} open')
    cmd('tap Tap 18'); run(2.5); healthy(19)
    cmd(f'tap {w} false'); run(7)
    ok(w, rd(4, 3)[0], code); ok('current', CCR(), duty(2)); ok('relay', RELAY(), 0); run(.5)
    ok('display', {disp()} | {(run(.8), disp())[1] for _ in range(4)}, {f'E0{code}', '19'})
    cmd(f'tap {w} true'); run(3); healthy(19)


inputs = lambda: [cmd(c) for c in ('gpioPortB OnGPIO 10 true', 'gpioPortB OnGPIO 2 true', 'gpioPortF OnGPIO 1 true', 'gpioPortD OnGPIO 0 true')]
try:
    cmd(f'$bus={PORT + 1}')
    cmd(f'i @{HERE.replace(os.sep, "/")}/tp100.resc'.replace(' ', '\\ ').replace('i\\ ', 'i ', 1))
    bus = connect(PORT + 1)
    inputs()
    cmd('tap Tap 9')
    if GROUP == 'start':
        part('reset state')
        run(.05)
        ok('no current before the first measurement', CCR(), lambda v: v <= duty(2) + 2)
        ok('relay open before healthy', RELAY(), 0)
    run(5)
    if GROUP == 'start':
        part('blank unit: measures, but never healthy before it is commissioned')
        ok('E10', rd(4, 3)[0], 10); ok('relay', RELAY(), 0); ok('2 mA', CCR(), duty(2)); ok('valid bit', rd(4, 2)[0] & 1, 0)
        wr(0, 1); run(6); ok('writing another register does not commission', (rd(4, 3)[0], RELAY()), (10, 0))
    ok('commissioning write', len(wr(3, 19)), 5); run(3); healthy(10)
    if GROUP == 'start':
        part('normal operation, 19 taps')
        v = rd(4, 0, 14)
        ok('current 12 mA', v[4], 12000); ok('chain ohm', v[7], lambda x: 1700 < x < 1900); ok('supply', v[9], lambda x: 4900 < x < 5100); ok('version', v[13], 100)
        ok('display', disp(), '10'); ok('display pins', pins(), '10'); ok('PWM', CCR(), duty(12))
        part('factory settings')
        ok('reset', len(wr(15, 0xA503)), 5); run(6); ok('not commissioned any more', (rd(4, 3)[0], RELAY(), CCR()), (10, 0, duty(2)))
    if GROUP == 'taps1': taps(1, 7)
    if GROUP == 'taps2': taps(7, 13)
    if GROUP == 'taps3': taps(13, 19)
    if GROUP == 'hi': wire('HiWire', 1)
    if GROUP == 'com': wire('ComWire', 2)
    if GROUP == 'lo': wire('LoWire', 3)
    if GROUP == 'short':
        for s in (1, 2):
            part(f'COM shorted to {("ground", "3.3 V")[s - 1]}')
            cmd(f'tap Short {s}'); run(6)
            ok('fault, no healthy signal', (rd(4, 3)[0] != 0, rd(4, 2)[0] & 1, RELAY(), CCR()), (True, 0, 0, duty(2)))
            cmd('tap Short 0'); run(4); healthy(10)
    if GROUP == 'stuck':
        part('wiper stuck between taps')
        cmd('tap Tap 17'); run(2.5); cmd('tap Tap 17.5'); run(8); ok('not yet', rd(4, 3)[0], 0); ok('marked as moving', rd(4, 2)[0] >> 8 & 1, 1); run(4); ok('stuck', (rd(4, 3)[0], RELAY()), (5, 0)); cmd('tap Tap 17'); run(2); healthy(18)
        part('loop open')
        cmd('gpioPortD OnGPIO 0 false'); run(1); ok('loop open', rd(4, 3)[0], 6); ok('relay drops', RELAY(), 0); ok('loop keeps the tap value', CCR(), duty(4 + 16 * 17 / 18)); cmd('gpioPortD OnGPIO 0 true'); run(.3); ok('loop back', rd(4, 3)[0], 0)
    if GROUP == 'settings':
        part('settings over Modbus')
        ok('bad value refused', wr(3, 40), bytes([0x86, 3])); ok('bad register refused', wr(99, 1), bytes([0x86, 2]))
        ok('loop test', (len(wr(9, 20000)), run(.1), CCR())[2], duty(20)); ok('not healthy during a test', (RELAY(), rd(4, 2)[0] >> 9 & 1, rd(4, 2)[0] & 1, rd(4, 4)[0]), (0, 1, 0, 20000)); wr(9, 0); run(2.2); healthy(10)
        part('clock')
        ok('bad time refused', ask(struct.pack('>BHHBHH', 16, 12, 2, 4, 0, 5)), bytes([0x90, 3]))
        ok('clock set', ask(struct.pack('>BHHBI', 16, 12, 2, 4, 1797724800))[:1], b'\x10')
        run(2); h, l = rd(4, 10, 2); ok('clock runs', (h << 16 | l) - 1797724800, lambda x: 1 <= x <= 8)
        part('settings are written once')
        run(6); w0 = num('i2c1.ee Written'); [wr(6, 500) for _ in range(5)]; run(8); ok('unchanged setting is not written again', num('i2c1.ee Written') - w0, 0)
        wr(8, 1); cmd('tap LoWire false'); run(6); ok('22 mA fault mode', CCR(), duty(22)); cmd('tap LoWire true'); run(3); healthy(10)
    if GROUP == 'restart':
        part('35 taps of 10 ohm, power cycle')
        wr(3, 35); wr(4, -17); run(6)
        cmd('tap Taps 35'); cmd('tap Step 10'); cmd('tap Tap 3'); run(3); healthy(-14); ok('display', disp(), '-14')
        for k in (4, 3): cmd(f'tap Tap {k}'); run(2)
        n, ops = rd(4, 12)[0], rd(4, 6)[0]; ok('movements counted', ops, lambda x: x >= 2)
        cmd('machine Reset'); inputs(); run(5)
        ok('settings survive', rd(3, 3, 2), (35, 65536 - 17)); ok('counter survives', rd(4, 6)[0], ops); ok('log survives', rd(4, 12)[0], lambda x: x >= n); healthy(-14)
        wr(14, 0); e = rd(4, 20, 9); ok('newest event is the restart', (e[4] & 0xFF, s16(e[5]), s16(e[6])), (4, -14, -14)); ok('no movement flagged', rd(4, 2)[0] >> 11 & 1, 0)
        cmd('tap Tap 5'); cmd('machine Reset'); inputs(); run(5); ok('movement while off is flagged, not counted', (s16(rd(4, 0)[0]), rd(4, 2)[0] >> 11 & 1, rd(4, 6)[0]), (-12, 1, ops))
    if GROUP == 'learn':
        part('learning 5 unequal taps')
        wr(3, 5); cmd('tap Taps 5'); cmd('tap Tap 0'); run(3); wr(15, 0xA501)
        ok('cannot be confirmed yet', wr(15, 0xA505), bytes([0x86, 3]))
        for k in (0, 1.2, 1.9, 3.1, 4): cmd(f'tap Tap {k}'); run(3.5)
        ok('recorded', rd(4, 14)[0], 5); ok('relay stays off while learning', RELAY(), 0)
        ok('confirm', len(wr(15, 0xA505)), 5); run(4); ok('table in use', rd(4, 2)[0] >> 7 & 1, 1)
        for k, n in ((1.2, 2), (3.1, 4), (1.9, 3)): cmd(f'tap Tap {k}'); run(3); healthy(n)
    if GROUP == 'keys':
        part('keys')
        wr(4, -17); run(2)
        key('gpioPortF', 1, 3.3); ok('menu', disp(), 'P01'); key('gpioPortB', 10, .1); ok('next', disp(), 'P02'); key('gpioPortF', 1, .1); ok('value', disp(), '-17')
        key('gpioPortB', 10, .1); ok('changed', disp(), '-16'); key('gpioPortF', 1, .1); key('gpioPortF', 1, 1.8); run(6); ok('saved by key', s16(rd(3, 4)[0]), -16)
        part('damaged frames and other stations')
        for junk in (b'\x01\x04\x00', b'\xff' * 300, b'\x01\x04\x00\x00\x00\x01\x00\x00'):
            bus.sendall(junk); run(.2)
        ok('still answers', rd(4, 13)[0], 100); ok('silent for another station', ask(struct.pack('>BHH', 4, 13, 1), 2), b''); ok('answers again', rd(4, 13)[0], 100)
        part('baud rate change answers at the old rate, then switches')
        ok('reply', len(wr(1, 3)), 5); run(.2); ok('new divider', num('sysbus ReadDoubleWord 0x4001380C'), 556)
finally:
    print(f'[{GROUP}] {checks} checks, {fails} failures, {time.time() - T0:.0f} s')
    proc.kill()
sys.exit(fails != 0)
