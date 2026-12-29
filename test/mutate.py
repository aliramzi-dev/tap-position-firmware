"""Plant known faults in a copy of the sources: every one must be caught by test_logic.c"""
import os, shutil, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
H = os.path.dirname(os.path.abspath(__file__)); S = os.path.join(H, '..', 'src')
M = [('tap.c', '#define OUTSIDE      V_COUNTS(20)', '#define OUTSIDE      V_COUNTS(3000)'), ('tap.c', '>= (int32_t)ms; }', '>= (int32_t)ms + 4000; }'), ('tap.c', 'if (t->diag_seen && (int32_t)(t->diag_ms - t0) >= 0) return true;', 'return true;'),
     ('tap.c', 'if (!low) { t->low_range = true; return; }', ''), ('tap.c', '* 35u ?', '* 60u ?'), ('tap.c', 'if (!t->have_tap || s != t->tap) leave(t, now);', ''), ('tap.c', 'F_LO_OPEN : F_HI_OPEN;', 'F_HI_OPEN : F_LO_OPEN;'),
     ('logic.c', '+ 8000 :', '+ 80000000 :'), ('logic.c', 'if (t->have_tap && t->tap >= c->taps)', 'if (0)'), ('logic.c', '0xA001', '0xA011'), ('store.c', ' || !write_cfg(CFG_B, &r)', ''), ('store.c', 'if (bus && s->cfg_ok && !(va', 'if (0 && !(va'), ('tap.c', 't->learn_n != c->taps', 't->learn_n < c->taps'), ('tap.c', '|| !t->learn_still || !t->learn_ms', ''), ('tap.c', 'd <= mean_step(c) / 3u || ', ''), ('tap.c', 'if (dist(t->ratio, z) > mean_step(c) / 6u) return false;', ''), ('ui.c', 'if (!u->edited)', 'if (1)'), ('store.c', 'e.seq >= s->next_seq', 'e.seq <= s->next_seq'),
     ('modbus.c', 'if (b[0] != address && !all) return 0;', ''), ('modbus.c', 'for (int pass = 0;', 'for (int pass = 1;'), ('ui.c', 'if (u->edited & 1u << i)', 'if (1)'), ('ui.c', 'config_t n = *c;', 'config_t n = u->edit;'),
     ('tap.c', '|| drop < (int32_t)MIN_DROP', ''), ('tap.c', 't->cand = 0xFF;                                     /* new dwell', '/* new dwell'), ('tap.c', 'if (lim < need) lim = need;', ''),
     ('tap.c', "if (t->open_last != F_NONE) lim += OPEN_COM_MS + CONFIRM_MS;", 'if (t->open_last != F_NONE) return;'), ('modbus.c', ' || !m->write_range(reg, cnt)', ''), ('ui.c', 'n.commissioned = 1;', '')]


def one(m):
    f, a, b = m
    d = tempfile.mkdtemp()
    for q in os.listdir(S): shutil.copy(os.path.join(S, q), d)
    p = os.path.join(d, f); t = open(p, encoding='utf8').read(); assert t.count(a) == 1, (f, a, t.count(a)); open(p, 'w', encoding='utf8').write(t.replace(a, b))
    e = os.path.join(d, 't.exe')
    c = subprocess.run(['gcc', '-std=c11', '-O1', '-I' + d, os.path.join(H, 'test_logic.c')] + [os.path.join(d, q + '.c') for q in ('tap', 'logic', 'store', 'modbus', 'ui')] + ['-lm', '-o', e], capture_output=True, text=True)
    try: r = subprocess.run([e], capture_output=True, text=True, timeout=60).returncode if c.returncode == 0 else 'no build'
    except subprocess.TimeoutExpired: r = 'hang'
    shutil.rmtree(d, ignore_errors=True)
    return r not in (0, 'no build'), f'({r}) {c.stderr[:200]}'


with ThreadPoolExecutor(8) as ex: R = list(ex.map(one, M))
for k, ((f, a, b), (caught, why)) in enumerate(zip(M, R)): print(k + 1, f, a[:48].strip(), '->', 'caught' if caught else 'MISSED ' + why)
n = sum(c for c, _ in R)
print(n, 'of', len(M), 'planted faults caught'); sys.exit(n != len(M))
