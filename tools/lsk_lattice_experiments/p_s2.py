p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
t = t.replace("p('kappa_max', 1.3)", "p('kappa_max', 1.34)")
old = '''            for hold in holds:
                if hold is None:
                    D = D1
                else:
                    ur = np.clip((ss - Lt - hold) / Lr, 0, 1)
                    back = 10 * ur**3 - 15 * ur**4 + 6 * ur**5   # 0 -> 1 smooth step
                    D = D1 * (1 - back)[None, :]
                cand_d.append(D); cand_t.append(targets); cand_L.append(np.full(len(targets), Lt))'''
new = '''            for hold in holds:
                if hold is None:
                    cand_d.append(D1); cand_t.append(targets); cand_L.append(np.full(len(targets), Lt))
                    continue
                ur = np.clip((ss - Lt - hold) / Lr, 0, 1)
                back = 10 * ur**3 - 15 * ur**4 + 6 * ur**5   # 0 -> 1 smooth step
                # second stage: back to the raceline, or on to a second offset (S-shaped manoeuvres,
                # e.g. swing wide first, then cut into a gap on the other side)
                for d2 in self.second_targets:
                    D = D1 * (1 - back)[None, :] + d2 * back[None, :]
                    cand_d.append(D); cand_t.append(targets); cand_L.append(np.full(len(targets), Lt))'''
assert old in t; t = t.replace(old, new)
t = t.replace("        self.kappa_max = float(p('kappa_max', 1.34).value)",
              "        self.kappa_max = float(p('kappa_max', 1.34).value)\n"
              "        self.second_targets = [float(x) for x in p('second_targets', [0.0, -0.3, 0.3]).value]")
open(p, 'w').write(t)
print('patched')
