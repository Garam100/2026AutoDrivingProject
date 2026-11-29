p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''        for c in range(ncomp):
            cp = pts[lab == c]
            if len(cp) < 3:
                continue
            o = self.box_outline(cp, sensor)
            if o is not None and len(o):
                out.append(o)'''
new = '''        mt = self.mem_t
        tnew = mt.max() if len(mt) else 0.0
        for c in range(ncomp):
            sel = lab == c
            cp = pts[sel]
            if len(cp) < 3:
                continue
            o = self.box_outline(cp, sensor)
            if o is None:
                # too long for one box: remembered hits smeared by pose error. Never drop a possible
                # obstacle -- refit on the newest hits only, and if still long keep them as raw points.
                self.stats['long_clusters'] = self.stats.get('long_clusters', 0) + 1
                cn = cp[mt[sel] >= tnew - 0.12]
                if len(cn) >= 3:
                    o = self.box_outline(cn, sensor)
                    if o is None:
                        o = cn
            if o is not None and len(o):
                out.append(o)'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
