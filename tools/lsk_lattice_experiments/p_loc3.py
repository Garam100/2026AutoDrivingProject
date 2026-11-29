p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''        tracking = (self.use_scan_match and getattr(self, 'matched', None) is not None and self.match_fail < 5)
        if not tracking and self.pose_gap(ts) > self.max_pose_gap:'''
new = '''        tracking = (self.use_scan_match and getattr(self, 'matched', None) is not None and self.match_fail < 25)
        if self.use_scan_match and self.pose_source != 'gt' and not tracking:
            # localisation not confirmed by the map: projecting hits with it would plant ghost obstacles
            self.stats['skipped_scans'] = self.stats.get('skipped_scans', 0) + 1
            return
        if not tracking and self.pose_gap(ts) > self.max_pose_gap:'''
assert old in t; t = t.replace(old, new)
old = '''                if mt is not None and self.match_fail < 5:
                    px, py, pyaw = self.propagate(mt[1:], mt[0], ts)'''
new = '''                if mt is not None and self.match_fail < 25:
                    px, py, pyaw = self.propagate(mt[1:], mt[0], ts)'''
assert old in t; t = t.replace(old, new)
# worst tick time in the 1 s report (CPU starvation shows up as stale localisation)
old = "        self.stats['ticks'] += 1; self.stats['ms'] += (time.perf_counter() - t0) * 1000"
new = ("        self.stats['ticks'] += 1; self.stats['ms'] += (time.perf_counter() - t0) * 1000\n"
       "        self.stats['max_ms'] = max(self.stats.get('max_ms', 0.0), (time.perf_counter() - t0) * 1000)")
assert old in t; t = t.replace(old, new)
t = t.replace("long_clusters {self.stats.get('long_clusters', 0)} ", "long_clusters {self.stats.get('long_clusters', 0)} max_ms {self.stats.get('max_ms', 0):.0f} match_fail {self.match_fail} ")
open(p, 'w').write(t)
print('patched')
