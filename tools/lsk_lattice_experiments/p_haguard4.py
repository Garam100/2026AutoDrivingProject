import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()
old = """            if body_clear < self.ha_guard_clear and prev_clear - body_clear > self.ha_guard_drop:"""
new = """            # the box may also show up just ahead of the body: watch the clearance over the next 2 m too
            prev_tight = getattr(self, '_tight_prev', 9.0)
            ahead_drop = self.tight_k < 0.0 and prev_tight - self.tight_k > self.ha_guard_drop
            if (body_clear < self.ha_guard_clear and prev_clear - body_clear > self.ha_guard_drop) or ahead_drop:"""
assert t.count(old) == 1, 'guard'
t = t.replace(old, new)
# remember the look-ahead clearance every tick (after the guard used the previous value)
old = """        # tight gap ahead (obstacle or wall within a few cm): drive through slowly and precisely"""
assert t.count(old) == 1, 'tight'
t = t.replace(old, """        self._tight_prev = self.tight_k
""" + old)
open(dst, 'w').write(t)
print('patched')
