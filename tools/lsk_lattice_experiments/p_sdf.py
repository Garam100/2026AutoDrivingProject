p = '/home/leepl/shared_dir/claude_work/lattice_pp/lattice_pp.py'
t = open(p).read()
old = '''        gy, gx = np.gradient(self.wall_edt)
        self.edt_gx, self.edt_gy = gx / res, -gy / res          # d(dist)/dx, d(dist)/dy in map axes (rows go -y)'''
new = '''        # signed distance (free > 0, inside walls < 0) so hits are pulled onto wall surfaces from both sides
        self.sdf = self.wall_edt - distance_transform_edt(occ) * res
        gy, gx = np.gradient(self.sdf)
        self.edt_gx, self.edt_gy = gx / res, -gy / res          # d(sdf)/dx, d(sdf)/dy in map axes (rows go -y)'''
assert old in t; t = t.replace(old, new)
old = '''        return self.wall_edt[r, c], self.edt_gx[r, c], self.edt_gy[r, c]'''
new = '''        return self.sdf[r, c], self.edt_gx[r, c], self.edt_gy[r, c]'''
assert old in t; t = t.replace(old, new)
old = '''            m = d < 0.25'''
new = '''            m = np.abs(d) < 0.25'''
assert old in t; t = t.replace(old, new)
old = '''        return (x, y, yaw), inl'''
new = '''        x0, y0, yaw0 = pose
        if math.hypot(x - x0, y - y0) > 0.3 or abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))) > 0.15:
            return pose, 0.0          # implausible jump: keep the localisation estimate
        return (x, y, yaw), inl'''
assert old in t; t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
