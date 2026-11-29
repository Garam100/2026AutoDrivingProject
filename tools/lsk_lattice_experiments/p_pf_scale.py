p = '/home/misys/forza_ws/race_stack/particle_filter/particle_filter/particle_filter.py'
t = open(p).read()
# 1) back to the C++ sensor evaluation
s = t.index("            # Evaluate the sensor model in the log domain.")
e = t.index("            if self.SHOW_FINE_TIMING:\n                t_eval = time.time()", s)
t = t[:s] + """            # evaluate the sensor model (table is pre-scaled, see precompute_sensor_model)
            self.range_method.eval_sensor_model(obs, self.ranges, self.weights, num_rays, self.MAX_PARTICLES)
""" + t[e:]
old = """            if self.SHOW_FINE_TIMING:
                t_eval = time.time()
            if self.SHOW_FINE_TIMING:"""
if old in t:
    pass
t = t.replace("""                t_eval = time.time()
            if self.SHOW_FINE_TIMING:
                t_squash""", """                t_eval = time.time()
            np.power(self.weights, self.INV_SQUASH_FACTOR, self.weights)
            if self.SHOW_FINE_TIMING:
                t_squash""", 1)
assert 'np.power(self.weights, self.INV_SQUASH_FACTOR, self.weights)\n            if self.SHOW_FINE_TIMING:\n                t_squash' in t
# 2) scale the table so a matching beam scores about 1
old = """        # upload the sensor model to RangeLib for ultra fast resolution
        if self.RANGELIB_VAR > 0:"""
new = """        # Scale every entry by the same constant so a beam that matches the map scores about 1.
        # eval_sensor_model multiplies ~120 beam probabilities; unscaled, even the true pose scores
        # about e^-360 and a cloud 0.3 m off underflows to zero for every particle, after which the
        # weights are reset to uniform and the filter drifts on odometry alone. A common factor
        # cancels in the normalisation, so only the numeric range changes.
        diag = np.diag(self.sensor_model_table)[1:-1]
        self.sensor_model_table /= float(np.median(diag))

        # upload the sensor model to RangeLib for ultra fast resolution
        if self.RANGELIB_VAR > 0:"""
assert t.count(old) == 1
t = t.replace(old, new)
open(p, 'w').write(t)
print('patched')
