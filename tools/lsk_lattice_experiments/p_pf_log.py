p = '/home/misys/forza_ws/race_stack/particle_filter/particle_filter/particle_filter.py'
t = open(p).read()
old = """            self.range_method.calc_range_repeat_angles(self.queries, self.downsampled_angles, self.ranges)
            if self.SHOW_FINE_TIMING:
                t_range = time.time()
            # evaluate the sensor model on the GPU
            self.range_method.eval_sensor_model(obs, self.ranges, self.weights, num_rays, self.MAX_PARTICLES)
            if self.SHOW_FINE_TIMING:
                t_eval = time.time()
            np.power(self.weights, self.INV_SQUASH_FACTOR, self.weights)"""
new = """            self.range_method.calc_range_repeat_angles(self.queries, self.downsampled_angles, self.ranges)
            if self.SHOW_FINE_TIMING:
                t_range = time.time()
            # Evaluate the sensor model in the log domain. eval_sensor_model multiplies the per-beam
            # probabilities directly; with ~120 beams even the true pose scores about e^-360, and a cloud
            # that is 0.3 m off underflows to zero for every particle. The weights then get reset to
            # uniform and the filter drifts on odometry alone (seen in simulation within one corner).
            if self.log_sensor_table is None:
                self.log_sensor_table = np.log(np.maximum(self.sensor_model_table, 1e-300))
            res = float(self.map_info.resolution)
            ob = np.minimum(np.rint(obs / res), self.MAX_RANGE_PX).astype(np.int32)
            rg = np.minimum(np.rint(self.ranges / res), self.MAX_RANGE_PX).astype(np.int32).reshape(self.MAX_PARTICLES, num_rays)
            logw = self.log_sensor_table[ob[None, :], rg].sum(axis=1) * self.INV_SQUASH_FACTOR
            logw -= logw.max()
            weights[:] = np.exp(logw)
            if self.SHOW_FINE_TIMING:
                t_eval = time.time()"""
assert t.count(old) == 1, 'sensor block'
t = t.replace(old, new)
old = "        self.LASER_OFFSET = 0.27"
assert t.count(old) == 1
t = t.replace(old, "        self.log_sensor_table = None\n" + old)
open(p, 'w').write(t)
print('patched')
