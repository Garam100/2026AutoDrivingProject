p = '/home/misys/forza_ws/race_stack/particle_filter/particle_filter/particle_filter.py'
t = open(p).read()
old = """            self.odometry_data = np.array([local_delta[0,0], local_delta[0,1], orientation - self.last_pose[2]])"""
new = """            # the particles are laser poses (ray casts start at the particle, the output subtracts the
            # laser offset), but the odometry moves the base link. A heading change d swings the laser,
            # which sits LASER_OFFSET ahead of the base link, by offset*(cos d - 1, sin d) in the old
            # frame; leaving that out drags the cloud sideways in every corner.
            dth = np.arctan2(np.sin(orientation - self.last_pose[2]), np.cos(orientation - self.last_pose[2]))
            self.odometry_data = np.array([local_delta[0,0] + self.LASER_OFFSET * (np.cos(dth) - 1.0),
                                           local_delta[0,1] + self.LASER_OFFSET * np.sin(dth), dth])"""
assert t.count(old) == 1
t = t.replace(old, new)
old = "        self.MOTION_DISPERSION_THETA = self.get_parameter('motion_dispersion_theta').value\n"
assert t.count(old) == 1
t = t.replace(old, old + "        self.LASER_OFFSET = 0.27  # laser ahead of base_link; same value the pose output subtracts\n")
open(p, 'w').write(t)
print('patched')
