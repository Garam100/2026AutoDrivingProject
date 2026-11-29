from typing import Union
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree

class FrenetConverter:
    def __init__(self, waypoints_x: np.array, waypoints_y: np.array, waypoints_psi: np.array):
        self.waypoints_x = waypoints_x
        self.waypoints_y = waypoints_y
        self.waypoints_psi = waypoints_psi
        self.waypoints_s = None
        self.spline_x = None
        self.spline_y = None
        self.raceline_length = None
        self.waypoints_distance_m = 0.1 # [m]
        self.iter_max = 3
        self.closest_index = None

        self.build_raceline()

    # build_raceline 함수 (수정: 이석규)
    def build_raceline(self):
        self.waypoints_s = [0.0]
        prev_wpnt_x =  self.waypoints_x[0]
        prev_wpnt_y =  self.waypoints_y[0]
        for wpnt_x, wpnt_y in zip(self.waypoints_x[1:], self.waypoints_y[1:]):
            dist = np.linalg.norm([wpnt_x - prev_wpnt_x, wpnt_y - prev_wpnt_y])
            prev_wpnt_x = wpnt_x
            prev_wpnt_y = wpnt_y
            self.waypoints_s.append(self.waypoints_s[-1] + dist)        
        self.spline_x = CubicSpline(self.waypoints_s, self.waypoints_x)
        self.spline_y = CubicSpline(self.waypoints_s, self.waypoints_y)
        self.raceline_length = self.waypoints_s[-1]
        self._waypoint_tree=cKDTree(np.column_stack([self.waypoints_x,self.waypoints_y]))

    # get_frenet 함수 (수정: 이석규)
    def get_frenet(self, x, y, s=None) -> np.array:
        # Compute Frenet coordinates for a given (x, y) point
        self.closest_index = self.get_closest_index(x, y) #update idx for other functionalities
        if s is None:
            s = self.closest_index*self.waypoints_distance_m
            s, d = self.get_frenet_coord(x, y, s)
        else:
            s, d = self.get_frenet_coord(x, y, s)

        return np.array([s, d])

    # get_approx_s 함수 (수정: 이석규)
    def get_approx_s(self, x, y) -> float:
        """
        Finds the s-coordinate of the given point by finding the nearest waypoint.
        """
        return self._nearest_indices(x,y)*self.waypoints_distance_m
    
    def get_frenet_velocities(self, vx, vy, theta) -> np.array:
        """
        Returns the Frenet velocities for the given Cartesian velocities.
        
        Args:
            vx (float): x-velocity
            vy (float): y-velocity
            theta (float): orientation of the vehicle
            
        Returns:
            np.array: [s_dot, d_dot] Frenet velocities
        """
        if self.closest_index is None:
            raise ValueError("FRENET CONVERTER: closest index is None, call get_closest_index first.")
        delta_psi = theta - self.waypoints_psi[self.closest_index]
        s_dot = vx * np.cos(delta_psi) - vy * np.sin(delta_psi)
        d_dot = vx * np.sin(delta_psi) + vy * np.cos(delta_psi)
        
        return np.array([s_dot, d_dot])

    # get_closest_index 함수 (수정: 이석규)
    def get_closest_index(self, x, y) -> int:
        """
        Finds the index of the closest waypoint to the given point.
        
        Args:
            x (float): x-coordinate of the point
            y (float): y-coordinate of the point
            
        Returns:
            int: index of the closest waypoint
        """
        self.closest_index = self._nearest_indices(x,y)
        return self.closest_index

    # _nearest_indices 함수는 이석규 담당
    def _nearest_indices(self,x,y):
        """Exact nearest seed with legacy lowest-index ties and invalid rows."""
        count=len(x)
        # Tree distances are double precision. Keep legacy subtraction/norm
        # rounding for float32, integer and other arithmetic combinations.
        # These O(N) probes also preserve numpy's scalar-promotion rules.
        dx_type=np.asarray(x-np.asarray(self.waypoints_x)[:1]).dtype
        dy_type=np.asarray(y-np.asarray(self.waypoints_y)[:1]).dtype
        if dx_type!=np.dtype('float64') or dy_type!=np.dtype('float64'):
            dx=x-np.tile(self.waypoints_x,(count,1)).T
            dy=y-np.tile(self.waypoints_y,(count,1)).T
            return np.argmin(np.linalg.norm([dx.T,dy.T],axis=0),axis=1)
        points=np.column_stack([np.broadcast_to(np.asarray(x,dtype=float),(count,)),
                                np.broadcast_to(np.asarray(y,dtype=float),(count,))])
        closest=np.zeros(count,dtype=int)
        finite=np.flatnonzero(np.isfinite(points).all(axis=1))
        if not len(finite):return closest
        distances,indices=self._waypoint_tree.query(points[finite],k=2,eps=0.)
        valid=np.isfinite(distances[:,0])&(indices[:,0]<self._waypoint_tree.n)
        closest[finite[valid]]=indices[valid,0]
        tolerance=1e-12*np.maximum(1.,distances[:,0])
        for j in np.flatnonzero(valid & (distances[:,1]-distances[:,0]<=tolerance)):
            row=finite[j]
            ids=sorted(self._waypoint_tree.query_ball_point(points[row],distances[j,0]+tolerance[j]))
            delta=self._waypoint_tree.data[ids]-points[row]
            closest[row]=ids[int(np.argmin(np.linalg.norm([delta[:,0],delta[:,1]],axis=0)))]
        return closest


    def get_frenet_coord(self, x, y, s, eps_m=0.01) -> float:
        """
        Finds the s-coordinate of the given point, considering the perpendicular
        projection of the point on the track.
        
        Args:
            x (float): x-coordinate of the point
            y (float): y-coordinate of the point
            s (float): estimated s-coordinate of the point
            eps_m (float): maximum error tolerance for the projection. Default is 0.01.
        
        Returns:
            The s-coordinate of the point on the track.
        """
        # Check if point is on the estimated s perpendicular to the track

        _, projection, d = self.check_perpendicular(x, y, s, eps_m)
        for i in range(self.iter_max):
            cand_s = (s + projection)%self.raceline_length
            _, cand_projection, cand_d = self.check_perpendicular(x, y, cand_s, eps_m)
            #print(f"candidate projection: {cand_projection}; projection: {projection}; d: {d} cand_d: {cand_d}")
            cand_projection = np.clip(cand_projection, -self.waypoints_distance_m/(2*self.iter_max), self.waypoints_distance_m/(2*self.iter_max))
            updated_idxs = np.abs(cand_projection) <= np.abs(projection)
            d[updated_idxs] = cand_d[updated_idxs]
            s[updated_idxs] = cand_s[updated_idxs]
            projection[updated_idxs] = cand_projection[updated_idxs]

        return s, d

    def check_perpendicular(self, x, y, s, eps_m=0.01) -> Union[bool, float]:
        # obtain unit vector parallel to the track
        dx_ds, dy_ds = self.get_derivative(s)
        tangent = np.array([dx_ds, dy_ds])
        if np.any(np.isnan(s)):
            raise ValueError("BUB FRENET CONVERTER: S is nan")
        tangent /= np.linalg.norm(tangent, axis=0)

        # obtain vector from the track to the point
        x_vec = x - self.spline_x(s)
        y_vec = y - self.spline_y(s)
        point_to_track = np.array([x_vec, y_vec])
        
        # check if the vectors are perpendicular
        # computes the projection of point_to_track on tangent
        proj = np.einsum('ij,ij->j', tangent, point_to_track)
        perps = np.array([-tangent[1, :], tangent[0, :]])
        d = np.einsum('ij,ij->j', perps, point_to_track)

        # TODO commented out because of computational efficiency
        # eps_m * point_to_track_norm is needed to make it scale invariant 
        # check_perpendicular becomes effectively cos(angle) <= eps_m

        # point_to_track_norm = np.linalg.norm(point_to_track, axis=0)
        # check_perpendicular = np.abs(proj) <= eps_m * point_to_track_norm
        check_perpendicular = None

        return check_perpendicular, proj, d
    
    def get_derivative(self, s) -> np.array:
        """
        Returns the derivative of the point corresponding to s on the chosen line. 
        
        Args: 
            s: parameter which is used to evaluate the spline
            line: argument used to choose the line. Can be 'int', 'mid', 'out'. Default is 'mid'.

        Returns:
            der: dx/ds, dy/ds
        """
        s = s%self.raceline_length

        der = [self.spline_x(s, 1), self.spline_y(s, 1)]
        
        return der
    

    def get_cartesian(self, s: float, d: float) -> np.array:
        """
        Convert Frenet coordinates to Cartesian coordinates
        
        Args:
            s (float): longitudinal coordinate
            d (float): lateral coordinate
            
        Returns:
            np.array: [x, y] Cartesian coordinates
        """
        x = self.spline_x(s)
        y = self.spline_y(s)
        psi = self.get_derivative(s)
        psi = np.arctan2(psi[1], psi[0])
        x += d * np.cos(psi + np.pi / 2)
        y += d * np.sin(psi + np.pi / 2)
        
        return np.array([x, y])
    


