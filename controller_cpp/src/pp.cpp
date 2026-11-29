#include "pp.hpp"
#include <cmath>
#include <limits>
#include <algorithm>

PP_Controller::PP_Controller(
    double t_clip_min_,
    double t_clip_max_,
    double m_l1_,
    double q_l1_,
    double speed_lookahead_,
    double lat_err_coeff_,
    double acc_scaler_for_steer_,
    double dec_scaler_for_steer_,
    double start_scale_speed_,
    double end_scale_speed_,
    double downscale_factor_,
    double speed_lookahead_for_steer_,

    bool   prioritize_dyn_,
    double trailing_gap_,
    double trailing_p_gain_,
    double trailing_i_gain_,
    double trailing_d_gain_,
    double blind_trailing_speed_,
    double trailing_to_gbtrack_speed_scale_,

    double loop_rate_,
    double wheelbase_,

    Logger logger_info_,
    Logger logger_warn_)

  : t_clip_min(t_clip_min_), t_clip_max(t_clip_max_),
    m_l1(m_l1_), q_l1(q_l1_),
    speed_lookahead(speed_lookahead_), lat_err_coeff(lat_err_coeff_),
    acc_scaler_for_steer(acc_scaler_for_steer_), dec_scaler_for_steer(dec_scaler_for_steer_),
    start_scale_speed(start_scale_speed_), end_scale_speed(end_scale_speed_),
    downscale_factor(downscale_factor_), speed_lookahead_for_steer(speed_lookahead_for_steer_),
    prioritize_dyn(prioritize_dyn_),
    trailing_gap(trailing_gap_), trailing_p_gain(trailing_p_gain_),
    trailing_i_gain(trailing_i_gain_), trailing_d_gain(trailing_d_gain_),
    blind_trailing_speed(blind_trailing_speed_),
    trailing_to_gbtrack_speed_scale(trailing_to_gbtrack_speed_scale_),
    loop_rate(loop_rate_), wheelbase(wheelbase_),
    logger_info(logger_info_), logger_warn(logger_warn_) {}

// main_loop 함수 (수정: 이석규)
PP_Controller::Output
PP_Controller::main_loop(const std::string& state,
                         const std::optional<Pose3>& position_in_map,
                         const std::vector<WpRow>& waypoint_array_in_map,
                         double speed_now,
                         const std::optional<Opp5>& opponent,
                         const std::optional<Fren4>& position_in_map_frenet,
                         const std::vector<double>& acc_now,
                         double track_length)
{
  // 업데이트
  state_         = state;
  if (position_in_map) pose_ = *position_in_map;
  wp_            = waypoint_array_in_map;
  speed_now_     = speed_now;
  opp_           = opponent;
  frenet_        = position_in_map_frenet;
  acc_now_       = acc_now;
  track_length_  = track_length;

  // PREPROCESS
  const double yaw = pose_[2];
  const Vec2 v{ std::cos(yaw)*speed_now_, std::sin(yaw)*speed_now_ };

  // Tracking error belongs to the selected local path, including evasion.
  auto [lat_e_norm, lateral_error] = calc_lateral_error_norm();
  auto [L1_point, L1_distance] = calc_L1_point(lateral_error);


  // LONGITUDINAL
  const double adv_ts_sp = speed_lookahead;
  const Vec2 la_pos{ pose_[0] + v[0]*adv_ts_sp, pose_[1] + v[1]*adv_ts_sp };
  const int idx_la = nearest_waypoint(la_pos, wp_);
  double global_speed = (idx_la >= 0) ? wp_[idx_la][2] : 0.0;
  // Preview may look past a curve/braking minimum into a faster section.
  // Never override the planner's bound at the actual projected position.
  global_speed = std::min(global_speed, current_profile_speed());
  global_speed = std::min(global_speed, regulated_path_speed());
  // A long mostly-straight path can dilute the legacy curvature-weighted
  // error reduction. Bound speed from the actual local-polyline error
  // before state-specific trailing logic, without raising any lower bound.
  if (tracking_error_gain != 0.0) {
    if (!std::isfinite(tracking_error_gain) || tracking_error_gain < 0.0
        || !std::isfinite(tracking_error_deadband) || tracking_error_deadband < 0.0
        || !std::isfinite(lateral_error) || !std::isfinite(global_speed)) {
      global_speed = 0.0;
    } else {
      const double excess = std::max(0.0, std::abs(lateral_error) - tracking_error_deadband);
      global_speed *= std::exp(-tracking_error_gain * excess);
    }
  }

  if (state_ == "StateType.TRAILING" && opp_ && frenet_) {
    speed_command_ = trailing_controller(global_speed);
  } else if (state_ == "StateType.TRAILING_TO_GBTRACK") {
    speed_command_ = global_speed * trailing_to_gbtrack_speed_scale;
  } else {
    i_gap_ = 0.0;
    speed_command_ = global_speed;
  }

  // 곡률 최신값을 반영해 감속
  speed_command_ = speed_adjust_lat_err(speed_command_, lat_e_norm);
  speed_command_ = speed_adjust_heading(speed_command_);

  // POSTPROCESS ...
  double speed = std::isfinite(speed_command_) ? std::max(speed_command_, 0.0) : 0.0;

  // LATERAL (이미 계산한 L1을 재사용)
  double steering_angle = calc_steering_angle(L1_point, L1_distance, yaw, lat_e_norm, v);

  // Rejoining can require a sharp command even on a straight reference.
  // Apply the lateral-acceleration bound to the actual issued steering,
  // after angle/rate limits, without raising any earlier speed bound.
  if (lateral_accel_limit != 0.0) {
    if (!std::isfinite(lateral_accel_limit) || lateral_accel_limit <= 0.0 ||
      !std::isfinite(wheelbase) || wheelbase <= 0.0 || !std::isfinite(steering_angle))
    {
      speed = 0.0;
    } else {
      const double command_curvature = std::abs(std::tan(steering_angle) / wheelbase);
      speed = std::isfinite(command_curvature) ?
        std::min(speed, std::sqrt(lateral_accel_limit / std::max(command_curvature, 1e-6))) : 0.0;
    }
  }

  return {speed, 0.0, 0.0, steering_angle, L1_point, L1_distance, idx_nearest_wp_};
}

// regulated_path_speed 함수는 이석규 담당
double PP_Controller::regulated_path_speed() const {
  if (lateral_accel_limit==0.) return std::numeric_limits<double>::infinity();
  if (!std::isfinite(lateral_accel_limit) || lateral_accel_limit<0.
      || !std::isfinite(braking_accel_limit) || braking_accel_limit<=0.
      || wp_.empty() || !std::isfinite(pose_[0]) || !std::isfinite(pose_[1])) return 0.;
  std::size_t segment=0;
  double fraction=0.,best=std::numeric_limits<double>::infinity();
  for (std::size_t i=0;i<wp_.size();++i) {
    const auto &a=wp_[i],&b=wp_[std::min(i+1,wp_.size()-1)];
    if (!std::isfinite(a[0]) || !std::isfinite(a[1])) return 0.;
    const double dx=b[0]-a[0],dy=b[1]-a[1],len2=dx*dx+dy*dy;
    const double t=len2>1e-12?clip(((pose_[0]-a[0])*dx+(pose_[1]-a[1])*dy)/len2,0.,1.):0.;
    const double ex=pose_[0]-a[0]-t*dx,ey=pose_[1]-a[1]-t*dy;
    if (ex*ex+ey*ey<best) {best=ex*ex+ey*ey;segment=i;fraction=t;}
  }
  auto limit=[&](double reference,double curvature) {
    if (!std::isfinite(reference) || reference<0. || !std::isfinite(curvature)) return -1.;
    return std::min(reference,std::sqrt(lateral_accel_limit/std::max(std::abs(curvature),1e-6)));
  };
  const auto &a=wp_[segment],&b=wp_[std::min(segment+1,wp_.size()-1)];
  double bound=limit(a[2]+fraction*(b[2]-a[2]),a[5]+fraction*(b[5]-a[5]));
  if (bound<0.) return 0.;
  double distance=0.;
  for (std::size_t i=segment+1;i<wp_.size();++i) {
    distance+=std::hypot(wp_[i][0]-wp_[i-1][0],wp_[i][1]-wp_[i-1][1])*(i==segment+1?1.-fraction:1.);
    const double value=limit(wp_[i][2],wp_[i][5]);
    if (value<0. || !std::isfinite(distance)) return 0.;
    bound=std::min(bound,std::sqrt(value*value+2.*braking_accel_limit*distance));
  }
  return bound;
}

// current_profile_speed 함수는 이석규 담당
double PP_Controller::current_profile_speed() const {
  double best=std::numeric_limits<double>::infinity(), speed=0.0;
  for (std::size_t i=0; i<wp_.size(); ++i) {
    const auto &a=wp_[i], &b=wp_[std::min(i+1,wp_.size()-1)];
    const double dx=b[0]-a[0], dy=b[1]-a[1], length2=dx*dx+dy*dy;
    const double t=length2>1e-12 ? clip(((pose_[0]-a[0])*dx+(pose_[1]-a[1])*dy)/length2,0.,1.) : 0.;
    const double ex=pose_[0]-a[0]-t*dx, ey=pose_[1]-a[1]-t*dy;
    const double distance2=ex*ex+ey*ey;
    if (distance2<best) {
      best=distance2;
      const double value=a[2]+t*(b[2]-a[2]);
      speed=std::isfinite(value) ? std::max(0.,value) : 0.;
    }
  }
  return speed;
}

int PP_Controller::nearest_waypoint(const Vec2& position, const std::vector<WpRow>& waypoints) const {
  if (waypoints.empty()) return -1;
  int best = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (int i=0;i<(int)waypoints.size();++i) {
    double dx = position[0] - waypoints[i][0];
    double dy = position[1] - waypoints[i][1];
    double d2 = dx*dx + dy*dy;
    if (d2 < best_d2) { best_d2 = d2; best = i; }
  }
  return best;
}

// waypoint_at_distance_before_car 함수 (수정: 이석규)
PP_Controller::Vec2
PP_Controller::waypoint_at_distance_before_car(double distance,
                                               const std::vector<WpRow>& waypoints,
                                               int idx_waypoint_behind_car) const
{
  if (waypoints.empty()) return Vec2{pose_[0], pose_[1]};
  if (distance <= 0.0) distance = t_clip_min;
  const double radius2 = distance * distance;
  const int first = std::max(0, std::min((int)waypoints.size()-1, idx_waypoint_behind_car));
  // Nav2 RPP's geometric principle: choose the first forward intersection
  // of the lookahead circle and the actual local polyline. A fixed index
  // assumes 10 cm Cartesian spacing, which offset Frenet paths do not have.
  for (int i=first; i<(int)waypoints.size(); ++i) {
    const double bx=waypoints[i][0]-pose_[0], by=waypoints[i][1]-pose_[1];
    if (bx*bx+by*by < radius2) continue;
    if (i==first) return Vec2{waypoints[i][0],waypoints[i][1]};
    const double ax=waypoints[i-1][0]-pose_[0], ay=waypoints[i-1][1]-pose_[1];
    const double dx=bx-ax,dy=by-ay;
    const double a=dx*dx+dy*dy,b=2.*(ax*dx+ay*dy),c=ax*ax+ay*ay-radius2;
    if (a<=1e-12) continue;
    const double discriminant=std::max(0.,b*b-4.*a*c);
    const double t=clip((-b+std::sqrt(discriminant))/(2.*a),0.,1.);
    return Vec2{pose_[0]+ax+t*dx,pose_[1]+ay+t*dy};
  }
  return Vec2{waypoints.back()[0],waypoints.back()[1]};
}

// calc_lateral_error_norm 함수 (수정: 이석규)
std::pair<double,double> PP_Controller::calc_lateral_error_norm() const {
  // The global Frenet d includes an intentional obstacle-avoidance offset.
  // Project onto the commanded polyline so that only actual tracking error
  // affects lookahead and speed. Segment projection avoids waypoint-spacing
  // artifacts. A one-point/degenerate path falls back to its point distance.
  double best_d2 = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < wp_.size(); ++i) {
    const double ax = wp_[i][0], ay = wp_[i][1];
    const double bx = (i + 1 < wp_.size()) ? wp_[i + 1][0] : ax;
    const double by = (i + 1 < wp_.size()) ? wp_[i + 1][1] : ay;
    const double dx = bx - ax, dy = by - ay;
    const double len2 = dx * dx + dy * dy;
    const double t = len2 > 1e-12
      ? clip(((pose_[0] - ax) * dx + (pose_[1] - ay) * dy) / len2, 0.0, 1.0)
      : 0.0;
    const double ex = pose_[0] - (ax + t * dx);
    const double ey = pose_[1] - (ay + t * dy);
    best_d2 = std::min(best_d2, ex * ex + ey * ey);
  }
  const double lateral_error = std::isfinite(best_d2)
    ? std::sqrt(best_d2) : (frenet_ ? std::abs((*frenet_)[1]) : 0.0);
  const double max_lat_e = 0.5, min_lat_e = 0.0;
  const double lat_e_clip = clip(lateral_error, min_lat_e, max_lat_e);
  const double lat_e_norm = 0.5 * ((lat_e_clip - min_lat_e) / (max_lat_e - min_lat_e));
  return {lat_e_norm, lateral_error};
}

double PP_Controller::speed_adjust_lat_err(double global_speed, double lat_e_norm) const {
  const double lat_e_coeff = clip(lat_err_coeff, 0.0, 1.0);
  const double lat_e = lat_e_norm * 2.0;
  const double curv = clip(curvature_waypoints_ / 0.65, 0.0, 1.0); // 0.65 하드코딩 된 것이므로 추후 개선 필요 
  return global_speed * (1.0 - lat_e_coeff + lat_e_coeff*std::exp(-lat_e*curv));
}

double PP_Controller::speed_adjust_heading(double speed_command) const {
  if (wp_.empty()) return speed_command;

  // 최근접 웨이포인트 인덱스를 내부에서 계산 (순서 의존성 제거)
  const int idx = nearest_waypoint({pose_[0], pose_[1]}, wp_);
  if (idx < 0 || idx >= static_cast<int>(wp_.size())) return speed_command;

  const double heading     = pose_[2];
  const double map_heading = wp_[idx][6];

  // 래핑된 각도 차이 dpsi ∈ [-pi, pi]
  const double dpsi = std::atan2(std::sin(heading - map_heading), std::cos(heading - map_heading));
  const double heading_error = std::abs(dpsi);

  // 임계값 및 최소 스케일
  const double ok_thresh   = M_PI / 9.0; // ≈ 20 degrees
  const double hard_thresh = M_PI / 2.0;  // 90 degrees
  const double min_scale   = 0.7;         // 최소 70%

  double scale = 1.0;
  if (heading_error <= ok_thresh) {
    scale = 1.0;
  } else if (heading_error < hard_thresh) {
    // 20°~90° 구간에서 1.0 → 0.5 선형 감소
    const double t = (heading_error - ok_thresh) / (hard_thresh - ok_thresh); // ∈ (0,1)
    scale = min_scale + (1.0 - min_scale) * (1.0 - t);
  } else {
    scale = min_scale;
  }

  // 로깅 (deg 표기)
  const double deg = heading_error * 180.0 / M_PI;
  // logger_info(("[PP] heading error=" + std::to_string(deg) + " deg, speed scale=" + std::to_string(scale)).c_str());

  return speed_command * scale;
}

double PP_Controller::acc_scaling(double steer) const {
  double mean_acc = 0.0;
  if (!acc_now_.empty()) {
    for (double a : acc_now_) mean_acc += a;
    mean_acc /= (double)acc_now_.size();
  }
  if (mean_acc >= 1.0)      steer *= acc_scaler_for_steer;
  else if (mean_acc <= -1.0)steer *= dec_scaler_for_steer;
  return steer;
}

double PP_Controller::speed_steer_scaling(double steer, double speed) const {
  const double speed_diff = std::max(0.1, end_scale_speed - start_scale_speed);
  const double factor = 1.0 - clip((speed - start_scale_speed)/speed_diff, 0.0, 1.0) * downscale_factor;
  return steer * factor;
}

// trailing_controller 함수 (수정: 이석규)
double PP_Controller::trailing_controller(double global_speed) {
  // opp_[2]=vs, frenet_[0]=s, [2]=vs
  const double opp_s = (*opp_)[0];
  const double opp_vs= (*opp_)[2];
  const bool opp_visible = ((*opp_)[4] > 0.5);

  const double my_s  = (*frenet_)[0];
  const double my_vs = (*frenet_)[2];

  gap_ = std::fmod(opp_s - my_s + track_length_, track_length_);
  gap_actual_ = gap_;
  gap_should_ = trailing_gap;
  gap_error_  = gap_should_ - gap_actual_;
  v_diff_     = my_vs - opp_vs;
  i_gap_ = clip(i_gap_ + gap_error_/loop_rate, -10.0, 10.0);

  const double p_value = gap_error_ * trailing_p_gain;
  const double d_value = v_diff_    * trailing_d_gain;
  const double i_value = i_gap_     * trailing_i_gain;

  trailing_command_ = clip(opp_vs - p_value - i_value - d_value, 0.0, global_speed);
  if (!opp_visible && gap_actual_ > gap_should_) {
    trailing_command_ = std::min(global_speed, std::max(blind_trailing_speed, trailing_command_));
  }
  return trailing_command_;
}

std::pair<PP_Controller::Vec2,double>
PP_Controller::calc_L1_point(double lateral_error) {
  idx_nearest_wp_ = nearest_waypoint({pose_[0], pose_[1]}, wp_);
  if (idx_nearest_wp_ < 0) idx_nearest_wp_ = 0;

  if ((int)wp_.size() - idx_nearest_wp_ > 2) {
    // 평균 곡률
    double sum=0.0; int cnt=0;
    for (int i=idx_nearest_wp_; i<(int)wp_.size(); ++i) { sum += std::abs(wp_[i][5]); ++cnt; }
    curvature_waypoints_ = (cnt>0) ? (sum/cnt) : 0.0;
  }

  double L1_distance = q_l1 + speed_now_ * m_l1;
  const double lower_bound = std::max(t_clip_min, std::sqrt(2.0)*std::abs(lateral_error));
  L1_distance = clip(L1_distance, lower_bound, t_clip_max);

  Vec2 L1_point = waypoint_at_distance_before_car(L1_distance, wp_, idx_nearest_wp_);
  return {L1_point, L1_distance};
}

// calc_steering_angle 함수 (수정: 이석규)
double PP_Controller::calc_steering_angle(const Vec2& L1_point,
                                          double /*L1_distance*/,
                                          double yaw,
                                          double lat_e_norm,
                                          const Vec2& v)
{
  // speed lookahead for steering
  double speed_la_for_lu = 0.0;
  if (state_ == "StateType.TRAILING" && opp_) {
    speed_la_for_lu = speed_now_;
  } else {
    const double adv_ts_st = speed_lookahead_for_steer;
    const Vec2 la_pos{ pose_[0] + v[0]*adv_ts_st, pose_[1] + v[1]*adv_ts_st };
    const int idx = nearest_waypoint(la_pos, wp_);
    speed_la_for_lu = (idx>=0) ? wp_[idx][2] : speed_now_;
  }
  const double speed_for_lu = speed_adjust_lat_err(speed_la_for_lu, lat_e_norm);

  // eta
  const Vec2 L1_vec{ L1_point[0] - pose_[0], L1_point[1] - pose_[1] };
  const double L1_norm = std::hypot(L1_vec[0], L1_vec[1]);
  double eta = 0.0;
  if (L1_norm <= 1e-8) {
    logger_warn("[PP] norm(L1_vector)==0, eta=0");
  } else {
    const double dot = (-std::sin(yaw))*L1_vec[0] + ( std::cos(yaw))*L1_vec[1];
    eta = std::asin( clip(dot / L1_norm, -1.0, 1.0) );
  }

  // Pure Pursuit geometry uses the Euclidean chord to the selected carrot.
  // The requested lookahead selects an index in Frenet s; on a bend or an
  // offset path it is not the distance in kappa = 2*y_carrot / |carrot|^2.
  double steer = std::atan( 2.0*wheelbase*std::sin(eta) / std::max(1e-6, L1_norm) );

  steer = acc_scaling(steer);
  steer = speed_steer_scaling(steer, speed_for_lu);

  // velocity-based scaling
  steer *= clip(1.0 + speed_steer_gain*speed_now_, 1.0, 1.25);

  // Align the stored command with the simulator's attainable angle/rate.
  // Otherwise an unattainable stored angle can keep the plant saturated
  // even after pursuit asks for countersteering (command windup).
  if (std::isfinite(steering_angle_limit) && steering_angle_limit > 0.0) {
    steer = clip(steer, -steering_angle_limit, steering_angle_limit);
    curr_steering_angle_ = clip(curr_steering_angle_, -steering_angle_limit, steering_angle_limit);
  }
  double threshold = 0.42;
  if (std::isfinite(steering_rate_limit)) {
    threshold = (steering_rate_limit > 0.0 && loop_rate > 0.0)
      ? std::min(threshold, steering_rate_limit / loop_rate) : 0.0;
  }
  if (std::abs(steer - curr_steering_angle_) > threshold) {
    // logger_info("[PP] steering angle clipped");
  }
  steer = clip(steer, curr_steering_angle_ - threshold, curr_steering_angle_ + threshold);
  curr_steering_angle_ = steer;

  return steer;
}
