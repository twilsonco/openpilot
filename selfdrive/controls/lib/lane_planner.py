import numpy as np
from cereal import log
from common.filter_simple import FirstOrderFilter
from common.numpy_fast import interp, clip
from common.op_params import opParams
from common.realtime import DT_MDL
from common.realtime import sec_since_boot
from selfdrive.config import Conversions as CV
from selfdrive.controls.lib.drive_helpers import apply_deadzone
from selfdrive.hardware import EON, TICI
from selfdrive.swaglog import cloudlog
from common.op_params import opParams

LaneTraffic = log.LateralPlan.LaneTraffic
Desire = log.LateralPlan.Desire

TRAJECTORY_SIZE = 33
LANE_DEPARTURE_THRESHOLD = 0.1

def min_max_mean(lst):
  mi, ma, me = 0,0,0
  for i in lst:
    if i < mi:
      mi = i
    if i > ma:
      ma = i
    me += i
  if len(lst):
    me /= len(lst)
  return mi,ma,me

# camera offset is meters from center car to camera
if EON:
  CAMERA_OFFSET = 0.06
  PATH_OFFSET = 0.0
elif TICI:
  CAMERA_OFFSET = -0.04
  PATH_OFFSET = -0.04
else:
  CAMERA_OFFSET = 0.0
  PATH_OFFSET = 0.0

LANE_WIDTH_DEFAULT = 3.7

class AUTO_AUTO_LANE_MODE:
  ENGAGE = 1
  NO_CHANGE = 0
  DISENGAGE = -1

class LANE_TRAFFIC:
  NONE = 0
  ONCOMING = 1
  ONGOING = 2
  STOPPED = 3
  
  def to_cereal(lt):
    if lt == LANE_TRAFFIC.NONE:
      return LaneTraffic.none
    elif lt == LANE_TRAFFIC.ONCOMING:
      return LaneTraffic.oncoming
    elif lt == LANE_TRAFFIC.ONGOING:
      return LaneTraffic.ongoing
    else:
      return LaneTraffic.stopped


def lead_between_lines(lll, rll, lead):
  return interp(lead.dRel, lll.x, lll.y) < -lead.yRel < interp(lead.dRel, rll.x, rll.y)

def lead_close_to_line(ll, lead, offset, is_left):
  if is_left:
    return interp(lead.dRel, ll.x, ll.y) - offset < -lead.yRel < interp(lead.dRel, ll.x, ll.y)
  else:
    return interp(lead.dRel, ll.x, ll.y) < -lead.yRel < interp(lead.dRel, ll.x, ll.y) + offset

class LaneOffset: 
  AUTO_MIN_SHOULDER_WIDTH_FACTOR = 0.0 # [unitless] shoulder width must be at least this factor of lane width
  AUTO_MAX_LANE_WIDTH_FACTOR = 0.6 # [unitless] adjacent lanes whose width is narrower than this factor of lane width are considered a shoulder
  MIN_NO_LANELINE_EDGE_CLEARANCE_M = 0.5 # [m] minimum clearance to the road edge kept by a no-laneline lane position
  AUTO_MIN_ROAD_EDGE_PROB = 0.5 # [] road edge confidence a no-laneline automatic lane position needs on both sides
  AUTO_MIN_ADJACENT_LANE_ROOM_M = 1.6 # [m] path to road edge distance that counts as room for an adjacent lane with no lane lines
  AUTO_MIN_ADJACENT_TARGET_DIST_M = 1.6 # [m] minimum |dPath| for a radar target to count as adjacent lane traffic with no lane lines
  VEHICLE_HALF_WIDTH_M = 0.89 # [m] GM Volt is 1.78 m wide: edge clearance is measured to the path centre, the body reaches this much further
  FRONT_HORIZON_POINTS = 10 # [points] about 1 s of the 33 point / 3.2 s trajectory: the near field a shift has to clear
  EDGE_CONFIRM_FRAMES = 4 # [frames] 0.2 s of agreement before the road edge proof arms or clears a side
  
  AUTO_MAX_PRED_LAT_ACCEL = 0.9 # [m/s^2] more than this predicted amount of lateral accel causes instant resuming of center position
  AUTO_MAX_CUR_LAT_ACCEL = 0.7 # same but for instantaneous vehicle lateral accel
  
  AUTO_AUTO_USE_MAX_LANE_PROB = True
  AUTO_MIN_LANELINE_PROB = 0.5
  AUTO_MIN_ADJACENT_LANELINE_PROB = 0.15
  
  AUTO_LANE_STATE_MIN_TIME = 3.0 # [s] amount of time the lane state must stay the same before it can be acted upon
  
  AUTO_ENABLE_MIN_SPEED_DEADZONE = 2. # [m/s]
  
  AUTO_TRAFFIC_MIN_DIST_LANE_WIDTH_FACTOR = 1.25 # [unitless] factor of current lane width used to check against adjacent lead distance
  AUTO_TRAFFIC_STOPPED_MIN_DIST_LANE_WIDTH_FACTOR = 0.9 # [unitless] factor of current lane width used to check against adjacent lead distance, but for stopped objects
  
  ADJACENT_TRAFFIC_SEP_DIST_NONE = 2.5 # [s] separation follow distance used when <= 1 adjacent ongoing car
  
  def __init__(self, mass=0.):
    self._op_params = opParams(calling_function="lane planner LaneOffset")
    self.OFFSET = self._op_params.get('LP_offset') # [unitless] offset of the left/right positions as factor of current lane width
    self.AUTO_OFFSET_FACTOR = self._op_params.get('LP_offset_factor_automatic', force_update=True) # 20% less offset when auto mode
    self.OFFSET_MAX = self._op_params.get('LP_offset_maximum_m', force_update=True) # [m]
    self.DUR = self._op_params.get('LP_transition_duration_manual_s', force_update=True) # [s] time it takes to switch lane positions
    self.STEP = self.OFFSET / self.DUR * DT_MDL * LANE_WIDTH_DEFAULT
    
    self.DUR_SLOW = self._op_params.get('LP_transition_duration_automatic_s', force_update=True) # [s] same, but slower for when position change is caused by auto lane offset
    self.STEP_SLOW = self.OFFSET / self.DUR_SLOW * DT_MDL * LANE_WIDTH_DEFAULT
    self.AUTO_AUTO_USE_MAX_LANE_PROB = self._op_params.get('LP_auto_auto_use_max_lane_prob', force_update=True) # [bool] use max lane probability for auto auto lane position
    self.AUTO_MIN_LANELINE_PROB = self._op_params.get('LP_auto_auto_minimum_laneline_prob', force_update=True) # [unitless] minimum probability of a laneline being present for auto auto lane position to be enabled
    self.AUTO_ENABLE_TRAFFIC_MIN_SPEED = self._op_params.get('LP_auto_auto_minimum_speed_mph', force_update=True) * CV.MPH_TO_MS
    self.AUTO_TRAFFIC_TIMEOUT_ONCOMING = self._op_params.get('XR_TD_oncoming_timeout_s', force_update=True) # [s] amount of time auto lane position will be kept after last car is seen
    self.AUTO_TRAFFIC_TIMEOUT_ONGOING = self._op_params.get('XR_TD_ongoing_timeout_s', force_update=True) # [s] amount of time auto lane position will be kept after last car is seen
    self.AUTO_TRAFFIC_MIN_TIME = self._op_params.get('XR_TD_traffic_presence_cutoff_s', force_update=True) # [s] time an oncoming/ongoing car needs to be observed before it will be taken to indicate traffic
    self.AUTO_TRAFFIC_MIN_SPEED = self._op_params.get('XR_TD_min_traffic_moving_speed_mph', force_update=True) * CV.MPH_TO_MS # [m/s] need to go faster than this to be considered moving
    self.AUTO_CUTOFF_STEER_ANGLE = self._op_params.get('XR_TD_reset_steer_angle_deg', force_update=True) # [degrees] auto lane position reset traffic monitoring after this
    self.TRAFFIC_NEW_DETECT_STEER_CUTOFF = self._op_params.get('XR_TD_cutoff_steer_angle_deg', force_update=True) # [degrees] instantaneous traffic isn't detected if steer angle greater than this
    self.offset = 0.
    # capped copy of the commanded lane position, applied when the lane lines are not used
    # (opt-in LP_offset_ignore_laneline_prob); see update_no_laneline_offset
    self.no_laneline_offset = 0.0
    self.lane_pos = 0.
    self.offset_scale = interp(float(mass), [1607., 2729.], [1., 0.7]) # scales down offset based on vehicle width (assumed to go as mass)
    self._auto_is_active = False
    self._auto_was_enabled_by_road_type = False
    self._road_type = 100 # unknown
    self._lane_pos_auto = 0. # 0., 1., -1. = center, left, right
    self._lane_probs = np.zeros(4) # [left adjacent, left, right, right adjacent]
    self._road_edge_probs = np.zeros(2) # [left, right]
    self._lane_width_mean_left_adjacent = 0.
    self._lane_width_mean_right_adjacent = 0.
    self._shoulder_width_mean_left = 0.
    self._shoulder_width_mean_right = 0.
    self._edge_width_mean_left = 0.
    self._edge_width_mean_right = 0.
    # closest approach to each edge over the whole trajectory, used to clamp a shift that is
    # applied to every one of those points (a mean lets a taper encroach past the clearance floor)
    self._edge_width_min_left = 0.
    self._edge_width_min_right = 0.
    self._edge_width_front_left = 0.
    self._edge_width_front_right = 0.
    # no-laneline bookkeeping: did update_traffic_info evaluate the classification this frame, and the
    # previous frame's unbounded reading (the leg C disengage asks for it twice in a row)
    self._traffic_evaluated = False
    self._lane_unbounded_last = False
    # per side persistence of the road edge proof (see edge_room_ok)
    self._edge_ok_run_left = 0
    self._edge_ok_run_right = 0
    self._edge_ok_state_left = False
    self._edge_ok_state_right = False
    self._cs = None
    self._long_plan = None
    self._lat_plan = None
    self._lat_accel_cur = 0.
    self._lat_accel_pred = 0.
    self._lat_curvature_cur = 0.
    self._lat_curvature_pred = 0.
    self._lane_state_changed_last_t = 0.
    self._auto_auto_enabled = False
    self._v_ego_last = 0.
    
    self.offset_min = -self.OFFSET_MAX
    self.offset_max = self.OFFSET_MAX
    
    self._left_traffic = LANE_TRAFFIC.NONE
    self._right_traffic = LANE_TRAFFIC.NONE
    self._left_traffic_last = LANE_TRAFFIC.NONE
    self._right_traffic_last = LANE_TRAFFIC.NONE
    self._left_traffic_temp = LANE_TRAFFIC.NONE
    self._right_traffic_temp = LANE_TRAFFIC.NONE
    self._left_traffic_count = 0
    self._right_traffic_count = 0
    self._left_traffic_min_sep_dist = FirstOrderFilter(self.ADJACENT_TRAFFIC_SEP_DIST_NONE, 10.0, DT_MDL)
    self._right_traffic_min_sep_dist = FirstOrderFilter(self.ADJACENT_TRAFFIC_SEP_DIST_NONE, 10.0, DT_MDL)
    self._left_traffic_last_seen_t = 0.
    self._right_traffic_last_seen_t = 0.
    # no-laneline mode only: the last frame whose classification on that side was traffic at all, so
    # the release in update() can require sustained missing evidence (see the no_laneline_mode block)
    self._left_traffic_no_proof_t = 0.
    self._right_traffic_no_proof_t = 0.
    self._radar_evidence_t = 0.
    self._left_traffic_last_seen = LANE_TRAFFIC.NONE
    self._right_traffic_last_seen = LANE_TRAFFIC.NONE
    self._left_traffic_temp_t = 0.
    self._right_traffic_temp_t = 0.
    self._lprob_last = 0.
    self._rprob_last = 0.
    self._max_prob_last = 0.
    self.last_op_param_update_t = 0.
    self._auto_auto_lane_position_action = AUTO_AUTO_LANE_MODE.NO_CHANGE
  
  def update_op_params(self, t=sec_since_boot()):
    if t - self.last_op_param_update_t <= 0.5:
      return
    self.last_op_param_update = t
    self.OFFSET = self._op_params.get('LP_offset') # [unitless] offset of the left/right positions as factor of current lane width
    self.AUTO_OFFSET_FACTOR = self._op_params.get('LP_offset_factor_automatic') # 20% less offset when auto mode
    self.OFFSET_MAX = self._op_params.get('LP_offset_maximum_m') # [m]
    self.DUR = self._op_params.get('LP_transition_duration_manual_s') # [s] time it takes to switch lane positions
    self.STEP = self.OFFSET / self.DUR * DT_MDL * LANE_WIDTH_DEFAULT
    
    self.DUR_SLOW = self._op_params.get('LP_transition_duration_automatic_s') # [s] same, but slower for when position change is caused by auto lane offset
    self.STEP_SLOW = self.OFFSET / self.DUR_SLOW * DT_MDL * LANE_WIDTH_DEFAULT
    self.AUTO_AUTO_USE_MAX_LANE_PROB = self._op_params.get('LP_auto_auto_use_max_lane_prob') # [bool] use max lane probability for auto auto lane position
    self.AUTO_MIN_LANELINE_PROB = self._op_params.get('LP_auto_auto_minimum_laneline_prob') # [unitless] minimum probability of a laneline being present for auto auto lane position to be enabled
    self.AUTO_ENABLE_TRAFFIC_MIN_SPEED = self._op_params.get('LP_auto_auto_minimum_speed_mph') * CV.MPH_TO_MS
    self.AUTO_TRAFFIC_TIMEOUT_ONCOMING = self._op_params.get('XR_TD_oncoming_timeout_s') # [s] amount of time auto lane position will be kept after last car is seen
    self.AUTO_TRAFFIC_TIMEOUT_ONGOING = self._op_params.get('XR_TD_ongoing_timeout_s') # [s] amount of time auto lane position will be kept after last car is seen
    self.AUTO_TRAFFIC_MIN_TIME = self._op_params.get('XR_TD_traffic_presence_cutoff_s') # [s] time an oncoming/ongoing car needs to be observed before it will be taken to indicate traffic
    self.AUTO_TRAFFIC_MIN_SPEED = self._op_params.get('XR_TD_min_traffic_moving_speed_mph') * CV.MPH_TO_MS # [m/s] need to go faster than this to be considered moving
    self.AUTO_CUTOFF_STEER_ANGLE = self._op_params.get('XR_TD_reset_steer_angle_deg') # [degrees] auto lane position reset traffic monitoring after this
    self.TRAFFIC_NEW_DETECT_STEER_CUTOFF = self._op_params.get('XR_TD_cutoff_steer_angle_deg')
  
  def do_auto_enable_traffic(self, ret, v_ego):
    v_ego_diff = apply_deadzone(v_ego - self.AUTO_ENABLE_TRAFFIC_MIN_SPEED, self.AUTO_ENABLE_MIN_SPEED_DEADZONE)
    v_ego_diff_last = apply_deadzone(self._v_ego_last - self.AUTO_ENABLE_TRAFFIC_MIN_SPEED, self.AUTO_ENABLE_MIN_SPEED_DEADZONE)
    max_lane_prob = max(self._lane_probs[1], self._lane_probs[2])
    if ret != AUTO_AUTO_LANE_MODE.ENGAGE and (self._left_traffic_last != self._left_traffic or self._right_traffic != self._right_traffic_last \
      or (v_ego_diff > 0. and v_ego_diff_last <= 0.) \
      or (v_ego_diff < 0. and v_ego_diff_last >= 0.) \
      or (self.AUTO_AUTO_USE_MAX_LANE_PROB and (max_lane_prob >= self.AUTO_MIN_LANELINE_PROB and self._max_prob_last <= self.AUTO_MIN_LANELINE_PROB) \
      or (max_lane_prob < self.AUTO_MIN_LANELINE_PROB and self._max_prob_last >= self.AUTO_MIN_LANELINE_PROB)) \
      or (not self.AUTO_AUTO_USE_MAX_LANE_PROB and ((self._lane_probs[1] >= self.AUTO_MIN_LANELINE_PROB and self._lprob_last <= self.AUTO_MIN_LANELINE_PROB) \
      or (self._lane_probs[1] < self.AUTO_MIN_LANELINE_PROB and self._lprob_last >= self.AUTO_MIN_LANELINE_PROB) \
      or (self._lane_probs[2] >= self.AUTO_MIN_LANELINE_PROB and self._rprob_last <= self.AUTO_MIN_LANELINE_PROB) \
      or (self._lane_probs[2] < self.AUTO_MIN_LANELINE_PROB and self._rprob_last >= self.AUTO_MIN_LANELINE_PROB)))):  
      # "Both lane lines visible" is the test that we are inside a bounded lane it is safe to shift
      # within. Under LP_auto_auto_ignore_laneline_prob the road edges make that same proof, so the
      # test becomes lane line independent instead of being dropped. The engage and disengage forms
      # are kept as two separate expressions (engage >, disengage both <) so the hysteresis today's
      # code has is preserved exactly when the flag is off.
      if self.no_laneline_mode():
        lane_bounded = self.road_edges_confident()
        # road_edges_confident is recomputed every frame, so its negation alone disengages on a single
        # frame of far edge flicker - and DISENGAGE writes AutoLanePositionActive and LanePosition
        # (lateral_planner.py:167-171), after which AUTO_LANE_STATE_MIN_TIME blocks re-engagement. The
        # lane line proof is a wide band (both probs < 0.5) that cannot toggle in one frame, so the
        # substitute asks for the unbounded reading twice in a row. Only the no-laneline branch is
        # changed, so the lane line path, flag off, is untouched.
        lane_unbounded = not (lane_bounded or self._lane_unbounded_last)
      else:
        lane_bounded = self._lane_probs[1] > self.AUTO_MIN_LANELINE_PROB and self._lane_probs[2] > self.AUTO_MIN_LANELINE_PROB
        lane_unbounded = self._lane_probs[1] < self.AUTO_MIN_LANELINE_PROB and self._lane_probs[2] < self.AUTO_MIN_LANELINE_PROB

      if not self._auto_is_active and v_ego_diff > 0. \
        and (self._left_traffic != LANE_TRAFFIC.NONE or self._right_traffic != LANE_TRAFFIC.NONE) \
        and lane_bounded:
          ret = AUTO_AUTO_LANE_MODE.ENGAGE
          self._auto_auto_enabled = True
      elif self._auto_is_active and self._auto_auto_enabled \
        and (self._left_traffic == LANE_TRAFFIC.NONE and self._right_traffic == LANE_TRAFFIC.NONE) \
          or v_ego_diff < 0. \
          or lane_unbounded:
            ret = AUTO_AUTO_LANE_MODE.DISENGAGE
            self._auto_auto_enabled = False
    self._lane_unbounded_last = lane_unbounded if 'lane_unbounded' in locals() else False
    return ret
            
  def do_auto_enable(self):
    ret = AUTO_AUTO_LANE_MODE.NO_CHANGE
    v_ego = self._cs.vEgo if self._cs is not None else 0.
    
    ret = self.do_auto_enable_traffic(ret, v_ego)

    self._auto_auto_lane_position_action = ret
    self._lprob_last = self._lane_probs[1]
    self._rprob_last = self._lane_probs[2]
    self._max_prob_last = max(self._lane_probs[1], self._lane_probs[2])
    self._left_traffic_last = self._left_traffic
    self._right_traffic_last = self._right_traffic
    self._v_ego_last = v_ego
    
    return ret
  
  def update_lane_info(self, md, v_ego, lane_width):
    self._lane_width_mean_left_adjacent = 0.
    self._lane_width_mean_right_adjacent = 0.
    self._shoulder_width_mean_left = 0.
    self._shoulder_width_mean_right = 0.
    self._edge_width_mean_left = 0.
    self._edge_width_mean_right = 0.
    self._edge_width_min_left = 0.
    self._edge_width_min_right = 0.
    self._edge_width_front_left = 0.
    self._edge_width_front_right = 0.
    self._lane_probs = np.zeros(4) # [left adjacent, left, right, right adjacent]
    self._road_edge_probs = np.zeros(2) # [left, right]
    # Road edges are useful by themselves: a lane position applied without lane lines clamps
    # against them, and there are no lane lines to measure a shoulder from in that case. So their
    # probabilities, and the clearance from the model path to each edge, are computed here rather
    # than inside the lane line gate below. roadEdgeProbs is published on the plan (selfdrive/
    # controls/lib/lateral_planner.py:445) and shown on the driver debug overlay (selfdrive/ui/
    # paint.cc:728), where it now reports real edge confidence with no visible lane lines.
    if len(md.roadEdges) >= 2 and len(md.roadEdges[0].t) == TRAJECTORY_SIZE \
        and len(md.roadEdges[1].t) == TRAJECTORY_SIZE and len(md.position.y) == TRAJECTORY_SIZE:
      self._road_edge_probs = [ interp(md.roadEdgeStds[i], [.3, 1.], [1.0, 0.0]) for i in range(2) ]
      path_y = np.array(md.position.y)
      # Geometry only, no confidence gate: the caller decides which edge standard deviations it
      # trusts (LP_offset_no_laneline_edge_std_max), so the clearance stays available to it.
      self._edge_width_mean_left = float(np.mean(path_y - np.array(md.roadEdges[0].y)))
      self._edge_width_mean_right = float(np.mean(np.array(md.roadEdges[1].y) - path_y))
      self._edge_width_min_left = float(np.min(path_y - np.array(md.roadEdges[0].y)))
      self._edge_width_min_right = float(np.min(np.array(md.roadEdges[1].y) - path_y))
      # The near field is what a shift can use: the 33 points span ~3.2 s, so a mean over all of them
      # lets a taper closing 2 s ahead average away the room the car needs now.
      self._edge_width_front_left = float(np.min((path_y - np.array(md.roadEdges[0].y))[:self.FRONT_HORIZON_POINTS]))
      self._edge_width_front_right = float(np.min((np.array(md.roadEdges[1].y) - path_y)[:self.FRONT_HORIZON_POINTS]))
    if len(md.laneLines) == 4 and len(md.laneLines[0].t) == TRAJECTORY_SIZE \
        and len(md.roadEdges) >= 2 and len(md.roadEdges[0].t) == TRAJECTORY_SIZE:
      
      # use mean lane widths so that it can start recentering in response to
      # upcoming bad conditions.
      self._lane_probs = md.laneLineProbs
            
      # get laneline probabilities
      for i in [0,2]: 
        rll_y, lll_y = np.array(md.laneLines[i+1].y), np.array(md.laneLines[i].y)
        if i == 0: # set left adjacent 
          self._lane_width_mean_left_adjacent = np.mean(rll_y - lll_y)
          if self._road_edge_probs[0] > 0.:
            self._shoulder_width_mean_left = np.mean(lll_y - np.array(md.roadEdges[0].y))
        elif i == 2: # set right 
          self._lane_width_mean_right_adjacent = np.mean(rll_y - lll_y)
          if self._road_edge_probs[1] > 0.:
            self._shoulder_width_mean_right = np.mean(np.array(md.roadEdges[1].y) - rll_y)

      
      # see if adjacent lane can be treated as shoulder because it's too narrow
      if self._lane_width_mean_left_adjacent < self.AUTO_MAX_LANE_WIDTH_FACTOR * lane_width:
        self._shoulder_width_mean_left += self._lane_width_mean_left_adjacent
        self._lane_width_mean_left_adjacent = 0.
      if self._lane_width_mean_right_adjacent < self.AUTO_MAX_LANE_WIDTH_FACTOR * lane_width:
        self._shoulder_width_mean_right += self._lane_width_mean_right_adjacent
        self._lane_width_mean_right_adjacent = 0.
    return
  
  def update_traffic_info(self, rs, lane_width, md):
    # The release in update() reads the debounced classification, and this function is the only thing
    # that writes it. Below it returns on any steering beyond TRAFFIC_NEW_DETECT_STEER_CUTOFF, which
    # leaves _left_traffic_temp at its previous value, so the no-proof clock has to know the
    # classification was not evaluated this frame: refreshing it from a stale temp would let the
    # evidence release never fire through a sustained curve.
    if self._cs is None or abs(self._cs.steeringAngleDeg) > self.TRAFFIC_NEW_DETECT_STEER_CUTOFF:
      self._traffic_evaluated = False
      return
    self._traffic_evaluated = True
    
    left_traffic = LANE_TRAFFIC.NONE
    right_traffic = LANE_TRAFFIC.NONE
    
    sep_dist = self.ADJACENT_TRAFFIC_SEP_DIST_NONE # [s] if <= 1 adjacent cars, this is the "separation" between them
    
    # A lead moving with us in the left/right adjacent lane is only traffic to move away from if
    # that lane exists. Today that is proven by the adjacent lane line; with no lane lines and leg C
    # on the proof is the road edge: there has to be lane sized room between the model path and the
    # edge, otherwise that side is a shoulder and the lead there is parked, not ongoing traffic.
    no_lanes_c = self.no_laneline_mode()
    left_adjacent_lane = self._lane_probs[0] > self.AUTO_MIN_ADJACENT_LANELINE_PROB \
      and self._lane_width_mean_left_adjacent > 0.
    right_adjacent_lane = self._lane_probs[3] > self.AUTO_MIN_ADJACENT_LANELINE_PROB \
      and self._lane_width_mean_right_adjacent > 0.
    if no_lanes_c:
      left_adjacent_lane = self._edge_width_mean_left > self.AUTO_MIN_ADJACENT_LANE_ROOM_M
      right_adjacent_lane = self._edge_width_mean_right > self.AUTO_MIN_ADJACENT_LANE_ROOM_M

    leads = rs.leadsLeft
    if len(leads) > 0:
      check_lane_width = lane_width * self.AUTO_TRAFFIC_MIN_DIST_LANE_WIDTH_FACTOR
      if md.laneLineProbs[0] >= self.AUTO_MIN_ADJACENT_LANELINE_PROB and md.laneLineProbs[1] >= self.AUTO_MIN_LANELINE_PROB \
        and md.laneLines[1].y[0] > -2.2:
          l1 = [l for l in leads if lead_between_lines(md.laneLines[0], md.laneLines[1], l)]
      elif md.laneLineProbs[1] >= self.AUTO_MIN_LANELINE_PROB and md.laneLines[1].y[0] > -2.:
        l1 = [l for l in leads if lead_close_to_line(md.laneLines[1], l, lane_width, True)]
      elif no_lanes_c:
        # Without lane lines the only lateral filter is this window, and it is one sided: measured
        # lane_width 3.368 m (a CarParams fallback, not the model's, so it stays 3.368 with no
        # lines) gives abs(dPath) < 4.210, which a target at 0.0 m passes as readily as one at
        # -3.6 m. A car in our own lane is within about 0.9 m of the path (the Volt is 1.78 m
        # wide) and an adjacent lane centre is about 3.5 m away, so the window needs an inner bound
        # as well: a target straight ahead belongs to longitudinal control, not to a lateral nudge
        # away from "traffic in the left lane".
        l1 = [l for l in leads if self.AUTO_MIN_ADJACENT_TARGET_DIST_M <= abs(l.dPath) < check_lane_width]
      else:
        l1 = [l for l in leads if abs(l.dPath) < check_lane_width]
        
      self._left_traffic_count = len(l1)
      if len(l1) > 0:
        lv = [l.vLeadK for l in l1]
        min_v, max_v, mean_v = min_max_mean(lv)
        check_v = min_v if abs(min_v - mean_v) < abs(max_v - mean_v) else max_v
        if check_v > self.AUTO_TRAFFIC_MIN_SPEED and left_adjacent_lane:
          left_traffic = LANE_TRAFFIC.ONGOING
          if len(l1) > 1:
            l1.sort(key= lambda x:x.dRel)
            sep_dist = min([(ldj.dRel - ldi.dRel) / (abs(ldi.vLeadK) + 0.1) for ldi,ldj in zip(l1[:-1], l1[1:])])
        elif check_v < -self.AUTO_TRAFFIC_MIN_SPEED:
          left_traffic = LANE_TRAFFIC.ONCOMING
        else:
          check_lane_width = lane_width * self.AUTO_TRAFFIC_STOPPED_MIN_DIST_LANE_WIDTH_FACTOR
          lv = [l.vLeadK for l in rs.leadsLeft if abs(l.dPath) < check_lane_width]
          if len(lv) > 0:
            left_traffic = LANE_TRAFFIC.STOPPED
    self._left_traffic_min_sep_dist.update(min(sep_dist, self.ADJACENT_TRAFFIC_SEP_DIST_NONE))
          
    sep_dist = self.ADJACENT_TRAFFIC_SEP_DIST_NONE # [s] if <= 1 adjacent cars, this is the "separation" between them
    leads = rs.leadsRight
    if len(leads) > 0:
      check_lane_width = lane_width * self.AUTO_TRAFFIC_MIN_DIST_LANE_WIDTH_FACTOR
      if md.laneLineProbs[3] >= self.AUTO_MIN_ADJACENT_LANELINE_PROB and md.laneLineProbs[2] >= self.AUTO_MIN_LANELINE_PROB \
        and md.laneLines[2].y[0] < 2.2:
          l1 = [l for l in leads if lead_between_lines(md.laneLines[2], md.laneLines[3], l)]
      elif md.laneLineProbs[2] >= self.AUTO_MIN_LANELINE_PROB and md.laneLines[2].y[0] < 2.:
        l1 = [l for l in leads if lead_close_to_line(md.laneLines[2], l, lane_width, True)]
      elif no_lanes_c:
        # Inner bound, same reason as the left side above.
        l1 = [l for l in leads if self.AUTO_MIN_ADJACENT_TARGET_DIST_M <= abs(l.dPath) < check_lane_width]
      else:
        l1 = [l for l in leads if abs(l.dPath) < check_lane_width]
      
      self._right_traffic_count = len(l1)
      if len(l1) > 0:
        lv = [l.vLeadK for l in l1]
        min_v, max_v, mean_v = min_max_mean(lv)
        check_v = min_v if abs(min_v - mean_v) < abs(max_v - mean_v) else max_v
        if check_v > self.AUTO_TRAFFIC_MIN_SPEED and right_adjacent_lane:
          right_traffic = LANE_TRAFFIC.ONGOING
          if len(l1) > 1:
            l1.sort(key= lambda x:x.dRel)
            sep_dist = min([(ldj.dRel - ldi.dRel) / (abs(ldi.vLeadK) + 0.1) for ldi,ldj in zip(l1[:-1], l1[1:])])
        elif check_v < -self.AUTO_TRAFFIC_MIN_SPEED:
          right_traffic = LANE_TRAFFIC.ONCOMING
        else:
          check_lane_width = lane_width * self.AUTO_TRAFFIC_STOPPED_MIN_DIST_LANE_WIDTH_FACTOR
          lv = [l.vLeadK for l in rs.leadsRight if abs(l.dPath) < check_lane_width]
          if len(lv) > 0:
            right_traffic = LANE_TRAFFIC.STOPPED
    self._right_traffic_min_sep_dist.update(min(sep_dist, self.ADJACENT_TRAFFIC_SEP_DIST_NONE))
    
    if left_traffic != LANE_TRAFFIC.NONE:
      if self._left_traffic_temp != left_traffic:
        self._left_traffic_temp_t = self._t
      elif self._t - self._left_traffic_temp_t >= self.AUTO_TRAFFIC_MIN_TIME:
        self._left_traffic_last_seen_t = self._t
        self._left_traffic_last_seen = left_traffic
        self._left_traffic = left_traffic
    else:
      if (self._left_traffic_last_seen == LANE_TRAFFIC.ONCOMING \
          and self._t - self._left_traffic_last_seen_t > self.AUTO_TRAFFIC_TIMEOUT_ONCOMING) \
        or (self._left_traffic_last_seen != LANE_TRAFFIC.ONCOMING \
          and self._t - self._left_traffic_last_seen_t > self.AUTO_TRAFFIC_TIMEOUT_ONGOING):
        self._left_traffic = left_traffic
    
    self._left_traffic_temp = left_traffic
      
    if right_traffic != LANE_TRAFFIC.NONE:
      if self._right_traffic_temp != right_traffic:
        self._right_traffic_temp_t = self._t
      elif self._t - self._right_traffic_temp_t >= self.AUTO_TRAFFIC_MIN_TIME:
        self._right_traffic_last_seen_t = self._t
        self._left_traffic_last_seen = right_traffic
        self._right_traffic = right_traffic
    else:
      if (self._right_traffic_last_seen == LANE_TRAFFIC.ONCOMING \
          and self._t - self._right_traffic_last_seen_t > self.AUTO_TRAFFIC_TIMEOUT_ONCOMING) \
        or (self._right_traffic_last_seen != LANE_TRAFFIC.ONCOMING \
          and self._t - self._right_traffic_last_seen_t > self.AUTO_TRAFFIC_TIMEOUT_ONGOING):
        self._right_traffic = right_traffic
    
    self._right_traffic_temp = right_traffic
      
    return
  
  def update_lane_pos_auto(self, lane_width):
    lane_pos_auto = 0.
    timeout_override = False

    # With no lane lines the AUTO_MIN_LANELINE_PROB tests below have no geometry to work with, so
    # the leg B flag substitutes the road edge envelope, gated on the same confidence the manual leg
    # requires: a shift toward a side is allowed when the model reports that edge with confidence and
    # the near field leaves room for the car's half width plus MIN_NO_LANELINE_EDGE_CLEARANCE_M.
    # _edge_width_* is pure geometry - the model emits roadEdges even when roadEdgeStds calls them
    # noise - so ungated it commits the position toward an edge the log reports as noise.
    no_lines = self.no_laneline_mode()
    right_side_ok = self._lane_probs[2] >= self.AUTO_MIN_LANELINE_PROB \
      or (no_lines and self.edge_room_ok("right"))
    left_side_ok = self._lane_probs[1] >= self.AUTO_MIN_LANELINE_PROB \
      or (no_lines and self.edge_room_ok("left"))

    if self._left_traffic in [LANE_TRAFFIC.ONCOMING, LANE_TRAFFIC.ONGOING] \
        and self._right_traffic == LANE_TRAFFIC.NONE \
        and right_side_ok:
      lane_pos_auto = -1.
      timeout_override = True
    elif self._right_traffic in [LANE_TRAFFIC.ONCOMING, LANE_TRAFFIC.ONGOING] \
        and self._left_traffic == LANE_TRAFFIC.NONE \
        and left_side_ok:
      lane_pos_auto = 1.
      timeout_override = True
    if lane_pos_auto != 0. \
        and ((self._lat_accel_cur >= self.AUTO_MAX_CUR_LAT_ACCEL \
          and np.sign(self._lat_curvature_cur) == np.sign(lane_pos_auto)) \
        or (self._lat_accel_pred >= self.AUTO_MAX_PRED_LAT_ACCEL \
          and np.sign(self._lat_curvature_pred) == np.sign(lane_pos_auto))):
      lane_pos_auto = 0.
    
    if self._cs is not None \
        and (self._cs.leftBlinker and lane_pos_auto == -1. \
        or self._cs.rightBlinker and lane_pos_auto == 1.):
      lane_pos_auto = 0.
      timeout_override = False
    
    if lane_pos_auto != self._lane_pos_auto:
      self._lane_state_changed_last_t = self._t
      if timeout_override:
        self._lane_state_changed_last_t -= self.AUTO_LANE_STATE_MIN_TIME + 1.
    
    self._lane_pos_auto = lane_pos_auto
    return lane_pos_auto
    
  def update(self, lane_pos=0., lane_width=LANE_WIDTH_DEFAULT, auto_active=False, md=None, sm=None): # 0., 1., -1. = center, left, right
    self._t = sec_since_boot()
    self.update_op_params()
    no_lines_adjacent_zero = self.no_laneline_mode()
    if sm is not None:
      if sm.valid.get('carState', False):
        self._cs = sm['carState']
      if sm.valid.get('longitudinalPlan', False):
        self._long_plan = sm['longitudinalPlan']
      if sm.valid.get('lateralPlan', False):
        self._lat_plan = sm['lateralPlan']
    
    if md is not None:
      if self._cs is not None:
        self.update_lane_info(md, self._cs.vEgo, lane_width)
        self.update_traffic_info(sm['radarState'], lane_width, md)
        lane_depart = False
        if self._lat_plan is not None:
          right_lane_visible = self._lat_plan.rProb > 0.25
          left_lane_visible = self._lat_plan.lProb > 0.25
          l_lane_change_prob = md.meta.desirePrediction[Desire.laneChangeLeft - 1]
          r_lane_change_prob = md.meta.desirePrediction[Desire.laneChangeRight - 1]
          l_lane_close = left_lane_visible and (md.laneLines[1].y[0] > -(0.9 + self.offset))
          r_lane_close = right_lane_visible and (md.laneLines[2].y[0] < (0.9 - self.offset))
          l_lane_depart = l_lane_change_prob > LANE_DEPARTURE_THRESHOLD and l_lane_close
          r_lane_depart = r_lane_change_prob > LANE_DEPARTURE_THRESHOLD and r_lane_close
          lane_depart = l_lane_depart or r_lane_depart
          
        if abs(self._cs.steeringAngleDeg) > self.AUTO_CUTOFF_STEER_ANGLE or lane_depart:
          self._left_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1
          self._right_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1
          self._right_traffic = LANE_TRAFFIC.NONE
          self._left_traffic = LANE_TRAFFIC.NONE
        else:
          # The clears below read md.laneLines y values, which the model leaves zero filled when it
          # has no line on that side, so with no lane lines they would wipe every traffic
          # classification the radar produced (0.0 > -(0.5 + offset) is always true). Under the leg
          # B / leg C no-laneline mode the road edge and radar envelope in no_laneline_target()
          # covers the same risk instead.
          if not self.no_laneline_mode():
            if self._left_traffic == LANE_TRAFFIC.ONCOMING and \
              (md.laneLines[1].y[0] > -(0.5 + self.offset) or md.laneLines[1].y[0] < -(2.5 + self.offset)):
              self._left_traffic = LANE_TRAFFIC.NONE
            if self._right_traffic == LANE_TRAFFIC.ONCOMING and \
              (md.laneLines[2].y[0] < (0.5 + self.offset) or md.laneLines[2].y[0] > (2.5 + self.offset)):
              self._right_traffic = LANE_TRAFFIC.NONE 

        # _lane_width_mean_*_adjacent comes from the adjacent lane lines, so it is 0. whenever there
        # are no lines: same reason as the clears above, same treatment. Kept outside the if/else
        # above, where they have always run.
        if not no_lines_adjacent_zero and self._right_traffic == LANE_TRAFFIC.ONGOING and self._lane_width_mean_right_adjacent == 0.:
          self._right_traffic = LANE_TRAFFIC.NONE
          self._right_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1

        if not no_lines_adjacent_zero and self._left_traffic == LANE_TRAFFIC.ONGOING and self._lane_width_mean_left_adjacent == 0.:
          self._left_traffic = LANE_TRAFFIC.NONE
          self._left_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1

        # lProb / rProb and _max_prob_last are lane line confidence: with no lines they are all ~0,
        # which would time out traffic the radar just found. Line confidence is not the evidence for
        # a no-laneline position, the road edge envelope is.
        if not self.no_laneline_mode():
          if ((not self.AUTO_AUTO_USE_MAX_LANE_PROB and self._lat_plan.lProb < 0.02) or self._max_prob_last < 0.05) and self._left_traffic == LANE_TRAFFIC.NONE \
              and self._t - self._lane_state_changed_last_t < self.AUTO_LANE_STATE_MIN_TIME:
            self._left_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1

          if ((not self.AUTO_AUTO_USE_MAX_LANE_PROB and self._lat_plan.rProb < 0.02) or self._max_prob_last < 0.05) and self._right_traffic == LANE_TRAFFIC.NONE \
              and self._t - self._lane_state_changed_last_t < self.AUTO_LANE_STATE_MIN_TIME:
            self._right_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1
        elif md is not None and sm is not None \
            and not getattr(sm, "valid", {}).get("radarState", False) \
            and self._t - self._radar_evidence_t > self.AUTO_TRAFFIC_TIMEOUT_ONGOING:
          # An invalid radar is absent evidence. SubMaster keeps the last received tracks in sm.data
          # when a service goes invalid, so update_traffic_info keeps classifying frozen targets and
          # refreshing the traffic state from them; with no lane lines there is no geometry left to
          # clear it, so the position would be held on stale evidence indefinitely.
          self._left_traffic = LANE_TRAFFIC.NONE
          self._right_traffic = LANE_TRAFFIC.NONE
          self._left_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1
          self._right_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1
        elif md is not None and sm is not None and getattr(sm, "valid", {}).get("radarState", False):
          # The clears above are the fast release the 60 s AUTO_TRAFFIC_TIMEOUT_ONCOMING window
          # relies on: with lane lines a classification is dropped as soon as the line geometry
          # stops supporting it, so that window never has to expire. Measured: with the radar going
          # empty at frame 300, lane lines release _left_traffic and lane_pos on the very next frame,
          # while with no lines the ONCOMING state (and with it a 0.43 m position) survives the whole
          # 6 s of the test. In no-laneline mode the radar reading is therefore the release, two ways:
          # no detection on that side for AUTO_TRAFFIC_TIMEOUT_ONGOING (5 s, the window already used
          # for non-oncoming traffic), or - when the side keeps reporting vehicles that are simply not
          # adjacent-lane traffic, e.g. a far vehicle in our own lane at dPath 0.0, which is exactly
          # what keeps leadsLeft non-empty - that side failing to prove traffic for the same 5 s.
          # Time holding a state is not evidence, and a single frame of missing evidence is not proof
          # of absence either, so the second test measures _left_traffic_no_proof_t, the last frame
          # whose classification was traffic at all. Releasing on the first NONE frame was measured
          # to jump _left_traffic_last_seen_t from 14.95 s to -46.05 s in one frame, i.e. no
          # hysteresis at all, so a single radar dropout would drop a 0.43 m position instantly.
          rs = sm['radarState']
          self._radar_evidence_t = self._t
          if self._left_traffic != LANE_TRAFFIC.NONE and len(rs.leadsLeft) == 0 \
              and self._t - self._left_traffic_last_seen_t > self.AUTO_TRAFFIC_TIMEOUT_ONGOING:
            self._left_traffic = LANE_TRAFFIC.NONE
            self._left_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1

          if self._right_traffic != LANE_TRAFFIC.NONE and len(rs.leadsRight) == 0 \
              and self._t - self._right_traffic_last_seen_t > self.AUTO_TRAFFIC_TIMEOUT_ONGOING:
            self._right_traffic = LANE_TRAFFIC.NONE
            self._right_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1

          # A state inherited from lane line mode has no no-proof timestamp yet, and _t - 0. is far
          # past the window: seed it on the first no-laneline frame so entering the mode is not
          # itself treated as five seconds of missing evidence.
          if self._left_traffic != LANE_TRAFFIC.NONE and self._left_traffic_no_proof_t == 0.:
            self._left_traffic_no_proof_t = self._t
          if self._right_traffic != LANE_TRAFFIC.NONE and self._right_traffic_no_proof_t == 0.:
            self._right_traffic_no_proof_t = self._t

          if self._traffic_evaluated and self._left_traffic_temp != LANE_TRAFFIC.NONE:
            self._left_traffic_no_proof_t = self._t
          if self._traffic_evaluated and self._right_traffic_temp != LANE_TRAFFIC.NONE:
            self._right_traffic_no_proof_t = self._t

          # - that side's proof of traffic has gone stale: _left_traffic_no_proof_t is the last frame
          #   whose classification was traffic, and it only advances on frames update_traffic_info
          #   actually evaluated, so this covers a side that keeps reporting vehicles that are simply
          #   not adjacent-lane traffic (a far vehicle in our own lane at dPath 0.0, which is exactly
          #   what keeps leadsLeft non-empty) AND a classification frozen by steering beyond
          #   TRAFFIC_NEW_DETECT_STEER_CUTOFF. The debounced state is not consulted: through a
          #   sustained curve it keeps its last value, so requiring it to read NONE first would let
          #   the release never fire. Time holding a state is not evidence, and a single frame of
          #   missing evidence is not proof of absence either, hence the window (releasing on the first
          #   NONE frame was measured to jump _left_traffic_last_seen_t from 14.95 s to -46.05 s in one
          #   frame, i.e. no hysteresis, dropping a 0.43 m position instantly).
          if self._left_traffic != LANE_TRAFFIC.NONE \
              and self._t - self._left_traffic_no_proof_t > self.AUTO_TRAFFIC_TIMEOUT_ONGOING:
            self._left_traffic = LANE_TRAFFIC.NONE
            self._left_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1

          if self._right_traffic != LANE_TRAFFIC.NONE \
              and self._t - self._right_traffic_no_proof_t > self.AUTO_TRAFFIC_TIMEOUT_ONGOING:
            self._right_traffic = LANE_TRAFFIC.NONE
            self._right_traffic_last_seen_t -= self.AUTO_TRAFFIC_TIMEOUT_ONCOMING + 1

        self.update_lane_pos_auto(lane_width)
      if self._long_plan is not None:
        self._lat_accel_cur = self._long_plan.visionCurrentLateralAcceleration
        self._lat_accel_pred = self._long_plan.visionMaxPredictedLateralAcceleration
        self._lat_curvature_pred = self._long_plan.visionMaxPredictedCurvature
      if self._lat_plan is not None and len(self._lat_plan.curvatures) > 0:
        self._lat_curvature_cur = self._lat_plan.curvatures[0]
      self._auto_is_active = auto_active
    else:
      self._auto_is_active = False
      
    do_slow = self._auto_is_active # and self._lane_pos_auto != 0.
    if self._auto_is_active and self._auto_auto_lane_position_action != AUTO_AUTO_LANE_MODE.DISENGAGE:
      if self._t - self._lane_state_changed_last_t > self.AUTO_LANE_STATE_MIN_TIME:
        self.lane_pos = self._lane_pos_auto
      else:
        self.lane_pos = 0.
    elif self._auto_auto_lane_position_action == AUTO_AUTO_LANE_MODE.DISENGAGE:
      self.lane_pos = 0.
    else:
      self.lane_pos = lane_pos
    offset = self.OFFSET * self.offset_scale * self.lane_pos * lane_width * (self.AUTO_OFFSET_FACTOR if self._auto_is_active else 1.)
    
    if self._auto_is_active:
      if self._left_traffic_temp == LANE_TRAFFIC.ONCOMING:
        self.offset_max = 0.0
      else:
        self.offset_max = self.OFFSET_MAX
      if self._right_traffic_temp == LANE_TRAFFIC.ONCOMING:
        self.offset_min = 0.0
      else:
        self.offset_min = -self.OFFSET_MAX
    else:
      self.offset_min = -self.OFFSET_MAX
      self.offset_max = self.OFFSET_MAX
    
    offset = clip(offset, self.offset_min, self.offset_max)
    
    if offset > self.offset:
      self.offset = min(offset, self.offset + (self.STEP_SLOW if do_slow else self.STEP))
    elif offset < self.offset:
      self.offset = max(offset, self.offset - (self.STEP_SLOW if do_slow else self.STEP))
    return clip(self.offset, -self.OFFSET_MAX, self.OFFSET_MAX)

  def no_laneline_mode(self) -> bool:
    """True when this frame must position without relying on lane line geometry: the leg B flag
    (LP_auto_position_ignore_laneline_prob) is on and neither current lane line is confident.

    That is the condition the road edge and adjacent lane radar envelope in no_laneline_target()
    covers, so the gates that historically required line geometry (the AUTO_MIN_LANELINE_PROB tests
    in update_lane_pos_auto, and the traffic clears in update() that read md.laneLines y values,
    which are zero filled when the model has no line) are replaced by that envelope instead of
    being skipped: with the flag on and a confident edge on the side being moved toward, the
    position is allowed; with no edge information it is refused."""
    if not (self._op_params.get('LP_auto_position_ignore_laneline_prob')
            or self._op_params.get('LP_auto_auto_ignore_laneline_prob')):
      return False
    return max(self._lane_probs[1], self._lane_probs[2]) < self.AUTO_MIN_LANELINE_PROB

  def edge_room_ok(self, side: str) -> bool:
    """No-laneline stand-in for 'this side's lane line is visible'. The side is usable for a shift
    when the model reports that edge with confidence AND the closest point of the near field
    (FRONT_HORIZON_POINTS, about 1 s of the trajectory) leaves room for the car's half width plus
    MIN_NO_LANELINE_EDGE_CLEARANCE_M. Clearance is measured to the path centre, so the half width is
    part of the budget: a 0.5 m gap at the centreline leaves 0.39 m of body clearance on a 1.78 m
    Volt. side is 'left' or 'right'.

    This feeds the position SELECTION, which is re-evaluated every frame from far geometry, so it is
    debounced: a run of EDGE_CONFIRM_FRAMES agreeing frames arms a side and the same run of opposing
    frames clears it. Measured, an edge confidence alternating frame to frame yanked a taken position
    189 times in 400 frames (a sawtooth the driver feels as a weave); with the filter the position is
    simply not taken on flickering geometry. The clamp in no_laneline_target is a limit, not a
    selection, and is deliberately not debounced.
    """
    i = 0 if side == "left" else 1
    room = self._edge_width_front_left if side == "left" else self._edge_width_front_right
    ok = (self._road_edge_probs[i] >= self.AUTO_MIN_ROAD_EDGE_PROB
          and room >= self.VEHICLE_HALF_WIDTH_M + self.MIN_NO_LANELINE_EDGE_CLEARANCE_M)
    run = self._edge_ok_run_left if side == "left" else self._edge_ok_run_right
    run = int(np.clip(run + (1 if ok else -1), -self.EDGE_CONFIRM_FRAMES, self.EDGE_CONFIRM_FRAMES))
    armed = self._edge_ok_state_left if side == "left" else self._edge_ok_state_right
    if run >= self.EDGE_CONFIRM_FRAMES:
      armed = True
    elif run <= -self.EDGE_CONFIRM_FRAMES:
      armed = False
    if side == "left":
      self._edge_ok_run_left, self._edge_ok_state_left = run, armed
    else:
      self._edge_ok_run_right, self._edge_ok_state_right = run, armed
    return armed

  def road_edges_confident(self) -> bool:
    """True when the model sees both road edges with usable confidence and there is lane sized room
    to each side of the model path.

    This is the proof that replaces "both lane lines visible" wherever the traffic driven lane
    position uses that to establish we are inside a bounded lane it is safe to shift within: the
    engage and disengage tests in do_auto_enable_traffic, and, together with the per side tests in
    update_lane_pos_auto, the room an applied shift may use. Its confidence is the same road edge
    probability the plan publishes (interp of md.roadEdgeStds, lateralPlan.roadEdgeProbs at
    lateral_planner.py:445), so it cannot be true on an edge the log reports as noise.
    """
    return (min(self._road_edge_probs) >= self.AUTO_MIN_ROAD_EDGE_PROB
            and self._edge_width_mean_left > self.AUTO_MIN_ADJACENT_LANE_ROOM_M
            and self._edge_width_mean_right > self.AUTO_MIN_ADJACENT_LANE_ROOM_M)

  def no_laneline_target(self, md=None) -> float:
    """The lane position the no-laneline path should aim at this frame, 0.0 when the envelope
    refuses it. See update_no_laneline_offset for the envelope."""
    if not self._op_params.get('LP_offset_ignore_laneline_prob'):
      return 0.0

    cap = self._op_params.get('LP_offset_no_laneline_m')
    # Metres, not lane width: the commanded position only sets the direction here. Taking the
    # magnitude from self.offset too would make the shift a function of LP.lane_width, which is the
    # certainty weighted blend that collapses toward the speed fallback interp(v,[0,31],[2.5,3.5])
    # exactly when no lines are visible (measured at the LP_offset 0.11 default: 0.275 m at 0 m/s
    # growing to the 0.35 m cap by 31 m/s). LP_offset_no_laneline_m is the driver's metres knob.
    offset = float(np.sign(self.offset) * cap)
    if offset == 0.0:
      return 0.0

    # LanePosition +1 = left, and the model frame is right-positive, so the edge we approach when
    # moving left is the left one. _edge_width_min_* is the closest approach of the model path to
    # that edge over the trajectory, i.e. the room available when there are no lane lines to offset
    # from (_edge_width_mean_* is the mean of the same points and is used for the room gate).
    if self._op_params.get('LP_offset_no_laneline_needs_road_edges'):
      i = 0 if offset > 0. else 1
      std_max = self._op_params.get('LP_offset_no_laneline_edge_std_max')
      if md is not None and len(md.roadEdgeStds) > i:
        edge_prob = interp(md.roadEdgeStds[i], [0.3, max(std_max, 0.31)], [1.0, 0.0])
      else:
        edge_prob = self._road_edge_probs[i]
      # md.roadEdgeStds carries the only confidence the model publishes for an edge: ModelV2 has
      # roadEdges and roadEdgeStds, while roadEdgeProbs (cereal/log.capnp:1089) is a plan side value
      # this file computes from the stds and lateral_planner.py:445 publishes for the UI
      # (selfdrive/ui/paint.cc:728). Reading it back off md would read a field the schema does not
      # define, which pycapnp reports as capnp.UndefinedField, so the stds and the driver's
      # LP_offset_no_laneline_edge_std_max are the gate.
      clearance = self._edge_width_front_left if offset > 0. else self._edge_width_front_right
      if edge_prob <= 0.0:
        return 0.0
      # The closest point of the near field, not the mean, and the budget includes the car's half
      # width: the shift is applied to every point, and MIN_NO_LANELINE_EDGE_CLEARANCE_M alone is
      # clearance of the path centreline, not of the body.
      room = max(clearance - (self.VEHICLE_HALF_WIDTH_M + self.MIN_NO_LANELINE_EDGE_CLEARANCE_M), 0.0)
      offset = float(np.sign(offset) * min(abs(offset), room))
      if offset == 0.0:
        return 0.0

    # Never move toward a vehicle radar put in the adjacent lane. _left_traffic / _right_traffic
    # are the debounced LANE_TRAFFIC states update_traffic_info maintains; their ONCOMING and
    # STOPPED classifications come from dPath and vLeadK, so they work with no lane lines.
    if self._op_params.get('LP_offset_no_laneline_respect_radar'):
      if (self._left_traffic if offset > 0. else self._right_traffic) != LANE_TRAFFIC.NONE:
        return 0.0

    return offset

  def update_no_laneline_offset(self, md=None) -> float:
    """Ramped no-laneline lane position, applied by get_d_path weighted by 1 - d_prob and by
    apply_path_offset in full. Off by default: LP_offset_ignore_laneline_prob.

    It ramps towards no_laneline_target() at self.STEP per frame - the rate the lane position
    itself uses - because the target is not continuous: switching the flag off, losing a road edge
    or a vehicle appearing in the adjacent lane all drop it to zero, and applying that directly
    would step the planned path by the full offset in one frame. Measured: un-ramped, turning the
    flag off at the 0.50 m offset moves the path by 0.503 m in a single frame."""
    target = self.no_laneline_target(md)
    delta = target - self.no_laneline_offset
    if abs(delta) <= self.STEP:
      self.no_laneline_offset = target
    else:
      self.no_laneline_offset += self.STEP * float(np.sign(delta))
    return self.no_laneline_offset

class LanePlanner:
  def __init__(self, wide_camera=False, mass=0.):
    self.ll_t = np.zeros((TRAJECTORY_SIZE,))
    self.ll_x = np.zeros((TRAJECTORY_SIZE,))
    self.lll_y = np.zeros((TRAJECTORY_SIZE,))
    self.rll_y = np.zeros((TRAJECTORY_SIZE,))
    self.lane_width_estimate = FirstOrderFilter(LANE_WIDTH_DEFAULT, 9.95, DT_MDL)
    self.lane_width_certainty = FirstOrderFilter(1.0, 0.95, DT_MDL)
    self.lane_width = LANE_WIDTH_DEFAULT
    self.lane_offset = LaneOffset(mass)
    self.lane_dist_from_center = FirstOrderFilter(0.0, 5.0, DT_MDL)
    self.op_params = opParams(calling_function="lane planner LanePlanner")

    self.lll_prob = 0.
    self.rll_prob = 0.
    self.d_prob = 0.

    self.lll_std = 0.
    self.rll_std = 0.

    self.l_lane_change_prob = 0.
    self.r_lane_change_prob = 0.

    self.camera_offset = -CAMERA_OFFSET if wide_camera else CAMERA_OFFSET
    self.path_offset = -PATH_OFFSET if wide_camera else PATH_OFFSET

  def parse_model(self, md, lane_pos = 0., sm=None, auto_lane_pos_active=False):
    self.camera_offset = self.op_params.get('LP_camera_offset_m')  # update camera offset
    self.path_offset = self.op_params.get('LP_path_offset_m')  # update camera offset
    offset = self.lane_offset.update(lane_pos, self.lane_width, auto_active=auto_lane_pos_active, md=md, sm=sm)
    self.lane_offset.update_no_laneline_offset(md)
    if len(md.laneLines) == 4 and len(md.laneLines[0].t) == TRAJECTORY_SIZE:
      self.ll_t = (np.array(md.laneLines[1].t) + np.array(md.laneLines[2].t))/2
      # left and right ll x is the same
      self.ll_x = md.laneLines[1].x
      # only offset left and right lane lines; offsetting path does not make sense
      self.lll_y = np.array(md.laneLines[1].y) - self.camera_offset
      self.rll_y = np.array(md.laneLines[2].y) - self.camera_offset
      self.lane_dist_from_center.update((self.rll_y[0] + self.lll_y[0]) * 0.5)
      self.lll_y -= offset
      self.rll_y -= offset
      self.lll_prob = md.laneLineProbs[1]
      self.rll_prob = md.laneLineProbs[2]
      self.lll_std = md.laneLineStds[1]
      self.rll_std = md.laneLineStds[2]

    if len(md.meta.desireState):
      self.l_lane_change_prob = md.meta.desireState[log.LateralPlan.Desire.laneChangeLeft]
      self.r_lane_change_prob = md.meta.desireState[log.LateralPlan.Desire.laneChangeRight]

  def get_d_path(self, v_ego, path_t, path_xyz):
    # Reduce reliance on lanelines that are too far apart or
    # will be in a few seconds
    # Work on a copy: this function used to rewrite path_xyz in place and hand the same array
    # back, which destroyed LateralPlanner.path_xyz (the model path) after the unconditional call
    # in lateral_planner.py, so the laneless modes that select self.path_xyz received the lane
    # line path, and laneless_mode 0 (which calls this twice per frame) applied path_offset twice.
    path_xyz = np.array(path_xyz, dtype=float, copy=True)
    path_xyz[:, 1] -= self.path_offset
    l_prob, r_prob = self.lll_prob, self.rll_prob
    width_pts = self.rll_y - self.lll_y
    prob_mods = []
    for t_check in [0.0, 1.5, 3.0]:
      width_at_t = interp(t_check * (v_ego + 7), self.ll_x, width_pts)
      prob_mods.append(interp(width_at_t, [4.0, 5.0], [1.0, 0.0]))
    mod = min(prob_mods)
    l_prob *= mod
    r_prob *= mod

    # Reduce reliance on uncertain lanelines
    l_std_mod = interp(self.lll_std, [.15, .3], [1.0, 0.0])
    r_std_mod = interp(self.rll_std, [.15, .3], [1.0, 0.0])
    l_prob *= l_std_mod
    r_prob *= r_std_mod

    # Find current lanewidth
    self.lane_width_certainty.update(l_prob * r_prob)
    current_lane_width = abs(self.rll_y[0] - self.lll_y[0])
    self.lane_width_estimate.update(current_lane_width)
    speed_lane_width = interp(v_ego, [0., 31.], [2.5, 3.5])
    self.lane_width = self.lane_width_certainty.x * self.lane_width_estimate.x + \
                      (1 - self.lane_width_certainty.x) * speed_lane_width

    clipped_lane_width = min(4.0, self.lane_width)
    path_from_left_lane = self.lll_y + clipped_lane_width / 2.0
    path_from_right_lane = self.rll_y - clipped_lane_width / 2.0

    self.d_prob = l_prob + r_prob - l_prob * r_prob
    lane_path_y = (l_prob * path_from_left_lane + r_prob * path_from_right_lane) / (l_prob + r_prob + 0.0001)
    safe_idxs = np.isfinite(self.ll_t)
    if safe_idxs[0]:
      lane_path_y_interp = np.interp(path_t, self.ll_t[safe_idxs], lane_path_y[safe_idxs])
      path_xyz[:,1] = self.d_prob * lane_path_y_interp + (1.0 - self.d_prob) * path_xyz[:,1]
      # Lane positioning without lane lines (opt-in LP_offset_ignore_laneline_prob): keep the
      # commanded position shaping the path as the lane lines fade out. Fully applied below
      # LP_no_laneline_d_prob_threshold, weighted to zero as d_prob recovers, so the default
      # (LP_offset_ignore_laneline_prob = False -> no_laneline_offset = 0) is bit-identical.
      d_prob_thr = max(self.op_params.get('LP_no_laneline_d_prob_threshold'), 1e-6)
      path_xyz[:, 1] -= clip((d_prob_thr - self.d_prob) / d_prob_thr, 0.0, 1.0) * self.lane_offset.no_laneline_offset
    else:
      cloudlog.warning("Lateral mpc - NaNs in laneline times, ignoring")
    return path_xyz

  def apply_path_offset(self, path_xyz):
    """Path for the modes that ignore the lane lines entirely: the model path plus the camera
    offset (LP_path_offset_m) and, when LP_offset_ignore_laneline_prob is on, the commanded lane
    position in full (capped by LP_offset_no_laneline_m). Returns a copy; never mutates."""
    out = np.array(path_xyz, dtype=float, copy=True)
    out[:, 1] -= self.path_offset
    out[:, 1] -= self.lane_offset.no_laneline_offset
    return out
