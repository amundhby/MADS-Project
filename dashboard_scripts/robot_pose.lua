-- robot_pose.lua
-- Builds three poses {x, y, z, qw, qx, qy, qz} for the Dashboard's 3D view:
--   ref_pose    <- ego_state     (theoretical reference)
--   filt_pose   <- ego_state_47  (our filtered + fused estimate)
--   htc_pose    <- htc           (HTC tracker, ground truth)
-- Plot ~robot_pose/ref_pose, ~robot_pose/filt_pose and ~robot_pose/htc_pose
-- in the same 3D trajectory view.

topics = {"ego_state", "ego_state_47", "htc"}

-- true  = put everything in the z = 0 plane (easier to compare the 2D paths)
-- false = use the tracker's real height
local FLAT = true

----------------------------------------------------------------- helpers --

-- Heading (yaw, RADIANS) around z -> quaternion w, x, y, z
local function yaw_to_quat(yaw)
  return math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)
end

-- Read element (i, j) of a 3x3 matrix, 1-based.
-- Works both for nested arrays {{..},{..},{..}} and flat arrays {9 values}.
local function el(R, i, j)
  if type(R[1]) == "table" then return R[i][j] end
  return R[(i - 1) * 3 + j]        -- row-major flat
end

-- 3x3 rotation matrix -> quaternion w, x, y, z (standard, numerically safe)
local function mat_to_quat(R)
  local m00, m01, m02 = el(R,1,1), el(R,1,2), el(R,1,3)
  local m10, m11, m12 = el(R,2,1), el(R,2,2), el(R,2,3)
  local m20, m21, m22 = el(R,3,1), el(R,3,2), el(R,3,3)
  local tr = m00 + m11 + m22
  local w, x, y, z
  if tr > 0 then
    local s = math.sqrt(tr + 1) * 2
    w = 0.25 * s
    x = (m21 - m12) / s
    y = (m02 - m20) / s
    z = (m10 - m01) / s
  elseif m00 > m11 and m00 > m22 then
    local s = math.sqrt(1 + m00 - m11 - m22) * 2
    w = (m21 - m12) / s
    x = 0.25 * s
    y = (m01 + m10) / s
    z = (m02 + m20) / s
  elseif m11 > m22 then
    local s = math.sqrt(1 + m11 - m00 - m22) * 2
    w = (m02 - m20) / s
    x = (m01 + m10) / s
    y = 0.25 * s
    z = (m12 + m21) / s
  else
    local s = math.sqrt(1 + m22 - m00 - m11) * 2
    w = (m10 - m01) / s
    x = (m02 + m20) / s
    y = (m12 + m21) / s
    z = 0.25 * s
  end
  return w, x, y, z
end

------------------------------------------------------------------- main --

function process(topic, m)

  -- Reference: ego_state -> ego_state -> x, y, theta
  if topic == "ego_state" and m.ego_state then
    local s = m.ego_state
    if not (s.x and s.y and s.theta) then return nil end
    local qw, qx, qy, qz = yaw_to_quat(s.theta)
    return { ref_pose = {s.x, s.y, 0, qw, qx, qy, qz},
             ref_yaw_deg = math.deg(s.theta) }
  end

  -- Our estimate: ego_state_47 -> filter -> x_F, y_F, attitude_F
  if topic == "ego_state_47" and m.filter then
    local f = m.filter
    if not (f.x_F and f.y_F and f.attitude_F) then return nil end
    local qw, qx, qy, qz = yaw_to_quat(f.attitude_F)
    return { filt_pose = {f.x_F, f.y_F, 0, qw, qx, qy, qz},
             filt_yaw_deg = math.deg(f.attitude_F) }
  end

  -- Tracker: htc -> Htracker -> pose -> position[1..3], R (3x3)
  if topic == "htc" and m.Htracker and m.Htracker.pose then
    local p = m.Htracker.pose
    if not (p.position and p.R) then return nil end
    local qw, qx, qy, qz = mat_to_quat(p.R)
    local z = FLAT and 0 or p.position[3]
    return { htc_pose = {p.position[1], p.position[2], z, qw, qx, qy, qz} }
  end

  return nil
end
