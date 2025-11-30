import os
import pinocchio as pin
from pinocchio import casadi as cpin
import casadi as ca

# =====================================================================
# 1) Load URDF model from a relative path
# =====================================================================

# Directory containing this Python script
current_dir = os.path.dirname(__file__)
# URDF file stored inside a "urdf" subfolder next to this script
urdf_path = os.path.join(current_dir, "urdf", "iiwa14.urdf")

# Load robot model
model = pin.buildModelFromUrdf(urdf_path)
data  = model.createData()
print("URDF loaded. nq:", model.nq, "nv:", model.nv)

# Create symbolic CasADi version of the model
cmodel = cpin.Model(model)
cdata  = cmodel.createData()

nq = cmodel.nq     # number of generalized coordinates
nv = cmodel.nv     # number of generalized velocities

# =====================================================================
# 2) Define symbolic states (q, v)
# =====================================================================

# Joint position vector q (symbolic)
q = ca.SX.sym("q", nq)

# Joint velocity vector v (symbolic)
v = ca.SX.sym("v", nv)

# =====================================================================
# 3) Mass matrix M(q)
# =====================================================================

# Compute symbolic composite rigid-body mass matrix
M = cpin.crba(cmodel, cdata, q)

# Enforce perfect symmetry: useful for numerical stability
M = 0.5 * (M + M.T)

# Convert to a CasADi function
KukaDynamicM_fun = ca.Function("KukaDynamicM", [q], [M])

# =====================================================================
# 4) Nonlinear dynamics bias term h(q,v)
#    Includes Coriolis + centrifugal + gravity terms
#    Computed using RNEA with zero acceleration
# =====================================================================

a0 = ca.SX.zeros(nv, 1)               # zero joint accelerations
h  = cpin.rnea(cmodel, cdata, q, v, a0)

KukaDynamicH_fun = ca.Function("KukaDynamicH", [q, v], [h])

# =====================================================================
# 4.1) Add joint friction model: tau_fric(v) = Fv * v + Fs * sign(v)
#      (element-wise, viscous + Coulomb)
# =====================================================================

# Identified viscous friction Fv and Coulomb friction Fs for joints 1..7
# From your iiwa14_physical_params block
Fv_vec = ca.DM([0.24150, 0.37328, 0.11025, 0.10000, 0.10000, 0.12484, 0.10000])
Fs_vec = ca.DM([0.31909, 0.18130, 0.07302, 0.17671, 0.03463, 0.13391, 0.08710])

# Element-wise: tau_fric = Fv .* v + Fs .* sign(v)
tau_fric = Fv_vec * v + Fs_vec * ca.sign(v)

# Friction-only torque function
KukaFriction_fun = ca.Function("KukaFriction", [v], [tau_fric])

# Nonlinear term including friction:
#   h_fric(q, v) = h(q, v) + tau_fric(v)
h_fric = h + tau_fric

KukaDynamicH_fric_fun = ca.Function("KukaDynamicH_fric", [q, v], [h_fric])

# =====================================================================
# 5) Forward kinematics for ALL robot frames
#    Output: stacked vector of poses for each frame
# =====================================================================

# Compute forward kinematics
cpin.forwardKinematics(cmodel, cdata, q)
cpin.updateFramePlacements(cmodel, cdata)

frame_poses = []

# Loop through *every* frame in the model
for frame_id, frame in enumerate(cmodel.frames):

    oMi = cdata.oMf[frame_id]   # world placement of the frame

    p_i = oMi.translation       # position (3×1)
    R_i = oMi.rotation          # rotation matrix (3×3)

    # Pose vector = [p; vec(R)] → 12×1
    pose_i = ca.vertcat(p_i, ca.reshape(R_i, 9, 1))
    frame_poses.append(pose_i)

# Stack all poses into one long vector
FK_all = ca.vertcat(*frame_poses)

KukaFK_fun = ca.Function("KukaFK", [q], [FK_all])

# =====================================================================
# 6) Jacobian for the end-effector "iiwa_link_7"
#    6×7 Jacobian, expressed in LOCAL_WORLD_ALIGNED coordinates
# =====================================================================

ee_frame_name = "iiwa_link_7"
ee_id = cmodel.getFrameId(ee_frame_name)
print("EE frame", ee_frame_name, "has frame index:", ee_id)

# Compute Jacobian (angular + linear velocity)
J6 = cpin.computeFrameJacobian(
    cmodel, cdata, q, ee_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
)

KukaJacobian_fun = ca.Function("KukaJacobian", [q], [J6])

# =====================================================================
# 7) End-effector pose (position + rotation matrix)
# =====================================================================

# Forward kinematics for given q
cpin.forwardKinematics(cmodel, cdata, q)
cpin.updateFramePlacement(cmodel, cdata, ee_id)

oMf = cdata.oMf[ee_id]          # world placement of end-effector

p_ee = oMf.translation          # position (3×1)
R_ee = oMf.rotation             # rotation matrix (3×3)

pose_vec = ca.vertcat(p_ee, ca.reshape(R_ee, 9, 1))

KukaPose_fun = ca.Function("KukaPose", [q], [pose_vec])

# =====================================================================
# 8) Generate C-code with MEX interface
# =====================================================================

print("Generating MEX C code...")

KukaDynamicM_fun.generate("KukaDynamicM.c", {"mex": True})
KukaDynamicH_fun.generate("KukaDynamicH.c", {"mex": True})
KukaDynamicH_fric_fun.generate("KukaDynamicH_fric.c", {"mex": True})
KukaFriction_fun.generate("KukaFriction.c", {"mex": True})
KukaFK_fun.generate("KukaFK.c", {"mex": True})
KukaJacobian_fun.generate("KukaJacobian.c", {"mex": True})
KukaPose_fun.generate("KukaPose.c", {"mex": True})

print("✔ Generated:")
print("  KukaDynamicM.c")
print("  KukaDynamicH.c")
print("  KukaDynamicH_fric.c  (h + friction)")
print("  KukaFriction.c       (tau_fric)")
print("  KukaFK.c")
print("  KukaJacobian.c")
print("  KukaPose.c")
