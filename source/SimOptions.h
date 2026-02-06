#ifndef SIM_OPTIONS_H
#define SIM_OPTIONS_H

#ifndef SIM_THREADS
  // @brief Number of simulation threads
  #define SIM_THREADS 0
#endif

#ifndef USE_POSE_DELTA
  // @brief Use pose deltas to control the robot
  #define USE_POSE_DELTA 0
#endif

#ifndef USE_PCM
  // @brief Use the Persistent Contact Manifold for collision detection (slower but more accurate, use for detailed contact handling)
  #define USE_PCM 0
#endif

#ifndef USE_CUDA
  // @brief Use the GPU for collision detection (in practice, mandatory if USE_PCM is enabled and triangle meshes are used)
  #define USE_CUDA 0
#endif

#ifndef USE_PVD
  // @brief Use the PhysX Visual Debugger for debugging
  #define USE_PVD 0
#endif

#ifndef PVD_HOST
  // @brief Host for the PVD
  #define PVD_HOST "127.0.0.1"
#endif

#ifndef OMNI_PVD
  // @brief Use the Omni PVD for debugging
  #define OMNI_PVD 0
#endif

#ifndef USE_GSL
  // @brief Use the GNU Scientific Library for pseudo-inverse computation in place of Eigen (faster)
  #define USE_GSL 1
#endif

#ifndef OCP
  // @brief Solve optimal control problem (receding horizon) to derive joint accelerations
  #define OCP 1
#endif

#ifndef JERK_OCP
  // @brief Use jerk minimization in the optimal control problem (acceleration minimization otherwise)
  #define JERK_OCP 0
#endif

#ifndef NULL_SPACE
  // @brief Use null space home posture attractor
  #define NULL_SPACE 1
#endif

#ifndef IK_ASYNC
  // @brief If multiple kinematic chains are present, solve the IK problems asynchronously
  #define IK_ASYNC 0
#endif

#ifndef ENABLE_CONTACT_REPORT
  // @brief Enable contact visualization
  #define ENABLE_CONTACT_REPORT 0
#endif

#ifndef SHOW_MILD_CONTACTS
  // @brief Show mild contacts (no compentration but offset violated) in the visualization
  #define SHOW_MILD_CONTACTS 1
#endif

#ifndef TF_SUBGROUPS
  // @brief Update gripper configuration by looking at the ROS TF tree
  #define TF_SUBGROUPS 0
#endif

#ifndef GRIPPER_VISUAL
  // @brief Use the viusalization meshes of the gripper for collision detection.
  // Requires USE_CUDA to directly use the triangle meshes for collision detection.
  // Otherwise, the meshes are converted to convex hulls.
  #define GRIPPER_VISUAL 1
#endif

#ifndef GRIPPER_CONVEX
  // @brief Keep the convex hulls of the triangle meshes of the gripper for collision detection,
  //  even if USE_CUDA is enabled.
  #define GRIPPER_CONVEX 0
#endif

#ifndef DYNAMIC_ACTORS
  // @brief Allow runtime insertion of dynamic objects, treated as static objects otherwise. Requires USE_CUDA.
  #define DYNAMIC_ACTORS 1 * USE_CUDA
#endif

#ifndef COLLISION_INFO
  // @brief Print collision information via ROS topic
  #define COLLISION_INFO 0
#warning "Collision info causes race conditions in the ROS topic (to fix)"
#endif

#ifndef COUT_COLLISION_INFO
  // @brief Print collision information also via cout
  #define COUT_COLLISION_INFO 0
#endif

#ifndef CONTACT_INFO
  // @brief Print contact information via ROS topic
  #define CONTACT_INFO 0
#endif

#ifndef SDF
  // @brief Use signed distance fields for collision detection (faster but less accurate, typically not recommended)
  #define SDF 0
#endif

#ifndef SDF_SPACING
  // @brief Spacing of the signed distance field
  #define SDF_SPACING 0.01f
#endif

#ifndef HIGH_RES_SDF_SPACING
  // @brief Spacing of the signed distance field for high resolution meshes (grippers, mesh actors, etc.)
  #define HIGH_RES_SDF_SPACING 0.001f
#endif

#ifndef SAFETY_POS_MARGIN
  // @brief Safety margin on the joint position limits (0.95 means 95% of the joint range is used for the simulation)
  #define SAFETY_POS_MARGIN 1.f
#endif

#ifndef SAFETY_VEL_TOLERANCE
  // @brief Tolerance on the joint velocity limits (0.05 means only 95% of the joint velocity range is used for the simulation, but the reduced range cannot be exceeded by more than 5%)
  #define SAFETY_VEL_TOLERANCE 0.05f
#endif

#ifndef DYNAMIC_CONTACT_THRESHOLD
  // @brief Dynamically change the contact threshold via ROS topic
  #define DYNAMIC_CONTACT_THRESHOLD 1
#endif

#ifndef SYNC_HW_VELOCITIES
  // @brief Update articulation velocities
  #define SYNC_HW_VELOCITIES 0
#endif

#ifndef CLAMP_VELOCITY
  // @brief Clamp the joint velocity to the joint velocity limits in the optimal control problem
  #define CLAMP_VELOCITY 1
#endif

#ifndef DYNAMIC_OBSTACLES
  // @brief Treat dynamic obstacles as static obstacles (i.e., without velocity but with updated pose) for collision detection
  #define DYNAMIC_OBSTACLES 1
#endif

#ifndef OBSTACLE_RADIUS
  // @brief Radius of the refreshable obstacles (spheres) in the simulation
  #define OBSTACLE_RADIUS 0.05f
#endif

#ifndef THROW_RADIUS
  // @brief Radius of the thrown objects (spheres) in the simulation
  #define THROW_RADIUS 0.05f
#endif

#ifndef CONTACT_RADIUS
  // @brief Radius of markers for contact visualization in RViz
  #define CONTACT_RADIUS 0.005f
#endif

#ifndef STEP_CALLBACK_INTERNAL
  // @brief Enable a callback function that populates a simulation trajectory with the joint states at each simulation step (designed for the python API)
  #define STEP_CALLBACK_INTERNAL 1
#endif

#endif // SIM_OPTIONS_H
