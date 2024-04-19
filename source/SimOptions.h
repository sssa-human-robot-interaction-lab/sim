#ifndef SIM_OPTIONS_H
#define SIM_OPTIONS_H

// Half of the minimum allowed distance between collision shapes
#ifndef CONTACT_REST_OFFSET
  #define CONTACT_REST_OFFSET 0.004f
#endif

// Simulation substeps per prediction step
#ifndef SUBSTEPS
  #define SUBSTEPS 5.f
#endif

// Use the GPU for collision detection
#ifndef USE_CUDA
  #define USE_CUDA 0
#endif

// Solve optimal control problem to derive joint accelerations
#ifndef OCP
  #define OCP 1
#endif

// Solve one OCP per joint
#ifndef JOINT_OCP
  #define JOINT_OCP 1
#endif

// Use the viusalization meshes of the gripper for collision detection
#ifndef GRIPPER_VISUAL
  #define GRIPPER_VISUAL 1
#endif

// Use the convex hulls of the gripper visualization meshes for collision detection
#ifndef GRIPPER_CONVEX
  #define GRIPPER_CONVEX 1
#endif

// Allow runtime insertion of dynamic objects
#ifndef DYNAMIC_ACTORS
  #define DYNAMIC_ACTORS 0
#endif

#endif // SIM_OPTIONS_H