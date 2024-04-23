#ifndef SIM_OPTIONS_H
#define SIM_OPTIONS_H

// Number of simulation threads
#ifndef SIM_THREADS
  #define SIM_THREADS 0
#endif

// Use parallel collision detection
#ifndef USE_PABP
  #define USE_PABP 1
#endif

// Half of the minimum allowed distance between collision shapes
#ifndef CONTACT_REST_OFFSET
  #define CONTACT_REST_OFFSET 0.004
#endif

// Simulation substeps per prediction step
#ifndef SUBSTEPS
  #define SUBSTEPS 5
#endif

// Use the GPU for collision detection
#ifndef USE_CUDA
  #define USE_CUDA 0
#endif

// Solve optimal control problem to derive joint accelerations
#ifndef OCP
  #define OCP 1
#endif

// Use asynchronous optimization
#ifndef OCP_ASYNC
  #define OCP_ASYNC 1
#endif

// Generate convex hulls for collision detection of manipulator links
#ifndef MANIPULATOR_CONVEX
  #define MANIPULATOR_CONVEX 1
#endif

// Use the viusalization meshes of the gripper for collision detection
#ifndef GRIPPER_VISUAL
  #define GRIPPER_VISUAL 0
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
