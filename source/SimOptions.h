#ifndef SIM_OPTIONS_H
#define SIM_OPTIONS_H

#ifndef SIM_THREADS
  // Number of simulation threads
  #define SIM_THREADS 0
#endif

#ifndef USE_PABP
  // Use parallel collision detection
  #define USE_PABP 1
#endif

#ifndef CONTACT_REST_OFFSET
  // Half of the minimum allowed distance between collision shapes
  #define CONTACT_REST_OFFSET 0.004
#endif

#ifndef SUBSTEPS
  // Simulation substeps per prediction step
  #define SUBSTEPS 5
#endif

#ifndef USE_CUDA
  // Use the GPU for collision detection
  #define USE_CUDA 0
#endif

#ifndef OCP
  // Solve optimal control problem to derive joint accelerations
  #define OCP 1
#endif

#ifndef OCP_ASYNC
  // Use asynchronous optimization
  #define OCP_ASYNC 1
#endif

#ifndef MANIPULATOR_CONVEX
  // Generate convex hulls for collision detection of manipulator links
  #define MANIPULATOR_CONVEX 1
#endif

#ifndef GRIPPER_VISUAL
  // Use the viusalization meshes of the gripper for collision detection
  #define GRIPPER_VISUAL 0
#endif

#ifndef GRIPPER_CONVEX
  // Use the convex hulls of the gripper visualization meshes for collision detection
  #define GRIPPER_CONVEX 1
#endif

#ifndef DYNAMIC_ACTORS
  // Allow runtime insertion of dynamic objects
  #define DYNAMIC_ACTORS 0
#endif

#endif // SIM_OPTIONS_H
