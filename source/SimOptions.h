#ifndef SIM_OPTIONS_H
#define SIM_OPTIONS_H

#ifndef SIM_THREADS
  // Number of simulation threads
  #define SIM_THREADS 0
#endif

#ifndef CONTACT_REST_OFFSET
  // Half of the minimum allowed distance between collision shapes
  #define CONTACT_REST_OFFSET 0.001f
#endif

#ifndef SUBSTEPS
  // Simulation substeps per prediction step
  #define SUBSTEPS 5
#endif

#ifndef USE_CUDA
  // Use the GPU for collision detection
  #define USE_CUDA 1
#endif

#ifndef OCP
  // Solve optimal control problem to derive joint accelerations
  #define OCP 1
#endif

#ifndef OCP_ASYNC
  // Use asynchronous optimization
  #define OCP_ASYNC 1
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
  // @brief Allow runtime insertion of dynamic objects, treated as static objects otherwise
  // In both cases, USE_CUDA is required to use the triangle meshes for collision detection.
  #define DYNAMIC_ACTORS 0
#endif

#ifndef COLLISION_INFO
  // @brief Print collision information via ROS topic
  #define COLLISION_INFO 0
#endif

#endif // SIM_OPTIONS_H
