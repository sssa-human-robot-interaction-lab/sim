#ifndef SIM_OPTIONS_H
#define SIM_OPTIONS_H

#ifndef SIM_THREADS
  // Number of simulation threads
  #define SIM_THREADS 0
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

#ifndef IK_ASYNC
  // If multiple kinematic chains are present, solve the IK problems asynchronously
  #define IK_ASYNC 1
#endif

#ifndef ENABLE_CONTACT_REPORT
  // Enable contact visualization
  #define ENABLE_CONTACT_REPORT 1
#endif

#ifndef SHOW_MILD_CONTACTS
  // Show mild contacts (no compentration but offset violated) in the visualization
  #define SHOW_MILD_CONTACTS 0
#endif

#ifndef GRIPPER_VISUAL
  // @brief Use the viusalization meshes of the gripper for collision detection.
  // Requires USE_CUDA to directly use the triangle meshes for collision detection.
  // Otherwise, the meshes are converted to convex hulls.
  #define GRIPPER_VISUAL 0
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
