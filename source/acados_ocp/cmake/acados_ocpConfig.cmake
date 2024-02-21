set(acados_ocp_INCLUDE_DIRS 
  ${CMAKE_CURRENT_LIST_DIR}/../include
  $ENV{ACADOS_SOURCE_DIR}/include
  $ENV{ACADOS_SOURCE_DIR}/include/blasfeo/include
  $ENV{ACADOS_SOURCE_DIR}/include/hpipm/include
  ${CMAKE_CURRENT_LIST_DIR}/../c_generated_code
)

file(GLOB C_LIBS ${CMAKE_CURRENT_LIST_DIR}/../c_generated_code/*.so)

set(acados_ocp_LIBRARIES 
  $ENV{ACADOS_SOURCE_DIR}/lib/libacados.so
  $ENV{ACADOS_SOURCE_DIR}/lib/libhpipm.so
  $ENV{ACADOS_SOURCE_DIR}/lib/libblasfeo.so
  -lm
  -ldl
  -lpthread  
  ${C_LIBS}
)
