cmake_minimum_required(VERSION 3.3)
# Headless SimITL dyno / trace runner for motor+propeller system identification

add_executable(simitl-replicator
  ${CMAKE_CURRENT_SOURCE_DIR}/main.cpp
)

target_include_directories(simitl-replicator PUBLIC
  "../../src"
  "../../extern"
  "../../lib"
  "${CMAKE_CURRENT_SOURCE_DIR}"
)

set_target_properties(simitl-replicator PROPERTIES
  BUILD_RPATH "$ORIGIN"
  INSTALL_RPATH "$ORIGIN"
)

target_compile_features(simitl-replicator PUBLIC cxx_std_17)

if (UNIX)
  target_link_libraries(simitl-replicator PUBLIC -lpthread -lrt)
endif ()

if (WIN32)
  target_link_libraries(simitl-replicator PUBLIC user32 kernel32)
endif ()

target_link_libraries(simitl-replicator PUBLIC
  fmt-header-only
  SimITL
  sitl
)
