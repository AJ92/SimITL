cmake_minimum_required(VERSION 3.3)

set(SOURCE_FILES
  ${CMAKE_CURRENT_SOURCE_DIR}/util/SimplexNoise.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/sim/bf.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/sim/physics.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/sim/sim.cpp
)

# SimInTheLoop shared library
add_library(
  SimITL   SHARED
  main.cpp
  ${SOURCE_FILES}
)

if (WIN32)
  set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -T${CMAKE_SOURCE_DIR}/extern/bf_platform/link/sitl_win.ld")
elseif (NOT APPLE)
  set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -T${CMAKE_SOURCE_DIR}/extern/betaflight/src/platform/SIMULATOR/link/sitl.ld")
endif()

target_include_directories(SimITL PUBLIC
  "./"
  "../extern"
  "../lib"
)

target_compile_features(SimITL PUBLIC cxx_std_17)

# Pass all PG_REGISTER* objects directly to the linker so KEEP(*(.pg_registry))
# retains every registered PG on both ELF and Windows PE/COFF, while linking
# the rest of libsitl.a normally so unused upstream objects stay excluded.
target_sources(SimITL PRIVATE $<TARGET_OBJECTS:sitl_pg>)

target_link_libraries(SimITL
  PRIVATE sitl             # bf sitl + platform bridge
  PUBLIC  simitlsharedmem  # shared mem for game client communication
)

if (UNIX)
  target_link_libraries(SimITL PUBLIC -lpthread)
endif (UNIX)

if (WIN32)
  target_link_libraries(SimITL PUBLIC wsock32 ws2_32)
endif (WIN32)

# Build-time guard (native builds): verify every Betaflight CLI valueTable[]
# entry resolves via pgFind() inside the built SimITL shared library.
if (NOT CMAKE_CROSSCOMPILING)
  add_executable(simitl-verify-pg EXCLUDE_FROM_ALL verify_pg.c)
  target_link_libraries(simitl-verify-pg PRIVATE SimITL)
  set_target_properties(simitl-verify-pg PROPERTIES
    BUILD_RPATH "$ORIGIN"
  )
  add_custom_target(simitl-pg-check ALL
    COMMAND $<TARGET_FILE:simitl-verify-pg>
    DEPENDS SimITL simitl-verify-pg
    COMMENT "Verifying CLI settings against .pg_registry"
    VERBATIM
  )
endif()
