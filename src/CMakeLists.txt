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
  # Bind internal function calls directly inside libSimITL.so to avoid PLT overhead while keeping symbols exported.
  set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -T${CMAKE_SOURCE_DIR}/extern/betaflight/src/platform/SIMULATOR/link/sitl.ld -Wl,--no-undefined -Wl,-Bsymbolic-functions")
endif()

target_include_directories(SimITL PUBLIC
  "./"
  "../extern"
)

target_compile_features(SimITL PUBLIC cxx_std_17)
# Avoid libm errno overhead on 8 kHz math calls while keeping strict IEEE-754 behavior, and check stdio formats.
target_compile_options(SimITL PRIVATE -fno-math-errno ${SIMITL_FORMAT_WARNING_FLAGS})

# Whole-archive sitl privately so KEEP(*(.pg_registry)) retains every compiled
# PG entry on both Linux and Windows without propagating into tool executables.
if (CMAKE_VERSION VERSION_GREATER_EQUAL "3.24")
  target_link_libraries(SimITL PRIVATE $<LINK_LIBRARY:WHOLE_ARCHIVE,sitl>)
else()
  target_link_libraries(SimITL PRIVATE -Wl,--whole-archive sitl -Wl,--no-whole-archive)
endif()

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
  target_compile_options(simitl-verify-pg PRIVATE ${SIMITL_FORMAT_WARNING_FLAGS})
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
