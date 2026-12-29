cmake_minimum_required(VERSION 3.3)
project(SimITL)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(GEN_COVERAGE "Generate coverage profile" OFF)

if (WIN32)
  message("-- Win32 --")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wa,-mbig-obj")
  set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -static-libgcc -static-libstdc++")
endif ()

if (GEN_COVERAGE)
  message("Building with coverage")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -O0 -fprofile-arcs -ftest-coverage")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -g -O0 -fprofile-arcs -ftest-coverage")
endif ()

set(CMAKE_SIZEOF_VOID_P 8)  # Enforces 64-bit pointer size
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2")  # -g -O0

# Strict stdio format warnings for repo-owned targets (keeps third-party code noise-free).
set(SIMITL_FORMAT_WARNING_FLAGS -Wformat=2 -Wformat-security -Wformat-signedness)
if (CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  list(APPEND SIMITL_FORMAT_WARNING_FLAGS -Wformat-overflow=2 -Wformat-truncation=2)
endif ()

# sitl lib 
#  used by the SimITL executable which contains the betaflight sitl target and extensions
add_subdirectory(extern/)

# SimITL executable
add_subdirectory(src/)

# SimITL-Tester
# enables testing of a SimITL process without a gameclient
add_subdirectory(tools/simitl-tester)

# SimITL-playback
# enables playback of ghosts from pr0p
add_subdirectory(tools/simitl-playback)

# SimITL-replicator
# headless dyno / trace runner for motor+propeller system identification
add_subdirectory(tools/replicator)

install(TARGETS simitl-replicator simitl-playback simitl-tester SimITL sitl
        RUNTIME DESTINATION bin           COMPONENT Runtime
        LIBRARY DESTINATION bin           COMPONENT Runtime
        ARCHIVE DESTINATION lib/simitl    COMPONENT Development)