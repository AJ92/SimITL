# External dependencies

add_subdirectory(fmt EXCLUDE_FROM_ALL)

set(LWS_WITH_MINIMAL_EXAMPLES OFF CACHE BOOL "disable minimal examples" FORCE)
set(LWS_WITHOUT_TESTAPPS ON CACHE BOOL "Don't build the libwebsocket-test-apps" FORCE)
set(LWS_WITHOUT_TEST_SERVER ON CACHE BOOL "Don't build the test server" FORCE)
set(LWS_WITHOUT_TEST_SERVER_EXTPOLL ON CACHE BOOL "Don't build the test server version that uses external poll" FORCE)
set(LWS_WITHOUT_TEST_PING ON CACHE BOOL "Don't build the ping test application" FORCE)
set(LWS_WITHOUT_TEST_CLIENT ON CACHE BOOL "Don't build the client test application" FORCE)
set(LWS_WITH_SSL OFF CACHE BOOL "disable ssl" FORCE)
set(LWS_WITH_SHARED OFF CACHE BOOL "Build the shared version of the library" FORCE)
add_subdirectory(libwebsockets)

# Automatically collect upstream Betaflight sources from mk/source.mk + SITL target.mk
include("${CMAKE_SOURCE_DIR}/cmake/BetaflightSources.cmake")

set(BF_EXCLUDES
    main.c
    drivers/serial_tcp.c
    io/displayport_max7456.c
)

# On Windows/MinGW, libc already provides isalnum/tolower/strcasecmp;
# platform_sim.c supplies strcasestr and strsep instead of overriding string_light.c.
if(WIN32)
    list(APPEND BF_EXCLUDES common/string_light.c)
endif()

bf_collect_sources(
    "${CMAKE_CURRENT_SOURCE_DIR}/betaflight"
    BETAFLIGHT_UPSTREAM_SOURCES
    PG_OUT_VAR BETAFLIGHT_PG_SOURCES
    EXCLUDES ${BF_EXCLUDES}
)

set(BF_PLATFORM_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/bf_platform/platform_sim.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bf_platform/adc_sim.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bf_platform/displayport_sim.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bf_platform/dshot_sim.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bf_platform/serial_ws.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bf_platform/bf_bridge.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bf_bridge.h"
)

# Shared compile configuration for Betaflight C units (kept private to extern/)
add_library(sitl_compile_opts INTERFACE)
target_compile_features(sitl_compile_opts INTERFACE c_std_11)
target_compile_definitions(sitl_compile_opts INTERFACE
    SITL
    SIMULATOR
    SIMULATOR_BUILD=1
    HOSTED_BUILD
    _GNU_SOURCE
    __TARGET__="SimITL"
    __REVISION__="1"
    __FORKNAME__="betaflight"
    __MCU_NAME__="SIMULATOR"
    HSE_VALUE=8000000
    FLASH_SIZE=2048
)

# Include order enforces the no-core-shadowing boundary:
# - Only bf_platform/target provides target.h (which wraps upstream SITL/target.h)
# - All core Betaflight headers come directly from extern/betaflight/src/main
# - Platform headers come directly from extern/betaflight/src/platform/SIMULATOR
target_include_directories(sitl_compile_opts INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/bf_platform/target"
    "${CMAKE_CURRENT_SOURCE_DIR}/betaflight/src/main"
    "${CMAKE_CURRENT_SOURCE_DIR}/betaflight/src/platform/SIMULATOR"
    "${CMAKE_CURRENT_SOURCE_DIR}/betaflight/src/platform/SIMULATOR/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/bf_platform"
    "${CMAKE_CURRENT_SOURCE_DIR}/libwebsockets/include"
)

# Compile all PG_REGISTER* translation units once as an OBJECT library so
# SimITL can link them directly (preventing static-archive stripping of
# .pg_registry entries on both ELF and Windows PE/COFF) while libsitl.a
# remains a complete standalone archive.
add_library(sitl_pg OBJECT ${BETAFLIGHT_PG_SOURCES})
target_link_libraries(sitl_pg PRIVATE sitl_compile_opts)
set_property(TARGET sitl_pg PROPERTY POSITION_INDEPENDENT_CODE ON)

add_library(
    sitl
    STATIC
    # SHARED won't work as PG linker section symbols must live in the final binary
    ${BETAFLIGHT_UPSTREAM_SOURCES}
    ${BF_PLATFORM_SOURCES}
    $<TARGET_OBJECTS:sitl_pg>
)
target_link_libraries(sitl PRIVATE sitl_compile_opts)

# Consumers of sitl (SimITL / tools) only see extern/ (bf_bridge.h), never BF internals
target_include_directories(sitl PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}"
)

set_property(TARGET sitl PROPERTY POSITION_INDEPENDENT_CODE ON)
set_property(TARGET websockets PROPERTY POSITION_INDEPENDENT_CODE ON)

target_link_libraries(sitl PUBLIC fmt-header-only)
target_link_libraries(sitl PRIVATE websockets)
