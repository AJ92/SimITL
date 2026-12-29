cmake_minimum_required(VERSION 3.3)
# Test tool to instrument SimITL process without a game client

set(SOURCE_FILES
  ${CMAKE_CURRENT_SOURCE_DIR}/main.cpp
)

# SimInTheLoop executable
add_executable(simitl-tester
  ${SOURCE_FILES}
)

target_include_directories(simitl-tester PUBLIC 
  "../../src"
  "../../extern"
)

set_target_properties(simitl-tester PROPERTIES
  BUILD_RPATH "$ORIGIN"
  INSTALL_RPATH "$ORIGIN"
)

target_compile_features(simitl-tester PUBLIC cxx_std_17)
target_compile_options(simitl-tester PRIVATE ${SIMITL_FORMAT_WARNING_FLAGS})

if (UNIX)
  target_link_libraries(simitl-tester PUBLIC -lpthread -lrt)
endif (UNIX)


if (WIN32)
  target_link_libraries(simitl-tester PUBLIC user32 kernel32)
endif (WIN32)

target_link_libraries(simitl-tester PUBLIC 
  SimITL
  sitl
)

