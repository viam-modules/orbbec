cmake_minimum_required(VERSION 3.10)
project(orbbec)

set(CMAKE_PROJECT_VERSION 0.0.1)
project(viam-orbbec
    DESCRIPTION "Viam module for orbbec cameras"
    HOMEPAGE_URL https://github.com/viam-modules/orbbec
    LANGUAGES CXX
)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/src/cmake")

# - `VIAM_ORBBEC_CLANG_TIDY`
#
# This causes the module to run clang-tidy with the options specified in
# the .clang-tidy file.
#
option(VIAM_ORBBEC_CLANG_TIDY "Run the clang-tidy linter" OFF)

# Here we set the rpath to accomodate the deployment case, a directory containing
# ├── bin
# │   └── orbbec-module
# ├── lib
#     └── <runtime dependencies>
# On Windows the directory structure is flat
if (APPLE)
    list(PREPEND CMAKE_INSTALL_RPATH "@loader_path/../lib")
else()
    list(PREPEND CMAKE_INSTALL_RPATH "$ORIGIN/../lib")
endif()

add_executable(orbbec-cli src/cli/main.cpp)
add_executable(orbbec-module
    src/viam/orbbec/main.cpp
    src/viam/orbbec/orbbec.cpp
    src/viam/orbbec/device_properties.cpp
    src/viam/orbbec/discovery.cpp
    src/viam/orbbec/encoding.cpp
    src/viam/orbbec/model_config.cpp
    src/viam/orbbec/ob_device.cpp
    src/viam/orbbec/resource_config.cpp
    src/viam/orbbec/orbbec_firmware.cpp
    src/viam/orbbec/orbbec_windows_registry.cpp
)
target_include_directories(orbbec-module PRIVATE src)

target_compile_features(orbbec-cli PRIVATE cxx_std_20)
target_compile_features(orbbec-module PRIVATE cxx_std_20)

# clang-tidy runs on orbbec-module only; orbbec-cli is a debugging tool and is not linted.
# clang-tidy finds the .clang-tidy file in the repository root on its own, by searching up from
# each source file.
if (VIAM_ORBBEC_CLANG_TIDY)
  find_program(CLANG_TIDY_EXE NAMES "clang-tidy-19" "clang-tidy")
  if (NOT CLANG_TIDY_EXE)
    message(FATAL_ERROR "VIAM_ORBBEC_CLANG_TIDY is ON but clang-tidy was not found. Install it, or set CLANG_TIDY_EXE to its path.")
  endif()
  set_target_properties(orbbec-module PROPERTIES CXX_CLANG_TIDY "${CLANG_TIDY_EXE}")
endif()

if (APPLE)
    set(CMAKE_OSX_DEPLOYMENT_TARGET "14.5")
endif()

include(fetch_orbbec)

find_package(OrbbecSDK REQUIRED)
find_package(viam-cpp-sdk REQUIRED)
find_package(Threads REQUIRED)
find_package(CURL REQUIRED)
find_package(libzip REQUIRED)
find_package(PNG REQUIRED)

target_link_libraries(orbbec-cli
    PRIVATE ob::OrbbecSDK
    PRIVATE Threads::Threads
)

target_link_libraries(orbbec-module
    PRIVATE ob::OrbbecSDK
    PRIVATE Threads::Threads
    PRIVATE viam-cpp-sdk::viamsdk
    PRIVATE CURL::libcurl
    PRIVATE libzip::zip
    PRIVATE PNG::PNG
)

if (LINUX)
    set(_post_exclude_regex
	    ".*ld-linux.*\\.so.*"
	    ".*libc\\.so.*"
	    ".*libdl\\.so.*"
	    ".*libgcc.*\\.so.*"
	    ".*libm\\.so.*"
	    ".*libpthread\\.so.*"
    )
endif()

if (APPLE)
    # For reasons unclear to me the install command below doesn't work without this
    set(_framework_dest_arg "FRAMEWORK" "DESTINATION" "lib")
endif()


if (WIN32)
    # Install the target without scanning system DLLs
    install(TARGETS orbbec-module
        RUNTIME
    )
    install(FILES "${OrbbecSDK_DIR}/orbbecsdk.dll" DESTINATION bin)
    install(DIRECTORY "${OrbbecSDK_DIR}/extensions" DESTINATION bin)

else()
    install(
        TARGETS orbbec-module
        RUNTIME_DEPENDENCIES
            POST_EXCLUDE_REGEXES ${_post_exclude_regex}
        RUNTIME
        LIBRARY
        ${_framework_dest_arg}
    )
    install(
        PROGRAMS
            first_run.sh
            install_udev_rules.sh
        DESTINATION ${CMAKE_INSTALL_PREFIX}
    )
    # The lib/extensions directory contains some shared libraries which are
    # mandatory for our use case but not picked up by the runtime dependency set
    # because they are loaded at runtime.
    install(
        DIRECTORY ${OrbbecSDK_DIR}/extensions
        DESTINATION lib
        )
endif()


install(
    FILES
        meta.json
        99-obsensor-libusb.rules
    DESTINATION ${CMAKE_INSTALL_PREFIX}
)

