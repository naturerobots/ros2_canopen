cmake_minimum_required(VERSION 3.16)
project(lely_core_libraries)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
set(python_version "python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}")

include(ExternalProject)
set(lely_patches
  ${CMAKE_CURRENT_SOURCE_DIR}/patches/0001-Fix-dcf-tools.patch
  # Backport of lely-core 31f24e06 "fix GCC 13 warnings" (GCC >= 13, Jazzy and newer)
  ${CMAKE_CURRENT_SOURCE_DIR}/patches/0002-Fix-GCC13-warnings.patch
  # From upstream ros2_canopen master: ATOMIC_VAR_INIT removed in C23 (GCC >= 15, Lyrical)
  ${CMAKE_CURRENT_SOURCE_DIR}/patches/0003-Fix-C23-compat.patch
)
ExternalProject_Add(upstr_lely_core_libraries    # Name for custom target
  #--Download step--------------
  SOURCE_DIR ${CMAKE_CURRENT_BINARY_DIR}/upstream
  INSTALL_DIR "${CMAKE_INSTALL_PREFIX}"  # Installation prefix
  BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR}/build
  GIT_REPOSITORY https://gitlab.com/lely_industries/lely-core.git
  GIT_TAG 7824cbb2ac08d091c4fa2fb397669b938de9e3f5
  TIMEOUT 60
  # The commit is pinned, so the update step is never needed. Without this, the update step
  # (which has no stamp file) runs on every build and triggers patch, configure (autoreconf)
  # and a full rebuild + reinstall of lely, which relinks every canopen package.
  UPDATE_DISCONNECTED TRUE
  #PATCH step: runs once after download, and again when a patch file changes (see below)
  PATCH_COMMAND git reset --hard
  COMMAND git apply --whitespace=fix ${lely_patches}
  #CONFIGURE step execute autoreconf and configure
  CONFIGURE_COMMAND autoreconf -i <SOURCE_DIR>
  COMMAND <SOURCE_DIR>/configure --prefix=<INSTALL_DIR> --disable-cython --disable-doc --disable-tests --disable-static --disable-diag
  #BUILD STEP execute make
  BUILD_COMMAND $(MAKE) -C ${CMAKE_CURRENT_BINARY_DIR}/build
  #INSTALL step: only re-runs when the build step did, so unchanged libraries are not
  #reinstalled (a reinstall touches the .so files and relinks all downstream packages)
  INSTALL_COMMAND $(MAKE) -C ${CMAKE_CURRENT_BINARY_DIR}/build install
)
# Re-apply the patches (and rebuild) when one of them changes
ExternalProject_Add_StepDependencies(upstr_lely_core_libraries patch ${lely_patches})

set(lely_core_cmake_DIR "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include("cmake/lely_core_libraries-extras.cmake" NO_POLICY_SCOPE)


install(
  DIRECTORY cmake
  DESTINATION share/${PROJECT_NAME}
)

ament_python_install_package(cogen SCRIPTS_DESTINATION lib/cogen)

# install entry-point script(s) in bin as well
install(
    DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_python/cogen/scripts/
    DESTINATION ${CMAKE_INSTALL_PREFIX}/bin/
    USE_SOURCE_PERMISSIONS)

ament_export_include_directories(include)
ament_export_libraries(lely-can lely-co lely-coapp lely-ev lely-io2 lely-io lely-libc lely-tap lely-util)
ament_package(
  CONFIG_EXTRAS
  "cmake/lely_core_libraries-extras.cmake"
  "cmake/lely_core_libraries-targets-extras.cmake"
)
