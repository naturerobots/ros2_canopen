#   Copyright (c) 2023 Vishnuprasad Prachandabhanu
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Boost.System is header-only since Boost 1.69 and its CMake component is gone in
# Boost >= 1.89 (Lyrical), so only thread is requested.
find_package(Boost REQUIRED COMPONENTS thread)

# yaml_cpp_vendor does not provide a usable <pkg>_TARGETS on all distros (empty on Jazzy),
# so link yaml-cpp's own target. Its name differs between yaml-cpp 0.7 (Humble: yaml-cpp)
# and 0.8 (Jazzy/Lyrical: yaml-cpp::yaml-cpp).
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(canopen_core_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(canopen_core_YAML_CPP_TARGET yaml-cpp)
endif()
