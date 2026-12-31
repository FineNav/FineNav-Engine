cmake_minimum_required(VERSION 3.22)
project(finenav_memory)

set(CMAKE_CXX_STANDARD 20)

if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif ()

find_package(ament_cmake REQUIRED)
find_package(finenav_common REQUIRED)
find_package(nlohmann_json REQUIRED)

add_library(finenav_memory SHARED
        src/json_file_memory_store.cpp
        src/memory_types.cpp
        src/proximity_memory_retriever.cpp
        src/semantic_memory.cpp
)

target_include_directories(finenav_memory PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_compile_features(finenav_memory PUBLIC cxx_std_20)

# nlohmann_json is an implementation detail of the default file backend; no
# public header includes it.
target_link_libraries(finenav_memory nlohmann_json::nlohmann_json)
ament_target_dependencies(finenav_memory finenav_common)

install(TARGETS finenav_memory
        EXPORT finenav_memoryTargets
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)
install(DIRECTORY include/
        DESTINATION include/${PROJECT_NAME}
)

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_targets(finenav_memoryTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(finenav_common)

if (BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_find_gtest()
    add_subdirectory(test)
endif ()

ament_package()
