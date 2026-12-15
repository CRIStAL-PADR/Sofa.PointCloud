cmake_minimum_required(VERSION 3.12)

project(Sofa.PointCloud LANGUAGES CXX)
option(SOFA_POINTCLOUD_CUDA "Enable CUDA support")
set(SOFA_POINTCLOUD_SRC "src/sofa/pointcloud")

find_package(Sofa.Core REQUIRED)
find_package(Sofa.Component.Visual REQUIRED)
find_package(Sofa.GL REQUIRED)
find_package(Cosserat REQUIRED)
find_package(liegroups REQUIRED)
find_package(SofaPython3 REQUIRED)

# ================= CUDA detection =================
if(SOFA_POINTCLOUD_CUDA)
    include(CheckLanguage)
    check_language(CUDA)

    if(CMAKE_CUDA_COMPILER)
        enable_language(CUDA)
        set(HAVE_CUDA TRUE)
        message(WARNING "CUDA enabled")
    else()
        set(HAVE_CUDA FALSE)
        message(WARNING "CUDA requested but not found, disabling")
    endif()
else()
    set(HAVE_CUDA FALSE)
endif()

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(HAVE_CUDA)
    set(CMAKE_CUDA_STANDARD 17)
    set(CMAKE_CUDA_FLAGS "-D__CUDA_NO_MATH_FUNCTIONS__ -O3 -std=c++17 -Xcompiler=-fPIC -Wno-attributes -fsized-deallocation -v")
    if(NOT MSVC)
        target_compile_options(${PROJECT_NAME} PRIVATE -Wno-attributes -fsized-deallocation -Xcompiler=-fPIC)
    endif()
endif()



set(HEADER_FILES
    ${SOFA_POINTCLOUD_SRC}/config.h.in
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudContainer.h
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudTransform.h
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudRenderer.h
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudRendererBackend.h
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudRendererCUDA.h
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudVisualModel.h
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudInspector.h
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudPoseExtractor.h
    ${SOFA_POINTCLOUD_SRC}/components/RigidMapping[SE3].h
    ${SOFA_POINTCLOUD_SRC}/components/liteviz-dataloader.h
    extlibs/tinyply/source/tinyply.h
    extlibs/diff-gaussian-rasterization/cuda_rasterizer/rasterizer.h
    extlibs/diff-gaussian-rasterization/cuda_rasterizer/rasterizer_impl.h
    extlibs/diff-gaussian-rasterization/cuda_rasterizer/forward.h
)

set(SOURCE_FILES
    ${SOFA_POINTCLOUD_SRC}/init.cpp
    ${SOFA_POINTCLOUD_SRC}/fwd.h
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudContainer.cpp
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudTransform.cpp
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudRenderer.cpp
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudVisualModel.cpp
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudInspector.cpp
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudRendererCUDA.cpp
    ${SOFA_POINTCLOUD_SRC}/components/PointCloudPoseExtractor.cpp
    ${SOFA_POINTCLOUD_SRC}/components/RigidMapping[SE3].cpp
)

# CUDA sources conditionnels
if(HAVE_CUDA)
    list(APPEND SOURCE_FILES
        ${SOFA_POINTCLOUD_SRC}/components/PointCloudRendererBackend.cu
    )
else()
    list(APPEND SOURCE_FILES
        ${SOFA_POINTCLOUD_SRC}/components/PointCloudRendererBackend.cpp
    )
endif()

# TBB
set(TBB_TEST OFF CACHE BOOL "" FORCE)
set(TBB_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS ON CACHE BOOL "" FORCE)
set(TBB_ENABLE_IPO OFF CACHE BOOL "" FORCE)
add_subdirectory("extlibs/tbb")

add_library(${PROJECT_NAME} SHARED ${HEADER_FILES} ${SOURCE_FILES})
target_link_libraries(${PROJECT_NAME} PUBLIC Sofa.Core Sofa.Component.Visual Sofa.GL SofaPython3::Plugin Cosserat tbb)
target_link_libraries(${PROJECT_NAME} PRIVATE liegroups)

# ================ Handle tinyply as a submodules ===============
set(TINYPLY_DIR "${CMAKE_SOURCE_DIR}/extlibs/tinyply")
target_include_directories(${PROJECT_NAME} PRIVATE
    "${TINYPLY_DIR}/source"
)

if(HAVE_CUDA)
    target_compile_definitions(${PROJECT_NAME} PRIVATE SOFA_POINTCLOUD_USE_CUDA)
    set_target_properties(${PROJECT_NAME}  PROPERTIES CUDA_ARCHITECTURES 89)
endif()

if(SOFA_BUILD_TESTS)
    add_subdirectory(tests)
endif()

if(TARGET TBB::tbb)
    add_custom_command(
        TARGET ${PROJECT_NAME}
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:TBB::tbb>
        $<TARGET_FILE_DIR:${PROJECT_NAME}>
    )
endif()

if(SOFA_BUILD_TESTS)
    add_subdirectory(tests)
endif()

sofa_create_package_with_targets(
    PACKAGE_NAME ${PROJECT_NAME}
    PACKAGE_VERSION ${Sofa_VERSION}
    TARGETS ${PROJECT_NAME} AUTO_SET_TARGET_PROPERTIES
    INCLUDE_SOURCE_DIR "src"
    INCLUDE_INSTALL_DIR "${PROJECT_NAME}"
    RELOCATABLE "plugins"
)
