cmake_minimum_required(VERSION 3.22)

project(Sofa.PointCloud_test)


set(SOURCE_FILES
    src/RigidMapping[SE3]_test.cpp
    src/PointCloudContainer_test.cpp
    src/PointCloudPoseExtractor_test.cpp
    src/PointCloudVisualModel_test.cpp
)

add_executable(${PROJECT_NAME} ${SOURCE_FILES})
target_link_libraries(${PROJECT_NAME} Sofa.PointCloud Sofa.Testing Sofa.Component.Mapping.Testing)

file(COPY ${CMAKE_CURRENT_SOURCE_DIR}/assets
    DESTINATION ${CMAKE_BINARY_DIR}/bin/${PROJECT_NAME}.d
)

install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/assets
        DESTINATION ${CMAKE_BINARY_DIR}/bin/${PROJECT_NAME}.d)

