# === Lidar 静态库 ===
set(file_fold
coder
data
proc
set
util
)

foreach(fold ${file_fold})
    file(GLOB_RECURSE tmp_header
    ${SRC_DIR}/LibLIDAR/header/${fold}/*.h)
    source_group("Header Files\\${fold}" FILES ${tmp_header})
    list(APPEND LIDAR_ALL_HEADER ${tmp_header}) 
    list(APPEND LIDAR_HEADER_DIR  ${SRC_DIR}/LibLIDAR/header/${fold})
endforeach()

foreach(fold ${file_fold})
    file(GLOB_RECURSE tmp_source
     ${SRC_DIR}/LibLIDAR/source/${fold}/*.cpp)
    source_group("Source Files\\${fold}" FILES ${tmp_source})
    list(APPEND LIDAR_ALL_SRC ${tmp_source})
endforeach()

add_library(LibLIDAR STATIC ${LIDAR_ALL_SRC})

# NOTE: the source list above is populated with file(GLOB_RECURSE), which CMake
# only re-evaluates when this file changes.  Touch this comment whenever a new
# .cpp is added under source/ so that it is picked up without a full reconfigure.
# (touched 2026-09-12: hwa_lidar_globalmap.cpp)

target_sources(LibLIDAR
    PRIVATE
    ${LIDAR_ALL_HEADER} 
)

target_include_directories(LibLIDAR
  PUBLIC
  ${LIDAR_HEADER_DIR}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(LibLIDAR
    PUBLIC
    LibBASE
    glfw 
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
)

target_precompile_headers(LibLIDAR PRIVATE
    ${SRC_DIR}/LibLIDAR/pch/pch_liblidar.h
)
