cmake_minimum_required(VERSION 3.8)
project(kinematic_ackermann_mpc)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# coinor-libipopt-dev 는 CMake config 를 제공하지 않으므로 pkg-config 를 우선 쓰고,
# 없으면 수동으로 헤더/라이브러리를 찾는다.
# 설치: sudo apt install coinor-libipopt-dev
find_package(PkgConfig)
if(PkgConfig_FOUND)
  pkg_check_modules(IPOPT ipopt)
endif()

if(NOT IPOPT_FOUND)
  find_path(IPOPT_INCLUDE_DIR IpTNLP.hpp PATH_SUFFIXES coin coin-or coin-or/ipopt)
  find_library(IPOPT_LIBRARY ipopt)
  if(IPOPT_INCLUDE_DIR AND IPOPT_LIBRARY)
    set(IPOPT_INCLUDE_DIRS ${IPOPT_INCLUDE_DIR})
    set(IPOPT_LIBRARIES ${IPOPT_LIBRARY})
    set(IPOPT_FOUND TRUE)
  endif()
endif()

if(NOT IPOPT_FOUND)
  message(FATAL_ERROR
    "IPOPT 개발 헤더/라이브러리를 찾을 수 없습니다. "
    "다음으로 설치하세요: sudo apt install coinor-libipopt-dev")
endif()

add_library(${PROJECT_NAME}_core
  src/mpc_problem.cpp
  src/mpc_controller.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${IPOPT_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC ${IPOPT_LIBRARIES})
target_compile_options(${PROJECT_NAME}_core PUBLIC ${IPOPT_CFLAGS_OTHER})
# vehicle_params.hpp 가 rclcpp::Node 파라미터 API 를 쓰므로 core 에도 필요.
ament_target_dependencies(${PROJECT_NAME}_core PUBLIC rclcpp)

add_executable(${PROJECT_NAME}_node src/mpc_node.cpp)
target_link_libraries(${PROJECT_NAME}_node PUBLIC ${PROJECT_NAME}_core)
ament_target_dependencies(${PROJECT_NAME}_node PUBLIC rclcpp std_msgs)

install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../docs/차량 재원 값.txt"
  DESTINATION share/${PROJECT_NAME}/config
  RENAME vehicle_params.yaml
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
