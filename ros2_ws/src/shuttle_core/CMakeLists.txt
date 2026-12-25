cmake_minimum_required(VERSION 3.5)
project(shuttle_core C CXX)

find_package(ament_cmake REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 保持与原 Makefile 一致的编译选项（不使用 -Werror，兼容现有旧式 C 代码）
add_compile_options(-Wall -O2 -g -fno-strict-aliasing)

# 可选日志级别覆盖，例如：colcon build --cmake-args -DSHUTTLE_LOG_LEVEL=LOG_LEVEL_DEBUG
if(DEFINED SHUTTLE_LOG_LEVEL)
  add_definitions(-DLOG_DEFAULT_LEVEL=${SHUTTLE_LOG_LEVEL})
endif()

# ---------- MySQL 编译/链接参数（当前纯本地模式默认关闭，恢复数据库同步时传 -DSHUTTLE_ENABLE_MYSQL=ON） ----------
option(SHUTTLE_ENABLE_MYSQL "Enable MySQL point table sync in position_data_store" OFF)
if(SHUTTLE_ENABLE_MYSQL)
  execute_process(
    COMMAND mysql_config --cflags
    OUTPUT_VARIABLE MYSQL_CFLAGS_RAW
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE MYSQL_CFLAGS_RES
  )
  if(MYSQL_CFLAGS_RES EQUAL 0 AND NOT "${MYSQL_CFLAGS_RAW}" STREQUAL "")
    separate_arguments(MYSQL_CFLAGS_LIST UNIX_COMMAND "${MYSQL_CFLAGS_RAW}")
  else()
    message(WARNING "mysql_config --cflags 未成功执行，将尝试默认系统头文件路径")
    set(MYSQL_CFLAGS_LIST "")
  endif()

  execute_process(
    COMMAND mysql_config --libs
    OUTPUT_VARIABLE MYSQL_LIBS_RAW
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE MYSQL_LIBS_RES
  )
  if(MYSQL_LIBS_RES EQUAL 0 AND NOT "${MYSQL_LIBS_RAW}" STREQUAL "")
    separate_arguments(MYSQL_LIBS_LIST UNIX_COMMAND "${MYSQL_LIBS_RAW}")
  else()
    message(WARNING "mysql_config --libs 未成功执行，回退为 -lmysqlclient")
    set(MYSQL_LIBS_LIST "-lmysqlclient")
  endif()
else()
  set(MYSQL_CFLAGS_LIST "-DPOSITION_STORE_NO_MYSQL")
  set(MYSQL_LIBS_LIST "")
endif()

# ---------- Net-SNMP 链接参数（RSSI 采集依赖） ----------
execute_process(
  COMMAND net-snmp-config --agent-libs
  OUTPUT_VARIABLE NETSNMP_LIBS_RAW
  OUTPUT_STRIP_TRAILING_WHITESPACE
  RESULT_VARIABLE NETSNMP_LIBS_RES
)
if(NETSNMP_LIBS_RES EQUAL 0 AND NOT "${NETSNMP_LIBS_RAW}" STREQUAL "")
  separate_arguments(NETSNMP_LIBS_LIST UNIX_COMMAND "${NETSNMP_LIBS_RAW}")
else()
  set(NETSNMP_LIBS_LIST "-lnetsnmp")
endif()

# ---------- 主控可执行文件：linux_shuttle ----------
set(SHUTTLE_SOURCES
  src/app/main.c
  src/app/motor_run.c
  src/app/rcs.c
  src/app/rcs_local.c
  src/app/task.c
  src/app/wcs.c
  src/app/web_control.c
  src/app/obstacle_avoidance.c
  src/app/Parameter_Set.c
  src/app/distance_calculator.c
  src/app/position_data_store.c
  src/app/rssi_collector.c
  src/app/local_task_config.c
  src/app/local_execution.c
  src/app/local_motor_fault.c
  src/app/local_move.c
  src/app/recovery_planner.cpp
  src/app/local_task_resume.c
  src/app/local_task_planner.c
  src/app/local_inbound.c
  src/common/typestr.c
  src/common/log.c
  src/common/csv_utils.c
  src/common/time_utils.c
  src/common/fleet_state_reporter.c
  src/driver/can/can_LS.c
  src/driver/can/can_drive.c
  src/driver/sensor/get_obstacle_dis.c
  src/driver/io/io_rec.c
  src/driver/sensor/scan.c
  src/driver/battery/battery.c
  src/driver/network/tcp_client.c
  src/driver/web/web_data.c
  src/driver/network/tcp_server.c
  src/driver/camera/camera_udp.c
  src/middleware/motor.c
)

add_executable(linux_shuttle ${SHUTTLE_SOURCES})

target_include_directories(linux_shuttle PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/src/app
  ${CMAKE_CURRENT_SOURCE_DIR}/src/common
  ${CMAKE_CURRENT_SOURCE_DIR}/src/middleware
)

target_compile_options(linux_shuttle PRIVATE ${MYSQL_CFLAGS_LIST})
target_link_libraries(linux_shuttle PRIVATE
  m
  freetype
  pthread
  ${MYSQL_LIBS_LIST}
  ${NETSNMP_LIBS_LIST}
)

# ---------- 参数共享库：libparam_set.so（供 Python ctypes 加载） ----------
add_library(param_set SHARED
  src/app/Parameter_Set.c
  src/common/typestr.c
  src/common/log.c
)

target_include_directories(param_set PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/src/app
  ${CMAKE_CURRENT_SOURCE_DIR}/src/common
)

# 仅编译 Python ctypes 所需的配置读写接口，并在链接期强制拦截未定义符号
target_compile_definitions(param_set PRIVATE PARAM_SET_SHARED_LIB)
target_link_libraries(param_set PRIVATE pthread m)
set_target_properties(param_set PROPERTIES LINK_FLAGS "-Wl,--no-undefined")

# ---------- 安装规则（契合源码与部署产物分离） ----------
install(TARGETS linux_shuttle
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS param_set
  LIBRARY DESTINATION lib
)

# 默认配置与初始表单模板（config.json / local_task.conf / rssi.conf / position_data.csv / sku_data.csv）
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
