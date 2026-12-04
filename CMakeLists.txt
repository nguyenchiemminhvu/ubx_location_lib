cmake_minimum_required(VERSION 3.16)

set(CASTLE_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/castle/include)

set(LOCATION_SERVICE_CORE_SOURCES
    src/components/location_service.cpp
    src/ubx_hal/gnss_transport.cpp
    src/ubx_hal/ubx_stream.cpp
    src/ubx_hal/nmea_stream.cpp
    src/ubx_hal/port_receiver.cpp
    src/ubx_hal/ubx_config_file.cpp
    src/ubx_hal/ubx_controller.cpp
    src/ubx_hal/recorder.cpp
    src/ubx_hal/reset_line.cpp
    src/ubx_hal/gnss_hal.cpp
    src/platform/worker_pool.cpp
    src/platform/tick_source.cpp
    src/service/china_service.cpp
    src/service/location_logger.cpp
    src/service/diagnostic.cpp
    src/service/waypoint_list.cpp
    src/service/statistic.cpp
    src/service/remote_config.cpp
)

set(CASTLE_POC_WARNING_OPTIONS
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wnon-virtual-dtor
    -Wold-style-cast
    -fno-exceptions
    -fno-rtti
)

set(CASTLE_POC_OPTIONS
    ${CASTLE_POC_WARNING_OPTIONS}
    -flto
    -Oz
    -s
    -fvisibility=hidden
    -Wcpp
)

if(DEFINED ENV{ZEPHYR_BASE} AND (DEFINED BOARD OR DEFINED WEST_PYTHON))
    find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
    project(castle_poc LANGUAGES CXX)

    target_sources(app PRIVATE
        src/main.cpp
        ${LOCATION_SERVICE_CORE_SOURCES}
    )
    target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_include_directories(app SYSTEM PRIVATE ${CASTLE_INCLUDE_DIR})
    target_compile_options(app PRIVATE ${CASTLE_POC_WARNING_OPTIONS})
    target_compile_definitions(app PRIVATE $<$<BOOL:${CONFIG_ARCH_POSIX}>:_GNU_SOURCE>)
    return()
endif()

project(castle_poc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build-recipe configuration options (overridable via CMake -D... or Yocto EXTRA_OECMAKE / CXXFLAGS).
# Feature switches: seed `gnss::config::*` `enabled` fields at compile time (graph & API stay intact).
option(GNSS_ENABLE_UART1 "Enable receiver UART1 (host port 0, control port)" ON)
option(GNSS_ENABLE_UART2 "Enable receiver UART2 (host port 1)" ON)
option(GNSS_ENABLE_CHIP_CONTROL "Enable commands to the receiver (config sync, CFG-RST, ESF-MEAS, RESET_N recovery)" ON)
option(GNSS_ENABLE_RECORD "Enable raw UART stream recording" ON)
option(GNSS_ENABLE_REPLAY "Enable raw .rec stream replay" ON)
option(GNSS_ENABLE_DIAGNOSTIC "Enable health monitoring and recovery escalation" ON)
option(GNSS_ENABLE_WAYPOINT_LIST "Enable waypoint list recording" ON)
option(GNSS_ENABLE_STATISTIC "Enable runtime CPU, memory, jitter and top-k statistics" ON)
option(GNSS_ENABLE_LOCATION_LOGGER "Enable asynchronous data-store field logger" ON)
option(GNSS_ENABLE_REMOTE_CONFIG "Enable asynchronous JSON/XML remote receiver configuration" ON)

set(GNSS_TRANSPORT_MODE "UART" CACHE STRING "Serial transport mode: UART, PTY_SLAVE, or PTY_MASTER")
set_property(CACHE GNSS_TRANSPORT_MODE PROPERTY STRINGS UART PTY_SLAVE PTY_MASTER)
set(GNSS_UART0_DEVICE "" CACHE STRING "Control UART device path (empty disables)")
set(GNSS_UART0_BAUD "115200" CACHE STRING "Control UART baud rate")
set(GNSS_UART1_DEVICE "" CACHE STRING "Auxiliary data UART device path (empty disables)")
set(GNSS_UART1_BAUD "115200" CACHE STRING "Auxiliary UART baud rate")
option(GNSS_AUTO_BAUD "Enable automatic UART baud detection" ON)

set(GNSS_UBX_CONFIG_FILE "/etc/ubx_config.cfg" CACHE STRING "Desired u-blox INI configuration file")
set(GNSS_VALSET_LAYERS "1" CACHE STRING "CFG-VALSET layer mask (1 RAM, 2 BBR, 4 Flash)")
option(GNSS_SYNC_ENABLED "Synchronize receiver configuration at boot and resume" ON)
option(GNSS_FORCE_WRITE "Write all configuration keys without CFG-VALGET diff" OFF)

set(GNSS_RESET_GPIO "/sys/devices/platform/gnss/reset_n" CACHE STRING "RESET_N GPIO sysfs value path")
option(GNSS_RESET_ASSERT_HIGH "Assert RESET_N high instead of active-low" OFF)

set(GNSS_RECORD_PREFIX "/tmp/gnss_record" CACHE STRING "Default raw recording prefix (<prefix>.port<N>.rec)")
option(GNSS_RECORD_ON_BOOT "Enable raw recording automatically at boot" OFF)
set(GNSS_REPLAY_PREFIX "" CACHE STRING "Default raw replay prefix (<prefix>.port<N>.rec)")
option(GNSS_REPLAY_ON_BOOT "Start HAL in replay mode automatically at boot" OFF)
set(GNSS_REPLAY_BPS "0" CACHE STRING "Replay throughput in bytes/s (0 = max_bandwidth)")
option(GNSS_REPLAY_LOOP "Restart replay when end of file is reached" OFF)

set(GNSS_DIAG_L1_SEC "5" CACHE STRING "Seconds without bytes/PVT before L1 reopen")
set(GNSS_DIAG_L2_SEC "10" CACHE STRING "Seconds without bytes/PVT before L2 cold start")
set(GNSS_DIAG_L3_SEC "20" CACHE STRING "Seconds without bytes/PVT before L3 hardware reset")
set(GNSS_WAYPOINT_FILE "/tmp/location_service_waypoint_list.csv" CACHE STRING "Waypoint CSV persistence path")
set(GNSS_WAYPOINT_DISTANCE_M "50" CACHE STRING "Minimum distance in meters between waypoints")
if(GNSS_ENABLE_UART1)
    set(GNSS_WAYPOINT_PORT_DEFAULT "0")
else()
    set(GNSS_WAYPOINT_PORT_DEFAULT "1")
endif()
set(GNSS_WAYPOINT_PORT "${GNSS_WAYPOINT_PORT_DEFAULT}" CACHE STRING "UART port index providing fixes to waypoint_list (0 = UART1, 1 = UART2; must be enabled)")
option(GNSS_STATISTIC_ON_BOOT "Enable runtime statistic feature automatically at boot" ON)
set(GNSS_STATISTIC_REPORT_MS "5000" CACHE STRING "Statistic periodic report interval in ms")
set(GNSS_STATISTIC_CPU_PERIOD_MS "1000" CACHE STRING "CPU usage sampling interval in ms")
set(GNSS_STATISTIC_PVT_PERIOD_MS "100" CACHE STRING "Nominal PVT arrival period in ms (0 = auto-detect)")
option(GNSS_CHINA_SHIFT "Enable WGS-84 to GCJ-02 shift inside mainland China" ON)
option(GNSS_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS "Reject remote_config JSON/XML payloads containing unbound keys" OFF)
set(GNSS_LOG_LEVEL "1" CACHE STRING "Minimum log level (0=debug, 1=info, 2=warning, 3=error)")
set(GNSS_TICK_PERIOD_MS "10" CACHE STRING "Nominal system tick interval in ms")
option(GNSS_BUILD_TESTS "Build location_service verification tests" OFF)

# Worker thread stack sizes in bytes (0 = OS / Castle runtime default).
set(GNSS_DEFAULT_STACK_SIZE "131072" CACHE STRING "Default worker thread stack size in bytes")
set(GNSS_WORKER_POOL_STACK_SIZE "${GNSS_DEFAULT_STACK_SIZE}" CACHE STRING "worker_pool thread stack size in bytes")
set(GNSS_PORT_RECEIVER_STACK_SIZE "${GNSS_DEFAULT_STACK_SIZE}" CACHE STRING "port_receiver thread stack size in bytes")
set(GNSS_RECORDER_STACK_SIZE "${GNSS_DEFAULT_STACK_SIZE}" CACHE STRING "recorder thread stack size in bytes")
set(GNSS_CONTROLLER_STACK_SIZE "131072" CACHE STRING "ubx_controller thread stack size in bytes")
set(GNSS_LOCATION_LOGGER_STACK_SIZE "${GNSS_DEFAULT_STACK_SIZE}" CACHE STRING "location_logger feature thread stack size in bytes")
set(GNSS_DIAGNOSTIC_STACK_SIZE "${GNSS_DEFAULT_STACK_SIZE}" CACHE STRING "diagnostic feature thread stack size in bytes")
set(GNSS_WAYPOINT_LIST_STACK_SIZE "${GNSS_DEFAULT_STACK_SIZE}" CACHE STRING "waypoint_list feature thread stack size in bytes")
set(GNSS_STATISTIC_STACK_SIZE "${GNSS_DEFAULT_STACK_SIZE}" CACHE STRING "statistic feature thread stack size in bytes")
set(GNSS_PERF_MONITOR_STACK_SIZE "${GNSS_DEFAULT_STACK_SIZE}" CACHE STRING "statistic perf_monitor thread stack size in bytes")
set(GNSS_REMOTE_CONFIG_STACK_SIZE "524288" CACHE STRING "remote_config feature thread stack size in bytes")
set(GNSS_TICK_STACK_SIZE "${GNSS_DEFAULT_STACK_SIZE}" CACHE STRING "tick_source thread stack size in bytes")

function(gnss_bool_to_int VAR OUT_VAR)
    if(${VAR})
        set(${OUT_VAR} 1 PARENT_SCOPE)
    else()
        set(${OUT_VAR} 0 PARENT_SCOPE)
    endif()
endfunction()

gnss_bool_to_int(GNSS_ENABLE_UART1 GNSS_ENABLE_UART1_VAL)
gnss_bool_to_int(GNSS_ENABLE_UART2 GNSS_ENABLE_UART2_VAL)
gnss_bool_to_int(GNSS_ENABLE_CHIP_CONTROL GNSS_ENABLE_CHIP_CONTROL_VAL)
gnss_bool_to_int(GNSS_ENABLE_RECORD GNSS_ENABLE_RECORD_VAL)
gnss_bool_to_int(GNSS_ENABLE_REPLAY GNSS_ENABLE_REPLAY_VAL)
gnss_bool_to_int(GNSS_ENABLE_DIAGNOSTIC GNSS_ENABLE_DIAGNOSTIC_VAL)
gnss_bool_to_int(GNSS_ENABLE_WAYPOINT_LIST GNSS_ENABLE_WAYPOINT_LIST_VAL)
gnss_bool_to_int(GNSS_ENABLE_STATISTIC GNSS_ENABLE_STATISTIC_VAL)
gnss_bool_to_int(GNSS_ENABLE_LOCATION_LOGGER GNSS_ENABLE_LOCATION_LOGGER_VAL)
gnss_bool_to_int(GNSS_ENABLE_REMOTE_CONFIG GNSS_ENABLE_REMOTE_CONFIG_VAL)
gnss_bool_to_int(GNSS_AUTO_BAUD GNSS_AUTO_BAUD_VAL)
gnss_bool_to_int(GNSS_SYNC_ENABLED GNSS_SYNC_ENABLED_VAL)
gnss_bool_to_int(GNSS_FORCE_WRITE GNSS_FORCE_WRITE_VAL)
gnss_bool_to_int(GNSS_RESET_ASSERT_HIGH GNSS_RESET_ASSERT_HIGH_VAL)
gnss_bool_to_int(GNSS_RECORD_ON_BOOT GNSS_RECORD_ON_BOOT_VAL)
gnss_bool_to_int(GNSS_REPLAY_ON_BOOT GNSS_REPLAY_ON_BOOT_VAL)
gnss_bool_to_int(GNSS_REPLAY_LOOP GNSS_REPLAY_LOOP_VAL)
gnss_bool_to_int(GNSS_STATISTIC_ON_BOOT GNSS_STATISTIC_ON_BOOT_VAL)
gnss_bool_to_int(GNSS_CHINA_SHIFT GNSS_CHINA_SHIFT_VAL)
gnss_bool_to_int(GNSS_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS GNSS_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS_VAL)

string(TOUPPER "${GNSS_TRANSPORT_MODE}" GNSS_TRANSPORT_MODE_UPPER)
if(GNSS_TRANSPORT_MODE_UPPER STREQUAL "UART")
    set(GNSS_TRANSPORT_MODE_VAL "0U")
elseif(GNSS_TRANSPORT_MODE_UPPER STREQUAL "PTY_SLAVE" OR GNSS_TRANSPORT_MODE_UPPER STREQUAL "SLAVE")
    set(GNSS_TRANSPORT_MODE_VAL "1U")
elseif(GNSS_TRANSPORT_MODE_UPPER STREQUAL "PTY_MASTER" OR GNSS_TRANSPORT_MODE_UPPER STREQUAL "MASTER")
    set(GNSS_TRANSPORT_MODE_VAL "2U")
else()
    message(FATAL_ERROR "Invalid GNSS_TRANSPORT_MODE='${GNSS_TRANSPORT_MODE}'. Expected UART, PTY_SLAVE, or PTY_MASTER.")
endif()
if(NOT GNSS_TICK_PERIOD_MS MATCHES "^[0-9]+$" OR GNSS_TICK_PERIOD_MS LESS 1)
    message(FATAL_ERROR "Invalid GNSS_TICK_PERIOD_MS='${GNSS_TICK_PERIOD_MS}'. Expected positive integer milliseconds.")
endif()

find_package(Threads REQUIRED)

set(CASTLE_POC_DEFINITIONS
    _GNU_SOURCE
    CASTLE_USING_POSIX_APIS=1
    CASTLE_USING_PTHREAD=1
    CASTLE_EXT_ENABLE_GPIO_LINUX_FILE=1
    CASTLE_USING_TIMEX=0
    GNSS_CFG_ENABLE_UART1=${GNSS_ENABLE_UART1_VAL}
    GNSS_CFG_ENABLE_UART2=${GNSS_ENABLE_UART2_VAL}
    GNSS_CFG_ENABLE_CHIP_CONTROL=${GNSS_ENABLE_CHIP_CONTROL_VAL}
    GNSS_CFG_ENABLE_RECORD=${GNSS_ENABLE_RECORD_VAL}
    GNSS_CFG_ENABLE_REPLAY=${GNSS_ENABLE_REPLAY_VAL}
    GNSS_CFG_ENABLE_DIAGNOSTIC=${GNSS_ENABLE_DIAGNOSTIC_VAL}
    GNSS_CFG_ENABLE_WAYPOINT_LIST=${GNSS_ENABLE_WAYPOINT_LIST_VAL}
    GNSS_CFG_ENABLE_STATISTIC=${GNSS_ENABLE_STATISTIC_VAL}
    GNSS_CFG_ENABLE_LOCATION_LOGGER=${GNSS_ENABLE_LOCATION_LOGGER_VAL}
    GNSS_CFG_ENABLE_REMOTE_CONFIG=${GNSS_ENABLE_REMOTE_CONFIG_VAL}
    GNSS_CFG_TRANSPORT_MODE=${GNSS_TRANSPORT_MODE_VAL}
    GNSS_CFG_UART0_DEVICE="${GNSS_UART0_DEVICE}"
    GNSS_CFG_UART0_BAUD=${GNSS_UART0_BAUD}U
    GNSS_CFG_UART1_DEVICE="${GNSS_UART1_DEVICE}"
    GNSS_CFG_UART1_BAUD=${GNSS_UART1_BAUD}U
    GNSS_CFG_AUTO_BAUD=${GNSS_AUTO_BAUD_VAL}
    GNSS_CFG_UBX_CONFIG_FILE="${GNSS_UBX_CONFIG_FILE}"
    GNSS_CFG_VALSET_LAYERS=${GNSS_VALSET_LAYERS}U
    GNSS_CFG_SYNC_ENABLED=${GNSS_SYNC_ENABLED_VAL}
    GNSS_CFG_FORCE_WRITE=${GNSS_FORCE_WRITE_VAL}
    GNSS_CFG_RESET_GPIO="${GNSS_RESET_GPIO}"
    GNSS_CFG_RESET_ASSERT_HIGH=${GNSS_RESET_ASSERT_HIGH_VAL}
    GNSS_CFG_RECORD_PREFIX="${GNSS_RECORD_PREFIX}"
    GNSS_CFG_RECORD_ON_BOOT=${GNSS_RECORD_ON_BOOT_VAL}
    GNSS_CFG_REPLAY_PREFIX="${GNSS_REPLAY_PREFIX}"
    GNSS_CFG_REPLAY_ON_BOOT=${GNSS_REPLAY_ON_BOOT_VAL}
    GNSS_CFG_REPLAY_BPS=${GNSS_REPLAY_BPS}U
    GNSS_CFG_REPLAY_LOOP=${GNSS_REPLAY_LOOP_VAL}
    GNSS_CFG_DIAG_L1_SEC=${GNSS_DIAG_L1_SEC}U
    GNSS_CFG_DIAG_L2_SEC=${GNSS_DIAG_L2_SEC}U
    GNSS_CFG_DIAG_L3_SEC=${GNSS_DIAG_L3_SEC}U
    GNSS_CFG_WAYPOINT_FILE="${GNSS_WAYPOINT_FILE}"
    GNSS_CFG_WAYPOINT_DISTANCE_M=${GNSS_WAYPOINT_DISTANCE_M}U
    GNSS_CFG_WAYPOINT_PORT=${GNSS_WAYPOINT_PORT}U
    GNSS_CFG_STATISTIC_ON_BOOT=${GNSS_STATISTIC_ON_BOOT_VAL}
    GNSS_CFG_STATISTIC_REPORT_MS=${GNSS_STATISTIC_REPORT_MS}U
    GNSS_CFG_STATISTIC_CPU_PERIOD_MS=${GNSS_STATISTIC_CPU_PERIOD_MS}U
    GNSS_CFG_STATISTIC_PVT_PERIOD_MS=${GNSS_STATISTIC_PVT_PERIOD_MS}U
    GNSS_CFG_CHINA_SHIFT=${GNSS_CHINA_SHIFT_VAL}
    GNSS_CFG_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS=${GNSS_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS_VAL}
    GNSS_CFG_LOG_LEVEL=${GNSS_LOG_LEVEL}U
    GNSS_CFG_TICK_PERIOD_MS=${GNSS_TICK_PERIOD_MS}U
    CASTLE_EVENT_HANDLER_STACK_SIZE=${GNSS_DEFAULT_STACK_SIZE}U
    CASTLE_THREAD_POOL_STACK_SIZE=${GNSS_WORKER_POOL_STACK_SIZE}U
    GNSS_CFG_DEFAULT_STACK_SIZE=${GNSS_DEFAULT_STACK_SIZE}U
    GNSS_CFG_WORKER_POOL_STACK_SIZE=${GNSS_WORKER_POOL_STACK_SIZE}U
    GNSS_CFG_PORT_RECEIVER_STACK_SIZE=${GNSS_PORT_RECEIVER_STACK_SIZE}U
    GNSS_CFG_RECORDER_STACK_SIZE=${GNSS_RECORDER_STACK_SIZE}U
    GNSS_CFG_CONTROLLER_STACK_SIZE=${GNSS_CONTROLLER_STACK_SIZE}U
    GNSS_CFG_LOCATION_LOGGER_STACK_SIZE=${GNSS_LOCATION_LOGGER_STACK_SIZE}U
    GNSS_CFG_DIAGNOSTIC_STACK_SIZE=${GNSS_DIAGNOSTIC_STACK_SIZE}U
    GNSS_CFG_WAYPOINT_LIST_STACK_SIZE=${GNSS_WAYPOINT_LIST_STACK_SIZE}U
    GNSS_CFG_STATISTIC_STACK_SIZE=${GNSS_STATISTIC_STACK_SIZE}U
    GNSS_CFG_PERF_MONITOR_STACK_SIZE=${GNSS_PERF_MONITOR_STACK_SIZE}U
    GNSS_CFG_TICK_STACK_SIZE=${GNSS_TICK_STACK_SIZE}U
    GNSS_CFG_REMOTE_CONFIG_STACK_SIZE=${GNSS_REMOTE_CONFIG_STACK_SIZE}U
)

add_library(location_service_core OBJECT ${LOCATION_SERVICE_CORE_SOURCES})
target_include_directories(location_service_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(location_service_core SYSTEM PUBLIC ${CASTLE_INCLUDE_DIR})
target_compile_definitions(location_service_core PUBLIC ${CASTLE_POC_DEFINITIONS})
target_compile_options(location_service_core PUBLIC ${CASTLE_POC_OPTIONS})

add_executable(location_service
    src/main.cpp
    $<TARGET_OBJECTS:location_service_core>
)
target_include_directories(location_service PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(location_service SYSTEM PRIVATE ${CASTLE_INCLUDE_DIR})
target_compile_definitions(location_service PRIVATE ${CASTLE_POC_DEFINITIONS})
target_compile_options(location_service PRIVATE ${CASTLE_POC_OPTIONS})
target_link_libraries(location_service PRIVATE Threads::Threads rt)
set_target_properties(location_service PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

configure_file(config/ubx_config.cfg ${CMAKE_BINARY_DIR}/ubx_config.cfg COPYONLY)

install(TARGETS location_service RUNTIME DESTINATION bin)
install(FILES config/ubx_config.cfg DESTINATION etc)
