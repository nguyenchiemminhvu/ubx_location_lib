/**
 * @file build_config.hpp
 * @brief Build-recipe configuration defaults (`GNSS_CFG_*`) for CMake, Yocto BitBake, and Kconfig.
 *
 * Developers configure hardware variants (China / non-China, UART endpoints, baud rates, reset
 * GPIO, UBX sync policy, record/replay prefixes, and RTOS memory sizing) directly in their build
 * recipe (`CMakeLists.txt` options, Yocto `.bb` / `.bbappend` `EXTRA_OECMAKE` or `CXXFLAGS`, or
 * Zephyr `prj.conf` / board `Kconfig.defconfig`) without maintaining variant `#ifdef` headers.
 *
 * Precedence for every setting:
 *   1. Explicit `-DGNSS_CFG_*=...` compile definition (CMake, BitBake, compiler flags)
 *   2. Zephyr Kconfig `CONFIG_GNSS_*` symbol (from `Kconfig` + `prj.conf` / board defconfig)
 *   3. Built-in target default (Embedded Linux vs Zephyr RTOS)
 */
#ifndef GNSS_CONFIG_BUILD_CONFIG_HPP
#define GNSS_CONFIG_BUILD_CONFIG_HPP

#include "castle/core/config.hpp"

#if CASTLE_USING_ZEPHYR
    #include <zephyr/devicetree.h>
    #include <zephyr/kernel.h>
#endif


/**
 * @name Serial Transport Mode Constants
 * @brief Compile-time values for `GNSS_CFG_TRANSPORT_MODE`.
 * @{
 */
/** @brief Native hardware UART (`zephyr_uart` on Zephyr RTOS, `linux_uart` on POSIX). */
#define GNSS_TRANSPORT_MODE_UART 0U
/** @brief Simulation PTY slave consumer reusing `castle::io::uart::linux_uart` (POSIX / Zephyr `native_sim`). */
#define GNSS_TRANSPORT_MODE_PTY_SLAVE 1U
/** @brief Simulation PTY master allocator using `castle::io::pty::pty` (POSIX / Zephyr `native_sim`). */
#define GNSS_TRANSPORT_MODE_PTY_MASTER 2U
/** @} */
/**
 * @name Zephyr Kconfig to GNSS_CFG Bridge
 * @brief Translates Zephyr `CONFIG_GNSS_*` Kconfig symbols into `GNSS_CFG_*` macros when not
 *        explicitly overridden on the compiler command line.
 */
#if CASTLE_USING_ZEPHYR

    #if !defined(GNSS_CFG_ENABLE_UART1) && defined(CONFIG_GNSS_ENABLE_UART1)
        #define GNSS_CFG_ENABLE_UART1 1
    #elif !defined(GNSS_CFG_ENABLE_UART1) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_ENABLE_UART1 0
    #endif
    #if !defined(GNSS_CFG_ENABLE_UART2) && defined(CONFIG_GNSS_ENABLE_UART2)
        #define GNSS_CFG_ENABLE_UART2 1
    #elif !defined(GNSS_CFG_ENABLE_UART2) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_ENABLE_UART2 0
    #endif
    #if !defined(GNSS_CFG_ENABLE_CHIP_CONTROL) && defined(CONFIG_GNSS_ENABLE_CHIP_CONTROL)
        #define GNSS_CFG_ENABLE_CHIP_CONTROL 1
    #elif !defined(GNSS_CFG_ENABLE_CHIP_CONTROL) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_ENABLE_CHIP_CONTROL 0
    #endif
    #if !defined(GNSS_CFG_ENABLE_RECORD) && defined(CONFIG_GNSS_ENABLE_RECORD)
        #define GNSS_CFG_ENABLE_RECORD 1
    #elif !defined(GNSS_CFG_ENABLE_RECORD) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_ENABLE_RECORD 0
    #endif
    #if !defined(GNSS_CFG_ENABLE_REPLAY) && defined(CONFIG_GNSS_ENABLE_REPLAY)
        #define GNSS_CFG_ENABLE_REPLAY 1
    #elif !defined(GNSS_CFG_ENABLE_REPLAY) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_ENABLE_REPLAY 0
    #endif
    #if !defined(GNSS_CFG_ENABLE_DIAGNOSTIC) && defined(CONFIG_GNSS_ENABLE_DIAGNOSTIC)
        #define GNSS_CFG_ENABLE_DIAGNOSTIC 1
    #elif !defined(GNSS_CFG_ENABLE_DIAGNOSTIC) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_ENABLE_DIAGNOSTIC 0
    #endif
    #if !defined(GNSS_CFG_ENABLE_WAYPOINT_LIST) && defined(CONFIG_GNSS_ENABLE_WAYPOINT_LIST)
        #define GNSS_CFG_ENABLE_WAYPOINT_LIST 1
    #elif !defined(GNSS_CFG_ENABLE_WAYPOINT_LIST) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_ENABLE_WAYPOINT_LIST 0
    #endif
    #if !defined(GNSS_CFG_ENABLE_STATISTIC) && defined(CONFIG_GNSS_ENABLE_STATISTIC)
        #define GNSS_CFG_ENABLE_STATISTIC 1
    #elif !defined(GNSS_CFG_ENABLE_STATISTIC) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_ENABLE_STATISTIC 0
    #endif
    #if !defined(GNSS_CFG_ENABLE_LOCATION_LOGGER) && defined(CONFIG_GNSS_ENABLE_LOCATION_LOGGER)
        #define GNSS_CFG_ENABLE_LOCATION_LOGGER 1
    #elif !defined(GNSS_CFG_ENABLE_LOCATION_LOGGER) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_ENABLE_LOCATION_LOGGER 0
    #endif
    #if !defined(GNSS_CFG_ENABLE_REMOTE_CONFIG) && defined(CONFIG_GNSS_ENABLE_REMOTE_CONFIG)
        #define GNSS_CFG_ENABLE_REMOTE_CONFIG 1
    #elif !defined(GNSS_CFG_ENABLE_REMOTE_CONFIG) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_ENABLE_REMOTE_CONFIG 0
    #endif

    #if !defined(GNSS_CFG_TRANSPORT_MODE)
        #if defined(CONFIG_GNSS_TRANSPORT_MODE_PTY_MASTER)
            #define GNSS_CFG_TRANSPORT_MODE GNSS_TRANSPORT_MODE_PTY_MASTER
        #elif defined(CONFIG_GNSS_TRANSPORT_MODE_PTY_SLAVE)
            #define GNSS_CFG_TRANSPORT_MODE GNSS_TRANSPORT_MODE_PTY_SLAVE
        #elif defined(CONFIG_GNSS_TRANSPORT_MODE_UART)
            #define GNSS_CFG_TRANSPORT_MODE GNSS_TRANSPORT_MODE_UART
        #endif
    #endif
    #if !defined(GNSS_CFG_UART0_DEVICE) && defined(CONFIG_GNSS_UART0_DEVICE)
        #define GNSS_CFG_UART0_DEVICE CONFIG_GNSS_UART0_DEVICE
    #endif
    #if !defined(GNSS_CFG_UART0_BAUD) && defined(CONFIG_GNSS_UART0_BAUD)
        #define GNSS_CFG_UART0_BAUD CONFIG_GNSS_UART0_BAUD
    #endif
    #if !defined(GNSS_CFG_UART1_DEVICE) && defined(CONFIG_GNSS_UART1_DEVICE)
        #define GNSS_CFG_UART1_DEVICE CONFIG_GNSS_UART1_DEVICE
    #endif
    #if !defined(GNSS_CFG_UART1_BAUD) && defined(CONFIG_GNSS_UART1_BAUD)
        #define GNSS_CFG_UART1_BAUD CONFIG_GNSS_UART1_BAUD
    #endif
    #if !defined(GNSS_CFG_AUTO_BAUD) && defined(CONFIG_GNSS_AUTO_BAUD)
        #define GNSS_CFG_AUTO_BAUD 1
    #elif !defined(GNSS_CFG_AUTO_BAUD) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_AUTO_BAUD 0
    #endif

    #if !defined(GNSS_CFG_UBX_CONFIG_FILE) && defined(CONFIG_GNSS_UBX_CONFIG_FILE)
        #define GNSS_CFG_UBX_CONFIG_FILE CONFIG_GNSS_UBX_CONFIG_FILE
    #endif
    #if !defined(GNSS_CFG_VALSET_LAYERS) && defined(CONFIG_GNSS_VALSET_LAYERS)
        #define GNSS_CFG_VALSET_LAYERS CONFIG_GNSS_VALSET_LAYERS
    #endif
    #if !defined(GNSS_CFG_SYNC_ENABLED) && defined(CONFIG_GNSS_SYNC_ENABLED)
        #define GNSS_CFG_SYNC_ENABLED 1
    #elif !defined(GNSS_CFG_SYNC_ENABLED) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_SYNC_ENABLED 0
    #endif
    #if !defined(GNSS_CFG_FORCE_WRITE) && defined(CONFIG_GNSS_FORCE_WRITE)
        #define GNSS_CFG_FORCE_WRITE 1
    #elif !defined(GNSS_CFG_FORCE_WRITE) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_FORCE_WRITE 0
    #endif

    #if !defined(GNSS_CFG_RESET_GPIO) && defined(CONFIG_GNSS_RESET_GPIO)
        #define GNSS_CFG_RESET_GPIO CONFIG_GNSS_RESET_GPIO
    #endif
    #if !defined(GNSS_CFG_RESET_ASSERT_HIGH) && defined(CONFIG_GNSS_RESET_ASSERT_HIGH)
        #define GNSS_CFG_RESET_ASSERT_HIGH 1
    #elif !defined(GNSS_CFG_RESET_ASSERT_HIGH) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_RESET_ASSERT_HIGH 0
    #endif

    #if !defined(GNSS_CFG_RECORD_PREFIX) && defined(CONFIG_GNSS_RECORD_PREFIX)
        #define GNSS_CFG_RECORD_PREFIX CONFIG_GNSS_RECORD_PREFIX
    #endif
    #if !defined(GNSS_CFG_RECORD_ON_BOOT) && defined(CONFIG_GNSS_RECORD_ON_BOOT)
        #define GNSS_CFG_RECORD_ON_BOOT 1
    #elif !defined(GNSS_CFG_RECORD_ON_BOOT) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_RECORD_ON_BOOT 0
    #endif

    #if !defined(GNSS_CFG_REPLAY_PREFIX) && defined(CONFIG_GNSS_REPLAY_PREFIX)
        #define GNSS_CFG_REPLAY_PREFIX CONFIG_GNSS_REPLAY_PREFIX
    #endif
    #if !defined(GNSS_CFG_REPLAY_ON_BOOT) && defined(CONFIG_GNSS_REPLAY_ON_BOOT)
        #define GNSS_CFG_REPLAY_ON_BOOT 1
    #elif !defined(GNSS_CFG_REPLAY_ON_BOOT) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_REPLAY_ON_BOOT 0
    #endif
    #if !defined(GNSS_CFG_REPLAY_BPS) && defined(CONFIG_GNSS_REPLAY_BPS)
        #define GNSS_CFG_REPLAY_BPS CONFIG_GNSS_REPLAY_BPS
    #endif
    #if !defined(GNSS_CFG_REPLAY_LOOP) && defined(CONFIG_GNSS_REPLAY_LOOP)
        #define GNSS_CFG_REPLAY_LOOP 1
    #elif !defined(GNSS_CFG_REPLAY_LOOP) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_REPLAY_LOOP 0
    #endif

    #if !defined(GNSS_CFG_DIAG_L1_SEC) && defined(CONFIG_GNSS_DIAG_L1_SEC)
        #define GNSS_CFG_DIAG_L1_SEC CONFIG_GNSS_DIAG_L1_SEC
    #endif
    #if !defined(GNSS_CFG_DIAG_L2_SEC) && defined(CONFIG_GNSS_DIAG_L2_SEC)
        #define GNSS_CFG_DIAG_L2_SEC CONFIG_GNSS_DIAG_L2_SEC
    #endif
    #if !defined(GNSS_CFG_DIAG_L3_SEC) && defined(CONFIG_GNSS_DIAG_L3_SEC)
        #define GNSS_CFG_DIAG_L3_SEC CONFIG_GNSS_DIAG_L3_SEC
    #endif

    #if !defined(GNSS_CFG_WAYPOINT_FILE) && defined(CONFIG_GNSS_WAYPOINT_FILE)
        #define GNSS_CFG_WAYPOINT_FILE CONFIG_GNSS_WAYPOINT_FILE
    #endif
    #if !defined(GNSS_CFG_WAYPOINT_DISTANCE_M) && defined(CONFIG_GNSS_WAYPOINT_DISTANCE_M)
        #define GNSS_CFG_WAYPOINT_DISTANCE_M CONFIG_GNSS_WAYPOINT_DISTANCE_M
    #endif
    #if !defined(GNSS_CFG_WAYPOINT_PORT) && defined(CONFIG_GNSS_WAYPOINT_PORT)
        #define GNSS_CFG_WAYPOINT_PORT CONFIG_GNSS_WAYPOINT_PORT
    #endif
    #if !defined(GNSS_CFG_STATISTIC_ON_BOOT) && defined(CONFIG_GNSS_STATISTIC_ON_BOOT)
        #define GNSS_CFG_STATISTIC_ON_BOOT 1
    #elif !defined(GNSS_CFG_STATISTIC_ON_BOOT) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_STATISTIC_ON_BOOT 0
    #endif
    #if !defined(GNSS_CFG_STATISTIC_REPORT_MS) && defined(CONFIG_GNSS_STATISTIC_REPORT_MS)
        #define GNSS_CFG_STATISTIC_REPORT_MS CONFIG_GNSS_STATISTIC_REPORT_MS
    #endif
    #if !defined(GNSS_CFG_STATISTIC_CPU_PERIOD_MS) && defined(CONFIG_GNSS_STATISTIC_CPU_PERIOD_MS)
        #define GNSS_CFG_STATISTIC_CPU_PERIOD_MS CONFIG_GNSS_STATISTIC_CPU_PERIOD_MS
    #endif
    #if !defined(GNSS_CFG_STATISTIC_PVT_PERIOD_MS) && defined(CONFIG_GNSS_STATISTIC_PVT_PERIOD_MS)
        #define GNSS_CFG_STATISTIC_PVT_PERIOD_MS CONFIG_GNSS_STATISTIC_PVT_PERIOD_MS
    #endif

    #if !defined(GNSS_CFG_CHINA_SHIFT) && defined(CONFIG_GNSS_CHINA_SHIFT)
        #define GNSS_CFG_CHINA_SHIFT 1
    #elif !defined(GNSS_CFG_CHINA_SHIFT) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_CHINA_SHIFT 0
    #endif
    #if !defined(GNSS_CFG_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS) && defined(CONFIG_GNSS_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS)
        #define GNSS_CFG_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS 1
    #elif !defined(GNSS_CFG_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS) && defined(CONFIG_LOCATION_SERVICE)
        #define GNSS_CFG_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS 0
    #endif

    #if !defined(GNSS_CFG_LOG_LEVEL) && defined(CONFIG_GNSS_LOG_LEVEL)
        #define GNSS_CFG_LOG_LEVEL CONFIG_GNSS_LOG_LEVEL
    #endif
    #if !defined(GNSS_CFG_TICK_PERIOD_MS) && defined(CONFIG_GNSS_TICK_PERIOD_MS)
        #define GNSS_CFG_TICK_PERIOD_MS CONFIG_GNSS_TICK_PERIOD_MS
    #endif

    #if !defined(GNSS_CFG_UART_RING_SIZE) && defined(CONFIG_GNSS_UART_RING_SIZE)
        #define GNSS_CFG_UART_RING_SIZE CONFIG_GNSS_UART_RING_SIZE
    #endif
    #if !defined(GNSS_CFG_UART_DMA_BUF_SIZE) && defined(CONFIG_GNSS_UART_DMA_BUF_SIZE)
        #define GNSS_CFG_UART_DMA_BUF_SIZE CONFIG_GNSS_UART_DMA_BUF_SIZE
    #endif
    #if !defined(GNSS_CFG_READ_CHUNK) && defined(CONFIG_GNSS_READ_CHUNK)
        #define GNSS_CFG_READ_CHUNK CONFIG_GNSS_READ_CHUNK
    #endif
    #if !defined(GNSS_CFG_RECORDER_SLOTS) && defined(CONFIG_GNSS_RECORDER_SLOTS)
        #define GNSS_CFG_RECORDER_SLOTS CONFIG_GNSS_RECORDER_SLOTS
    #endif
    #if !defined(GNSS_CFG_UBX_MAX_PAYLOAD) && defined(CONFIG_GNSS_UBX_MAX_PAYLOAD)
        #define GNSS_CFG_UBX_MAX_PAYLOAD CONFIG_GNSS_UBX_MAX_PAYLOAD
    #endif
    #if !defined(GNSS_CFG_WAYPOINT_CAPACITY) && defined(CONFIG_GNSS_WAYPOINT_CAPACITY)
        #define GNSS_CFG_WAYPOINT_CAPACITY CONFIG_GNSS_WAYPOINT_CAPACITY
    #endif
    #if !defined(GNSS_CFG_VALSET_QUEUE_CAPACITY) && defined(CONFIG_GNSS_VALSET_QUEUE_CAPACITY)
        #define GNSS_CFG_VALSET_QUEUE_CAPACITY CONFIG_GNSS_VALSET_QUEUE_CAPACITY
    #endif
    #if !defined(GNSS_CFG_REMOTE_CONFIG_MAX_PAYLOAD) && defined(CONFIG_GNSS_REMOTE_CONFIG_MAX_PAYLOAD)
        #define GNSS_CFG_REMOTE_CONFIG_MAX_PAYLOAD CONFIG_GNSS_REMOTE_CONFIG_MAX_PAYLOAD
    #endif
    #if !defined(GNSS_CFG_REMOTE_CONFIG_QUEUE_DEPTH) && defined(CONFIG_GNSS_REMOTE_CONFIG_QUEUE_DEPTH)
        #define GNSS_CFG_REMOTE_CONFIG_QUEUE_DEPTH CONFIG_GNSS_REMOTE_CONFIG_QUEUE_DEPTH
    #endif
    #if !defined(GNSS_CFG_CLI_OPTIONS) && defined(CONFIG_GNSS_CLI_OPTIONS)
        #define GNSS_CFG_CLI_OPTIONS 1
    #endif
    #if !defined(GNSS_CFG_DEFAULT_STACK_SIZE) && defined(CONFIG_GNSS_DEFAULT_STACK_SIZE)
        #define GNSS_CFG_DEFAULT_STACK_SIZE CONFIG_GNSS_DEFAULT_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_WORKER_POOL_STACK_SIZE) && defined(CONFIG_GNSS_WORKER_POOL_STACK_SIZE)
        #define GNSS_CFG_WORKER_POOL_STACK_SIZE CONFIG_GNSS_WORKER_POOL_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_PORT_RECEIVER_STACK_SIZE) && defined(CONFIG_GNSS_PORT_RECEIVER_STACK_SIZE)
        #define GNSS_CFG_PORT_RECEIVER_STACK_SIZE CONFIG_GNSS_PORT_RECEIVER_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_RECORDER_STACK_SIZE) && defined(CONFIG_GNSS_RECORDER_STACK_SIZE)
        #define GNSS_CFG_RECORDER_STACK_SIZE CONFIG_GNSS_RECORDER_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_CONTROLLER_STACK_SIZE) && defined(CONFIG_GNSS_CONTROLLER_STACK_SIZE)
        #define GNSS_CFG_CONTROLLER_STACK_SIZE CONFIG_GNSS_CONTROLLER_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_LOCATION_LOGGER_STACK_SIZE) && defined(CONFIG_GNSS_LOCATION_LOGGER_STACK_SIZE)
        #define GNSS_CFG_LOCATION_LOGGER_STACK_SIZE CONFIG_GNSS_LOCATION_LOGGER_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_DIAGNOSTIC_STACK_SIZE) && defined(CONFIG_GNSS_DIAGNOSTIC_STACK_SIZE)
        #define GNSS_CFG_DIAGNOSTIC_STACK_SIZE CONFIG_GNSS_DIAGNOSTIC_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_WAYPOINT_LIST_STACK_SIZE) && defined(CONFIG_GNSS_WAYPOINT_LIST_STACK_SIZE)
        #define GNSS_CFG_WAYPOINT_LIST_STACK_SIZE CONFIG_GNSS_WAYPOINT_LIST_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_STATISTIC_STACK_SIZE) && defined(CONFIG_GNSS_STATISTIC_STACK_SIZE)
        #define GNSS_CFG_STATISTIC_STACK_SIZE CONFIG_GNSS_STATISTIC_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_PERF_MONITOR_STACK_SIZE) && defined(CONFIG_GNSS_PERF_MONITOR_STACK_SIZE)
        #define GNSS_CFG_PERF_MONITOR_STACK_SIZE CONFIG_GNSS_PERF_MONITOR_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_TICK_STACK_SIZE) && defined(CONFIG_GNSS_TICK_STACK_SIZE)
        #define GNSS_CFG_TICK_STACK_SIZE CONFIG_GNSS_TICK_STACK_SIZE
    #endif
    #if !defined(GNSS_CFG_REMOTE_CONFIG_STACK_SIZE) && defined(CONFIG_GNSS_REMOTE_CONFIG_STACK_SIZE)
        #define GNSS_CFG_REMOTE_CONFIG_STACK_SIZE CONFIG_GNSS_REMOTE_CONFIG_STACK_SIZE
    #endif

#endif // CASTLE_USING_ZEPHYR

/**
 * @name Compile-Time Feature Enable Defaults
 * @brief Default `0`/`1` switches seeding `enabled` fields in `gnss::config::*` structs.
 *
 * Keeping feature switches as configuration defaults rather than `#ifdef` class guards preserves
 * `service_graph` layout and public C++ signatures across all build variants while still stopping
 * disabled worker threads and short-circuiting disabled runtime paths.
 * @{
 */
#if !defined(GNSS_CFG_ENABLE_UART1)
    /** @brief Default enable flag (`1`/`0`) for host port 0 (receiver UART1, primary control + stream port). */
    #define GNSS_CFG_ENABLE_UART1 1
#endif
#if !defined(GNSS_CFG_ENABLE_UART2)
    /** @brief Default enable flag (`1`/`0`) for host port 1 (receiver UART2, auxiliary stream port). */
    #define GNSS_CFG_ENABLE_UART2 1
#endif
#if !defined(GNSS_CFG_ENABLE_CHIP_CONTROL)
    /** @brief Default enable flag (`1`/`0`) for outbound UBX commands, config sync, and L2/L3 reset recovery. */
    #define GNSS_CFG_ENABLE_CHIP_CONTROL 1
#endif
#if !defined(GNSS_CFG_ENABLE_RECORD)
    /** @brief Default enable flag (`1`/`0`) for lock-free raw UART stream recording (`.rec` files). */
    #define GNSS_CFG_ENABLE_RECORD 1
#endif
#if !defined(GNSS_CFG_ENABLE_REPLAY)
    /** @brief Default enable flag (`1`/`0`) for raw `.rec` file stream replay mode. */
    #define GNSS_CFG_ENABLE_REPLAY 1
#endif
#if !defined(GNSS_CFG_ENABLE_DIAGNOSTIC)
    /** @brief Default enable flag (`1`/`0`) for `service::diagnostic` stall detection and recovery escalation. */
    #define GNSS_CFG_ENABLE_DIAGNOSTIC 1
#endif
#if !defined(GNSS_CFG_ENABLE_WAYPOINT_LIST)
    /** @brief Default enable flag (`1`/`0`) for `service::waypoint_list` distance/turn pearl recording. */
    #define GNSS_CFG_ENABLE_WAYPOINT_LIST 1
#endif
#if !defined(GNSS_CFG_ENABLE_STATISTIC)
    /** @brief Default enable flag (`1`/`0`) for `service::statistic` CPU, memory, jitter, and top-k telemetry. */
    #define GNSS_CFG_ENABLE_STATISTIC 1
#endif
#if !defined(GNSS_CFG_ENABLE_LOCATION_LOGGER)
    /** @brief Default enable flag (`1`/`0`) for `service::location_logger` asynchronous data-store logging. */
    #define GNSS_CFG_ENABLE_LOCATION_LOGGER 1
#endif
#if !defined(GNSS_CFG_ENABLE_REMOTE_CONFIG)
    /** @brief Default enable flag (`1`/`0`) for `service::remote_config` runtime UBX configuration control. */
    #define GNSS_CFG_ENABLE_REMOTE_CONFIG 1
#endif
/** @} */

/**
 * @name Transport Endpoints and Baud Rate Defaults
 * @brief Default device paths/bindings, initial UART speeds, and automatic baud-rate detection policy.
 * @{
 */
/** @brief Compile-time serial transport mode (`GNSS_TRANSPORT_MODE_UART`, `_PTY_SLAVE`, or `_PTY_MASTER`). */
#if !defined(GNSS_CFG_TRANSPORT_MODE)
    #define GNSS_CFG_TRANSPORT_MODE GNSS_TRANSPORT_MODE_UART
#endif

#if (GNSS_CFG_TRANSPORT_MODE != GNSS_TRANSPORT_MODE_UART) \
    && (GNSS_CFG_TRANSPORT_MODE != GNSS_TRANSPORT_MODE_PTY_SLAVE) \
    && (GNSS_CFG_TRANSPORT_MODE != GNSS_TRANSPORT_MODE_PTY_MASTER)
    #error "GNSS_CFG_TRANSPORT_MODE must be GNSS_TRANSPORT_MODE_UART (0), GNSS_TRANSPORT_MODE_PTY_SLAVE (1), or GNSS_TRANSPORT_MODE_PTY_MASTER (2)."
#endif

#if (GNSS_CFG_TRANSPORT_MODE != GNSS_TRANSPORT_MODE_UART) && !CASTLE_USING_POSIX_APIS
    #error "PTY simulation transport modes require POSIX APIs (Linux or Zephyr native_sim with external/native libc)."
#endif

/** @brief Default device path, PTY symlink/path, or Zephyr devicetree chosen alias for host port 0. */
#if !defined(GNSS_CFG_UART0_DEVICE)
    #if (GNSS_CFG_TRANSPORT_MODE != GNSS_TRANSPORT_MODE_UART)
        #define GNSS_CFG_UART0_DEVICE "/tmp/gnss0"
    #elif CASTLE_USING_ZEPHYR
        #define GNSS_CFG_UART0_DEVICE "zephyr,gnss-uart"
    #else
        #define GNSS_CFG_UART0_DEVICE "/dev/ttyS1"
    #endif
#endif

/** @brief Default initial baud rate [bps] for host port 0 (control UART). */
#if !defined(GNSS_CFG_UART0_BAUD)
    #if CASTLE_USING_ZEPHYR
        #if DT_HAS_CHOSEN(zephyr_gnss_uart) && DT_NODE_HAS_PROP(DT_CHOSEN(zephyr_gnss_uart), current_speed)
            #define GNSS_CFG_UART0_BAUD DT_PROP(DT_CHOSEN(zephyr_gnss_uart), current_speed)
        #else
            #define GNSS_CFG_UART0_BAUD 115200U
        #endif
    #else
        #define GNSS_CFG_UART0_BAUD 115200U
    #endif
#endif

/** @brief Default device path or Zephyr devicetree chosen alias for host port 1 (empty disables port 1). */
#if !defined(GNSS_CFG_UART1_DEVICE)
    #if CASTLE_USING_ZEPHYR
        #if DT_HAS_CHOSEN(zephyr_gnss_uart_aux)
            #define GNSS_CFG_UART1_DEVICE "zephyr,gnss-uart-aux"
        #else
            #define GNSS_CFG_UART1_DEVICE ""
        #endif
    #else
        #define GNSS_CFG_UART1_DEVICE ""
    #endif
#endif

/** @brief Default initial baud rate [bps] for host port 1 (auxiliary data UART). */
#if !defined(GNSS_CFG_UART1_BAUD)
    #if CASTLE_USING_ZEPHYR
        #if DT_HAS_CHOSEN(zephyr_gnss_uart_aux) && DT_NODE_HAS_PROP(DT_CHOSEN(zephyr_gnss_uart_aux), current_speed)
            #define GNSS_CFG_UART1_BAUD DT_PROP(DT_CHOSEN(zephyr_gnss_uart_aux), current_speed)
        #else
            #define GNSS_CFG_UART1_BAUD 115200U
        #endif
    #else
        #define GNSS_CFG_UART1_BAUD 115200U
    #endif
#endif

/** @brief Default enable flag (`1`/`0`) for automatic UART baud-rate hunting on unparseable input. */
#if !defined(GNSS_CFG_AUTO_BAUD)
    #define GNSS_CFG_AUTO_BAUD 1
#endif
/** @} */

/**
 * @name UBX Configuration Synchronization Defaults
 * @brief Default INI configuration path, target memory layers, and boot synchronization policy.
 * @{
 */
/** @brief Default filesystem path to the desired u-blox INI configuration file (empty disables file load). */
#if !defined(GNSS_CFG_UBX_CONFIG_FILE)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_UBX_CONFIG_FILE ""
    #else
        #define GNSS_CFG_UBX_CONFIG_FILE "/etc/ubx_config.cfg"
    #endif
#endif

/** @brief Default `UBX-CFG-VALSET` layer bitmask (`0x01` RAM, `0x02` BBR, `0x04` Flash). */
#if !defined(GNSS_CFG_VALSET_LAYERS)
    #define GNSS_CFG_VALSET_LAYERS 1U
#endif

/** @brief Default enable flag (`1`/`0`) for boot-time and post-resume UBX configuration synchronization. */
#if !defined(GNSS_CFG_SYNC_ENABLED)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_SYNC_ENABLED 0
    #else
        #define GNSS_CFG_SYNC_ENABLED 1
    #endif
#endif

/** @brief Default flag (`1`/`0`) to write all config keys via `CFG-VALSET` without `CFG-VALGET` diffing. */
#if !defined(GNSS_CFG_FORCE_WRITE)
    #define GNSS_CFG_FORCE_WRITE 0
#endif
/** @} */

/**
 * @name Hardware Reset and Recovery Defaults
 * @brief Default `RESET_N` GPIO endpoint and assertion polarity for Level-3 hardware recovery.
 * @{
 */
/** @brief Default Linux sysfs GPIO `value` path or Zephyr devicetree alias for receiver `RESET_N`. */
#if !defined(GNSS_CFG_RESET_GPIO)
    #if CASTLE_USING_ZEPHYR
        #if DT_HAS_CHOSEN(zephyr_gnss_reset)
            #define GNSS_CFG_RESET_GPIO "zephyr,gnss-reset"
        #else
            #define GNSS_CFG_RESET_GPIO ""
        #endif
    #else
        #define GNSS_CFG_RESET_GPIO "/sys/devices/platform/gnss/reset_n"
    #endif
#endif

/** @brief Default `RESET_N` assertion polarity (`0` = active-low `0->1`, `1` = active-high `1->0`). */
#if !defined(GNSS_CFG_RESET_ASSERT_HIGH)
    #define GNSS_CFG_RESET_ASSERT_HIGH 0
#endif
/** @} */

/**
 * @name Raw Stream Recording and Replay Defaults
 * @brief Default file prefixes, boot-activation flags, and replay pacing parameters.
 * @{
 */
/** @brief Default file path prefix (`<prefix>.port<N>.rec`) used when raw UART recording is enabled. */
#if !defined(GNSS_CFG_RECORD_PREFIX)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_RECORD_PREFIX ""
    #else
        #define GNSS_CFG_RECORD_PREFIX "/tmp/gnss_record"
    #endif
#endif

/** @brief Default flag (`1`/`0`) to start raw UART recording automatically during `init()`. */
#if !defined(GNSS_CFG_RECORD_ON_BOOT)
    #define GNSS_CFG_RECORD_ON_BOOT 0
#endif

/** @brief Default file path prefix (`<prefix>.port<N>.rec`) or direct file path for stream replay. */
#if !defined(GNSS_CFG_REPLAY_PREFIX)
    #define GNSS_CFG_REPLAY_PREFIX ""
#endif

/** @brief Default flag (`1`/`0`) to enter `.rec` stream replay mode automatically at boot. */
#if !defined(GNSS_CFG_REPLAY_ON_BOOT)
    #define GNSS_CFG_REPLAY_ON_BOOT 0
#endif

/** @brief Default replay throughput limit in bytes/second (`0U` = unthrottled maximum bandwidth). */
#if !defined(GNSS_CFG_REPLAY_BPS)
    #define GNSS_CFG_REPLAY_BPS 0U
#endif

/** @brief Default flag (`1`/`0`) to rewind and loop `.rec` replay files upon reaching end-of-file. */
#if !defined(GNSS_CFG_REPLAY_LOOP)
    #define GNSS_CFG_REPLAY_LOOP 0
#endif
/** @} */

/**
 * @name Service-Layer Feature and Logging Defaults
 * @brief Thresholds, periods, persistence paths, datum policy, and minimum log level defaults.
 * @{
 */
/** @brief Default silence/no-PVT threshold in seconds before triggering Level-1 UART reopen recovery. */
#if !defined(GNSS_CFG_DIAG_L1_SEC)
    #define GNSS_CFG_DIAG_L1_SEC 5U
#endif

/** @brief Default stall duration in seconds before triggering Level-2 `UBX-CFG-RST` cold-start recovery. */
#if !defined(GNSS_CFG_DIAG_L2_SEC)
    #define GNSS_CFG_DIAG_L2_SEC 10U
#endif

/** @brief Default stall duration in seconds before triggering Level-3 hardware `RESET_N` pulse recovery. */
#if !defined(GNSS_CFG_DIAG_L3_SEC)
    #define GNSS_CFG_DIAG_L3_SEC 20U
#endif

/** @brief Default CSV output path for `service::waypoint_list` persistence (empty disables disk writes). */
#if !defined(GNSS_CFG_WAYPOINT_FILE)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_WAYPOINT_FILE ""
    #else
        #define GNSS_CFG_WAYPOINT_FILE "/tmp/location_service_waypoint_list.csv"
    #endif
#endif

/** @brief Default minimum WGS-84 geodesic distance in meters between consecutive recorded waypoints. */
#if !defined(GNSS_CFG_WAYPOINT_DISTANCE_M)
    #define GNSS_CFG_WAYPOINT_DISTANCE_M 50U
#endif

/** @brief Default UART port index (`0U` or `1U`) supplying fixes to `service::waypoint_list`. */
#if !defined(GNSS_CFG_WAYPOINT_PORT)
    #define GNSS_CFG_WAYPOINT_PORT ((GNSS_CFG_ENABLE_UART1) ? 0U : 1U)
#endif

/** @brief Default flag (`1`/`0`) to enable `service::statistic` collection automatically at boot. */
#if !defined(GNSS_CFG_STATISTIC_ON_BOOT)
    #define GNSS_CFG_STATISTIC_ON_BOOT 0
#endif

/** @brief Default periodic telemetry report emission interval in milliseconds for `service::statistic`. */
#if !defined(GNSS_CFG_STATISTIC_REPORT_MS)
    #define GNSS_CFG_STATISTIC_REPORT_MS 5000U
#endif

/** @brief Default CPU and memory sampling interval in milliseconds for `gnss_perf_mon`. */
#if !defined(GNSS_CFG_STATISTIC_CPU_PERIOD_MS)
    #define GNSS_CFG_STATISTIC_CPU_PERIOD_MS 1000U
#endif

/** @brief Default nominal PVT arrival period in milliseconds (`0U` = auto-detect from `iTOW` deltas). */
#if !defined(GNSS_CFG_STATISTIC_PVT_PERIOD_MS)
    #define GNSS_CFG_STATISTIC_PVT_PERIOD_MS 100U
#endif

/** @brief Default enable flag (`1`/`0`) for mainland China WGS-84 to GCJ-02 coordinate transformation. */
#if !defined(GNSS_CFG_CHINA_SHIFT)
    #if defined(GNSS_CFG_ENABLE_CHINA_SHIFT)
        #define GNSS_CFG_CHINA_SHIFT GNSS_CFG_ENABLE_CHINA_SHIFT
    #else
        #define GNSS_CFG_CHINA_SHIFT 1
    #endif
#endif
/** @brief Alias macro mirroring `GNSS_CFG_CHINA_SHIFT` for uniform `GNSS_CFG_ENABLE_*` naming. */
#if !defined(GNSS_CFG_ENABLE_CHINA_SHIFT)
    #define GNSS_CFG_ENABLE_CHINA_SHIFT GNSS_CFG_CHINA_SHIFT
#endif

/** @brief Default flag (`1`/`0`) to reject `service::remote_config` JSON/XML payloads containing unbound keys. */
#if !defined(GNSS_CFG_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS)
    #define GNSS_CFG_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS 0
#endif

/** @brief Default process-wide minimum log severity (`0` debug, `1` info, `2` warning, `3` error). */
#if !defined(GNSS_CFG_LOG_LEVEL)
    #define GNSS_CFG_LOG_LEVEL 1U
#endif

/** @brief Default nominal system tick interval in milliseconds for `platform::tick_source`. */
#if !defined(GNSS_CFG_TICK_PERIOD_MS)
    #define GNSS_CFG_TICK_PERIOD_MS 10U
#endif

#if (GNSS_CFG_TICK_PERIOD_MS <= 0)
    #error "GNSS_CFG_TICK_PERIOD_MS must be greater than 0."
#endif
/** @} */

/**
 * @name Command-Line Interface Defaults
 * @{
 */
/** @brief Default flag (`1`/`0`) enabling optional POSIX command-line override support when compiled in. */
#if !defined(GNSS_CFG_CLI_OPTIONS)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_CLI_OPTIONS 0
    #else
        #define GNSS_CFG_CLI_OPTIONS 1
    #endif
#endif
/** @} */

/**
 * @name Static Buffer and Container Capacities
 * @brief Compile-time memory bounds tuned separately for Embedded Linux and Zephyr RTOS targets.
 * @{
 */
/** @brief Zephyr UART software ring-buffer byte capacity (`castle::io::uart::zephyr_uart`). */
#if !defined(GNSS_CFG_UART_RING_SIZE)
    #define GNSS_CFG_UART_RING_SIZE 2048U
#endif

/** @brief Zephyr UART async DMA ping-pong receive buffer size in bytes. */
#if !defined(GNSS_CFG_UART_DMA_BUF_SIZE)
    #define GNSS_CFG_UART_DMA_BUF_SIZE 256U
#endif

/** @brief Per-read byte buffer capacity in `hal::port_receiver` (`4096U` Linux, `512U` Zephyr). */
#if !defined(GNSS_CFG_READ_CHUNK)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_READ_CHUNK 512U
    #else
        #define GNSS_CFG_READ_CHUNK 4096U
    #endif
#endif

/** @brief Number of `1024`-byte SPSC capture ring slots per UART port in `hal::recorder`. */
#if !defined(GNSS_CFG_RECORDER_SLOTS)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_RECORDER_SLOTS 4U
    #else
        #define GNSS_CFG_RECORDER_SLOTS 64U
    #endif
#endif

/** @brief Maximum UBX frame payload size in bytes accepted by `hal::ubx_stream`'s parser. */
#if !defined(GNSS_CFG_UBX_MAX_PAYLOAD)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_UBX_MAX_PAYLOAD 2048U
    #else
        #define GNSS_CFG_UBX_MAX_PAYLOAD 8192U
    #endif
#endif

/** @brief Fixed ring-buffer capacity (maximum stored pearls) of `service::waypoint_list`. */
#if !defined(GNSS_CFG_WAYPOINT_CAPACITY)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_WAYPOINT_CAPACITY 10U
    #else
        #define GNSS_CFG_WAYPOINT_CAPACITY 10U
    #endif
#endif

/** @brief Maximum queued `UBX-CFG-VALSET` transaction chunks in `hal::ubx_controller`. */
#if !defined(GNSS_CFG_VALSET_QUEUE_CAPACITY)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_VALSET_QUEUE_CAPACITY 4U
    #else
        #define GNSS_CFG_VALSET_QUEUE_CAPACITY 8U
    #endif
#endif

/** @brief Maximum byte length of a single JSON/XML payload accepted by `service::remote_config`. */
#if !defined(GNSS_CFG_REMOTE_CONFIG_MAX_PAYLOAD)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_REMOTE_CONFIG_MAX_PAYLOAD 512U
    #else
        #define GNSS_CFG_REMOTE_CONFIG_MAX_PAYLOAD 32768U
    #endif
#endif

/** @brief Maximum DOM node count for `service::remote_config` JSON/XML workspaces. */
#if !defined(GNSS_CFG_REMOTE_CONFIG_MAX_NODES)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_REMOTE_CONFIG_MAX_NODES 96U
    #else
        #define GNSS_CFG_REMOTE_CONFIG_MAX_NODES 2048U
    #endif
#endif

/** @brief Maximum XML attribute count for `service::remote_config` XML workspace. */
#if !defined(GNSS_CFG_REMOTE_CONFIG_MAX_ATTRIBUTES)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_REMOTE_CONFIG_MAX_ATTRIBUTES 96U
    #else
        #define GNSS_CFG_REMOTE_CONFIG_MAX_ATTRIBUTES 512U
    #endif
#endif

/** @brief Maximum nesting depth for `service::remote_config` JSON/XML DOM parsers. */
#if !defined(GNSS_CFG_REMOTE_CONFIG_MAX_DEPTH)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_REMOTE_CONFIG_MAX_DEPTH 8U
    #else
        #define GNSS_CFG_REMOTE_CONFIG_MAX_DEPTH 12U
    #endif
#endif

/** @brief Maximum queued JSON/XML configuration payloads in `service::remote_config`. */
#if !defined(GNSS_CFG_REMOTE_CONFIG_QUEUE_DEPTH)
    #define GNSS_CFG_REMOTE_CONFIG_QUEUE_DEPTH 4U
#endif
/** @} */

/**
 * @name Deterministic Worker Thread Stack Sizes
 * @brief Per-component background thread stack sizes in bytes (`0U` uses runtime/OS default).
 *
 * On POSIX, non-zero sizes are clamped to `PTHREAD_STACK_MIN` and page-aligned before
 * `pthread_attr_setstacksize()`. On Zephyr RTOS, sizes size static `K_THREAD_STACK` buffers.
 * @{
 */
/** @brief Fallback worker-thread stack size in bytes (`128 KiB` on Linux, `4 KiB` on Zephyr). */
#if !defined(GNSS_CFG_DEFAULT_STACK_SIZE)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_DEFAULT_STACK_SIZE 4096U
    #else
        #define GNSS_CFG_DEFAULT_STACK_SIZE 131072U
    #endif
#endif

/** @brief Stack size in bytes for each `platform::worker_pool` thread (`gnss_work*`). */
#if !defined(GNSS_CFG_WORKER_POOL_STACK_SIZE)
    #define GNSS_CFG_WORKER_POOL_STACK_SIZE GNSS_CFG_DEFAULT_STACK_SIZE
#endif

/** @brief Stack size in bytes for each `hal::port_receiver` thread (`gnss_rx0`, `gnss_rx1`). */
#if !defined(GNSS_CFG_PORT_RECEIVER_STACK_SIZE)
    #define GNSS_CFG_PORT_RECEIVER_STACK_SIZE GNSS_CFG_DEFAULT_STACK_SIZE
#endif

/** @brief Stack size in bytes for the `hal::recorder` file-writer thread (`gnss_rec`). */
#if !defined(GNSS_CFG_RECORDER_STACK_SIZE)
    #define GNSS_CFG_RECORDER_STACK_SIZE GNSS_CFG_DEFAULT_STACK_SIZE
#endif

/** @brief Stack size in bytes for `hal::ubx_controller` (`gnss_ctrl`; holds 8 KiB INI read buffer). */
#if !defined(GNSS_CFG_CONTROLLER_STACK_SIZE)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_CONTROLLER_STACK_SIZE 8192U
    #else
        #define GNSS_CFG_CONTROLLER_STACK_SIZE 131072U
    #endif
#endif

/** @brief Stack size in bytes for the `service::location_logger` feature thread (`location`). */
#if !defined(GNSS_CFG_LOCATION_LOGGER_STACK_SIZE)
    #define GNSS_CFG_LOCATION_LOGGER_STACK_SIZE GNSS_CFG_DEFAULT_STACK_SIZE
#endif

/** @brief Stack size in bytes for the `service::diagnostic` feature thread (`diagnostic`). */
#if !defined(GNSS_CFG_DIAGNOSTIC_STACK_SIZE)
    #define GNSS_CFG_DIAGNOSTIC_STACK_SIZE GNSS_CFG_DEFAULT_STACK_SIZE
#endif

/** @brief Stack size in bytes for the `service::waypoint_list` feature thread (`waypoint_list`). */
#if !defined(GNSS_CFG_WAYPOINT_LIST_STACK_SIZE)
    #define GNSS_CFG_WAYPOINT_LIST_STACK_SIZE GNSS_CFG_DEFAULT_STACK_SIZE
#endif

/** @brief Stack size in bytes for the `service::statistic` feature thread (`gnss_stat`). */
#if !defined(GNSS_CFG_STATISTIC_STACK_SIZE)
    #define GNSS_CFG_STATISTIC_STACK_SIZE GNSS_CFG_DEFAULT_STACK_SIZE
#endif

/** @brief Stack size in bytes for `service::statistic`'s CPU/memory sampler thread (`gnss_perf_mon`). */
#if !defined(GNSS_CFG_PERF_MONITOR_STACK_SIZE)
    #define GNSS_CFG_PERF_MONITOR_STACK_SIZE GNSS_CFG_DEFAULT_STACK_SIZE
#endif

/** @brief Stack size in bytes for the `platform::tick_source` timer thread (`gnss_tick`). */
#if !defined(GNSS_CFG_TICK_STACK_SIZE)
    #define GNSS_CFG_TICK_STACK_SIZE GNSS_CFG_DEFAULT_STACK_SIZE
#endif

/** @brief Stack size in bytes for the `service::remote_config` parser/dispatch thread (`remote_cfg`). */
#if !defined(GNSS_CFG_REMOTE_CONFIG_STACK_SIZE)
    #if CASTLE_USING_ZEPHYR
        #define GNSS_CFG_REMOTE_CONFIG_STACK_SIZE 8192U
    #else
        #define GNSS_CFG_REMOTE_CONFIG_STACK_SIZE 524288U
    #endif
#endif
/** @} */

#endif // GNSS_CONFIG_BUILD_CONFIG_HPP
