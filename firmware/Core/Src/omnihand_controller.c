#include "omnihand_controller.h"

#include "cmsis_os.h"
#include "portable.h"
#include "usbd_cdc_if.h"

#include <stdbool.h>
#include <string.h>

#define OMNIHAND_AXIS_COUNT                 10U
#define OMNIHAND_HLS_AXIS_COUNT            7U
#define OMNIHAND_SCS_AXIS_COUNT            3U

#define OMNIHAND_CAN_NODE_ID               0x009U
#define OMNIHAND_SERIAL_NODE_ID            0x0001U
#define OMNIHAND_BROADCAST_ID              0x07FFU
#define OMNIHAND_CAN_MASTER_ID_DEFAULT     0x109U
#define OMNIHAND_CAN_MASTER_ID_MAX         0x07FEU

#define OMNIHAND_SER_HDR0                  0xEEU
#define OMNIHAND_SER_HDR1                  0xAAU
#define OMNIHAND_SERVO_HDR                 0xFFU
#define OMNIHAND_SERVO_BROADCAST_ID        0xFEU

#define OMNIHAND_MAX_SERIAL_PAYLOAD        192U
#define OMNIHAND_REPLY_DATA_MAX            (OMNIHAND_MAX_SERIAL_PAYLOAD - 1U)
#define OMNIHAND_HOST_QUEUE_DEPTH          16U
#define OMNIHAND_CAN_QUEUE_DEPTH           8U
#define OMNIHAND_DEBUG_QUEUE_DEPTH         8U
#define OMNIHAND_RS485_RX_BUF_SIZE         256U
#define OMNIHAND_HLS_RX_BUF_SIZE           256U
#define OMNIHAND_SCS_RX_BUF_SIZE           256U
#define OMNIHAND_SERVO_STREAM_BUF_SIZE     512U

#define OMNIHAND_CTRL_STACK_SIZE           (1024U * 6U)
#define OMNIHAND_HOST_STACK_SIZE           (1024U * 4U)
#define OMNIHAND_CAN_STACK_SIZE            (1024U * 3U)
#define OMNIHAND_CTRL_SERVICE_PERIOD_MS    3U
#define OMNIHAND_SCS_SERVICE_PERIOD_MS     4U
#define OMNIHAND_LIMIT_RETRY_PERIOD_MS     1000U
#define OMNIHAND_HLS_FEEDBACK_GROUP_SIZE   OMNIHAND_HLS_AXIS_COUNT
#define OMNIHAND_HLS_READ_REVERSE_DIAG     0U
#define OMNIHAND_HLS_SYNC_READ_GUARD_ENABLE 0U
#define OMNIHAND_HLS_SYNC_READ_GUARD_ID    0xFDU
#define OMNIHAND_HLS_READY_DEPTH           3U
#define OMNIHAND_SCS_READY_DEPTH           (OMNIHAND_SCS_AXIS_COUNT * 3U)
#define OMNIHAND_HLS_FAST_TX_BUF_SIZE      96U
#define OMNIHAND_SCS_FAST_TX_BUF_SIZE      64U
#define OMNIHAND_HLS_FULL_FEEDBACK_LEN     15U
#define OMNIHAND_SCS_FEEDBACK_LEN          11U
#define OMNIHAND_HLS_FAST_REPLY_LEN        (OMNIHAND_HLS_FULL_FEEDBACK_LEN + 6U)
#define OMNIHAND_SCS_FAST_REPLY_LEN        (OMNIHAND_SCS_FEEDBACK_LEN + 6U)
#define OMNIHAND_FAST_FEEDBACK_WAIT_MS     4U
#define OMNIHAND_TASK_FLAG_SCS_RX_IDLE     0x00000001UL
#define OMNIHAND_TASK_FLAG_SERVO_TIMER     0x00000002UL
#define OMNIHAND_TASK_FLAG_SCS_TIMER       0x00000004UL
#define OMNIHAND_HLS_TIMER_IRQ_PRIORITY    5U
#define OMNIHAND_SCS_TIMER_IRQ_PRIORITY    6U
#define OMNIHAND_SERVO_UART_IRQ_PRIORITY   6U
#define OMNIHAND_RUNTIME_IRQ_PRIORITY      7U

#define OMNIHAND_RS485_TIMEOUT_MS          30U
#define OMNIHAND_SERVO_TIMEOUT_MS          1U
#define OMNIHAND_DMA_TX_TIMEOUT_MS         30U
#define OMNIHAND_SERVO_WRITE_ACK_MS        5U
#define OMNIHAND_USB_TX_RETRY_MS           2U
#define OMNIHAND_USB_TX_RETRY_COUNT        5U

#define OMNIHAND_TOUCH_SENSOR_COUNT        7U
#define OMNIHAND_TOUCH_MAX_RAW_LEN         102U
#define OMNIHAND_TOUCH_RECORD_HEADER_LEN   4U
#define OMNIHAND_TOUCH_I2C_TIMEOUT_MS      8U
#define OMNIHAND_TOUCH_STARTUP_DELAY_MS    1500UL
#define OMNIHAND_TOUCH_RECOVERY_DELAY_MS   100UL
#define OMNIHAND_TOUCH_SCAN_PERIOD_MS      10U
#define OMNIHAND_TOUCH_CACHE_MUTEX_WAIT_MS 2U
#define OMNIHAND_TOUCH_STACK_SIZE          (1024U * 3U)

#define OMNIHAND_PROTO_ERR_NONE            0U
#define OMNIHAND_PROTO_ERR_COMM            101U
#define OMNIHAND_PROTO_ERR_ACTUATOR        102U
#define OMNIHAND_PROTO_ERR_CALIB           104U
#define OMNIHAND_PROTO_ERR_PARAM           105U

#define OMNIHAND_CMD_SET_ENABLE            0x01U
#define OMNIHAND_CMD_GET_ENABLE            0x02U
#define OMNIHAND_CMD_SET_SINGLE_POS        0x06U
#define OMNIHAND_CMD_GET_SINGLE_POS        0x07U
#define OMNIHAND_CMD_SET_ALL_POS           0x08U
#define OMNIHAND_CMD_GET_ALL_POS           0x09U
#define OMNIHAND_CMD_GET_ALL_CURRENT       0x0AU
#define OMNIHAND_CMD_GET_ALL_SPEED         0x0BU
#define OMNIHAND_CMD_GET_ALL_TEMP          0x0CU
#define OMNIHAND_CMD_GET_ERROR             0x0DU
#define OMNIHAND_CMD_CLR_ERROR             0x0EU
#define OMNIHAND_CMD_TOUCH_SINGLE          0x11U
#define OMNIHAND_CMD_TOUCH_GROUP1          0x12U
#define OMNIHAND_CMD_TOUCH_GROUP2          0x13U
#define OMNIHAND_CMD_TOUCH_GROUP3          0x14U
#define OMNIHAND_CMD_SET_ALL_MIXED         0x32U
#define OMNIHAND_CMD_GET_FULL_STATE        0x33U
#define OMNIHAND_CMD_GET_PASSIVE_RAW       0x35U
#define OMNIHAND_CMD_GET_STATUS_PASSIVE    0x36U
#define OMNIHAND_CMD_GET_ALL_SPEED_CURRENT 0x3DU
#define OMNIHAND_CMD_SET_CONTROL_SOURCE    0x80U
#define OMNIHAND_CMD_GET_CONTROL_SOURCE    0x81U
#define OMNIHAND_CMD_SET_FRICTION_COMP     0x82U
#define OMNIHAND_CMD_GET_FRICTION_COMP     0x83U
#define OMNIHAND_CMD_CALIB_CENTER          0x84U
#define OMNIHAND_CMD_SET_CALIB_LIMITS      0x85U
#define OMNIHAND_CMD_GET_CALIB             0x86U
#define OMNIHAND_CMD_SET_CALIB_REVERSE     0x87U
#define OMNIHAND_CMD_SET_CALIB_MODE        0x8BU
#define OMNIHAND_CMD_GET_CALIB_MODE        0x8CU
#define OMNIHAND_CMD_SET_GLOBAL_ACCEL      0x8DU
#define OMNIHAND_CMD_GET_GLOBAL_ACCEL      0x8EU
#define OMNIHAND_CMD_SET_OUTPUT_MAX        0x8FU
#define OMNIHAND_CMD_GET_OUTPUT_MAX        0x90U
#define OMNIHAND_CMD_SET_POS_TARGET_TORQUE 0x91U
#define OMNIHAND_CMD_GET_POS_TARGET_TORQUE 0x92U
#define OMNIHAND_CMD_GET_SERVO_BUS_MAP     0x95U
#define OMNIHAND_CMD_RESCAN_SERVO_BUS_MAP  0x96U
#define OMNIHAND_CMD_GET_FLASH_CONFIG      0x97U
#define OMNIHAND_CMD_SET_FLASH_CONFIG      0x98U
#define OMNIHAND_CMD_SET_CAN_MASTER_ID     0x99U
#define OMNIHAND_CMD_GET_CAN_MASTER_ID     0x9AU
#define OMNIHAND_CMD_SERVO_LATENCY_TEST    0x9BU
#define OMNIHAND_CMD_GET_SIGNED_FORCE_FEEDBACK 0x9CU
#define OMNIHAND_CMD_GET_VENDOR_INFO       0xA0U
#define OMNIHAND_CMD_SET_VENDOR_INFO       0xA1U
#define OMNIHAND_CMD_SET_SERVO_PASSTHROUGH 0xA2U
#define OMNIHAND_CMD_GET_SERVO_PASSTHROUGH 0xA3U
#define OMNIHAND_CMD_SERVO_RAW_READ        0xA4U
#define OMNIHAND_CMD_SERVO_RAW_WRITE       0xA5U
#define OMNIHAND_CMD_ENTER_DEBUG           0xD0U
#define OMNIHAND_CMD_SET_PURE_FORCE        0x89U
#define OMNIHAND_CMD_GET_SERIAL            0xC2U
#define OMNIHAND_CMD_GET_MODEL_VERSION     0xCDU
#define OMNIHAND_CMD_OTA_CONTROL           0xF1U

#define OMNIHAND_SERVO_PASSTHROUGH_MAX_DATA       54U
#define OMNIHAND_SERVO_PASSTHROUGH_FLAG_EEPROM    0x01U
#define OMNIHAND_SERVO_PASSTHROUGH_RESULT_OK      0U
#define OMNIHAND_SERVO_PASSTHROUGH_RESULT_INACTIVE 1U
#define OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_LEN 2U
#define OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_BUS 3U
#define OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_ID  4U
#define OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_DATA_LEN 5U
#define OMNIHAND_SERVO_PASSTHROUGH_RESULT_IO      6U
#define OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_FLAGS 7U
#define OMNIHAND_SERVO_PASSTHROUGH_RESULT_BLOCKED 8U

#define OMNIHAND_LOGICAL_MIN_POSITION      0U
#define OMNIHAND_LOGICAL_CENTER_POSITION   2047U
#define OMNIHAND_LOGICAL_MAX_POSITION      4096U

#define OMNIHAND_HLS_PHYSICAL_MAX_POSITION 4095U
#define OMNIHAND_SCS_PHYSICAL_MAX_POSITION 1023U

#define OMNIHAND_CALIB_FLASH_MAGIC         0x4F484341UL
#define OMNIHAND_CALIB_FLASH_VERSION       1U
#define OMNIHAND_CALIB_AXIS_FLAG_VALID     0x0001U
#define OMNIHAND_CALIB_FLASH_ADDR          (FLASH_BASE + FLASH_SIZE - FLASH_PAGE_SIZE)
#define OMNIHAND_VENDOR_INFO_FLASH_ADDR    (FLASH_BASE + 0x7F000UL)
#define OMNIHAND_VENDOR_INFO_SERIAL_OFFSET 1U
#define OMNIHAND_VENDOR_INFO_SERIAL_LEN    19U
#define OMNIHAND_VENDOR_INFO_SW_OFFSET     20U
#define OMNIHAND_VENDOR_INFO_HW_OFFSET     23U
#define OMNIHAND_VENDOR_INFO_DOF_OFFSET    26U
#define OMNIHAND_VENDOR_INFO_PAGE_LEN      FLASH_PAGE_SIZE
#define OMNIHAND_VENDOR_INFO_MAGIC         0x4449484FUL
#define OMNIHAND_VENDOR_INFO_FLAG_TYPE     0x0001U
#define OMNIHAND_VENDOR_INFO_FLAG_SERIAL   0x0002U
#define OMNIHAND_VENDOR_INFO_FLAG_SW       0x0004U
#define OMNIHAND_VENDOR_INFO_FLAG_HW       0x0008U
#define OMNIHAND_VENDOR_INFO_FLAG_DOF      0x0010U
#define OMNIHAND_VENDOR_INFO_FLAGS_VALID   0x001FU
#define OMNIHAND_VENDOR_INFO_SET_LEN       33U
#define OMNIHAND_VENDOR_INFO_VERSION_MAX   99U
#define OMNIHAND_VENDOR_INFO_DOF_MAX       32U
#define OMNIHAND_CONFIG_FLASH_MAGIC        0x4F484346UL
#define OMNIHAND_CONFIG_FLASH_VERSION_V2   2U
#define OMNIHAND_CONFIG_FLASH_VERSION      3U
#define OMNIHAND_CONFIG_CHUNK_MAX_LEN      58U
#define OMNIHAND_SERVO_BUS_GROUPS          3U
#define OMNIHAND_SERVO_BUS_GROUP_SIZE      6U

#define OMNIHAND_RESCAN_REASON_OK          0U
#define OMNIHAND_RESCAN_REASON_NOT_CALIB   1U
#define OMNIHAND_RESCAN_REASON_MUTEX       2U
#define OMNIHAND_RESCAN_REASON_SCAN_FAIL   3U
#define OMNIHAND_RESCAN_REASON_FLASH_FAIL  4U

#define OMNIHAND_FLASH_IMPORT_OK           0U
#define OMNIHAND_FLASH_IMPORT_NOT_CALIB    1U
#define OMNIHAND_FLASH_IMPORT_BAD_LEN      2U
#define OMNIHAND_FLASH_IMPORT_BAD_OFFSET   3U
#define OMNIHAND_FLASH_IMPORT_BAD_IMAGE    4U
#define OMNIHAND_FLASH_IMPORT_FLASH_FAIL   5U

#define OMNIHAND_VENDOR_INFO_REASON_OK         0U
#define OMNIHAND_VENDOR_INFO_REASON_NOT_CALIB  1U
#define OMNIHAND_VENDOR_INFO_REASON_BAD_LEN    2U
#define OMNIHAND_VENDOR_INFO_REASON_BAD_MAGIC  3U
#define OMNIHAND_VENDOR_INFO_REASON_BAD_FLAGS  4U
#define OMNIHAND_VENDOR_INFO_REASON_BAD_FIELD  5U
#define OMNIHAND_VENDOR_INFO_REASON_FLASH_FAIL 6U

#define OMNIHAND_OTA_REQUEST_SUBCMD        0x01U
#define OMNIHAND_VENDOR_BOOT_STATUS_ADDR   (FLASH_BASE + 0x10800UL)
#define OMNIHAND_VENDOR_BOOT_OTA_WORD      0xFFFFFFFFUL
#define OMNIHAND_VENDOR_BOOT_STATUS_CLEAR  0x00000000UL

#define OMNIHAND_SW_VERSION_MAJOR          1U
#define OMNIHAND_SW_VERSION_MINOR          0U
#define OMNIHAND_SW_VERSION_PATCH          8U
#define OMNIHAND_HW_VERSION_MAJOR          1U
#define OMNIHAND_HW_VERSION_MINOR          0U
#define OMNIHAND_HW_VERSION_PATCH          0U
#define OMNIHAND_MODEL_VERSION_BASE_LEN    10U
#define OMNIHAND_BUILD_TIMESTAMP_LEN       20U
#define OMNIHAND_MODEL_VERSION_PAYLOAD_LEN (OMNIHAND_MODEL_VERSION_BASE_LEN + OMNIHAND_BUILD_TIMESTAMP_LEN)
#define OMNIHAND_FALLBACK_DEVICE_TYPE      2U
#define OMNIHAND_FALLBACK_PRODUCT_0        'T'
#define OMNIHAND_FALLBACK_PRODUCT_1        '1'
#define OMNIHAND_FALLBACK_SERIAL           "XGVOMN0102603310001"

static const char k_omnihand_build_timestamp[] = __DATE__ " " __TIME__;
_Static_assert((sizeof(k_omnihand_build_timestamp) - 1U) == OMNIHAND_BUILD_TIMESTAMP_LEN,
               "unexpected compiler build timestamp length");

#define OMNIHAND_HLS_REG_MIN_ANGLE_LIMIT   9U
#define OMNIHAND_HLS_REG_MAX_ANGLE_LIMIT   11U
#define OMNIHAND_HLS_REG_MAX_TORQUE        16U
#define OMNIHAND_HLS_REG_PROTECT_CURRENT   28U
#define OMNIHAND_HLS_REG_POSITION_OFFSET   31U
#define OMNIHAND_HLS_REG_MODE              33U
#define OMNIHAND_HLS_REG_TORQUE_ENABLE     40U
#define OMNIHAND_HLS_REG_ACC               41U
#define OMNIHAND_HLS_REG_GOAL_POSITION     42U
#define OMNIHAND_HLS_REG_TARGET_TORQUE     44U
#define OMNIHAND_HLS_REG_RUN_SPEED         46U
#define OMNIHAND_HLS_REG_TORQUE_LIMIT      48U
#define OMNIHAND_HLS_REG_EEPROM_LOCK       55U
#define OMNIHAND_HLS_REG_PRESENT_POS       56U
#define OMNIHAND_HLS_REG_PRESENT_CURRENT   69U

#define OMNIHAND_SCS_REG_MAX_TORQUE        16U
#define OMNIHAND_SCS_REG_MIN_ANGLE_LIMIT   9U
#define OMNIHAND_SCS_REG_MAX_ANGLE_LIMIT   11U
#define OMNIHAND_SCS_REG_TORQUE_ENABLE     40U
#define OMNIHAND_SCS_REG_GOAL_POSITION     42U
#define OMNIHAND_SCS_REG_GOAL_TIME         44U
#define OMNIHAND_SCS_REG_RUN_SPEED         46U
#define OMNIHAND_SCS_REG_LOCK              48U
#define OMNIHAND_SCS_REG_PRESENT_POS       56U

#define OMNIHAND_SERVO_INST_READ           0x02U
#define OMNIHAND_SERVO_INST_WRITE          0x03U
#define OMNIHAND_SERVO_INST_SYNC_READ      0x82U
#define OMNIHAND_SERVO_INST_SYNC_WRITE     0x83U

#define OMNIHAND_SERVO_LATENCY_READ        0U
#define OMNIHAND_SERVO_LATENCY_WRITE       1U
#define OMNIHAND_SERVO_LATENCY_WRITE_READ  2U

#define OMNIHAND_HLS_MODE_POSITION         0U
#define OMNIHAND_HLS_MODE_CONST_CURRENT    2U
#define OMNIHAND_HLS_POSITION_ACC_FAST     30U
#define OMNIHAND_HLS_MAX_POSITION_SPEED    4095U
#define OMNIHAND_SCS_MAX_POSITION_SPEED    1000U
#define OMNIHAND_DEFAULT_POSITION_SPEED    4095
#define OMNIHAND_DEFAULT_POSITION_TORQUE   2047U
#define OMNIHAND_DEFAULT_HLS_PROTECT_CURRENT 2047U
#define OMNIHAND_DEFAULT_SCS_MAX_TORQUE    1000U
#define OMNIHAND_PWM_LIMIT_FULL            1000U
#define OMNIHAND_OUTPUT_LIMIT_MAX          1000U
#define OMNIHAND_DEFAULT_OUTPUT_LIMIT      980U
#define OMNIHAND_DEFAULT_TLIMIT_CURRENT    OMNIHAND_DEFAULT_OUTPUT_LIMIT
#define OMNIHAND_FRICTION_COMP_SPEED_DEADBAND 4

#define OMNIHAND_SERVO_POS_STEPS_PER_REV   4096L
#define OMNIHAND_HLS_POS_COUNTS_PER_REV    ((float)(OMNIHAND_HLS_PHYSICAL_MAX_POSITION + 1U))
#define OMNIHAND_SCS_POS_COUNTS_PER_REV    ((float)(OMNIHAND_SCS_PHYSICAL_MAX_POSITION + 1U))
#define OMNIHAND_SERVO_SPEED_RAW_RPM_X1000 732L
#define OMNIHAND_CTRL_SERVICE_FREQ_HZ      (1000U / OMNIHAND_CTRL_SERVICE_PERIOD_MS)
#define OMNIHAND_CTRL_SERVICE_FREQ_HZ_F    (1000.0f / (float)OMNIHAND_CTRL_SERVICE_PERIOD_MS)
#define OMNIHAND_SCS_SERVICE_FREQ_HZ_F     (1000.0f / (float)OMNIHAND_SCS_SERVICE_PERIOD_MS)
#define OMNIHAND_VELOCITY_GAP_WARN_MS      (OMNIHAND_CTRL_SERVICE_PERIOD_MS + 1U)
#define OMNIHAND_SCS_VELOCITY_GAP_WARN_MS  (OMNIHAND_SCS_SERVICE_PERIOD_MS + 2U)
#define OMNIHAND_VELOCITY_RESEED_GAP_MS    50U
#define OMNIHAND_VELOCITY_DT_SCALE_MIN     0.5f
#define OMNIHAND_VELOCITY_DT_SCALE_MAX     8.0f
#define OMNIHAND_VELOCITY_DELTA_WARN_HLS   96.0f
#define OMNIHAND_VELOCITY_DELTA_WARN_SCS   32.0f
#define OMNIHAND_VELOCITY_RESIDUAL_WARN_HLS 128.0f
#define OMNIHAND_VELOCITY_RESIDUAL_WARN_SCS 48.0f
#define OMNIHAND_VELOCITY_SCOPE_FAULT_REV_FRACTION 0.25f
#define OMNIHAND_VEL_OBSERVER_ALPHA_DEFAULT      0.45f
#define OMNIHAND_VEL_OBSERVER_BETA_DEFAULT       0.12f
#define OMNIHAND_VEL_OBSERVER_QUANT_LSB_DEFAULT  0.50f
#define OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT    32767.0f
#define OMNIHAND_VEL_REPORT_LOW_GAIN_DEFAULT     0.02f
#define OMNIHAND_VEL_REPORT_HIGH_GAIN_DEFAULT    0.25f
#define OMNIHAND_VEL_REPORT_SWITCH_LSB_DEFAULT   16.0f

#define OMNIHAND_DEBUG_SESSION_TIMEOUT_MS   60000U
#define OMNIHAND_DBG_HDR0                   0xA5U
#define OMNIHAND_DBG_HDR1                   0x5AU
#define OMNIHAND_DBG_PROTO_VERSION          1U
#define OMNIHAND_DBG_MAX_PAYLOAD            192U
#define OMNIHAND_DBG_MAX_BODY               (OMNIHAND_DBG_MAX_PAYLOAD + 2U)
#define OMNIHAND_DBG_MAX_FRAME              (2U + 2U + OMNIHAND_DBG_MAX_BODY + 2U)
#define OMNIHAND_DBG_CMD_INFO               0x01U
#define OMNIHAND_DBG_CMD_READ_REGS          0x10U
#define OMNIHAND_DBG_CMD_WRITE_REGS         0x11U
#define OMNIHAND_DBG_CMD_SCOPE_CONFIG       0x20U
#define OMNIHAND_DBG_CMD_SCOPE_START        0x21U
#define OMNIHAND_DBG_CMD_SCOPE_STOP         0x22U
#define OMNIHAND_DBG_CMD_SCOPE_STATUS       0x23U
#define OMNIHAND_DBG_CMD_SCOPE_DATA         0x80U
#define OMNIHAND_DBG_STATUS_OK              0U
#define OMNIHAND_DBG_STATUS_BAD_CMD         1U
#define OMNIHAND_DBG_STATUS_BAD_LEN         2U
#define OMNIHAND_DBG_STATUS_BAD_PARAM       3U
#define OMNIHAND_DBG_STATUS_BUSY            4U
#define OMNIHAND_DBG_STATUS_UNSUPPORTED     5U
#define OMNIHAND_DBG_REG_TYPE_F32           1U
#define OMNIHAND_DBG_REG_TYPE_U32           2U
#define OMNIHAND_DBG_REG_FLAG_WRITABLE      0x01U
#define OMNIHAND_DBG_REG_VEL_ALPHA          0x0001U
#define OMNIHAND_DBG_REG_VEL_BETA           0x0002U
#define OMNIHAND_DBG_REG_VEL_QUANT_LSB      0x0003U
#define OMNIHAND_DBG_REG_VEL_MAX_LSB        0x0004U
#define OMNIHAND_DBG_REG_OUT_LOW_GAIN       0x0005U
#define OMNIHAND_DBG_REG_OUT_HIGH_GAIN      0x0006U
#define OMNIHAND_DBG_REG_OUT_SWITCH_LSB     0x0007U
#define OMNIHAND_DBG_REG_LOOP_HZ            0x0100U
#define OMNIHAND_DBG_REG_HEAP_FREE          0x0101U
#define OMNIHAND_DBG_REG_HEAP_MIN_FREE      0x0102U
#define OMNIHAND_DBG_REG_HEAP_LARGEST_FREE  0x0103U
#define OMNIHAND_DBG_REG_DIAG_SCOPE_ERR     0x0200U
#define OMNIHAND_DBG_REG_DIAG_VEL_AXIS      0x0201U
#define OMNIHAND_DBG_REG_DIAG_VEL_CODE      0x0202U
#define OMNIHAND_DBG_REG_DIAG_VEL_DT_MS     0x0203U
#define OMNIHAND_DBG_REG_DIAG_VEL_DELTA     0x0204U
#define OMNIHAND_DBG_REG_DIAG_VEL_RESIDUAL  0x0205U
#define OMNIHAND_DBG_REG_DIAG_VEL_STEP_S    0x0206U
#define OMNIHAND_DBG_REG_DIAG_VEL_EVENTS    0x0207U
#define OMNIHAND_DBG_REG_DIAG_TIMER_TICK    0x0208U
#define OMNIHAND_DBG_REG_DIAG_TIMER_DELTA   0x0209U
#define OMNIHAND_DBG_REG_DIAG_TIMER_MISSED  0x020AU
#define OMNIHAND_DBG_REG_DIAG_TIMER_FLAGS   0x020BU
#define OMNIHAND_DBG_REG_DIAG_TIMER_LOOPS   0x020CU
#define OMNIHAND_DBG_REG_DIAG_HLS_WAIT      0x020DU
#define OMNIHAND_DBG_REG_DIAG_SCS_WAIT      0x020EU
#define OMNIHAND_DBG_REG_DIAG_CTRL_TICK     0x020FU
#define OMNIHAND_DBG_REG_DIAG_SCS_TO_AXIS   0x0210U
#define OMNIHAND_DBG_REG_DIAG_SCS_TO_INDEX  0x0211U
#define OMNIHAND_DBG_REG_DIAG_SCS_TO_AGE_MS 0x0212U
#define OMNIHAND_DBG_REG_DIAG_SCS_TO_TICKS  0x0213U
#define OMNIHAND_DBG_REG_DIAG_SCS_TO_AVAIL  0x0214U
#define OMNIHAND_DBG_REG_DIAG_SCS_TO_READY  0x0215U
#define OMNIHAND_DBG_REG_DIAG_SCS_TO_PEND   0x0216U
#define OMNIHAND_DBG_REG_DIAG_SCS_RX_EVENT  0x0217U
#define OMNIHAND_DBG_REG_DIAG_SCS_RX_POS    0x0218U
#define OMNIHAND_DBG_REG_DIAG_SCS_RX_AVAIL  0x0219U
#define OMNIHAND_DBG_REG_DIAG_SCS_RX_IDLE   0x021AU
#define OMNIHAND_DBG_REG_DIAG_SCS_RX_TC     0x021BU
#define OMNIHAND_DBG_REG_DIAG_SCS_RX_HT     0x021CU
#define OMNIHAND_DBG_REG_DIAG_SCS_TO_RXSIZE 0x021DU
#define OMNIHAND_DBG_REG_DIAG_SCS_TO_RXEVT  0x021EU
#define OMNIHAND_DBG_REG_DIAG_SCS_TO_RXPOS  0x021FU
#define OMNIHAND_DBG_REG_DIAG_HLS_TO_EXPECT 0x0220U
#define OMNIHAND_DBG_REG_DIAG_HLS_TO_AVAIL  0x0221U
#define OMNIHAND_DBG_REG_DIAG_HLS_TO_COPIED 0x0222U
#define OMNIHAND_DBG_REG_DIAG_HLS_TO_PEND   0x0223U
#define OMNIHAND_DBG_REG_DIAG_HLS_TO_LEN    0x0224U
#define OMNIHAND_DBG_REG_DIAG_HLS_TO_READY  0x0225U
#define OMNIHAND_DBG_REG_DIAG_HLS_TO_TICKS  0x0226U
#define OMNIHAND_DBG_REG_DIAG_HLS_TO_RXSIZE 0x0227U
#define OMNIHAND_DBG_REG_DIAG_HLS_RX_EVENT  0x0228U
#define OMNIHAND_DBG_REG_DIAG_HLS_RX_POS    0x0229U
#define OMNIHAND_DBG_REG_DIAG_HLS_RX_AVAIL  0x022AU
#define OMNIHAND_DBG_REG_DIAG_HLS_RX_IDLE   0x022BU
#define OMNIHAND_DBG_REG_DIAG_HLS_RX_TC     0x022CU
#define OMNIHAND_DBG_REG_DIAG_HLS_RX_HT     0x022DU
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_TICK 0x022EU
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_DMA  0x022FU
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_LAST 0x0230U
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_AVAIL 0x0231U
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_PEND 0x0232U
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_AGE  0x0233U
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_IDS0 0x0234U
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_IDS1 0x0235U
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_AX0  0x0236U
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_AX1  0x0237U
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_ISR  0x0238U
#define OMNIHAND_DBG_REG_DIAG_UART_ERR_CNDTR 0x0239U
#define OMNIHAND_DBG_REG_DIAG_HLS_CYCLE_RX0 0x023AU
#define OMNIHAND_DBG_REG_DIAG_HLS_CYCLE_TXLEN 0x023BU
#define OMNIHAND_DBG_REG_DIAG_HLS_CYCLE_READ 0x023CU
#define OMNIHAND_DBG_REG_DIAG_HLS_CYCLE_WRITE 0x023DU
#define OMNIHAND_DBG_REG_DIAG_HLS_CYCLE_TICK 0x023EU
#define OMNIHAND_DBG_REG_DIAG_HLS_LINE_NOISE 0x023FU
#define OMNIHAND_DBG_REG_DIAG_HLS_LINE_ISR   0x0240U
#define OMNIHAND_DBG_REG_DIAG_HLS_LINE_POS   0x0241U
#define OMNIHAND_DBG_REG_DIAG_HLS_LINE_STATE 0x0242U
#define OMNIHAND_DBG_SCOPE_MODE_STOPPED     0U
#define OMNIHAND_DBG_SCOPE_MODE_CONTINUOUS  1U
#define OMNIHAND_DBG_SCOPE_MODE_CAPTURE     2U
#define OMNIHAND_DBG_SCOPE_MAX_CHANNELS     8U
#define OMNIHAND_DBG_SCOPE_BUFFER_COUNT     2U
#define OMNIHAND_DBG_SCOPE_BUFFER_SAMPLES   16U
#define OMNIHAND_DBG_SCOPE_TX_SAMPLES_PER_FRAME 8U
#define OMNIHAND_DBG_SCOPE_BAUD_UTIL_PCT    70U
#define OMNIHAND_DBG_SCOPE_EARLY_TOL_US     150U
#define OMNIHAND_DBG_SCOPE_CH_TARGET_POS    0x00U
#define OMNIHAND_DBG_SCOPE_CH_FEEDBACK_POS  0x20U
#define OMNIHAND_DBG_SCOPE_CH_SPEED_COMPAT  0x40U
#define OMNIHAND_DBG_SCOPE_CH_SPEED_STEP_S  0x60U
#define OMNIHAND_DBG_SCOPE_CH_CURRENT       0x80U
#define OMNIHAND_DBG_SCOPE_CH_LOAD          0xA0U
#define OMNIHAND_DBG_SCOPE_CH_TORQUE_REG    0xC0U
#define OMNIHAND_DBG_SCOPE_CH_SPEED_RAW_REG 0xE0U
#define OMNIHAND_DBG_SCOPE_CH_ERROR_CODE    0xDFU
#define OMNIHAND_DBG_SCOPE_CH_KIND_MASK     0xE0U
#define OMNIHAND_DBG_SCOPE_CH_INDEX_MASK    0x1FU
#define OMNIHAND_DBG_SCOPE_ERR_NONE         0
#define OMNIHAND_DBG_SCOPE_ERR_COMM         1
#define OMNIHAND_DBG_SCOPE_ERR_OVERFLOW     2
#define OMNIHAND_DBG_SCOPE_ERR_FEEDBACK     3
#define OMNIHAND_DBG_SCOPE_ERR_HLS_WAIT     4
#define OMNIHAND_DBG_SCOPE_ERR_SCS_WAIT     5
#define OMNIHAND_DBG_SCOPE_ERR_VEL_GAP      10
#define OMNIHAND_DBG_SCOPE_ERR_VEL_DELTA    11
#define OMNIHAND_DBG_SCOPE_ERR_VEL_RESIDUAL 12
#define OMNIHAND_DBG_BREAK_STOP_BYTE        0x03U
#define OMNIHAND_DBG_BREAK_STOP_COUNT       4U

typedef enum
{
  OMNIHAND_HOST_SRC_RS485 = 0,
  OMNIHAND_HOST_SRC_USB = 1,
  OMNIHAND_HOST_SRC_CAN = 2
} OmniHandHostSource_t;

typedef enum
{
  OMNIHAND_BUS_HLS = 0,
  OMNIHAND_BUS_SCS = 1
} OmniHandBusType_t;

typedef enum
{
  OMNIHAND_UART_RS485 = 0,
  OMNIHAND_UART_HLS = 1,
  OMNIHAND_UART_SCS = 2
} OmniHandUartPort_t;

typedef struct
{
  OmniHandBusType_t bus;
  uint8_t servo_id;
  uint16_t min_position;
  uint16_t max_position;
  uint16_t default_position;
} OmniHandAxisConfig_t;

typedef struct
{
  uint8_t index;
  uint8_t addr8_read;
  uint8_t raw_len;
} OmniHandTouchSensor_t;

typedef struct
{
  HAL_StatusTypeDef status;
  uint8_t raw_len;
  uint8_t raw[OMNIHAND_TOUCH_MAX_RAW_LEN];
  uint32_t update_tick;
} OmniHandTouchCache_t;

typedef struct
{
  uint8_t stage;
  uint8_t head_index;
  uint8_t payload_len;
  uint8_t payload_index;
  uint8_t crc_l;
  uint16_t node_id;
  uint8_t payload[OMNIHAND_MAX_SERIAL_PAYLOAD];
} OmniHandSerialParser_t;

typedef struct
{
  OmniHandHostSource_t source;
  uint16_t node_id;
  uint8_t cmd;
  uint8_t len;
  uint8_t payload[OMNIHAND_MAX_SERIAL_PAYLOAD];
} OmniHandHostMessage_t;

typedef struct
{
  uint8_t stage;
  uint16_t body_len;
  uint16_t body_index;
  uint8_t crc_l;
  uint8_t body[OMNIHAND_DBG_MAX_BODY];
} OmniHandDebugParser_t;

typedef struct
{
  OmniHandHostSource_t source;
  uint8_t cmd;
  uint8_t seq;
  uint16_t len;
  uint8_t payload[OMNIHAND_DBG_MAX_PAYLOAD];
} OmniHandDebugPacket_t;

typedef struct
{
  float alpha;
  float beta;
  float quant_lsb;
  float max_lsb;
  float report_low_gain;
  float report_high_gain;
  float report_switch_lsb;
} OmniHandVelocityObserverConfig_t;

typedef struct
{
  uint32_t t_us;
  int16_t value[OMNIHAND_DBG_SCOPE_MAX_CHANNELS];
} OmniHandDebugScopeSample_t;

typedef struct
{
  uint8_t mode;
  uint8_t running;
  uint8_t complete;
  uint8_t overflow;
  uint8_t channel_count;
  uint8_t channels[OMNIHAND_DBG_SCOPE_MAX_CHANNELS];
  uint16_t sample_rate_hz;
  uint16_t requested_samples;
  uint16_t captured_samples;
  uint32_t sample_period_us;
  uint32_t next_sample_us;
  uint32_t sample_seq;
  uint32_t dropped_samples;
  uint8_t write_buffer;
  uint16_t write_index;
  uint8_t ready_mask;
  uint16_t valid_count[OMNIHAND_DBG_SCOPE_BUFFER_COUNT];
  uint8_t tx_active;
  uint8_t tx_buffer;
  uint16_t tx_index;
} OmniHandDebugScope_t;

typedef struct
{
  uint8_t count;
  uint8_t addr;
  uint8_t len;
  uint8_t ids[OMNIHAND_HLS_FEEDBACK_GROUP_SIZE];
  uint8_t axes[OMNIHAND_HLS_FEEDBACK_GROUP_SIZE];
} OmniHandPendingFeedback_t;

typedef struct
{
  int16_t raw_position;
  int16_t raw_speed;
  int16_t raw_load;
  int16_t raw_current;
  int16_t position;
  int16_t speed;
  int16_t speed_step_s;
  int16_t load;
  int16_t current;
  uint8_t temperature;
  uint8_t status;
  uint8_t torque_feedback;
  uint8_t online;
  uint8_t position_valid;
  uint32_t update_tick;
} OmniHandAxisState_t;

typedef struct
{
  int16_t physical_min;
  int16_t physical_center;
  int16_t physical_max;
  uint8_t valid;
} OmniHandAxisLimit_t;

typedef struct
{
  int16_t physical_min;
  int16_t physical_center;
  int16_t physical_max;
  uint16_t flags;
} OmniHandFlashAxisLimit_t;

typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t axis_count;
  OmniHandFlashAxisLimit_t axis[OMNIHAND_AXIS_COUNT];
  uint16_t crc;
  uint16_t reserved;
} OmniHandCalibrationFlash_t;

typedef struct
{
  uint8_t torque_enable;
  volatile uint8_t torque_sync_pending;
  uint8_t servo_mode;
  volatile uint8_t mode_sync_pending;
  uint8_t calibration_mode;
  uint8_t pos_mode_profile_sync_pending;
  uint32_t position_dirty_mask;
  uint32_t force_dirty_mask;
  uint32_t torque_limit_dirty_mask;
  uint16_t torque_limit_current[OMNIHAND_AXIS_COUNT];
  float friction_comp_coeff[OMNIHAND_AXIS_COUNT];
} OmniHandControlState_t;

typedef struct
{
  uint8_t torque_enable;
  uint8_t servo_mode;
  uint8_t calibration_mode;
  uint16_t position[OMNIHAND_AXIS_COUNT];
  int16_t speed[OMNIHAND_AXIS_COUNT];
  uint16_t torque_limit[OMNIHAND_AXIS_COUNT];
  int16_t force[OMNIHAND_AXIS_COUNT];
} OmniHandCommandCache_t;

typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t length;
  int16_t center_offset[OMNIHAND_AXIS_COUNT];
  uint16_t min_limit[OMNIHAND_AXIS_COUNT];
  uint16_t max_limit[OMNIHAND_AXIS_COUNT];
  uint8_t reverse_dir[OMNIHAND_AXIS_COUNT];
  uint8_t pos_mode_accel;
  uint16_t protect_current[OMNIHAND_AXIS_COUNT];
  uint16_t pos_target_torque[OMNIHAND_AXIS_COUNT];
  uint16_t torque_limit_current[OMNIHAND_AXIS_COUNT];
  float friction_comp_coeff[OMNIHAND_AXIS_COUNT];
  uint8_t servo_bus_map[OMNIHAND_SERVO_BUS_GROUPS * OMNIHAND_SERVO_BUS_GROUP_SIZE];
  uint32_t crc32;
} OmniHandConfigImageV2_t;

typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t length;
  int16_t center_offset[OMNIHAND_AXIS_COUNT];
  uint16_t min_limit[OMNIHAND_AXIS_COUNT];
  uint16_t max_limit[OMNIHAND_AXIS_COUNT];
  uint8_t reverse_dir[OMNIHAND_AXIS_COUNT];
  uint8_t pos_mode_accel;
  uint16_t protect_current[OMNIHAND_AXIS_COUNT];
  uint16_t pos_target_torque[OMNIHAND_AXIS_COUNT];
  uint16_t torque_limit_current[OMNIHAND_AXIS_COUNT];
  float friction_comp_coeff[OMNIHAND_AXIS_COUNT];
  uint8_t servo_bus_map[OMNIHAND_SERVO_BUS_GROUPS * OMNIHAND_SERVO_BUS_GROUP_SIZE];
  uint16_t can_master_id;
  uint16_t reserved;
  uint32_t crc32;
} OmniHandConfigImage_t;

typedef struct
{
  OmniHandHwIf_t hw;
  osMessageQueueId_t host_queue;
  osMessageQueueId_t can_queue;
  osMessageQueueId_t debug_queue;
  osThreadId_t task_handle;
  osThreadId_t host_task_handle;
  osThreadId_t can_task_handle;
  osThreadId_t touch_task_handle;
  osMutexId_t touch_cache_mutex;
  osMutexId_t host_command_mutex;
  osSemaphoreId_t rs485_tx_done_sem;
  osSemaphoreId_t hls_tx_done_sem;
  osSemaphoreId_t scs_tx_done_sem;
  OmniHandSerialParser_t rs485_parser;
  OmniHandSerialParser_t usb_parser;
  uint8_t rs485_rx_buf[OMNIHAND_RS485_RX_BUF_SIZE];
  uint8_t hls_rx_buf[OMNIHAND_HLS_RX_BUF_SIZE];
  uint8_t scs_rx_buf[OMNIHAND_SCS_RX_BUF_SIZE];
  uint16_t rs485_rx_last_pos;
  uint16_t hls_rx_last_pos;
  uint16_t scs_rx_last_pos;
  uint8_t hls_stream_buf[OMNIHAND_SERVO_STREAM_BUF_SIZE];
  uint8_t scs_stream_buf[OMNIHAND_SERVO_STREAM_BUF_SIZE];
  volatile uint16_t hls_stream_wr;
  volatile uint16_t hls_stream_rd;
  volatile uint16_t scs_stream_wr;
  volatile uint16_t scs_stream_rd;
  uint8_t enable_state;
  uint8_t control_source;
  uint8_t pure_force_mode;
  uint8_t initialized;
  volatile uint8_t servo_bus_pause;
  volatile uint8_t servo_passthrough_mode;
  uint8_t servo_passthrough_bus;
  uint8_t servo_passthrough_id;
  uint8_t hls_feedback_index;
  uint8_t scs_feedback_index;
  uint8_t hls_pending_count;
  uint8_t hls_pending_addr;
  uint8_t hls_pending_len;
  uint8_t hls_pending_ids[OMNIHAND_HLS_FEEDBACK_GROUP_SIZE];
  uint8_t hls_pending_axes[OMNIHAND_HLS_FEEDBACK_GROUP_SIZE];
  volatile uint8_t hls_ready_count;
  volatile uint8_t hls_ready_rd;
  volatile uint8_t hls_ready_wr;
  OmniHandPendingFeedback_t hls_ready[OMNIHAND_HLS_READY_DEPTH];
  uint8_t hls_ready_rx[OMNIHAND_HLS_READY_DEPTH][OMNIHAND_SERVO_STREAM_BUF_SIZE];
  uint16_t hls_ready_rx_len[OMNIHAND_HLS_READY_DEPTH];
  uint32_t hls_ready_tick[OMNIHAND_HLS_READY_DEPTH];
  uint32_t hls_ready_timer_tick[OMNIHAND_HLS_READY_DEPTH];
  volatile uint8_t scs_pending_valid;
  volatile uint8_t scs_pending_count;
  volatile uint8_t scs_pending_index;
  volatile uint8_t scs_pending_id;
  volatile uint8_t scs_pending_axis;
  volatile uint8_t scs_pending_ids[OMNIHAND_SCS_AXIS_COUNT];
  volatile uint8_t scs_pending_axes[OMNIHAND_SCS_AXIS_COUNT];
  volatile uint8_t scs_ready_count;
  volatile uint8_t scs_ready_ids[OMNIHAND_SCS_READY_DEPTH];
  volatile uint8_t scs_ready_axes[OMNIHAND_SCS_READY_DEPTH];
  uint32_t hls_pending_tick;
  uint32_t hls_pending_timer_tick;
  volatile uint32_t scs_pending_tick;
  volatile uint32_t scs_pending_timer_tick;
  uint32_t touch_ready_tick;
  uint16_t can_master_id;
  uint16_t protocol_error;
  uint8_t hls_fast_tx_buf[OMNIHAND_HLS_FAST_TX_BUF_SIZE];
  uint8_t scs_fast_tx_buf[OMNIHAND_SCS_FAST_TX_BUF_SIZE];
  uint8_t scs_deferred_write_buf[OMNIHAND_SCS_FAST_TX_BUF_SIZE];
  volatile uint16_t scs_deferred_write_len;
  uint8_t scs_deferred_write_addr;
  uint8_t scs_deferred_write_item_len;
  uint8_t scs_limits_valid;
  uint8_t scs_saved_limits[OMNIHAND_SCS_AXIS_COUNT][4];
  uint8_t axis_limits_loaded_from_servo;
  OmniHandAxisLimit_t axis_limit[OMNIHAND_AXIS_COUNT];
  uint16_t last_position_cmd[OMNIHAND_AXIS_COUNT];
  int16_t last_speed_cmd[OMNIHAND_AXIS_COUNT];
  uint16_t last_torque_limit[OMNIHAND_AXIS_COUNT];
  int16_t last_force_cmd[OMNIHAND_AXIS_COUNT];
  OmniHandCommandCache_t command_cache[2];
  volatile uint8_t command_cache_active;
  volatile uint8_t command_cache_publish_busy;
  volatile uint8_t command_cache_publish_pending;
  OmniHandAxisState_t axis_state[OMNIHAND_AXIS_COUNT];
  OmniHandTouchCache_t touch_cache[OMNIHAND_TOUCH_SENSOR_COUNT];
} OmniHandController_t;

static OmniHandController_t g_omnihand;
static OmniHandControlState_t g_control;
static OmniHandConfigImage_t g_cfg;
static OmniHandDebugParser_t g_debug_parser;
static OmniHandVelocityObserverConfig_t g_velocity_observer_cfg;
static OmniHandDebugScope_t g_debug_scope;
static volatile int16_t g_debug_scope_error_code;
static OmniHandConfigImage_t g_flash_export_image;
static uint8_t g_flash_import_buf[sizeof(OmniHandConfigImage_t)];
static uint8_t g_vendor_info_page_buf[OMNIHAND_VENDOR_INFO_PAGE_LEN];
static uint16_t g_flash_import_total_len;
static uint16_t g_flash_import_received;
static uint32_t g_cycles_per_us = 1U;
volatile uint32_t g_omnihand_dbg[OMNIHAND_DBG_WORDS];
static OmniHandDebugScopeSample_t g_debug_scope_storage[OMNIHAND_DBG_SCOPE_BUFFER_COUNT][OMNIHAND_DBG_SCOPE_BUFFER_SAMPLES];
static OmniHandDebugScopeSample_t *g_debug_scope_buf[OMNIHAND_DBG_SCOPE_BUFFER_COUNT];
static float g_velocity_pos_est[OMNIHAND_AXIS_COUNT];
static float g_velocity_delta_est[OMNIHAND_AXIS_COUNT];
static float g_velocity_report_delta[OMNIHAND_AXIS_COUNT];
static float g_velocity_last_measured_pos[OMNIHAND_AXIS_COUNT];
static uint32_t g_velocity_last_update_tick[OMNIHAND_AXIS_COUNT];
static uint32_t g_velocity_valid_mask;
static uint32_t g_velocity_diag_last_axis;
static uint32_t g_velocity_diag_last_code;
static uint32_t g_velocity_diag_last_dt_ms;
static uint32_t g_velocity_diag_event_count;
static float g_velocity_diag_last_delta_counts;
static float g_velocity_diag_last_residual_counts;
static float g_velocity_diag_last_step_s;
static volatile uint32_t g_servo_timer_tick_count;
static volatile uint32_t g_servo_timer_last_task_delta;
static volatile uint32_t g_servo_timer_missed_count;
static volatile uint32_t g_servo_timer_flag_status;
static volatile uint32_t g_servo_timer_loop_count;
static volatile uint32_t g_servo_timer_last_control_tick;
static volatile uint32_t g_scs_timer_tick_count;
static volatile uint32_t g_scs_timer_last_task_delta;
static volatile uint32_t g_scs_timer_loop_count;
static volatile uint32_t g_hls_wait_count;
static volatile uint32_t g_scs_wait_count;
static volatile uint32_t g_debug_session_until_ms;
static OmniHandHostSource_t g_debug_source;
static uint8_t g_debug_tx_seq;
static uint8_t g_debug_break_stop_count;
static uint32_t g_debug_cycle_last;
static uint64_t g_debug_cycle_high;

typedef enum
{
  OMNIHAND_DBG_PKT_NONE = 0,
  OMNIHAND_DBG_PKT_WAIT_HDR_TIMEOUT = 1,
  OMNIHAND_DBG_PKT_HEAD_TIMEOUT = 2,
  OMNIHAND_DBG_PKT_BAD_ID = 3,
  OMNIHAND_DBG_PKT_BAD_LEN = 4,
  OMNIHAND_DBG_PKT_DATA_TIMEOUT = 5,
  OMNIHAND_DBG_PKT_CSUM_TIMEOUT = 6,
  OMNIHAND_DBG_PKT_BAD_CSUM = 7,
  OMNIHAND_DBG_PKT_OK = 8,
  OMNIHAND_DBG_PKT_ACK_TIMEOUT_ACCEPTED = 9,
  OMNIHAND_DBG_PKT_ACK_STATUS_NONZERO = 10,
  OMNIHAND_DBG_PKT_SYNC_WRITE_NO_ACK = 11
} OmniHandDbgPktResult_t;

enum
{
  /* JLink watch: g_omnihand_dbg[index]
     0  magic(0x4F4D4442='OMDB')
     1  last host cmd
     2  last host len
     3  last host src
     4  last host node id
     5  host queue count
     6  set-pure-force frame count
     7  handler stage (0x89xx for pure-force chain)
     8  force frame valid
     9  pure_force_mode state
     10 SetPureForceMode status
     11 ClearPureForceTargets status
     12 protocol error code
     13 last UART TX port
     14 last UART TX len
     15 last UART TX status (+1, 0=untouched)
     16 last UART error port
     17 last UART error code
     18 last servo write port
     19 last servo write id
     20 last servo write addr
     21 last servo write len
     22 last servo write TX status (+1)
     23 last servo reply packet result, see OmniHandDbgPktResult_t
     24 last servo reply expected id
     25 last servo reply head[0]
     26 last servo reply head[1]
     27 last servo reply status byte
     28 last servo read id
     29 last servo read addr
     30 last servo read status (+1)
     31 last RS485 RX chunk bytes
     32 last HLS RX chunk bytes
     33 last SCS RX chunk bytes
     34 last SET_ENABLE value
     35 last SetTorqueEnable status (+1)
     36 force-frame sequence
     37 last force-mode request
     38 serial frame OK count
     39 serial CRC error count
     40..49  logical force output after friction compensation and limiting
     50..59  force write trace per axis: [7:0]=HAL+1 [15:8]=pkt result [23:16]=ack status
              sync-write uses pkt result 11 because broadcast frames have no ACK
     60..69  encoded force raw written per axis
     70..79  last logical feedback position per axis
     80..89  last feedback load/current indicator per axis
     90..99  last feedback flags per axis: [0]=online [15:8]=status
     100..109 mode switch trace per axis: [31]=enable req [30:24]=step [23:0]=write trace
     110..119 clear-target trace per axis: [23:0]=write trace
     120 flash save status (+1)
     121 flash config address
     122 flash erase bank
     123 flash erase page
     124 flash erase page_error
     125 HAL flash error code
  */
  OMNIHAND_DBG_MAGIC = 0,
  OMNIHAND_DBG_LAST_HOST_CMD = 1,
  OMNIHAND_DBG_LAST_HOST_LEN = 2,
  OMNIHAND_DBG_LAST_HOST_SRC = 3,
  OMNIHAND_DBG_LAST_HOST_NODE = 4,
  OMNIHAND_DBG_HOST_QUEUE_COUNT = 5,
  OMNIHAND_DBG_SET_PURE_FORCE_COUNT = 6,
  OMNIHAND_DBG_HANDLER_STAGE = 7,
  OMNIHAND_DBG_FORCE_FRAME_VALID = 8,
  OMNIHAND_DBG_PURE_FORCE_MODE = 9,
  OMNIHAND_DBG_SET_PURE_FORCE_STATUS = 10,
  OMNIHAND_DBG_CLEAR_TARGETS_STATUS = 11,
  OMNIHAND_DBG_PROTOCOL_ERROR = 12,
  OMNIHAND_DBG_LAST_UART_TX_PORT = 13,
  OMNIHAND_DBG_LAST_UART_TX_LEN = 14,
  OMNIHAND_DBG_LAST_UART_TX_STATUS = 15,
  OMNIHAND_DBG_UART_ERR_PORT = 16,
  OMNIHAND_DBG_UART_ERR_CODE = 17,
  OMNIHAND_DBG_LAST_SERVO_WRITE_PORT = 18,
  OMNIHAND_DBG_LAST_SERVO_WRITE_ID = 19,
  OMNIHAND_DBG_LAST_SERVO_WRITE_ADDR = 20,
  OMNIHAND_DBG_LAST_SERVO_WRITE_LEN = 21,
  OMNIHAND_DBG_LAST_SERVO_WRITE_TX_STATUS = 22,
  OMNIHAND_DBG_LAST_SERVO_PKT_RESULT = 23,
  OMNIHAND_DBG_LAST_SERVO_PKT_EXPECT_ID = 24,
  OMNIHAND_DBG_LAST_SERVO_PKT_HEAD0 = 25,
  OMNIHAND_DBG_LAST_SERVO_PKT_HEAD1 = 26,
  OMNIHAND_DBG_LAST_SERVO_PKT_STATUS = 27,
  OMNIHAND_DBG_LAST_SERVO_READ_ID = 28,
  OMNIHAND_DBG_LAST_SERVO_READ_ADDR = 29,
  OMNIHAND_DBG_LAST_SERVO_READ_STATUS = 30,
  OMNIHAND_DBG_RS485_RX_LAST_CHUNK = 31,
  OMNIHAND_DBG_HLS_RX_LAST_CHUNK = 32,
  OMNIHAND_DBG_SCS_RX_LAST_CHUNK = 33,
  OMNIHAND_DBG_LAST_SET_ENABLE_VALUE = 34,
  OMNIHAND_DBG_LAST_TORQUE_ENABLE_STATUS = 35,
  OMNIHAND_DBG_FORCE_MSG_SEQ = 36,
  OMNIHAND_DBG_FORCE_MODE_REQUEST = 37,
  OMNIHAND_DBG_SERIAL_FRAME_OK_COUNT = 38,
  OMNIHAND_DBG_SERIAL_CRC_ERR_COUNT = 39,
  OMNIHAND_DBG_AXIS_FORCE_CMD_BASE = 40,
  OMNIHAND_DBG_AXIS_FORCE_WRITE_STATUS_BASE = 50,
  OMNIHAND_DBG_AXIS_FORCE_RAW_BASE = 60,
  OMNIHAND_DBG_AXIS_FEEDBACK_POS_BASE = 70,
  OMNIHAND_DBG_AXIS_FEEDBACK_LOAD_BASE = 80,
  OMNIHAND_DBG_AXIS_FEEDBACK_FLAGS_BASE = 90,
  OMNIHAND_DBG_AXIS_MODE_STATUS_BASE = 100,
  OMNIHAND_DBG_AXIS_CLEAR_STATUS_BASE = 110,
  OMNIHAND_DBG_FLASH_SAVE_STATUS = 120,
  OMNIHAND_DBG_FLASH_SAVE_ADDR = 121,
  OMNIHAND_DBG_FLASH_SAVE_BANK = 122,
  OMNIHAND_DBG_FLASH_SAVE_PAGE = 123,
  OMNIHAND_DBG_FLASH_SAVE_PAGE_ERROR = 124,
  OMNIHAND_DBG_FLASH_ERROR_CODE = 125,
  OMNIHAND_DBG_LIMIT_LOAD_SOURCE = 126,
  OMNIHAND_DBG_LIMIT_BACKFILL_STATUS = 127,
  OMNIHAND_DBG_AXIS_VEL_DT_MS_BASE = 128,
  OMNIHAND_DBG_AXIS_VEL_FLAGS_BASE = 138,
  OMNIHAND_DBG_VEL_DIAG_LAST_AXIS = 148,
  OMNIHAND_DBG_VEL_DIAG_LAST_CODE = 149,
  OMNIHAND_DBG_VEL_DIAG_LAST_DT_MS = 150,
  OMNIHAND_DBG_VEL_DIAG_EVENT_COUNT = 151,
  OMNIHAND_DBG_TIMER_TICK = 152,
  OMNIHAND_DBG_TIMER_DELTA = 153,
  OMNIHAND_DBG_TIMER_MISSED = 154,
  OMNIHAND_DBG_TIMER_FLAGS = 155,
  OMNIHAND_DBG_TIMER_LOOPS = 156,
  OMNIHAND_DBG_HLS_WAIT_COUNT = 157,
  OMNIHAND_DBG_SCS_WAIT_COUNT = 158,
  OMNIHAND_DBG_CTRL_TICK = 159,
  OMNIHAND_DBG_SCS_TIMEOUT_AXIS = 160,
  OMNIHAND_DBG_SCS_TIMEOUT_INDEX = 161,
  OMNIHAND_DBG_SCS_TIMEOUT_AGE_MS = 162,
  OMNIHAND_DBG_SCS_TIMEOUT_TIMER_AGE = 163,
  OMNIHAND_DBG_SCS_TIMEOUT_AVAILABLE = 164,
  OMNIHAND_DBG_SCS_TIMEOUT_READY_COUNT = 165,
  OMNIHAND_DBG_SCS_TIMEOUT_PENDING_COUNT = 166,
  OMNIHAND_DBG_SCS_RX_LAST_EVENT = 167,
  OMNIHAND_DBG_SCS_RX_LAST_POS = 168,
  OMNIHAND_DBG_SCS_RX_LAST_AVAILABLE = 169,
  OMNIHAND_DBG_SCS_RX_IDLE_COUNT = 170,
  OMNIHAND_DBG_SCS_RX_TC_COUNT = 171,
  OMNIHAND_DBG_SCS_RX_HT_COUNT = 172,
  OMNIHAND_DBG_SCS_TIMEOUT_RX_SIZE = 173,
  OMNIHAND_DBG_SCS_TIMEOUT_RX_EVENT = 174,
  OMNIHAND_DBG_SCS_TIMEOUT_RX_POS = 175,
  OMNIHAND_DBG_ENABLE_STATE = 176,
  OMNIHAND_DBG_TORQUE_ENABLE = 177,
  OMNIHAND_DBG_MODE_SYNC_PENDING = 178,
  OMNIHAND_DBG_TORQUE_SYNC_PENDING = 179,
  OMNIHAND_DBG_SERVO_BUS_PAUSE = 180,
  OMNIHAND_DBG_HLS_TIMEOUT_EXPECTED = 181,
  OMNIHAND_DBG_HLS_TIMEOUT_AVAILABLE = 182,
  OMNIHAND_DBG_HLS_TIMEOUT_COPIED = 183,
  OMNIHAND_DBG_HLS_TIMEOUT_PENDING_COUNT = 184,
  OMNIHAND_DBG_HLS_TIMEOUT_PENDING_LEN = 185,
  OMNIHAND_DBG_HLS_TIMEOUT_READY_COUNT = 186,
  OMNIHAND_DBG_HLS_TIMEOUT_TIMER_AGE = 187,
  OMNIHAND_DBG_HLS_TIMEOUT_RX_SIZE = 188,
  OMNIHAND_DBG_HLS_RX_LAST_EVENT = 189,
  OMNIHAND_DBG_HLS_RX_LAST_POS = 190,
  OMNIHAND_DBG_HLS_RX_LAST_AVAILABLE = 191,
  OMNIHAND_DBG_HLS_RX_IDLE_COUNT = 192,
  OMNIHAND_DBG_HLS_RX_TC_COUNT = 193,
  OMNIHAND_DBG_HLS_RX_HT_COUNT = 194,
  OMNIHAND_DBG_UART_ERR_TIMER_TICK = 195,
  OMNIHAND_DBG_UART_ERR_DMA_POS = 196,
  OMNIHAND_DBG_UART_ERR_LAST_POS = 197,
  OMNIHAND_DBG_UART_ERR_AVAILABLE = 198,
  OMNIHAND_DBG_UART_ERR_PENDING_COUNT = 199,
  OMNIHAND_DBG_UART_ERR_PENDING_AGE = 200,
  OMNIHAND_DBG_UART_ERR_PENDING_IDS0 = 201,
  OMNIHAND_DBG_UART_ERR_PENDING_IDS1 = 202,
  OMNIHAND_DBG_UART_ERR_PENDING_AXES0 = 203,
  OMNIHAND_DBG_UART_ERR_PENDING_AXES1 = 204,
  OMNIHAND_DBG_UART_ERR_USART_ISR = 205,
  OMNIHAND_DBG_UART_ERR_DMA_COUNTER = 206,
  OMNIHAND_DBG_HLS_CYCLE_RX_START_POS = 207,
  OMNIHAND_DBG_HLS_CYCLE_TX_LEN = 208,
  OMNIHAND_DBG_HLS_CYCLE_READ_COUNT = 209,
  OMNIHAND_DBG_HLS_CYCLE_WRITE_ENABLED = 210,
  OMNIHAND_DBG_HLS_CYCLE_TIMER_TICK = 211,
  OMNIHAND_DBG_HLS_LINE_NOISE_COUNT = 212,
  OMNIHAND_DBG_HLS_LINE_NOISE_ISR = 213,
  OMNIHAND_DBG_HLS_LINE_NOISE_DMA_POS = 214,
  OMNIHAND_DBG_HLS_LINE_NOISE_STATE = 215
};

static void OmniHand_DbgStoreU32(uint16_t index, uint32_t value)
{
  if (index < OMNIHAND_DBG_WORDS)
  {
    g_omnihand_dbg[index] = value;
  }
}

static void OmniHand_DbgStoreStatus(uint16_t index, HAL_StatusTypeDef status)
{
  OmniHand_DbgStoreU32(index, (uint32_t)status + 1U);
}

static void OmniHand_DbgStoreI16(uint16_t index, int16_t value)
{
  OmniHand_DbgStoreU32(index, (uint32_t)(uint16_t)value);
}

static void OmniHand_DbgBump(uint16_t index)
{
  if (index < OMNIHAND_DBG_WORDS)
  {
    g_omnihand_dbg[index] = g_omnihand_dbg[index] + 1U;
  }
}

static void OmniHand_DbgStoreControlState(void)
{
  OmniHand_DbgStoreU32(OMNIHAND_DBG_ENABLE_STATE, g_omnihand.enable_state);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_TORQUE_ENABLE, g_control.torque_enable);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_MODE_SYNC_PENDING, g_control.mode_sync_pending);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_TORQUE_SYNC_PENDING, g_control.torque_sync_pending);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SERVO_BUS_PAUSE, g_omnihand.servo_bus_pause);
}

static uint32_t OmniHand_DbgBuildWriteTrace(HAL_StatusTypeDef status)
{
  return (((uint32_t)status + 1U) & 0xFFU) |
         ((g_omnihand_dbg[OMNIHAND_DBG_LAST_SERVO_PKT_RESULT] & 0xFFU) << 8U) |
         ((g_omnihand_dbg[OMNIHAND_DBG_LAST_SERVO_PKT_STATUS] & 0xFFU) << 16U);
}

static uint8_t OmniHand_TryBeginCommandCachePublish(void)
{
  uint8_t locked = 0U;
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  if (g_omnihand.command_cache_publish_busy == 0U)
  {
    g_omnihand.command_cache_publish_busy = 1U;
    g_omnihand.command_cache_publish_pending = 0U;
    locked = 1U;
  }
  else
  {
    g_omnihand.command_cache_publish_pending = 1U;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }

  return locked;
}

static uint8_t OmniHand_EndCommandCachePublish(void)
{
  uint8_t retry;
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  retry = g_omnihand.command_cache_publish_pending;
  g_omnihand.command_cache_publish_pending = 0U;
  g_omnihand.command_cache_publish_busy = 0U;
  if (primask == 0U)
  {
    __enable_irq();
  }

  return retry;
}

static void OmniHand_CopyCommandCache(OmniHandCommandCache_t *cache)
{
  if (cache == NULL)
  {
    return;
  }

  cache->torque_enable = g_control.torque_enable;
  cache->servo_mode = g_control.servo_mode;
  cache->calibration_mode = g_control.calibration_mode;
  memcpy(cache->position, g_omnihand.last_position_cmd, sizeof(cache->position));
  memcpy(cache->speed, g_omnihand.last_speed_cmd, sizeof(cache->speed));
  memcpy(cache->torque_limit, g_omnihand.last_torque_limit, sizeof(cache->torque_limit));
  memcpy(cache->force, g_omnihand.last_force_cmd, sizeof(cache->force));
}

static void OmniHand_PublishCommandCache(void)
{
  do
  {
    uint8_t next;
    OmniHandCommandCache_t *cache;

    if (OmniHand_TryBeginCommandCachePublish() == 0U)
    {
      return;
    }

    next = (uint8_t)((g_omnihand.command_cache_active ^ 1U) & 1U);
    cache = &g_omnihand.command_cache[next];
    OmniHand_CopyCommandCache(cache);

    __DMB();
    g_omnihand.command_cache_active = next;
    __DMB();
  } while (OmniHand_EndCommandCachePublish() != 0U);
}

static const OmniHandCommandCache_t *OmniHand_ReadCommandCache(void)
{
  uint8_t active = (uint8_t)(g_omnihand.command_cache_active & 1U);

  __DMB();
  return &g_omnihand.command_cache[active];
}

static const OmniHandAxisConfig_t k_axis_cfg[OMNIHAND_AXIS_COUNT] =
{
  { OMNIHAND_BUS_HLS, 1U, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION, OMNIHAND_LOGICAL_CENTER_POSITION },
  { OMNIHAND_BUS_HLS, 2U, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION, OMNIHAND_LOGICAL_CENTER_POSITION },
  { OMNIHAND_BUS_HLS, 3U, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION, OMNIHAND_LOGICAL_CENTER_POSITION },
  { OMNIHAND_BUS_HLS, 5U, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION, OMNIHAND_LOGICAL_CENTER_POSITION },
  { OMNIHAND_BUS_SCS, 4U, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION, OMNIHAND_LOGICAL_CENTER_POSITION },
  { OMNIHAND_BUS_HLS, 6U, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION, OMNIHAND_LOGICAL_CENTER_POSITION },
  { OMNIHAND_BUS_HLS, 8U, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION, OMNIHAND_LOGICAL_CENTER_POSITION },
  { OMNIHAND_BUS_SCS, 7U, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION, OMNIHAND_LOGICAL_CENTER_POSITION },
  { OMNIHAND_BUS_HLS, 10U, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION, OMNIHAND_LOGICAL_CENTER_POSITION },
  { OMNIHAND_BUS_SCS, 9U, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION, OMNIHAND_LOGICAL_CENTER_POSITION }
};

static int16_t OmniHand_DebugScopeAxisError(uint8_t code, uint8_t axis_index)
{
  uint8_t axis_id = 0U;
  if (axis_index < OMNIHAND_AXIS_COUNT)
  {
    axis_id = k_axis_cfg[axis_index].servo_id;
  }
  if (axis_id == 0U)
  {
    axis_id = (uint8_t)(axis_index + 1U);
  }
  return (int16_t)(((uint16_t)code * 16U) + (uint16_t)axis_id);
}

static const OmniHandTouchSensor_t k_touch_sensors[OMNIHAND_TOUCH_SENSOR_COUNT] =
{
  { 0U, 0x03U, 16U },
  { 1U, 0x05U, 18U },
  { 2U, 0x07U, 18U },
  { 3U, 0x09U, 18U },
  { 4U, 0x0BU, 18U },
  { 5U, 0x0DU, 78U },
  { 6U, 0x0FU, 102U }
};

static const osThreadAttr_t k_ctrl_task_attr =
{
  .name = "omniCtrl",
  .priority = (osPriority_t)osPriorityHigh,
  .stack_size = OMNIHAND_CTRL_STACK_SIZE
};

static const osThreadAttr_t k_host_task_attr =
{
  .name = "hostTask",
  .priority = (osPriority_t)osPriorityNormal,
  .stack_size = OMNIHAND_HOST_STACK_SIZE
};

static const osThreadAttr_t k_can_task_attr =
{
  .name = "canTask",
  .priority = (osPriority_t)osPriorityAboveNormal,
  .stack_size = OMNIHAND_CAN_STACK_SIZE
};

static const osThreadAttr_t k_touch_task_attr =
{
  .name = "touchPoll",
  .priority = (osPriority_t)osPriorityLow,
  .stack_size = OMNIHAND_TOUCH_STACK_SIZE
};

static uint32_t OmniHand_Apb1TimerClockHz(void);
static HAL_StatusTypeDef OmniHand_ServoTimerStart(void);
static void OmniHand_Task(void *argument);
static void OmniHand_HostTask(void *argument);
static void OmniHand_CanTask(void *argument);
static void OmniHand_TouchTask(void *argument);
static void OmniHand_PublishCommandCache(void);
static const OmniHandCommandCache_t *OmniHand_ReadCommandCache(void);
static void OmniHand_HandleMessage(const OmniHandHostMessage_t *msg);
static void OmniHand_RefreshAllState(void);
static uint8_t OmniHand_TakePendingHlsFeedback(OmniHandPendingFeedback_t *pending,
                                               uint8_t *rx_snapshot,
                                               uint16_t rx_snapshot_size,
                                               uint16_t *rx_len);
static void OmniHand_ParseHlsFeedbackSnapshot(const OmniHandPendingFeedback_t *pending,
                                              const uint8_t *rx_snapshot,
                                              uint16_t rx_len);
static void OmniHand_ServiceScsFastTimeout(void);
static void OmniHand_ServiceScsRxIdle(void);
static void OmniHand_NotifyScsRxIdleFromIsr(void);
static void OmniHand_Reply(OmniHandHostSource_t source, uint8_t cmd, const uint8_t *payload, uint8_t len);
static void OmniHand_SerialParserPush(OmniHandSerialParser_t *parser, OmniHandHostSource_t source, uint8_t byte);
static void OmniHand_QueueDebugPacket(const OmniHandDebugPacket_t *pkt);
static UART_HandleTypeDef *OmniHand_AxisUart(uint8_t axis_index);
static HAL_StatusTypeDef OmniHand_ServoRead(UART_HandleTypeDef *uart, uint8_t id, uint8_t addr, uint8_t *data, uint8_t data_len);
static uint8_t OmniHand_BuildTouchSinglePayload(uint8_t selector, uint8_t *out, uint8_t cap);
static uint8_t OmniHand_BuildTouchGroupPayload(uint8_t first_index, uint8_t count, uint8_t *out, uint8_t cap);
static HAL_StatusTypeDef OmniHand_SaveConfigToFlash(void);
static void OmniHand_FlashEraseTarget(uint32_t address, uint32_t *bank, uint32_t *page);
static void OmniHand_ServiceControl(void);
static uint8_t OmniHand_QueuePendingHlsFeedbackFromIsr(void);
static HAL_StatusTypeDef OmniHand_StartFastHlsCycle(uint8_t from_isr);
static HAL_StatusTypeDef OmniHand_ServiceFastServoCycle(uint8_t from_isr);
static HAL_StatusTypeDef OmniHand_StartFastScsCycle(uint8_t from_isr);
static HAL_StatusTypeDef OmniHand_ServiceFastScsCycle(uint8_t from_isr);
static HAL_StatusTypeDef OmniHand_StartScsPendingRead(uint8_t pending_index, uint8_t from_isr);
static void OmniHand_PauseServoBusForDirectAccess(uint8_t *previous_pause);
static void OmniHand_ResumeServoBusAfterDirectAccess(uint8_t previous_pause);
static uint8_t OmniHand_SetServoPassthroughMode(uint8_t enable, uint8_t bus, uint8_t servo_id);
static uint8_t OmniHand_ServoPassthroughRead(const OmniHandHostMessage_t *msg, uint8_t *out, uint8_t *reply_len);
static uint8_t OmniHand_ServoPassthroughWrite(const OmniHandHostMessage_t *msg, uint8_t *out, uint8_t *reply_len);
static HAL_StatusTypeDef OmniHand_SetAxisPosition(uint8_t axis_index, uint16_t position, int16_t speed, uint16_t torque_limit);
static int16_t OmniHand_DecodeSigned15(uint16_t raw);
static void OmniHand_InitVelocityObserver(void);
static float OmniHand_PositionNormalizeCount(float position, float counts_per_rev);
static float OmniHand_PositionErrorCount(float measured, float predicted, float counts_per_rev);
static float OmniHand_QuantizedResidual(float residual);
static float OmniHand_AxisCountsPerRev(uint8_t axis_index);
static uint32_t OmniHand_AxisNominalVelocityPeriodMs(uint8_t axis_index);
static float OmniHand_AxisNominalVelocityFreqHz(uint8_t axis_index);
static float OmniHand_AxisSpeedRawToDelta(uint8_t axis_index, float speed_lsb, float sample_freq_hz);
static int16_t OmniHand_AxisDeltaToSpeedRaw(uint8_t axis_index, float delta_counts, float sample_freq_hz);
static int16_t OmniHand_DeltaToCountPerSecond(float delta_counts, float sample_freq_hz);
static int16_t OmniHand_UpdateVelocityObserver(uint8_t axis_index, float measured_position, float sample_freq_hz, float dt_scale, float *position_est, float *delta_est, float *residual_out);
static float OmniHand_FilterVelocityReport(uint8_t axis_index, float sample_freq_hz, float tracking_delta, float *report_delta);
static void OmniHand_UpdateAxisVelocity(uint8_t axis_index);
static void OmniHand_DebugSessionEnter(OmniHandHostSource_t source);
static uint8_t OmniHand_DebugSessionActiveFor(OmniHandHostSource_t source);
static void OmniHand_DebugParserReset(void);
static void OmniHand_DebugParserPush(OmniHandHostSource_t source, uint8_t byte);
static uint32_t OmniHand_DebugTimestampUs(void);
static HAL_StatusTypeDef OmniHand_DebugTxFrame(uint8_t cmd, const uint8_t *payload, uint16_t len);
static void OmniHand_DebugReplyStatus(uint8_t cmd, uint8_t status);
static uint8_t OmniHand_DebugReadRegister(uint16_t addr, uint8_t *type, uint8_t *flags, uint8_t *out4);
static uint8_t OmniHand_DebugWriteRegister(uint16_t addr, uint8_t type, const uint8_t *in4);
static void OmniHand_HandleDebugPacket(const OmniHandDebugPacket_t *pkt);
static void OmniHand_DebugScopeEmergencyStop(void);
static void OmniHand_DebugScopeClearError(void);
static void OmniHand_DebugScopeSetError(int16_t code);
static uint16_t OmniHand_DebugScopeMaxContinuousRate(uint8_t channel_count);
static void OmniHand_DebugScopeResetBuffers(void);
static uint8_t OmniHand_DebugScopeChannelValid(uint8_t channel);
static int16_t OmniHand_DebugScopeReadChannel(uint8_t channel);
static void OmniHand_DebugScopeConfigure(const uint8_t *payload, uint16_t len);
static void OmniHand_DebugScopeStart(void);
static void OmniHand_DebugScopeStop(uint8_t flush_partial);
static void OmniHand_DebugScopeBuildStatus(uint8_t *out, uint8_t *out_len);
static uint8_t OmniHand_DebugScopeMaybeSample(void);
static void OmniHand_DebugScopeServiceTx(void);
static uint8_t OmniHand_VendorInfoByteIsValid(uint8_t value);
static uint8_t OmniHand_VendorInfoAsciiIsValid(uint8_t value);
static uint8_t OmniHand_ReadVendorInfoByte(uint8_t offset, uint8_t fallback);
static void OmniHand_BuildSerialPayload(uint8_t *out);
static void OmniHand_BuildModelVersionPayload(uint8_t *out);
static void OmniHand_BuildVendorInfoPayload(uint16_t offset, uint8_t requested_len, uint8_t *out, uint8_t *out_len);
static HAL_StatusTypeDef OmniHand_SaveVendorInfoPage(const uint8_t *page);
static HAL_StatusTypeDef OmniHand_HandleVendorInfoSet(const uint8_t *payload,
                                                      uint8_t len,
                                                      uint8_t *reason,
                                                      uint16_t *applied_flags);
static void OmniHand_ConfigureRuntimeIrqPriorities(void);

static void OmniHand_SetProtocolError(uint16_t code)
{
  g_omnihand.protocol_error = code;
  OmniHand_DbgStoreU32(OMNIHAND_DBG_PROTOCOL_ERROR, code);
}

static uint8_t OmniHand_VendorInfoByteIsValid(uint8_t value)
{
  return ((value != 0U) && (value != 0xFFU)) ? 1U : 0U;
}

static uint8_t OmniHand_VendorInfoAsciiIsValid(uint8_t value)
{
  return ((value >= 0x20U) && (value <= 0x7EU)) ? 1U : 0U;
}

static uint8_t OmniHand_ReadVendorInfoByte(uint8_t offset, uint8_t fallback)
{
  const uint8_t *info = (const uint8_t *)OMNIHAND_VENDOR_INFO_FLASH_ADDR;
  uint8_t value = info[offset];
  return (OmniHand_VendorInfoByteIsValid(value) != 0U) ? value : fallback;
}

static void OmniHand_BuildSerialPayload(uint8_t *out)
{
  const uint8_t *info = (const uint8_t *)OMNIHAND_VENDOR_INFO_FLASH_ADDR;
  uint8_t use_vendor = 1U;

  for (uint8_t i = 0U; i < OMNIHAND_VENDOR_INFO_SERIAL_LEN; ++i)
  {
    uint8_t value = info[OMNIHAND_VENDOR_INFO_SERIAL_OFFSET + i];
    if ((OmniHand_VendorInfoByteIsValid(value) == 0U) ||
        (OmniHand_VendorInfoAsciiIsValid(value) == 0U))
    {
      use_vendor = 0U;
      break;
    }
  }

  if (use_vendor != 0U)
  {
    memcpy(out, &info[OMNIHAND_VENDOR_INFO_SERIAL_OFFSET], OMNIHAND_VENDOR_INFO_SERIAL_LEN);
  }
  else
  {
    memcpy(out, OMNIHAND_FALLBACK_SERIAL, OMNIHAND_VENDOR_INFO_SERIAL_LEN);
  }
}

static void OmniHand_BuildModelVersionPayload(uint8_t *out)
{
  out[0] = OmniHand_ReadVendorInfoByte(0U, OMNIHAND_FALLBACK_DEVICE_TYPE);
  out[1] = OMNIHAND_FALLBACK_PRODUCT_0;
  out[2] = OMNIHAND_FALLBACK_PRODUCT_1;
  out[3] = OMNIHAND_SW_VERSION_MAJOR;
  out[4] = OMNIHAND_SW_VERSION_MINOR;
  out[5] = OMNIHAND_SW_VERSION_PATCH;
  out[6] = OmniHand_ReadVendorInfoByte(OMNIHAND_VENDOR_INFO_HW_OFFSET + 0U, OMNIHAND_HW_VERSION_MAJOR);
  out[7] = OmniHand_ReadVendorInfoByte(OMNIHAND_VENDOR_INFO_HW_OFFSET + 1U, OMNIHAND_HW_VERSION_MINOR);
  out[8] = OmniHand_ReadVendorInfoByte(OMNIHAND_VENDOR_INFO_HW_OFFSET + 2U, OMNIHAND_HW_VERSION_PATCH);
  out[9] = OmniHand_ReadVendorInfoByte(OMNIHAND_VENDOR_INFO_DOF_OFFSET, OMNIHAND_AXIS_COUNT);
  memcpy(&out[OMNIHAND_MODEL_VERSION_BASE_LEN],
         k_omnihand_build_timestamp,
         OMNIHAND_BUILD_TIMESTAMP_LEN);
}

static void OmniHand_CycleCounterInit(void)
{
  uint32_t hclk = HAL_RCC_GetHCLKFreq();
  g_cycles_per_us = hclk / 1000000UL;
  if (g_cycles_per_us == 0U)
  {
    g_cycles_per_us = 1U;
  }

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t OmniHand_CycleCount(void)
{
  return DWT->CYCCNT;
}

static uint32_t OmniHand_ElapsedUs(uint32_t start_cycles)
{
  return (uint32_t)((DWT->CYCCNT - start_cycles) / g_cycles_per_us);
}

static uint16_t OmniHand_Crc16Ccitt(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0U;
  uint16_t i;

  for (i = 0U; i < len; ++i)
  {
    crc = (uint16_t)(crc ^ ((uint16_t)data[i] << 8U));
    for (uint8_t bit = 0U; bit < 8U; ++bit)
    {
      if ((crc & 0x8000U) != 0U)
      {
        crc = (uint16_t)((crc << 1U) ^ 0x1021U);
      }
      else
      {
        crc <<= 1U;
      }
    }
  }

  return crc;
}

static uint16_t OmniHand_Crc16Modbus(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;
  uint16_t i;

  for (i = 0U; i < len; ++i)
  {
    crc ^= data[i];
    for (uint8_t bit = 0U; bit < 8U; ++bit)
    {
      if ((crc & 0x0001U) != 0U)
      {
        crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
      }
      else
      {
        crc >>= 1U;
      }
    }
  }

  return crc;
}

static void OmniHand_RequestOtaBoot(void)
{
  uint8_t page_buf[FLASH_PAGE_SIZE];
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t page_error = 0U;
  uint32_t erase_bank;
  uint32_t erase_page;
  uint32_t page_start = OMNIHAND_VENDOR_BOOT_STATUS_ADDR -
                        ((OMNIHAND_VENDOR_BOOT_STATUS_ADDR - FLASH_BASE) % FLASH_PAGE_SIZE);
  uint32_t status_ofs = OMNIHAND_VENDOR_BOOT_STATUS_ADDR - page_start;
  uint64_t status_word = ((uint64_t)OMNIHAND_VENDOR_BOOT_STATUS_CLEAR << 32U) |
                         OMNIHAND_VENDOR_BOOT_OTA_WORD;
  HAL_StatusTypeDef status;

  memcpy(page_buf, (const void *)page_start, sizeof(page_buf));
  memcpy(&page_buf[status_ofs], &status_word, sizeof(status_word));

  status = HAL_FLASH_Unlock();
  if (status != HAL_OK)
  {
    return;
  }

  OmniHand_FlashEraseTarget(OMNIHAND_VENDOR_BOOT_STATUS_ADDR, &erase_bank, &erase_page);
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks = erase_bank;
  erase.Page = erase_page;
  erase.NbPages = 1U;
  status = HAL_FLASHEx_Erase(&erase, &page_error);
  if (status == HAL_OK)
  {
    for (uint32_t ofs = 0U; ofs < sizeof(page_buf); ofs += 8U)
    {
      uint64_t word;
      memcpy(&word, &page_buf[ofs], sizeof(word));
      if (word == 0xFFFFFFFFFFFFFFFFULL)
      {
        continue;
      }
      status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, page_start + ofs, word);
      if (status != HAL_OK)
      {
        break;
      }
    }
  }
  (void)HAL_FLASH_Lock();

  if (status != HAL_OK)
  {
    return;
  }

  __DSB();
  __disable_irq();
  NVIC_SystemReset();
}

static uint16_t OmniHand_ReadU16Le(const uint8_t *data)
{
  return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}

static uint16_t OmniHand_ReadU16Be(const uint8_t *data)
{
  return (uint16_t)(((uint16_t)data[0] << 8U) | (uint16_t)data[1]);
}

static int16_t OmniHand_ReadI16Le(const uint8_t *data)
{
  return (int16_t)OmniHand_ReadU16Le(data);
}

static uint16_t OmniHand_ReadBitsU(const uint8_t *data, uint16_t bit_offset, uint8_t bit_count)
{
  uint16_t value = 0U;

  for (uint8_t bit = 0U; bit < bit_count; ++bit)
  {
    uint16_t src_bit = (uint16_t)(bit_offset + bit);
    if ((data[src_bit / 8U] & (uint8_t)(1U << (src_bit % 8U))) != 0U)
    {
      value |= (uint16_t)(1U << bit);
    }
  }

  return value;
}

static int16_t OmniHand_ReadPackedI12(const uint8_t *data, uint8_t index)
{
  uint16_t raw = OmniHand_ReadBitsU(data, (uint16_t)index * 12U, 12U);

  if ((raw & 0x0800U) != 0U)
  {
    raw |= 0xF000U;
  }

  return (int16_t)raw;
}

static void OmniHand_WriteU16Le(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)(value & 0xFFU);
  data[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static void OmniHand_WriteU16Be(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)((value >> 8U) & 0xFFU);
  data[1] = (uint8_t)(value & 0xFFU);
}

static void OmniHand_WriteU32Le(uint8_t *data, uint32_t value)
{
  data[0] = (uint8_t)(value & 0xFFU);
  data[1] = (uint8_t)((value >> 8U) & 0xFFU);
  data[2] = (uint8_t)((value >> 16U) & 0xFFU);
  data[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

static void OmniHand_WriteI16Le(uint8_t *data, int16_t value)
{
  OmniHand_WriteU16Le(data, (uint16_t)value);
}

static float OmniHand_ReadF32Le(const uint8_t *data)
{
  float value = 0.0f;
  memcpy(&value, data, sizeof(value));
  return value;
}

static void OmniHand_WriteF32Le(uint8_t *data, float value)
{
  memcpy(data, &value, sizeof(value));
}

static void OmniHand_BuildVendorInfoPayload(uint16_t offset, uint8_t requested_len, uint8_t *out, uint8_t *out_len)
{
  const uint8_t *info = (const uint8_t *)OMNIHAND_VENDOR_INFO_FLASH_ADDR;
  uint16_t remaining;
  uint8_t chunk_len;

  if ((out == NULL) || (out_len == NULL) || (offset >= OMNIHAND_VENDOR_INFO_PAGE_LEN))
  {
    if (out_len != NULL)
    {
      *out_len = 0U;
    }
    return;
  }

  chunk_len = requested_len;
  if ((chunk_len == 0U) || (chunk_len > OMNIHAND_CONFIG_CHUNK_MAX_LEN))
  {
    chunk_len = OMNIHAND_CONFIG_CHUNK_MAX_LEN;
  }
  remaining = (uint16_t)(OMNIHAND_VENDOR_INFO_PAGE_LEN - offset);
  if (chunk_len > remaining)
  {
    chunk_len = (uint8_t)remaining;
  }

  OmniHand_WriteU16Le(&out[0], OMNIHAND_VENDOR_INFO_PAGE_LEN);
  OmniHand_WriteU16Le(&out[2], offset);
  out[4] = chunk_len;
  memcpy(&out[5], &info[offset], chunk_len);
  *out_len = (uint8_t)(5U + chunk_len);
}

static HAL_StatusTypeDef OmniHand_SaveVendorInfoPage(const uint8_t *page)
{
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t page_error = 0U;
  uint32_t erase_bank;
  uint32_t erase_page;
  HAL_StatusTypeDef status;

  if (page == NULL)
  {
    return HAL_ERROR;
  }

  status = HAL_FLASH_Unlock();
  if (status != HAL_OK)
  {
    return status;
  }

  OmniHand_FlashEraseTarget(OMNIHAND_VENDOR_INFO_FLASH_ADDR, &erase_bank, &erase_page);
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks = erase_bank;
  erase.Page = erase_page;
  erase.NbPages = 1U;
  status = HAL_FLASHEx_Erase(&erase, &page_error);
  if (status == HAL_OK)
  {
    for (uint16_t ofs = 0U; ofs < OMNIHAND_VENDOR_INFO_PAGE_LEN; ofs = (uint16_t)(ofs + 8U))
    {
      uint64_t word;
      memcpy(&word, &page[ofs], sizeof(word));
      if (word == 0xFFFFFFFFFFFFFFFFULL)
      {
        continue;
      }
      status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                 OMNIHAND_VENDOR_INFO_FLASH_ADDR + ofs,
                                 word);
      if (status != HAL_OK)
      {
        break;
      }
    }
  }
  (void)HAL_FLASH_Lock();

  return status;
}

static HAL_StatusTypeDef OmniHand_HandleVendorInfoSet(const uint8_t *payload,
                                                      uint8_t len,
                                                      uint8_t *reason,
                                                      uint16_t *applied_flags)
{
  uint32_t magic;
  uint16_t flags;
  uint16_t pending_flags = 0U;
  HAL_StatusTypeDef status;

  if (reason != NULL)
  {
    *reason = OMNIHAND_VENDOR_INFO_REASON_OK;
  }
  if (applied_flags != NULL)
  {
    *applied_flags = 0U;
  }
  if ((payload == NULL) || (len != OMNIHAND_VENDOR_INFO_SET_LEN))
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_VENDOR_INFO_REASON_BAD_LEN;
    }
    return HAL_ERROR;
  }

  magic = (uint32_t)payload[0] |
          ((uint32_t)payload[1] << 8U) |
          ((uint32_t)payload[2] << 16U) |
          ((uint32_t)payload[3] << 24U);
  if (magic != OMNIHAND_VENDOR_INFO_MAGIC)
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_VENDOR_INFO_REASON_BAD_MAGIC;
    }
    return HAL_ERROR;
  }

  flags = OmniHand_ReadU16Le(&payload[4]);
  if ((flags == 0U) || ((flags & (uint16_t)~OMNIHAND_VENDOR_INFO_FLAGS_VALID) != 0U))
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_VENDOR_INFO_REASON_BAD_FLAGS;
    }
    return HAL_ERROR;
  }

  if (((flags & OMNIHAND_VENDOR_INFO_FLAG_TYPE) != 0U) &&
      (OmniHand_VendorInfoByteIsValid(payload[6]) == 0U))
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_VENDOR_INFO_REASON_BAD_FIELD;
    }
    return HAL_ERROR;
  }

  if ((flags & OMNIHAND_VENDOR_INFO_FLAG_SERIAL) != 0U)
  {
    for (uint8_t i = 0U; i < OMNIHAND_VENDOR_INFO_SERIAL_LEN; ++i)
    {
      if (OmniHand_VendorInfoAsciiIsValid(payload[7U + i]) == 0U)
      {
        if (reason != NULL)
        {
          *reason = OMNIHAND_VENDOR_INFO_REASON_BAD_FIELD;
        }
        return HAL_ERROR;
      }
    }
  }

  if ((flags & OMNIHAND_VENDOR_INFO_FLAG_SW) != 0U)
  {
    for (uint8_t i = 0U; i < 3U; ++i)
    {
      if ((payload[26U + i] == 0xFFU) || (payload[26U + i] > OMNIHAND_VENDOR_INFO_VERSION_MAX))
      {
        if (reason != NULL)
        {
          *reason = OMNIHAND_VENDOR_INFO_REASON_BAD_FIELD;
        }
        return HAL_ERROR;
      }
    }
  }

  if ((flags & OMNIHAND_VENDOR_INFO_FLAG_HW) != 0U)
  {
    for (uint8_t i = 0U; i < 3U; ++i)
    {
      if ((payload[29U + i] == 0xFFU) || (payload[29U + i] > OMNIHAND_VENDOR_INFO_VERSION_MAX))
      {
        if (reason != NULL)
        {
          *reason = OMNIHAND_VENDOR_INFO_REASON_BAD_FIELD;
        }
        return HAL_ERROR;
      }
    }
  }

  if (((flags & OMNIHAND_VENDOR_INFO_FLAG_DOF) != 0U) &&
      ((payload[32] == 0U) || (payload[32] == 0xFFU) || (payload[32] > OMNIHAND_VENDOR_INFO_DOF_MAX)))
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_VENDOR_INFO_REASON_BAD_FIELD;
    }
    return HAL_ERROR;
  }

  memcpy(g_vendor_info_page_buf,
         (const void *)OMNIHAND_VENDOR_INFO_FLASH_ADDR,
         OMNIHAND_VENDOR_INFO_PAGE_LEN);

  if ((flags & OMNIHAND_VENDOR_INFO_FLAG_TYPE) != 0U)
  {
    g_vendor_info_page_buf[0] = payload[6];
    pending_flags |= OMNIHAND_VENDOR_INFO_FLAG_TYPE;
  }
  if ((flags & OMNIHAND_VENDOR_INFO_FLAG_SERIAL) != 0U)
  {
    memcpy(&g_vendor_info_page_buf[OMNIHAND_VENDOR_INFO_SERIAL_OFFSET],
           &payload[7],
           OMNIHAND_VENDOR_INFO_SERIAL_LEN);
    pending_flags |= OMNIHAND_VENDOR_INFO_FLAG_SERIAL;
  }
  if ((flags & OMNIHAND_VENDOR_INFO_FLAG_SW) != 0U)
  {
    memcpy(&g_vendor_info_page_buf[OMNIHAND_VENDOR_INFO_SW_OFFSET], &payload[26], 3U);
    pending_flags |= OMNIHAND_VENDOR_INFO_FLAG_SW;
  }
  if ((flags & OMNIHAND_VENDOR_INFO_FLAG_HW) != 0U)
  {
    memcpy(&g_vendor_info_page_buf[OMNIHAND_VENDOR_INFO_HW_OFFSET], &payload[29], 3U);
    pending_flags |= OMNIHAND_VENDOR_INFO_FLAG_HW;
  }
  if ((flags & OMNIHAND_VENDOR_INFO_FLAG_DOF) != 0U)
  {
    g_vendor_info_page_buf[OMNIHAND_VENDOR_INFO_DOF_OFFSET] = payload[32];
    pending_flags |= OMNIHAND_VENDOR_INFO_FLAG_DOF;
  }

  status = OmniHand_SaveVendorInfoPage(g_vendor_info_page_buf);
  if (status != HAL_OK)
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_VENDOR_INFO_REASON_FLASH_FAIL;
    }
    return status;
  }

  if (applied_flags != NULL)
  {
    *applied_flags = pending_flags;
  }
  return HAL_OK;
}

static uint32_t OmniHand_Crc32Lite(const uint8_t *data, uint16_t len)
{
  uint32_t crc = 0xFFFFFFFFUL;

  for (uint16_t i = 0U; i < len; ++i)
  {
    crc ^= data[i];
    for (uint8_t bit = 0U; bit < 8U; ++bit)
    {
      crc = ((crc & 1UL) != 0UL) ? ((crc >> 1U) ^ 0xEDB88320UL) : (crc >> 1U);
    }
  }

  return ~crc;
}

static uint16_t OmniHand_ClampU16(uint16_t value, uint16_t min, uint16_t max)
{
  if (value < min)
  {
    return min;
  }
  if (value > max)
  {
    return max;
  }
  return value;
}

static int16_t OmniHand_ClampI16(int16_t value, int16_t min, int16_t max)
{
  if (value < min)
  {
    return min;
  }
  if (value > max)
  {
    return max;
  }
  return value;
}

static uint8_t OmniHand_ClampU8(uint16_t value)
{
  return (value > 255U) ? 255U : (uint8_t)value;
}

static uint16_t OmniHand_PosTorqueFromU8(uint8_t value)
{
  return (uint16_t)((((uint32_t)value * 2047U) + 127U) / 255U);
}

static uint16_t OmniHand_TouchDevAddress(uint8_t addr8_read)
{
  return (uint16_t)(addr8_read & 0xFEU);
}

static int32_t OmniHand_TickDelta(uint32_t now, uint32_t target)
{
  return (int32_t)(now - target);
}

static const OmniHandTouchSensor_t *OmniHand_TouchSensorFromSelector(uint8_t selector)
{
  if (selector < OMNIHAND_TOUCH_SENSOR_COUNT)
  {
    return &k_touch_sensors[selector];
  }

  for (uint8_t i = 0U; i < OMNIHAND_TOUCH_SENSOR_COUNT; ++i)
  {
    if (k_touch_sensors[i].addr8_read == selector)
    {
      return &k_touch_sensors[i];
    }
  }

  return NULL;
}

static void OmniHand_TouchI2cDelayUs(uint32_t us)
{
  uint32_t start_cycles = OmniHand_CycleCount();

  while (OmniHand_ElapsedUs(start_cycles) < us)
  {
    __NOP();
  }
}

static HAL_StatusTypeDef OmniHand_RecoverTouchI2c(void)
{
  I2C_HandleTypeDef *hi2c = g_omnihand.hw.touch_i2c;
  GPIO_InitTypeDef GPIO_InitStruct;
  HAL_StatusTypeDef status;

  if (hi2c == NULL)
  {
    return HAL_ERROR;
  }

  (void)HAL_I2C_DeInit(hi2c);

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  memset(&GPIO_InitStruct, 0, sizeof(GPIO_InitStruct));
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

  HAL_GPIO_WritePin(touch_scl_GPIO_Port, touch_scl_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(touch_sda_GPIO_Port, touch_sda_Pin, GPIO_PIN_SET);

  GPIO_InitStruct.Pin = touch_scl_Pin;
  HAL_GPIO_Init(touch_scl_GPIO_Port, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = touch_sda_Pin;
  HAL_GPIO_Init(touch_sda_GPIO_Port, &GPIO_InitStruct);

  OmniHand_TouchI2cDelayUs(10U);
  for (uint8_t i = 0U; i < 9U; ++i)
  {
    HAL_GPIO_WritePin(touch_scl_GPIO_Port, touch_scl_Pin, GPIO_PIN_RESET);
    OmniHand_TouchI2cDelayUs(5U);
    HAL_GPIO_WritePin(touch_scl_GPIO_Port, touch_scl_Pin, GPIO_PIN_SET);
    OmniHand_TouchI2cDelayUs(5U);
  }

  HAL_GPIO_WritePin(touch_sda_GPIO_Port, touch_sda_Pin, GPIO_PIN_RESET);
  OmniHand_TouchI2cDelayUs(5U);
  HAL_GPIO_WritePin(touch_scl_GPIO_Port, touch_scl_Pin, GPIO_PIN_SET);
  OmniHand_TouchI2cDelayUs(5U);
  HAL_GPIO_WritePin(touch_sda_GPIO_Port, touch_sda_Pin, GPIO_PIN_SET);
  OmniHand_TouchI2cDelayUs(10U);

  status = HAL_I2C_Init(hi2c);
  if (status == HAL_OK)
  {
    if (HAL_I2CEx_ConfigAnalogFilter(hi2c, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
    {
      status = HAL_ERROR;
    }
    if (HAL_I2CEx_ConfigDigitalFilter(hi2c, 0) != HAL_OK)
    {
      status = HAL_ERROR;
    }
  }

  g_omnihand.touch_ready_tick = osKernelGetTickCount() + OMNIHAND_TOUCH_RECOVERY_DELAY_MS;
  return status;
}

static HAL_StatusTypeDef OmniHand_ReadTouchSensor(const OmniHandTouchSensor_t *sensor,
                                                  uint8_t *raw,
                                                  uint8_t *raw_len)
{
  HAL_StatusTypeDef status;
  uint32_t now;

  if (raw_len != NULL)
  {
    *raw_len = 0U;
  }
  if ((sensor == NULL) || (raw == NULL) || (raw_len == NULL) || (g_omnihand.hw.touch_i2c == NULL))
  {
    return HAL_ERROR;
  }

  now = osKernelGetTickCount();
  if (OmniHand_TickDelta(now, g_omnihand.touch_ready_tick) < 0)
  {
    return HAL_BUSY;
  }

  status = HAL_I2C_Master_Receive(g_omnihand.hw.touch_i2c,
                                  OmniHand_TouchDevAddress(sensor->addr8_read),
                                  raw,
                                  sensor->raw_len,
                                  OMNIHAND_TOUCH_I2C_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    *raw_len = sensor->raw_len;
  }
  else
  {
    (void)OmniHand_RecoverTouchI2c();
  }

  return status;
}

static void OmniHand_InitTouchCache(void)
{
  for (uint8_t i = 0U; i < OMNIHAND_TOUCH_SENSOR_COUNT; ++i)
  {
    g_omnihand.touch_cache[i].status = HAL_BUSY;
    g_omnihand.touch_cache[i].raw_len = 0U;
    g_omnihand.touch_cache[i].update_tick = 0U;
    memset(g_omnihand.touch_cache[i].raw, 0, sizeof(g_omnihand.touch_cache[i].raw));
  }
}

static void OmniHand_UpdateTouchCache(const OmniHandTouchSensor_t *sensor,
                                      HAL_StatusTypeDef status,
                                      const uint8_t *raw,
                                      uint8_t raw_len)
{
  OmniHandTouchCache_t *cache;
  osStatus_t mutex_status = osOK;

  if ((sensor == NULL) || (sensor->index >= OMNIHAND_TOUCH_SENSOR_COUNT))
  {
    return;
  }
  if (raw_len > sensor->raw_len)
  {
    raw_len = sensor->raw_len;
  }
  if (raw_len > OMNIHAND_TOUCH_MAX_RAW_LEN)
  {
    raw_len = OMNIHAND_TOUCH_MAX_RAW_LEN;
  }

  if (g_omnihand.touch_cache_mutex != NULL)
  {
    mutex_status = osMutexAcquire(g_omnihand.touch_cache_mutex, OMNIHAND_TOUCH_CACHE_MUTEX_WAIT_MS);
  }
  if (mutex_status != osOK)
  {
    return;
  }

  cache = &g_omnihand.touch_cache[sensor->index];
  cache->status = status;
  cache->raw_len = (status == HAL_OK) ? raw_len : 0U;
  cache->update_tick = osKernelGetTickCount();
  if ((status == HAL_OK) && (raw != NULL) && (raw_len > 0U))
  {
    memcpy(cache->raw, raw, raw_len);
  }
  if (cache->raw_len < OMNIHAND_TOUCH_MAX_RAW_LEN)
  {
    memset(&cache->raw[cache->raw_len], 0, OMNIHAND_TOUCH_MAX_RAW_LEN - cache->raw_len);
  }

  if (g_omnihand.touch_cache_mutex != NULL)
  {
    (void)osMutexRelease(g_omnihand.touch_cache_mutex);
  }
}

static uint8_t OmniHand_AppendTouchRecord(const OmniHandTouchSensor_t *sensor, uint8_t *out, uint8_t cap)
{
  uint8_t raw[OMNIHAND_TOUCH_MAX_RAW_LEN];
  uint8_t raw_len = 0U;
  uint8_t copy_len;
  HAL_StatusTypeDef status = HAL_BUSY;
  osStatus_t mutex_status;

  if ((sensor == NULL) || (out == NULL) || (cap < OMNIHAND_TOUCH_RECORD_HEADER_LEN))
  {
    return 0U;
  }

  memset(raw, 0, sizeof(raw));
  mutex_status = (g_omnihand.touch_cache_mutex != NULL)
               ? osMutexAcquire(g_omnihand.touch_cache_mutex, OMNIHAND_TOUCH_CACHE_MUTEX_WAIT_MS)
               : osOK;
  if (mutex_status == osOK)
  {
    const OmniHandTouchCache_t *cache = &g_omnihand.touch_cache[sensor->index];
    status = cache->status;
    raw_len = cache->raw_len;
    if (raw_len > sensor->raw_len)
    {
      raw_len = sensor->raw_len;
    }
    if (raw_len > OMNIHAND_TOUCH_MAX_RAW_LEN)
    {
      raw_len = OMNIHAND_TOUCH_MAX_RAW_LEN;
    }
    if (raw_len > 0U)
    {
      memcpy(raw, cache->raw, raw_len);
    }
    if (g_omnihand.touch_cache_mutex != NULL)
    {
      (void)osMutexRelease(g_omnihand.touch_cache_mutex);
    }
  }
  copy_len = raw_len;
  if (copy_len > (uint8_t)(cap - OMNIHAND_TOUCH_RECORD_HEADER_LEN))
  {
    copy_len = (uint8_t)(cap - OMNIHAND_TOUCH_RECORD_HEADER_LEN);
    status = HAL_ERROR;
  }

  out[0] = sensor->index;
  out[1] = sensor->addr8_read;
  out[2] = (uint8_t)status;
  out[3] = copy_len;
  if (copy_len > 0U)
  {
    memcpy(&out[OMNIHAND_TOUCH_RECORD_HEADER_LEN], raw, copy_len);
  }

  return (uint8_t)(OMNIHAND_TOUCH_RECORD_HEADER_LEN + copy_len);
}

static uint8_t OmniHand_BuildTouchSinglePayload(uint8_t selector, uint8_t *out, uint8_t cap)
{
  const OmniHandTouchSensor_t *sensor = OmniHand_TouchSensorFromSelector(selector);

  if (sensor == NULL)
  {
    return 0U;
  }

  return OmniHand_AppendTouchRecord(sensor, out, cap);
}

static uint8_t OmniHand_BuildTouchGroupPayload(uint8_t first_index, uint8_t count, uint8_t *out, uint8_t cap)
{
  uint8_t out_len = 0U;

  if (out == NULL)
  {
    return 0U;
  }

  for (uint8_t i = 0U; i < count; ++i)
  {
    uint8_t sensor_index = (uint8_t)(first_index + i);
    uint8_t record_len;
    if (sensor_index >= OMNIHAND_TOUCH_SENSOR_COUNT)
    {
      break;
    }
    if (out_len >= cap)
    {
      break;
    }

    record_len = OmniHand_AppendTouchRecord(&k_touch_sensors[sensor_index],
                                            &out[out_len],
                                            (uint8_t)(cap - out_len));
    if (record_len == 0U)
    {
      break;
    }
    out_len = (uint8_t)(out_len + record_len);
  }

  return out_len;
}

static int16_t OmniHand_ScaleSigned2047ToScsPwm(int16_t value)
{
  int32_t v = value;
  int32_t sign = 1L;
  uint32_t mag;
  uint32_t scaled;

  if (v < 0L)
  {
    sign = -1L;
    v = -v;
  }
  if (v > 2047L)
  {
    v = 2047L;
  }

  mag = (uint32_t)v;
  scaled = ((mag * 1000U) + 1023U) / 2047U;
  return (int16_t)((sign < 0L) ? -(int32_t)scaled : (int32_t)scaled);
}

static uint16_t OmniHand_NormalizeProtectCurrentForAxis(uint8_t axis_index, uint16_t value)
{
  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return 0U;
  }

  if (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_HLS)
  {
    return OmniHand_ClampU16(value, 0U, 2047U);
  }
  return OmniHand_ClampU16(value, 0U, OMNIHAND_DEFAULT_SCS_MAX_TORQUE);
}

static uint16_t OmniHand_AxisProtectOutputLimit(uint8_t axis_index)
{
  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return 0U;
  }
  return OmniHand_NormalizeProtectCurrentForAxis(axis_index, g_cfg.protect_current[axis_index]);
}

static uint16_t OmniHand_HlsTargetCurrentLimit(uint8_t axis_index)
{
  return OmniHand_AxisProtectOutputLimit(axis_index);
}

static uint16_t OmniHand_ScsTargetPwmLimit(uint8_t axis_index)
{
  return OmniHand_AxisProtectOutputLimit(axis_index);
}

static uint16_t OmniHand_PositionSpeedRaw(OmniHandBusType_t bus, int16_t speed)
{
  uint16_t speed_raw = (uint16_t)((speed < 0) ? -speed : speed);

  if (speed_raw == 0U)
  {
    speed_raw = (bus == OMNIHAND_BUS_SCS) ? OMNIHAND_SCS_MAX_POSITION_SPEED : OMNIHAND_HLS_MAX_POSITION_SPEED;
  }

  if (bus == OMNIHAND_BUS_SCS)
  {
    return OmniHand_ClampU16(speed_raw, 1U, OMNIHAND_SCS_MAX_POSITION_SPEED);
  }

  return OmniHand_ClampU16(speed_raw, 1U, OMNIHAND_HLS_MAX_POSITION_SPEED);
}

static uint16_t OmniHand_PhysicalPositionMax(OmniHandBusType_t bus)
{
  return (bus == OMNIHAND_BUS_SCS) ? OMNIHAND_SCS_PHYSICAL_MAX_POSITION : OMNIHAND_HLS_PHYSICAL_MAX_POSITION;
}

static uint16_t OmniHand_PhysicalCenterDefault(OmniHandBusType_t bus)
{
  return (bus == OMNIHAND_BUS_SCS) ? 512U : OMNIHAND_LOGICAL_CENTER_POSITION;
}

static int16_t OmniHand_DefaultCenterOffset(uint8_t axis_index)
{
  (void)axis_index;
  return 0;
}

static void OmniHand_FillDefaultServoBusMap(uint8_t *out)
{
  if (out == NULL)
  {
    return;
  }

  memset(out, 0, OMNIHAND_SERVO_BUS_GROUPS * OMNIHAND_SERVO_BUS_GROUP_SIZE);
  out[0] = 5U;
  out[1] = 1U;
  out[2] = 2U;
  out[3] = 3U;
  out[4] = 5U;
  out[5] = 6U;

  out[6] = 2U;
  out[7] = 8U;
  out[8] = 10U;

  out[12] = 3U;
  out[13] = 4U;
  out[14] = 7U;
  out[15] = 9U;
}

static uint8_t OmniHand_CanMasterIdIsValid(uint16_t id)
{
  return (id <= OMNIHAND_CAN_MASTER_ID_MAX) ? 1U : 0U;
}

static uint16_t OmniHand_NormalizeCanMasterId(uint16_t id)
{
  return (OmniHand_CanMasterIdIsValid(id) != 0U) ? id : OMNIHAND_CAN_MASTER_ID_DEFAULT;
}

static void OmniHand_FillConfigDefaults(OmniHandConfigImage_t *cfg)
{
  if (cfg == NULL)
  {
    return;
  }

  memset(cfg, 0, sizeof(*cfg));
  cfg->magic = OMNIHAND_CONFIG_FLASH_MAGIC;
  cfg->version = OMNIHAND_CONFIG_FLASH_VERSION;
  cfg->length = (uint16_t)sizeof(*cfg);
  cfg->pos_mode_accel = OMNIHAND_HLS_POSITION_ACC_FAST;
  cfg->can_master_id = OMNIHAND_CAN_MASTER_ID_DEFAULT;
  cfg->reserved = 0U;

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    cfg->center_offset[i] = OmniHand_DefaultCenterOffset(i);
    cfg->min_limit[i] = 0U;
    cfg->max_limit[i] = OmniHand_PhysicalPositionMax(k_axis_cfg[i].bus);
    cfg->reverse_dir[i] = 0U;
    cfg->protect_current[i] = (k_axis_cfg[i].bus == OMNIHAND_BUS_HLS) ?
                              OMNIHAND_DEFAULT_HLS_PROTECT_CURRENT :
                              OMNIHAND_DEFAULT_SCS_MAX_TORQUE;
    cfg->pos_target_torque[i] = OMNIHAND_DEFAULT_POSITION_TORQUE;
    cfg->torque_limit_current[i] = OMNIHAND_DEFAULT_TLIMIT_CURRENT;
    cfg->friction_comp_coeff[i] = 0.0f;
  }

  OmniHand_FillDefaultServoBusMap(cfg->servo_bus_map);
}

static void OmniHand_ResetConfigDefaults(void)
{
  OmniHand_FillConfigDefaults(&g_cfg);
}

static void OmniHand_DefaultAxisLimit(uint8_t axis_index, OmniHandAxisLimit_t *limit)
{
  uint16_t physical_max = OmniHand_PhysicalPositionMax(k_axis_cfg[axis_index].bus);

  limit->physical_min = 0;
  limit->physical_max = (int16_t)physical_max;
  limit->physical_center = (int16_t)(((int32_t)limit->physical_min + (int32_t)limit->physical_max) / 2L);
  limit->valid = 0U;
}

static uint8_t OmniHand_AxisLimitIsValid(uint8_t axis_index, const OmniHandAxisLimit_t *limit)
{
  uint16_t physical_max;

  if ((axis_index >= OMNIHAND_AXIS_COUNT) || (limit == NULL))
  {
    return 0U;
  }

  physical_max = OmniHand_PhysicalPositionMax(k_axis_cfg[axis_index].bus);
  if ((limit->physical_min < 0) ||
      (limit->physical_max > (int16_t)physical_max) ||
      (limit->physical_min >= limit->physical_max))
  {
    return 0U;
  }

  return 1U;
}

static void OmniHand_GetAxisLimit(uint8_t axis_index, OmniHandAxisLimit_t *limit)
{
  if ((axis_index < OMNIHAND_AXIS_COUNT) && (g_omnihand.axis_limit[axis_index].valid != 0U))
  {
    *limit = g_omnihand.axis_limit[axis_index];
  }
  else
  {
    OmniHand_DefaultAxisLimit(axis_index, limit);
  }
}

static int16_t OmniHand_MapRangeI16(int16_t value,
                                    int16_t in_min,
                                    int16_t in_max,
                                    int16_t out_min,
                                    int16_t out_max)
{
  int32_t numerator;
  int32_t denominator;
  int16_t lo;
  int16_t hi;

  if (in_max == in_min)
  {
    return out_min;
  }

  lo = (in_min < in_max) ? in_min : in_max;
  hi = (in_min < in_max) ? in_max : in_min;
  value = OmniHand_ClampI16(value, lo, hi);
  denominator = (int32_t)in_max - (int32_t)in_min;
  numerator = ((int32_t)value - (int32_t)in_min) * ((int32_t)out_max - (int32_t)out_min);
  if (numerator >= 0)
  {
    numerator += denominator / 2;
  }
  else
  {
    numerator -= denominator / 2;
  }

  return (int16_t)((int32_t)out_min + (numerator / denominator));
}

static uint16_t OmniHand_LogicalToPhysicalPosition(uint8_t axis_index, uint16_t logical_position)
{
  OmniHandAxisLimit_t limit;
  int16_t physical;

  logical_position = OmniHand_ClampU16(logical_position, OMNIHAND_LOGICAL_MIN_POSITION, OMNIHAND_LOGICAL_MAX_POSITION);
  OmniHand_GetAxisLimit(axis_index, &limit);

  /* OmniHand normalizes each joint linearly across its calibrated hard limits:
     min_limit -> 0, max_limit -> 4096. No center-point segment is used here. */
  physical = (g_cfg.reverse_dir[axis_index] == 0U) ?
             OmniHand_MapRangeI16((int16_t)logical_position,
                                  (int16_t)OMNIHAND_LOGICAL_MIN_POSITION,
                                  (int16_t)OMNIHAND_LOGICAL_MAX_POSITION,
                                  limit.physical_min,
                                  limit.physical_max) :
             OmniHand_MapRangeI16((int16_t)logical_position,
                                  (int16_t)OMNIHAND_LOGICAL_MIN_POSITION,
                                  (int16_t)OMNIHAND_LOGICAL_MAX_POSITION,
                                  limit.physical_max,
                                  limit.physical_min);

  return (uint16_t)physical;
}

static uint16_t OmniHand_PhysicalToLogicalPosition(uint8_t axis_index, int16_t physical_position)
{
  OmniHandAxisLimit_t limit;
  int16_t logical;

  OmniHand_GetAxisLimit(axis_index, &limit);
  physical_position = OmniHand_ClampI16(physical_position, limit.physical_min, limit.physical_max);

  logical = (g_cfg.reverse_dir[axis_index] == 0U) ?
            OmniHand_MapRangeI16(physical_position,
                                 limit.physical_min,
                                 limit.physical_max,
                                 (int16_t)OMNIHAND_LOGICAL_MIN_POSITION,
                                 (int16_t)OMNIHAND_LOGICAL_MAX_POSITION) :
            OmniHand_MapRangeI16(physical_position,
                                 limit.physical_min,
                                 limit.physical_max,
                                 (int16_t)OMNIHAND_LOGICAL_MAX_POSITION,
                                 (int16_t)OMNIHAND_LOGICAL_MIN_POSITION);

  return (uint16_t)logical;
}

static int16_t OmniHand_MapLogicalToPhysicalSigned(uint8_t axis_index, int16_t logical_value)
{
  return (g_cfg.reverse_dir[axis_index] != 0U) ? (int16_t)(-logical_value) : logical_value;
}

static int16_t OmniHand_MapPhysicalToLogicalSigned(uint8_t axis_index, int16_t physical_value)
{
  return (g_cfg.reverse_dir[axis_index] != 0U) ? (int16_t)(-physical_value) : physical_value;
}

static int16_t OmniHand_MapLogicalForceToServoSigned(uint8_t axis_index, int16_t logical_force)
{
  int16_t physical_position_dir_force = OmniHand_MapLogicalToPhysicalSigned(axis_index, logical_force);
  return (int16_t)(-physical_position_dir_force);
}

static int16_t OmniHand_MapServoSignedToLogicalForce(uint8_t axis_index, int16_t servo_value)
{
  return OmniHand_MapPhysicalToLogicalSigned(axis_index, (int16_t)(-servo_value));
}

static uint16_t OmniHand_CalibrationCrc(const OmniHandCalibrationFlash_t *calib)
{
  return OmniHand_Crc16Ccitt((const uint8_t *)calib,
                             (uint16_t)(sizeof(OmniHandCalibrationFlash_t) - sizeof(calib->crc) - sizeof(calib->reserved)));
}

static uint32_t OmniHand_ConfigImageCrc(const OmniHandConfigImage_t *cfg)
{
  return OmniHand_Crc32Lite((const uint8_t *)cfg, (uint16_t)(sizeof(*cfg) - sizeof(cfg->crc32)));
}

static uint32_t OmniHand_ConfigImageV2Crc(const OmniHandConfigImageV2_t *cfg)
{
  return OmniHand_Crc32Lite((const uint8_t *)cfg, (uint16_t)(sizeof(*cfg) - sizeof(cfg->crc32)));
}

static void OmniHand_CopyRuntimeToConfigImage(OmniHandConfigImage_t *cfg)
{
  if (cfg == NULL)
  {
    return;
  }

  cfg->pos_mode_accel = g_cfg.pos_mode_accel;
  cfg->can_master_id = OmniHand_NormalizeCanMasterId(g_cfg.can_master_id);
  cfg->reserved = 0U;
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    cfg->pos_target_torque[i] = g_omnihand.last_torque_limit[i];
    cfg->torque_limit_current[i] = g_control.torque_limit_current[i];
    cfg->friction_comp_coeff[i] = g_control.friction_comp_coeff[i];
  }
}

static void OmniHand_ApplyConfigToRuntime(void)
{
  g_control.pos_mode_profile_sync_pending = 1U;
  g_control.torque_limit_dirty_mask = 0U;
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    g_cfg.protect_current[i] = OmniHand_NormalizeProtectCurrentForAxis(i, g_cfg.protect_current[i]);
    g_omnihand.last_torque_limit[i] = OmniHand_ClampU16(g_cfg.pos_target_torque[i], 0U, 2047U);
    g_control.torque_limit_current[i] = OmniHand_ClampU16(g_cfg.torque_limit_current[i], 0U, OMNIHAND_OUTPUT_LIMIT_MAX);
    g_control.friction_comp_coeff[i] = g_cfg.friction_comp_coeff[i];
    g_control.torque_limit_dirty_mask |= (1UL << i);
  }
  OmniHand_PublishCommandCache();
}

static void OmniHand_FlashEraseTarget(uint32_t address, uint32_t *bank, uint32_t *page)
{
  uint32_t target_bank = FLASH_BANK_1;
  uint32_t target_page;

#if defined(FLASH_OPTR_DBANK)
  if (READ_BIT(FLASH->OPTR, FLASH_OPTR_DBANK) != 0U)
  {
    if (address >= (FLASH_BASE + FLASH_BANK_SIZE))
    {
      target_bank = FLASH_BANK_2;
      target_page = (address - FLASH_BASE - FLASH_BANK_SIZE) / FLASH_PAGE_SIZE;
    }
    else
    {
      target_page = (address - FLASH_BASE) / FLASH_PAGE_SIZE;
    }
  }
  else
#endif
  {
    target_page = (address - FLASH_BASE) / FLASH_PAGE_SIZE;
  }

  if (bank != NULL)
  {
    *bank = target_bank;
  }
  if (page != NULL)
  {
    *page = target_page;
  }
}

static void OmniHand_CopyConfigToAxisLimitsMask(uint16_t valid_mask)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    OmniHandAxisLimit_t limit;

    if ((valid_mask & (uint16_t)(1U << i)) == 0U)
    {
      OmniHand_DefaultAxisLimit(i, &g_omnihand.axis_limit[i]);
      continue;
    }

    limit.physical_min = (int16_t)g_cfg.min_limit[i];
    limit.physical_max = (int16_t)g_cfg.max_limit[i];
    limit.physical_center = (int16_t)(((int32_t)limit.physical_min + (int32_t)limit.physical_max) / 2L);
    limit.valid = 1U;
    if (OmniHand_AxisLimitIsValid(i, &limit) != 0U)
    {
      g_omnihand.axis_limit[i] = limit;
    }
    else
    {
      OmniHand_DefaultAxisLimit(i, &g_omnihand.axis_limit[i]);
    }
  }
}

static void OmniHand_CopyConfigToAxisLimits(void)
{
  OmniHand_CopyConfigToAxisLimitsMask((uint16_t)((1UL << OMNIHAND_AXIS_COUNT) - 1UL));
}

static uint8_t OmniHand_ValidateAndCopyConfigImage(const uint8_t *data, uint16_t len, OmniHandConfigImage_t *out_cfg)
{
  OmniHandConfigImage_t image;
  uint32_t magic;
  uint16_t version;
  uint16_t length;

  if ((data == NULL) || (out_cfg == NULL) || (len < 8U))
  {
    return 0U;
  }

  memcpy(&magic, &data[0], sizeof(magic));
  memcpy(&version, &data[4], sizeof(version));
  memcpy(&length, &data[6], sizeof(length));
  if (magic != OMNIHAND_CONFIG_FLASH_MAGIC)
  {
    return 0U;
  }

  if (version == OMNIHAND_CONFIG_FLASH_VERSION)
  {
    if ((len < sizeof(OmniHandConfigImage_t)) || (length != sizeof(OmniHandConfigImage_t)))
    {
      return 0U;
    }

    memcpy(&image, data, sizeof(image));
    if ((image.crc32 != OmniHand_ConfigImageCrc(&image)) ||
        (OmniHand_CanMasterIdIsValid(image.can_master_id) == 0U))
    {
      return 0U;
    }

    image.reserved = 0U;
    memcpy(out_cfg, &image, sizeof(image));
    return 1U;
  }

  if (version == OMNIHAND_CONFIG_FLASH_VERSION_V2)
  {
    OmniHandConfigImageV2_t image_v2;

    if ((len < sizeof(OmniHandConfigImageV2_t)) || (length != sizeof(OmniHandConfigImageV2_t)))
    {
      return 0U;
    }

    memcpy(&image_v2, data, sizeof(image_v2));
    if (image_v2.crc32 != OmniHand_ConfigImageV2Crc(&image_v2))
    {
      return 0U;
    }

    OmniHand_FillConfigDefaults(out_cfg);
    memcpy(out_cfg->center_offset, image_v2.center_offset, sizeof(out_cfg->center_offset));
    memcpy(out_cfg->min_limit, image_v2.min_limit, sizeof(out_cfg->min_limit));
    memcpy(out_cfg->max_limit, image_v2.max_limit, sizeof(out_cfg->max_limit));
    memcpy(out_cfg->reverse_dir, image_v2.reverse_dir, sizeof(out_cfg->reverse_dir));
    out_cfg->pos_mode_accel = image_v2.pos_mode_accel;
    memcpy(out_cfg->protect_current, image_v2.protect_current, sizeof(out_cfg->protect_current));
    memcpy(out_cfg->pos_target_torque, image_v2.pos_target_torque, sizeof(out_cfg->pos_target_torque));
    memcpy(out_cfg->torque_limit_current, image_v2.torque_limit_current, sizeof(out_cfg->torque_limit_current));
    memcpy(out_cfg->friction_comp_coeff, image_v2.friction_comp_coeff, sizeof(out_cfg->friction_comp_coeff));
    memcpy(out_cfg->servo_bus_map, image_v2.servo_bus_map, sizeof(out_cfg->servo_bus_map));
    out_cfg->can_master_id = OMNIHAND_CAN_MASTER_ID_DEFAULT;
    out_cfg->reserved = 0U;
    out_cfg->crc32 = 0UL;
    return 1U;
  }

  return 0U;
}

static uint8_t OmniHand_ConfigAxisLimitsAreDefault(const OmniHandConfigImage_t *cfg)
{
  if (cfg == NULL)
  {
    return 0U;
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    if ((cfg->min_limit[i] != 0U) ||
        (cfg->max_limit[i] != OmniHand_PhysicalPositionMax(k_axis_cfg[i].bus)))
    {
      return 0U;
    }
  }

  return 1U;
}

static void OmniHand_ResetAxisLimits(void)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    OmniHand_DefaultAxisLimit(i, &g_omnihand.axis_limit[i]);
  }
  g_omnihand.axis_limits_loaded_from_servo = 0U;
}

static void OmniHand_LoadAxisLimitsFromFlash(void)
{
  const OmniHandConfigImage_t *cfg = (const OmniHandConfigImage_t *)OMNIHAND_CALIB_FLASH_ADDR;
  const OmniHandCalibrationFlash_t *legacy = (const OmniHandCalibrationFlash_t *)OMNIHAND_CALIB_FLASH_ADDR;
  uint16_t legacy_valid_mask = 0U;

  OmniHand_ResetConfigDefaults();
  if (OmniHand_ValidateAndCopyConfigImage((const uint8_t *)cfg, FLASH_PAGE_SIZE, &g_cfg) != 0U)
  {
    if (OmniHand_ConfigAxisLimitsAreDefault(&g_cfg) != 0U)
    {
      OmniHand_ApplyConfigToRuntime();
      OmniHand_ResetAxisLimits();
      OmniHand_DbgStoreU32(OMNIHAND_DBG_LIMIT_LOAD_SOURCE, 4U);
      return;
    }

    OmniHand_CopyConfigToAxisLimits();
    OmniHand_ApplyConfigToRuntime();
    g_omnihand.axis_limits_loaded_from_servo = 1U;
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LIMIT_LOAD_SOURCE, 1U);
    return;
  }

  if ((legacy->magic == OMNIHAND_CALIB_FLASH_MAGIC) &&
      (legacy->version == OMNIHAND_CALIB_FLASH_VERSION) &&
      (legacy->axis_count == OMNIHAND_AXIS_COUNT) &&
      (legacy->crc == OmniHand_CalibrationCrc(legacy)))
  {
    for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
    {
      OmniHandAxisLimit_t limit;
      if ((legacy->axis[i].flags & OMNIHAND_CALIB_AXIS_FLAG_VALID) == 0U)
      {
        continue;
      }
      limit.physical_min = legacy->axis[i].physical_min;
      limit.physical_max = legacy->axis[i].physical_max;
      limit.physical_center = (int16_t)(((int32_t)limit.physical_min + (int32_t)limit.physical_max) / 2L);
      limit.valid = 1U;
      if (OmniHand_AxisLimitIsValid(i, &limit) == 0U)
      {
        continue;
      }
      g_cfg.min_limit[i] = (uint16_t)legacy->axis[i].physical_min;
      g_cfg.max_limit[i] = (uint16_t)legacy->axis[i].physical_max;
      g_cfg.center_offset[i] = (int16_t)(legacy->axis[i].physical_center -
                                         (int16_t)OmniHand_PhysicalCenterDefault(k_axis_cfg[i].bus));
      legacy_valid_mask |= (uint16_t)(1U << i);
    }

    if (legacy_valid_mask != 0U)
    {
      OmniHand_CopyConfigToAxisLimitsMask(legacy_valid_mask);
      OmniHand_ApplyConfigToRuntime();
      g_omnihand.axis_limits_loaded_from_servo =
        (legacy_valid_mask == (uint16_t)((1UL << OMNIHAND_AXIS_COUNT) - 1UL)) ? 1U : 0U;
      OmniHand_DbgStoreU32(OMNIHAND_DBG_LIMIT_LOAD_SOURCE, 2U);
      return;
    }
  }

  OmniHand_ApplyConfigToRuntime();
  OmniHand_ResetAxisLimits();
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LIMIT_LOAD_SOURCE, 0U);
}

static HAL_StatusTypeDef OmniHand_ReadAxisLimitFromServo(uint8_t axis_index)
{
  uint8_t raw[4];
  uint16_t min_position;
  uint16_t max_position;
  uint8_t reg_min;
  OmniHandAxisLimit_t limit;

  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return HAL_ERROR;
  }

  reg_min = (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_HLS) ? OMNIHAND_HLS_REG_MIN_ANGLE_LIMIT : OMNIHAND_SCS_REG_MIN_ANGLE_LIMIT;
  if (OmniHand_ServoRead(OmniHand_AxisUart(axis_index),
                         k_axis_cfg[axis_index].servo_id,
                         reg_min,
                         raw,
                         sizeof(raw)) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_HLS)
  {
    uint8_t offset_raw[2];
    min_position = OmniHand_ReadU16Le(&raw[0]);
    max_position = OmniHand_ReadU16Le(&raw[2]);
    if (OmniHand_ServoRead(OmniHand_AxisUart(axis_index),
                           k_axis_cfg[axis_index].servo_id,
                           OMNIHAND_HLS_REG_POSITION_OFFSET,
                           offset_raw,
                           sizeof(offset_raw)) == HAL_OK)
    {
      g_cfg.center_offset[axis_index] = OmniHand_DecodeSigned15(OmniHand_ReadU16Le(offset_raw));
    }
  }
  else
  {
    min_position = OmniHand_ReadU16Be(&raw[0]);
    max_position = OmniHand_ReadU16Be(&raw[2]);
  }
  limit.physical_min = (int16_t)min_position;
  limit.physical_max = (int16_t)max_position;
  limit.physical_center = (int16_t)(((int32_t)min_position + (int32_t)max_position) / 2L);
  limit.valid = 1U;
  if (OmniHand_AxisLimitIsValid(axis_index, &limit) == 0U)
  {
    return HAL_ERROR;
  }

  g_omnihand.axis_limit[axis_index] = limit;
  g_cfg.min_limit[axis_index] = min_position;
  g_cfg.max_limit[axis_index] = max_position;
  return HAL_OK;
}

static void OmniHand_BackfillAxisLimitsFromServo(void)
{
  uint8_t all_valid = 1U;
  uint8_t loaded_any = 0U;
  HAL_StatusTypeDef save_status = HAL_OK;

  if (g_omnihand.axis_limits_loaded_from_servo != 0U)
  {
    return;
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    if (g_omnihand.axis_limit[i].valid == 0U)
    {
      if (OmniHand_ReadAxisLimitFromServo(i) == HAL_OK)
      {
        loaded_any = 1U;
      }
    }

    if (g_omnihand.axis_limit[i].valid == 0U)
    {
      all_valid = 0U;
    }
  }

  g_omnihand.axis_limits_loaded_from_servo = all_valid;
  if ((all_valid != 0U) && (loaded_any != 0U))
  {
    save_status = OmniHand_SaveConfigToFlash();
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LIMIT_LOAD_SOURCE, 3U);
  }
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LIMIT_BACKFILL_STATUS,
                       (uint32_t)all_valid |
                       ((uint32_t)loaded_any << 8U) |
                       ((uint32_t)((uint8_t)save_status + 1U) << 16U));
}

static HAL_StatusTypeDef OmniHand_SaveConfigToFlash(void)
{
  OmniHandConfigImage_t image;
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t page_error = 0U;
  HAL_StatusTypeDef status;
  uint32_t address = OMNIHAND_CALIB_FLASH_ADDR;
  const uint8_t *bytes;
  uint32_t erase_bank;
  uint32_t erase_page;

  memcpy(&image, &g_cfg, sizeof(image));
  OmniHand_CopyRuntimeToConfigImage(&image);
  image.magic = OMNIHAND_CONFIG_FLASH_MAGIC;
  image.version = OMNIHAND_CONFIG_FLASH_VERSION;
  image.length = (uint16_t)sizeof(image);
  image.crc32 = 0UL;
  image.crc32 = OmniHand_ConfigImageCrc(&image);

  status = HAL_FLASH_Unlock();
  if (status != HAL_OK)
  {
    return status;
  }

  OmniHand_FlashEraseTarget(address, &erase_bank, &erase_page);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_FLASH_SAVE_ADDR, address);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_FLASH_SAVE_BANK, erase_bank);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_FLASH_SAVE_PAGE, erase_page);

  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks = erase_bank;
  erase.Page = erase_page;
  erase.NbPages = 1U;
  status = HAL_FLASHEx_Erase(&erase, &page_error);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_FLASH_SAVE_PAGE_ERROR, page_error);
  if (status == HAL_OK)
  {
    bytes = (const uint8_t *)&image;
    for (uint16_t ofs = 0U; ofs < sizeof(image); ofs = (uint16_t)(ofs + 8U))
    {
      uint64_t word = 0xFFFFFFFFFFFFFFFFULL;
      uint16_t copy_len = ((uint16_t)sizeof(image) - ofs) >= 8U ? 8U : (uint16_t)(sizeof(image) - ofs);
      memcpy(&word, &bytes[ofs], copy_len);
      status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address + ofs, word);
      if (status != HAL_OK)
      {
        break;
      }
    }
  }
  (void)HAL_FLASH_Lock();
  OmniHand_DbgStoreStatus(OMNIHAND_DBG_FLASH_SAVE_STATUS, status);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_FLASH_ERROR_CODE, HAL_FLASH_GetError());

  if (status == HAL_OK)
  {
    memcpy(&g_cfg, &image, sizeof(g_cfg));
  }

  return status;
}

static uint16_t OmniHand_BuildFlashConfigImage(uint8_t *out, uint16_t out_size)
{
  if ((out == NULL) || (out_size < sizeof(g_flash_export_image)))
  {
    return 0U;
  }

  memcpy(&g_flash_export_image, &g_cfg, sizeof(g_flash_export_image));
  OmniHand_CopyRuntimeToConfigImage(&g_flash_export_image);
  g_flash_export_image.magic = OMNIHAND_CONFIG_FLASH_MAGIC;
  g_flash_export_image.version = OMNIHAND_CONFIG_FLASH_VERSION;
  g_flash_export_image.length = (uint16_t)sizeof(g_flash_export_image);
  g_flash_export_image.crc32 = 0UL;
  g_flash_export_image.crc32 = OmniHand_ConfigImageCrc(&g_flash_export_image);
  memcpy(out, &g_flash_export_image, sizeof(g_flash_export_image));
  return (uint16_t)sizeof(g_flash_export_image);
}

static void OmniHand_BuildFlashConfigPayload(uint16_t offset, uint8_t requested_len, uint8_t *out, uint8_t *out_len)
{
  uint16_t total_len;
  uint16_t remaining;
  uint8_t chunk_len;

  if ((out == NULL) || (out_len == NULL))
  {
    return;
  }

  total_len = OmniHand_BuildFlashConfigImage((uint8_t *)&g_flash_export_image, (uint16_t)sizeof(g_flash_export_image));
  if ((total_len == 0U) || (offset >= total_len))
  {
    *out_len = 0U;
    return;
  }

  remaining = (uint16_t)(total_len - offset);
  chunk_len = requested_len;
  if ((chunk_len == 0U) || (chunk_len > OMNIHAND_CONFIG_CHUNK_MAX_LEN))
  {
    chunk_len = OMNIHAND_CONFIG_CHUNK_MAX_LEN;
  }
  if (chunk_len > remaining)
  {
    chunk_len = (uint8_t)remaining;
  }

  OmniHand_WriteU16Le(&out[0], total_len);
  OmniHand_WriteU16Le(&out[2], offset);
  out[4] = chunk_len;
  memcpy(&out[5], &((const uint8_t *)&g_flash_export_image)[offset], chunk_len);
  *out_len = (uint8_t)(chunk_len + 5U);
}

static HAL_StatusTypeDef OmniHand_HandleFlashConfigImportChunk(const uint8_t *payload,
                                                              uint8_t len,
                                                              uint8_t *reason,
                                                              uint16_t *next_offset)
{
  uint16_t total_len;
  uint16_t offset;
  uint8_t chunk_len;
  OmniHandConfigImage_t loaded;

  if (reason != NULL)
  {
    *reason = OMNIHAND_FLASH_IMPORT_OK;
  }
  if (next_offset != NULL)
  {
    *next_offset = g_flash_import_received;
  }
  if ((payload == NULL) || (len < 5U))
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_FLASH_IMPORT_BAD_LEN;
    }
    return HAL_ERROR;
  }

  total_len = OmniHand_ReadU16Le(&payload[0]);
  offset = OmniHand_ReadU16Le(&payload[2]);
  chunk_len = payload[4];
  if ((chunk_len == 0U) ||
      (chunk_len > OMNIHAND_CONFIG_CHUNK_MAX_LEN) ||
      (len < (uint8_t)(chunk_len + 5U)) ||
      (total_len > sizeof(g_flash_import_buf)) ||
      ((uint32_t)offset + chunk_len > total_len))
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_FLASH_IMPORT_BAD_LEN;
    }
    return HAL_ERROR;
  }

  if (offset == 0U)
  {
    g_flash_import_total_len = total_len;
    g_flash_import_received = 0U;
  }
  else if ((total_len != g_flash_import_total_len) || (offset != g_flash_import_received))
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_FLASH_IMPORT_BAD_OFFSET;
    }
    return HAL_ERROR;
  }

  memcpy(&g_flash_import_buf[offset], &payload[5], chunk_len);
  g_flash_import_received = (uint16_t)(offset + chunk_len);
  if (next_offset != NULL)
  {
    *next_offset = g_flash_import_received;
  }

  if (g_flash_import_received < g_flash_import_total_len)
  {
    return HAL_OK;
  }

  if (OmniHand_ValidateAndCopyConfigImage(g_flash_import_buf, g_flash_import_total_len, &loaded) == 0U)
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_FLASH_IMPORT_BAD_IMAGE;
    }
    g_flash_import_total_len = 0U;
    g_flash_import_received = 0U;
    return HAL_ERROR;
  }

  memcpy(&g_cfg, &loaded, sizeof(g_cfg));
  OmniHand_CopyConfigToAxisLimits();
  OmniHand_ApplyConfigToRuntime();
  if (OmniHand_SaveConfigToFlash() != HAL_OK)
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_FLASH_IMPORT_FLASH_FAIL;
    }
    g_flash_import_total_len = 0U;
    g_flash_import_received = 0U;
    return HAL_ERROR;
  }

  g_flash_import_total_len = 0U;
  g_flash_import_received = 0U;
  if (next_offset != NULL)
  {
    *next_offset = 0U;
  }

  return HAL_OK;
}

static int16_t OmniHand_DecodeSigned15(uint16_t raw)
{
  int16_t mag = (int16_t)(raw & 0x7FFFU);
  return ((raw & 0x8000U) != 0U) ? (int16_t)(-mag) : mag;
}

static uint16_t OmniHand_EncodeSigned15(int16_t value)
{
  uint16_t mag = (uint16_t)((value < 0) ? -value : value);

  if (mag > 0x7FFFU)
  {
    mag = 0x7FFFU;
  }

  return (uint16_t)(((value < 0) ? 0x8000U : 0U) | mag);
}

static int16_t OmniHand_NormalizeHlsPositionOffset(int32_t value)
{
  /* HLS position feedback is periodic over 4096 counts.  Crossing the
     signed offset register boundary must wrap by one revolution; clamping
     at +/-4095 leaves subsequent center calibration permanently stuck. */
  while (value < -4095L)
  {
    value += OMNIHAND_SERVO_POS_STEPS_PER_REV;
  }
  while (value > 4095L)
  {
    value -= OMNIHAND_SERVO_POS_STEPS_PER_REV;
  }

  return (int16_t)value;
}

static int16_t OmniHand_DecodeLoad(uint16_t raw)
{
  int16_t mag = (int16_t)(raw & 0x03FFU);
  return ((raw & 0x0400U) != 0U) ? (int16_t)(-mag) : mag;
}

static void OmniHand_InitVelocityObserver(void)
{
  g_velocity_observer_cfg.alpha = OMNIHAND_VEL_OBSERVER_ALPHA_DEFAULT;
  g_velocity_observer_cfg.beta = OMNIHAND_VEL_OBSERVER_BETA_DEFAULT;
  g_velocity_observer_cfg.quant_lsb = OMNIHAND_VEL_OBSERVER_QUANT_LSB_DEFAULT;
  g_velocity_observer_cfg.max_lsb = OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT;
  g_velocity_observer_cfg.report_low_gain = OMNIHAND_VEL_REPORT_LOW_GAIN_DEFAULT;
  g_velocity_observer_cfg.report_high_gain = OMNIHAND_VEL_REPORT_HIGH_GAIN_DEFAULT;
  g_velocity_observer_cfg.report_switch_lsb = OMNIHAND_VEL_REPORT_SWITCH_LSB_DEFAULT;
  memset(g_velocity_pos_est, 0, sizeof(g_velocity_pos_est));
  memset(g_velocity_delta_est, 0, sizeof(g_velocity_delta_est));
  memset(g_velocity_report_delta, 0, sizeof(g_velocity_report_delta));
  memset(g_velocity_last_measured_pos, 0, sizeof(g_velocity_last_measured_pos));
  memset(g_velocity_last_update_tick, 0, sizeof(g_velocity_last_update_tick));
  g_velocity_valid_mask = 0U;
  g_velocity_diag_last_axis = 0U;
  g_velocity_diag_last_code = 0U;
  g_velocity_diag_last_dt_ms = 0U;
  g_velocity_diag_event_count = 0U;
  g_velocity_diag_last_delta_counts = 0.0f;
  g_velocity_diag_last_residual_counts = 0.0f;
  g_velocity_diag_last_step_s = 0.0f;
}

static float OmniHand_PositionNormalizeCount(float position, float counts_per_rev)
{
  if (counts_per_rev < 1.0f)
  {
    return position;
  }
  while (position >= counts_per_rev)
  {
    position -= counts_per_rev;
  }
  while (position < 0.0f)
  {
    position += counts_per_rev;
  }
  return position;
}

static float OmniHand_PositionErrorCount(float measured, float predicted, float counts_per_rev)
{
  float err = measured - predicted;
  float half_rev = counts_per_rev * 0.5f;
  if (counts_per_rev < 1.0f)
  {
    return err;
  }
  while (err > half_rev)
  {
    err -= counts_per_rev;
  }
  while (err < -half_rev)
  {
    err += counts_per_rev;
  }
  return err;
}

static float OmniHand_QuantizedResidual(float residual)
{
  float quant_lsb = g_velocity_observer_cfg.quant_lsb;
  if (quant_lsb < 0.0f)
  {
    quant_lsb = -quant_lsb;
  }
  if (residual > quant_lsb)
  {
    return residual - quant_lsb;
  }
  if (residual < -quant_lsb)
  {
    return residual + quant_lsb;
  }
  return 0.0f;
}

static float OmniHand_AxisCountsPerRev(uint8_t axis_index)
{
  if ((axis_index < OMNIHAND_AXIS_COUNT) && (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_SCS))
  {
    return OMNIHAND_SCS_POS_COUNTS_PER_REV;
  }
  return OMNIHAND_HLS_POS_COUNTS_PER_REV;
}

static uint32_t OmniHand_AxisNominalVelocityPeriodMs(uint8_t axis_index)
{
  if ((axis_index < OMNIHAND_AXIS_COUNT) && (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_SCS))
  {
    return OMNIHAND_SCS_SERVICE_PERIOD_MS;
  }
  return OMNIHAND_CTRL_SERVICE_PERIOD_MS;
}

static float OmniHand_AxisNominalVelocityFreqHz(uint8_t axis_index)
{
  if ((axis_index < OMNIHAND_AXIS_COUNT) && (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_SCS))
  {
    return OMNIHAND_SCS_SERVICE_FREQ_HZ_F;
  }
  return OMNIHAND_CTRL_SERVICE_FREQ_HZ_F;
}

static float OmniHand_AxisVelocityDeltaWarn(uint8_t axis_index)
{
  if ((axis_index < OMNIHAND_AXIS_COUNT) && (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_SCS))
  {
    return OMNIHAND_VELOCITY_DELTA_WARN_SCS;
  }
  return OMNIHAND_VELOCITY_DELTA_WARN_HLS;
}

static float OmniHand_AxisVelocityResidualWarn(uint8_t axis_index)
{
  if ((axis_index < OMNIHAND_AXIS_COUNT) && (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_SCS))
  {
    return OMNIHAND_VELOCITY_RESIDUAL_WARN_SCS;
  }
  return OMNIHAND_VELOCITY_RESIDUAL_WARN_HLS;
}

static float OmniHand_AbsF(float value)
{
  return (value >= 0.0f) ? value : -value;
}

static uint8_t OmniHand_VelocityDiagShouldSetScopeError(uint8_t axis_index,
                                                        uint8_t code,
                                                        float delta_counts,
                                                        float residual_counts)
{
  float hard_fault_counts;

  if (code == OMNIHAND_DBG_SCOPE_ERR_NONE)
  {
    return 0U;
  }

  if ((code != OMNIHAND_DBG_SCOPE_ERR_VEL_DELTA) &&
      (code != OMNIHAND_DBG_SCOPE_ERR_VEL_RESIDUAL))
  {
    return 1U;
  }

  hard_fault_counts = OmniHand_AxisCountsPerRev(axis_index) *
                      OMNIHAND_VELOCITY_SCOPE_FAULT_REV_FRACTION;
  if (hard_fault_counts < 1.0f)
  {
    hard_fault_counts = 1.0f;
  }

  if (code == OMNIHAND_DBG_SCOPE_ERR_VEL_DELTA)
  {
    return (OmniHand_AbsF(delta_counts) >= hard_fault_counts) ? 1U : 0U;
  }
  return (OmniHand_AbsF(residual_counts) >= hard_fault_counts) ? 1U : 0U;
}

static void OmniHand_RecordVelocityDiag(uint8_t axis_index,
                                        uint8_t code,
                                        uint32_t dt_ms,
                                        float delta_counts,
                                        float residual_counts,
                                        float speed_step_s)
{
  uint8_t axis_id;

  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return;
  }

  axis_id = k_axis_cfg[axis_index].servo_id;
  if (axis_id == 0U)
  {
    axis_id = (uint8_t)(axis_index + 1U);
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_VEL_DT_MS_BASE + axis_index, dt_ms);
  if (code != OMNIHAND_DBG_SCOPE_ERR_NONE)
  {
    uint32_t flag = 1UL << ((code < 31U) ? code : 31U);
    g_omnihand_dbg[OMNIHAND_DBG_AXIS_VEL_FLAGS_BASE + axis_index] |= flag;
    g_velocity_diag_last_axis = axis_id;
    g_velocity_diag_last_code = code;
    g_velocity_diag_last_dt_ms = dt_ms;
    g_velocity_diag_last_delta_counts = delta_counts;
    g_velocity_diag_last_residual_counts = residual_counts;
    g_velocity_diag_last_step_s = speed_step_s;
    g_velocity_diag_event_count++;
    OmniHand_DbgStoreU32(OMNIHAND_DBG_VEL_DIAG_LAST_AXIS, g_velocity_diag_last_axis);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_VEL_DIAG_LAST_CODE, g_velocity_diag_last_code);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_VEL_DIAG_LAST_DT_MS, g_velocity_diag_last_dt_ms);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_VEL_DIAG_EVENT_COUNT, g_velocity_diag_event_count);
    if (OmniHand_VelocityDiagShouldSetScopeError(axis_index, code, delta_counts, residual_counts) != 0U)
    {
      OmniHand_DebugScopeSetError(OmniHand_DebugScopeAxisError(code, axis_index));
    }
  }
}

static void OmniHand_ClearVelocityDiagnostics(void)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_VEL_DT_MS_BASE + i, 0U);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_VEL_FLAGS_BASE + i, 0U);
  }
  g_velocity_diag_last_axis = 0U;
  g_velocity_diag_last_code = 0U;
  g_velocity_diag_last_dt_ms = 0U;
  g_velocity_diag_event_count = 0U;
  g_velocity_diag_last_delta_counts = 0.0f;
  g_velocity_diag_last_residual_counts = 0.0f;
  g_velocity_diag_last_step_s = 0.0f;
  OmniHand_DbgStoreU32(OMNIHAND_DBG_VEL_DIAG_LAST_AXIS, 0U);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_VEL_DIAG_LAST_CODE, 0U);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_VEL_DIAG_LAST_DT_MS, 0U);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_VEL_DIAG_EVENT_COUNT, 0U);
}

static float OmniHand_AxisSpeedRawToDelta(uint8_t axis_index, float speed_lsb, float sample_freq_hz)
{
  if (sample_freq_hz <= 0.0f)
  {
    sample_freq_hz = OmniHand_AxisNominalVelocityFreqHz(axis_index);
  }

  if ((axis_index < OMNIHAND_AXIS_COUNT) && (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_SCS))
  {
    return speed_lsb / sample_freq_hz;
  }

  return (speed_lsb * OMNIHAND_HLS_POS_COUNTS_PER_REV *
          (float)OMNIHAND_SERVO_SPEED_RAW_RPM_X1000) /
         (60000.0f * sample_freq_hz);
}

static int16_t OmniHand_AxisDeltaToSpeedRaw(uint8_t axis_index, float delta_counts, float sample_freq_hz)
{
  float speed;
  int32_t rounded;

  if (sample_freq_hz <= 0.0f)
  {
    sample_freq_hz = OmniHand_AxisNominalVelocityFreqHz(axis_index);
  }

  if ((axis_index < OMNIHAND_AXIS_COUNT) && (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_SCS))
  {
    speed = delta_counts * sample_freq_hz;
  }
  else
  {
    speed = (delta_counts * sample_freq_hz * 60000.0f) /
            (OMNIHAND_HLS_POS_COUNTS_PER_REV *
             (float)OMNIHAND_SERVO_SPEED_RAW_RPM_X1000);
  }

  if (speed > OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT)
  {
    speed = OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT;
  }
  else if (speed < -OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT)
  {
    speed = -OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT;
  }

  rounded = (speed >= 0.0f) ? (int32_t)(speed + 0.5f) : (int32_t)(speed - 0.5f);
  if (rounded > 32767L)
  {
    rounded = 32767L;
  }
  else if (rounded < -32767L)
  {
    rounded = -32767L;
  }
  return (int16_t)rounded;
}

static int16_t OmniHand_DeltaToCountPerSecond(float delta_counts, float sample_freq_hz)
{
  float speed = delta_counts * sample_freq_hz;
  int32_t rounded = (speed >= 0.0f) ? (int32_t)(speed + 0.5f) : (int32_t)(speed - 0.5f);

  if (rounded > 32767L)
  {
    rounded = 32767L;
  }
  else if (rounded < -32767L)
  {
    rounded = -32767L;
  }
  return (int16_t)rounded;
}

static int16_t OmniHand_UpdateVelocityObserver(uint8_t axis_index,
                                               float measured_position,
                                               float sample_freq_hz,
                                               float dt_scale,
                                               float *position_est,
                                               float *delta_est,
                                               float *residual_out)
{
  OmniHandVelocityObserverConfig_t cfg;
  float counts_per_rev = OmniHand_AxisCountsPerRev(axis_index);
  float predicted_position;
  float residual;
  float residual_q;
  float max_delta;
  uint32_t primask;

  if ((position_est == NULL) || (delta_est == NULL))
  {
    return 0;
  }

  if (dt_scale < OMNIHAND_VELOCITY_DT_SCALE_MIN)
  {
    dt_scale = OMNIHAND_VELOCITY_DT_SCALE_MIN;
  }
  else if (dt_scale > OMNIHAND_VELOCITY_DT_SCALE_MAX)
  {
    dt_scale = OMNIHAND_VELOCITY_DT_SCALE_MAX;
  }

  predicted_position = OmniHand_PositionNormalizeCount(*position_est + (*delta_est * dt_scale), counts_per_rev);
  residual = OmniHand_PositionErrorCount(measured_position, predicted_position, counts_per_rev);
  residual_q = OmniHand_QuantizedResidual(residual);
  if (residual_out != NULL)
  {
    *residual_out = residual;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  cfg = g_velocity_observer_cfg;
  if (primask == 0U)
  {
    __enable_irq();
  }

  if (cfg.alpha < 0.0f) { cfg.alpha = 0.0f; }
  if (cfg.alpha > 1.0f) { cfg.alpha = 1.0f; }
  if (cfg.beta < 0.0f) { cfg.beta = 0.0f; }
  if (cfg.beta > 1.0f) { cfg.beta = 1.0f; }
  if (cfg.max_lsb < 1.0f) { cfg.max_lsb = 1.0f; }
  if (cfg.max_lsb > OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT)
  {
    cfg.max_lsb = OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT;
  }

  max_delta = OmniHand_AxisSpeedRawToDelta(axis_index, cfg.max_lsb, sample_freq_hz);
  *position_est = OmniHand_PositionNormalizeCount(predicted_position + (cfg.alpha * residual_q), counts_per_rev);
  *delta_est += (cfg.beta * residual_q) / dt_scale;
  if (*delta_est > max_delta)
  {
    *delta_est = max_delta;
  }
  else if (*delta_est < -max_delta)
  {
    *delta_est = -max_delta;
  }

  return OmniHand_AxisDeltaToSpeedRaw(axis_index, *delta_est, sample_freq_hz);
}

static float OmniHand_FilterVelocityReport(uint8_t axis_index,
                                           float sample_freq_hz,
                                           float tracking_delta,
                                           float *report_delta)
{
  OmniHandVelocityObserverConfig_t cfg;
  float low_gain;
  float high_gain;
  float switch_delta;
  float abs_report;
  float abs_tracking;
  float activity;
  float tracking_activity;
  float gain;
  uint32_t primask;

  if (report_delta == NULL)
  {
    return tracking_delta;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  cfg = g_velocity_observer_cfg;
  if (primask == 0U)
  {
    __enable_irq();
  }

  low_gain = cfg.report_low_gain;
  high_gain = cfg.report_high_gain;
  if (low_gain < 0.001f) { low_gain = 0.001f; }
  if (low_gain > 1.0f) { low_gain = 1.0f; }
  if (high_gain < low_gain) { high_gain = low_gain; }
  if (high_gain > 1.0f) { high_gain = 1.0f; }
  if (cfg.report_switch_lsb < 0.5f)
  {
    cfg.report_switch_lsb = 0.5f;
  }
  if (cfg.report_switch_lsb > OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT)
  {
    cfg.report_switch_lsb = OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT;
  }

  switch_delta = OmniHand_AxisSpeedRawToDelta(axis_index, cfg.report_switch_lsb, sample_freq_hz);
  if (switch_delta < 0.001f)
  {
    switch_delta = 0.001f;
  }

  abs_report = (*report_delta >= 0.0f) ? *report_delta : -*report_delta;
  abs_tracking = (tracking_delta >= 0.0f) ? tracking_delta : -tracking_delta;
  activity = abs_report / (abs_report + switch_delta);
  if (abs_tracking > switch_delta)
  {
    tracking_activity = (abs_tracking - switch_delta) / (abs_tracking + switch_delta);
    if (tracking_activity > activity)
    {
      activity = tracking_activity;
    }
  }
  gain = low_gain + ((high_gain - low_gain) * activity);

  *report_delta += gain * (tracking_delta - *report_delta);
  if (((tracking_delta >= 0.0f) ? tracking_delta : -tracking_delta) < OmniHand_AxisSpeedRawToDelta(axis_index, 0.25f, sample_freq_hz))
  {
    if (((*report_delta >= 0.0f) ? *report_delta : -*report_delta) < OmniHand_AxisSpeedRawToDelta(axis_index, 0.25f, sample_freq_hz))
    {
      *report_delta = 0.0f;
    }
  }
  return *report_delta;
}

static void OmniHand_UpdateAxisVelocity(uint8_t axis_index)
{
  uint32_t axis_bit = (1UL << axis_index);
  OmniHandAxisState_t *state;
  uint16_t physical_max;
  uint32_t nominal_dt_ms;
  uint32_t dt_ms;
  float sample_freq_hz;
  float dt_scale = 1.0f;
  float measured_pos;
  float measured_delta = 0.0f;
  float residual = 0.0f;
  float report_delta;
  float speed_step_s;

  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return;
  }

  state = &g_omnihand.axis_state[axis_index];
  nominal_dt_ms = OmniHand_AxisNominalVelocityPeriodMs(axis_index);
  dt_ms = nominal_dt_ms;
  physical_max = OmniHand_PhysicalPositionMax(k_axis_cfg[axis_index].bus);
  measured_pos = (float)OmniHand_ClampI16(state->raw_position, 0, (int16_t)physical_max);
  sample_freq_hz = OmniHand_AxisNominalVelocityFreqHz(axis_index);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_VEL_DT_MS_BASE + axis_index, dt_ms);

  if ((g_velocity_valid_mask & axis_bit) == 0U)
  {
    g_velocity_pos_est[axis_index] = measured_pos;
    g_velocity_delta_est[axis_index] = 0.0f;
    g_velocity_report_delta[axis_index] = 0.0f;
    g_velocity_last_measured_pos[axis_index] = measured_pos;
    g_velocity_valid_mask |= axis_bit;
    state->speed = 0;
    state->speed_step_s = 0;
    return;
  }

  measured_delta = OmniHand_PositionErrorCount(measured_pos,
                                              g_velocity_last_measured_pos[axis_index],
                                              OmniHand_AxisCountsPerRev(axis_index));
  g_velocity_last_measured_pos[axis_index] = measured_pos;

  /* The observer follows the fixed servo sampling schedule. Real bus gaps are
     reported by HLS/SCS wait and frame diagnostics, not by task wakeup jitter. */

  if (OmniHand_AbsF(measured_delta) > OmniHand_AxisVelocityDeltaWarn(axis_index))
  {
    OmniHand_RecordVelocityDiag(axis_index,
                                OMNIHAND_DBG_SCOPE_ERR_VEL_DELTA,
                                dt_ms,
                                measured_delta,
                                0.0f,
                                (float)state->speed_step_s);
  }

  (void)OmniHand_UpdateVelocityObserver(axis_index,
                                        measured_pos,
                                        sample_freq_hz,
                                        dt_scale,
                                        &g_velocity_pos_est[axis_index],
                                        &g_velocity_delta_est[axis_index],
                                        &residual);
  if (OmniHand_AbsF(residual) > OmniHand_AxisVelocityResidualWarn(axis_index))
  {
    OmniHand_RecordVelocityDiag(axis_index,
                                OMNIHAND_DBG_SCOPE_ERR_VEL_RESIDUAL,
                                dt_ms,
                                measured_delta,
                                residual,
                                (float)state->speed_step_s);
    g_velocity_pos_est[axis_index] = measured_pos;
  }
  report_delta = OmniHand_FilterVelocityReport(axis_index,
                                               sample_freq_hz,
                                               g_velocity_delta_est[axis_index],
                                               &g_velocity_report_delta[axis_index]);
  state->speed = OmniHand_AxisDeltaToSpeedRaw(axis_index, report_delta, sample_freq_hz);
  state->speed_step_s = OmniHand_DeltaToCountPerSecond(report_delta, sample_freq_hz);
  speed_step_s = report_delta * sample_freq_hz;
  if (g_control.calibration_mode == 0U)
  {
    state->speed = OmniHand_MapPhysicalToLogicalSigned(axis_index, state->speed);
    state->speed_step_s = OmniHand_MapPhysicalToLogicalSigned(axis_index, state->speed_step_s);
    speed_step_s = (float)OmniHand_MapPhysicalToLogicalSigned(axis_index, (int16_t)speed_step_s);
  }
  OmniHand_RecordVelocityDiag(axis_index,
                              OMNIHAND_DBG_SCOPE_ERR_NONE,
                              dt_ms,
                              measured_delta,
                              residual,
                              speed_step_s);
}

static uint8_t OmniHand_AxisIndex(uint8_t axis)
{
  return ((axis >= 1U) && (axis <= OMNIHAND_AXIS_COUNT)) ? (uint8_t)(axis - 1U) : 0xFFU;
}

static uint8_t OmniHand_HostAxisToPhysicalIndex(uint8_t host_axis_index)
{
  uint8_t servo_id;

  if (host_axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return 0xFFU;
  }

  servo_id = (uint8_t)(host_axis_index + 1U);
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    if (k_axis_cfg[i].servo_id == servo_id)
    {
      return i;
    }
  }

  return 0xFFU;
}

static UART_HandleTypeDef *OmniHand_AxisUart(uint8_t axis_index)
{
  return (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_HLS) ? g_omnihand.hw.hls_uart : g_omnihand.hw.scs_uart;
}

static bool OmniHand_UartPortFromHandle(UART_HandleTypeDef *uart, OmniHandUartPort_t *port)
{
  if ((uart == NULL) || (port == NULL))
  {
    return false;
  }

  if (uart == g_omnihand.hw.rs485_uart)
  {
    *port = OMNIHAND_UART_RS485;
    return true;
  }
  if (uart == g_omnihand.hw.hls_uart)
  {
    *port = OMNIHAND_UART_HLS;
    return true;
  }
  if (uart == g_omnihand.hw.scs_uart)
  {
    *port = OMNIHAND_UART_SCS;
    return true;
  }

  return false;
}

static UART_HandleTypeDef *OmniHand_UartHandle(OmniHandUartPort_t port)
{
  switch (port)
  {
    case OMNIHAND_UART_RS485: return g_omnihand.hw.rs485_uart;
    case OMNIHAND_UART_HLS:   return g_omnihand.hw.hls_uart;
    case OMNIHAND_UART_SCS:   return g_omnihand.hw.scs_uart;
    default:                  return NULL;
  }
}

static osSemaphoreId_t OmniHand_UartTxSemaphore(OmniHandUartPort_t port)
{
  switch (port)
  {
    case OMNIHAND_UART_RS485: return g_omnihand.rs485_tx_done_sem;
    case OMNIHAND_UART_HLS:   return g_omnihand.hls_tx_done_sem;
    case OMNIHAND_UART_SCS:   return g_omnihand.scs_tx_done_sem;
    default:                  return NULL;
  }
}

static void OmniHand_ServoStreamSelect(OmniHandUartPort_t port,
                                       uint8_t **buf,
                                       volatile uint16_t **wr,
                                       volatile uint16_t **rd)
{
  if (port == OMNIHAND_UART_HLS)
  {
    *buf = g_omnihand.hls_stream_buf;
    *wr = &g_omnihand.hls_stream_wr;
    *rd = &g_omnihand.hls_stream_rd;
  }
  else if (port == OMNIHAND_UART_SCS)
  {
    *buf = g_omnihand.scs_stream_buf;
    *wr = &g_omnihand.scs_stream_wr;
    *rd = &g_omnihand.scs_stream_rd;
  }
  else
  {
    *buf = NULL;
    *wr = NULL;
    *rd = NULL;
  }
}

static void OmniHand_ServoStreamPush(OmniHandUartPort_t port, const uint8_t *data, uint16_t len)
{
  uint8_t *buf;
  volatile uint16_t *wr_ptr;
  volatile uint16_t *rd_ptr;
  uint16_t wr;
  uint16_t rd;

  OmniHand_ServoStreamSelect(port, &buf, &wr_ptr, &rd_ptr);
  if ((buf == NULL) || (data == NULL))
  {
    return;
  }

  wr = *wr_ptr;
  rd = *rd_ptr;
  for (uint16_t i = 0U; i < len; ++i)
  {
    uint16_t next = (uint16_t)((wr + 1U) % OMNIHAND_SERVO_STREAM_BUF_SIZE);
    if (next == rd)
    {
      rd = (uint16_t)((rd + 1U) % OMNIHAND_SERVO_STREAM_BUF_SIZE);
    }
    buf[wr] = data[i];
    wr = next;
  }
  *rd_ptr = rd;
  *wr_ptr = wr;
}

static bool OmniHand_ServoStreamPop(OmniHandUartPort_t port, uint8_t *byte)
{
  uint8_t *buf;
  volatile uint16_t *wr_ptr;
  volatile uint16_t *rd_ptr;
  uint16_t wr;
  uint16_t rd;

  OmniHand_ServoStreamSelect(port, &buf, &wr_ptr, &rd_ptr);
  if ((buf == NULL) || (byte == NULL))
  {
    return false;
  }

  wr = *wr_ptr;
  rd = *rd_ptr;
  if (rd == wr)
  {
    return false;
  }

  *byte = buf[rd];
  *rd_ptr = (uint16_t)((rd + 1U) % OMNIHAND_SERVO_STREAM_BUF_SIZE);
  return true;
}

static uint16_t OmniHand_ServoStreamRead(OmniHandUartPort_t port, uint8_t *data, uint16_t max_len)
{
  uint16_t count = 0U;

  if (data == NULL)
  {
    return 0U;
  }

  while (count < max_len)
  {
    if (OmniHand_ServoStreamPop(port, &data[count]) == false)
    {
      break;
    }
    ++count;
  }

  return count;
}

static uint16_t OmniHand_ServoStreamAvailable(OmniHandUartPort_t port)
{
  uint8_t *buf;
  volatile uint16_t *wr_ptr;
  volatile uint16_t *rd_ptr;
  uint16_t wr;
  uint16_t rd;

  OmniHand_ServoStreamSelect(port, &buf, &wr_ptr, &rd_ptr);
  if (buf == NULL)
  {
    return 0U;
  }

  wr = *wr_ptr;
  rd = *rd_ptr;
  return (wr >= rd) ? (uint16_t)(wr - rd) : (uint16_t)(OMNIHAND_SERVO_STREAM_BUF_SIZE - rd + wr);
}

static void OmniHand_ServoStreamClear(OmniHandUartPort_t port)
{
  uint8_t *buf;
  volatile uint16_t *wr_ptr;
  volatile uint16_t *rd_ptr;
  uint32_t primask;

  OmniHand_ServoStreamSelect(port, &buf, &wr_ptr, &rd_ptr);
  if (buf == NULL)
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  *rd_ptr = *wr_ptr;
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static HAL_StatusTypeDef OmniHand_StartUartRxDma(OmniHandUartPort_t port)
{
  UART_HandleTypeDef *uart = OmniHand_UartHandle(port);
  uint8_t *buf = NULL;
  uint16_t len = 0U;
  HAL_StatusTypeDef status;

  switch (port)
  {
    case OMNIHAND_UART_RS485:
      buf = g_omnihand.rs485_rx_buf;
      len = sizeof(g_omnihand.rs485_rx_buf);
      break;
    case OMNIHAND_UART_HLS:
      buf = g_omnihand.hls_rx_buf;
      len = sizeof(g_omnihand.hls_rx_buf);
      break;
    case OMNIHAND_UART_SCS:
      buf = g_omnihand.scs_rx_buf;
      len = sizeof(g_omnihand.scs_rx_buf);
      break;
    default:
      break;
  }

  if ((uart == NULL) || (buf == NULL) || (len == 0U))
  {
    return HAL_ERROR;
  }

  if (port == OMNIHAND_UART_HLS)
  {
    /*
     * HLS feedback is consumed at the TIM6 cycle boundary.  Keeping IDLE
     * callbacks enabled causes an IRQ between adjacent sync-read replies,
     * which can disturb the long 7-axis response burst.
     */
    status = HAL_UART_Receive_DMA(uart, buf, len);
  }
  else
  {
    status = HAL_UARTEx_ReceiveToIdle_DMA(uart, buf, len);
  }
  if ((status == HAL_OK) && (uart->hdmarx != NULL))
  {
    __HAL_DMA_DISABLE_IT(uart->hdmarx, DMA_IT_HT);
    if (port == OMNIHAND_UART_HLS)
    {
      __HAL_DMA_DISABLE_IT(uart->hdmarx, DMA_IT_TC);
    }
  }

  return status;
}

static HAL_StatusTypeDef OmniHand_UartTxDma(OmniHandUartPort_t port,
                                            const uint8_t *data,
                                            uint16_t len,
                                            uint32_t timeout_ms)
{
  UART_HandleTypeDef *uart = OmniHand_UartHandle(port);
  osSemaphoreId_t sem = OmniHand_UartTxSemaphore(port);
  HAL_StatusTypeDef status;

  if ((uart == NULL) || (sem == NULL) || (data == NULL) || (len == 0U))
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_PORT, port);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_LEN, len);
    OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_UART_TX_STATUS, HAL_ERROR);
    return HAL_ERROR;
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_PORT, port);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_LEN, len);

  while (osSemaphoreAcquire(sem, 0U) == osOK)
  {
  }

  if (port == OMNIHAND_UART_RS485)
  {
    HAL_GPIO_WritePin(g_omnihand.hw.rs485_de_port, g_omnihand.hw.rs485_de_pin, GPIO_PIN_SET);
  }

  status = HAL_UART_Transmit_DMA(uart, (uint8_t *)data, len);
  if (status != HAL_OK)
  {
    OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_UART_TX_STATUS, status);
    if (port == OMNIHAND_UART_RS485)
    {
      HAL_GPIO_WritePin(g_omnihand.hw.rs485_de_port, g_omnihand.hw.rs485_de_pin, GPIO_PIN_RESET);
    }
    return status;
  }

  if (osSemaphoreAcquire(sem, timeout_ms) != osOK)
  {
    (void)HAL_UART_AbortTransmit(uart);
    OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_UART_TX_STATUS, HAL_TIMEOUT);
    if (port == OMNIHAND_UART_RS485)
    {
      HAL_GPIO_WritePin(g_omnihand.hw.rs485_de_port, g_omnihand.hw.rs485_de_pin, GPIO_PIN_RESET);
    }
    return HAL_TIMEOUT;
  }

  OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_UART_TX_STATUS, HAL_OK);
  return HAL_OK;
}

static HAL_StatusTypeDef OmniHand_UartTxDmaStart(OmniHandUartPort_t port,
                                                 const uint8_t *data,
                                                 uint16_t len)
{
  UART_HandleTypeDef *uart = OmniHand_UartHandle(port);
  osSemaphoreId_t sem = OmniHand_UartTxSemaphore(port);
  HAL_StatusTypeDef status;

  if ((uart == NULL) || (sem == NULL) || (data == NULL) || (len == 0U))
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_PORT, port);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_LEN, len);
    OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_UART_TX_STATUS, HAL_ERROR);
    return HAL_ERROR;
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_PORT, port);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_LEN, len);
  while (osSemaphoreAcquire(sem, 0U) == osOK)
  {
  }

  if (port == OMNIHAND_UART_RS485)
  {
    HAL_GPIO_WritePin(g_omnihand.hw.rs485_de_port, g_omnihand.hw.rs485_de_pin, GPIO_PIN_SET);
  }

  status = HAL_UART_Transmit_DMA(uart, (uint8_t *)data, len);
  OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_UART_TX_STATUS, status);
  if ((status != HAL_OK) && (port == OMNIHAND_UART_RS485))
  {
    HAL_GPIO_WritePin(g_omnihand.hw.rs485_de_port, g_omnihand.hw.rs485_de_pin, GPIO_PIN_RESET);
  }

  return status;
}

static HAL_StatusTypeDef OmniHand_UartTxDmaStartFromIsr(OmniHandUartPort_t port,
                                                        const uint8_t *data,
                                                        uint16_t len)
{
  UART_HandleTypeDef *uart = OmniHand_UartHandle(port);
  HAL_StatusTypeDef status;

  if ((uart == NULL) || (data == NULL) || (len == 0U))
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_PORT, port);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_LEN, len);
    OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_UART_TX_STATUS, HAL_ERROR);
    return HAL_ERROR;
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_PORT, port);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_UART_TX_LEN, len);
  if (uart->gState != HAL_UART_STATE_READY)
  {
    OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_UART_TX_STATUS, HAL_BUSY);
    return HAL_BUSY;
  }

  status = HAL_UART_Transmit_DMA(uart, (uint8_t *)data, len);
  OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_UART_TX_STATUS, status);
  return status;
}

static void OmniHand_ProcessUartRxBytes(OmniHandUartPort_t port, const uint8_t *data, uint16_t len)
{
  if ((data == NULL) || (len == 0U))
  {
    return;
  }

  if (port == OMNIHAND_UART_RS485)
  {
    for (uint16_t i = 0U; i < len; ++i)
    {
      if (OmniHand_DebugSessionActiveFor(OMNIHAND_HOST_SRC_RS485) != 0U)
      {
        OmniHand_DebugParserPush(OMNIHAND_HOST_SRC_RS485, data[i]);
      }
      else
      {
        OmniHand_SerialParserPush(&g_omnihand.rs485_parser, OMNIHAND_HOST_SRC_RS485, data[i]);
      }
    }
  }
  else
  {
    OmniHand_ServoStreamPush(port, data, len);
  }
}

static uint16_t OmniHand_ConsumeCircularRx(OmniHandUartPort_t port,
                                           const uint8_t *buf,
                                           uint16_t buf_len,
                                           uint16_t *last_pos,
                                           uint16_t new_pos)
{
  uint16_t consumed = 0U;

  if ((buf == NULL) || (last_pos == NULL) || (buf_len == 0U))
  {
    return 0U;
  }

  if (new_pos > buf_len)
  {
    new_pos = buf_len;
  }

  if (new_pos == *last_pos)
  {
    return 0U;
  }

  if (new_pos > *last_pos)
  {
    consumed = (uint16_t)(new_pos - *last_pos);
    OmniHand_ProcessUartRxBytes(port, &buf[*last_pos], (uint16_t)(new_pos - *last_pos));
  }
  else
  {
    consumed = (uint16_t)(buf_len - *last_pos);
    if (consumed > 0U)
    {
      OmniHand_ProcessUartRxBytes(port, &buf[*last_pos], consumed);
    }
    if (new_pos > 0U)
    {
      consumed = (uint16_t)(consumed + new_pos);
      OmniHand_ProcessUartRxBytes(port, buf, new_pos);
    }
  }

  *last_pos = new_pos;
  return consumed;
}

static uint16_t OmniHand_RxDmaWritePos(UART_HandleTypeDef *uart, uint16_t buf_len)
{
  uint16_t pos;

  if ((uart == NULL) || (uart->hdmarx == NULL) || (buf_len == 0U))
  {
    return 0U;
  }

  pos = (uint16_t)(buf_len - (uint16_t)__HAL_DMA_GET_COUNTER(uart->hdmarx));
  if (pos > buf_len)
  {
    pos = buf_len;
  }
  return pos;
}

static uint32_t OmniHand_PackDebugBytes(const uint8_t *data, uint8_t count, uint8_t offset)
{
  uint32_t value = 0U;

  if (data == NULL)
  {
    return 0U;
  }

  for (uint8_t i = 0U; i < 4U; ++i)
  {
    uint8_t src = (uint8_t)(offset + i);
    if (src >= count)
    {
      break;
    }
    value |= ((uint32_t)data[src]) << (8U * i);
  }
  return value;
}

static void OmniHand_RecordUartErrorDiag(OmniHandUartPort_t port, UART_HandleTypeDef *huart)
{
  uint16_t buf_len = 0U;
  uint16_t last_pos = 0U;
  uint16_t dma_pos;
  uint16_t available = 0U;
  uint16_t dma_counter = 0U;

  switch (port)
  {
    case OMNIHAND_UART_RS485:
      buf_len = sizeof(g_omnihand.rs485_rx_buf);
      last_pos = g_omnihand.rs485_rx_last_pos;
      break;
    case OMNIHAND_UART_HLS:
      buf_len = sizeof(g_omnihand.hls_rx_buf);
      last_pos = g_omnihand.hls_rx_last_pos;
      available = OmniHand_ServoStreamAvailable(OMNIHAND_UART_HLS);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_COUNT,
                           g_omnihand.hls_pending_count);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_AGE,
                           (g_omnihand.hls_pending_count == 0U) ? 0U :
                           (g_servo_timer_tick_count - g_omnihand.hls_pending_timer_tick));
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_IDS0,
                           OmniHand_PackDebugBytes(g_omnihand.hls_pending_ids,
                                                   g_omnihand.hls_pending_count,
                                                   0U));
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_IDS1,
                           OmniHand_PackDebugBytes(g_omnihand.hls_pending_ids,
                                                   g_omnihand.hls_pending_count,
                                                   4U));
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_AXES0,
                           OmniHand_PackDebugBytes(g_omnihand.hls_pending_axes,
                                                   g_omnihand.hls_pending_count,
                                                   0U));
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_AXES1,
                           OmniHand_PackDebugBytes(g_omnihand.hls_pending_axes,
                                                   g_omnihand.hls_pending_count,
                                                   4U));
      break;
    case OMNIHAND_UART_SCS:
      buf_len = sizeof(g_omnihand.scs_rx_buf);
      last_pos = g_omnihand.scs_rx_last_pos;
      available = OmniHand_ServoStreamAvailable(OMNIHAND_UART_SCS);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_COUNT,
                           g_omnihand.scs_pending_count);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_AGE,
                           (g_omnihand.scs_pending_valid == 0U) ? 0U :
                           (g_scs_timer_tick_count - g_omnihand.scs_pending_timer_tick));
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_IDS0, 0U);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_IDS1, 0U);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_AXES0, 0U);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PENDING_AXES1, 0U);
      break;
    default:
      break;
  }

  if ((huart != NULL) && (huart->hdmarx != NULL))
  {
    dma_counter = (uint16_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
  }
  dma_pos = OmniHand_RxDmaWritePos(huart, buf_len);

  OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_TIMER_TICK, g_servo_timer_tick_count);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_DMA_POS, dma_pos);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_LAST_POS, last_pos);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_AVAILABLE, available);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_USART_ISR,
                       (huart == NULL) ? 0U : (uint32_t)huart->Instance->ISR);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_DMA_COUNTER, dma_counter);
}

static uint16_t OmniHand_ConsumeRxDmaNow(OmniHandUartPort_t port)
{
  UART_HandleTypeDef *uart = OmniHand_UartHandle(port);
  const uint8_t *buf = NULL;
  uint16_t buf_len = 0U;
  uint16_t *last_pos = NULL;
  uint16_t new_pos;

  if ((uart == NULL) || (uart->hdmarx == NULL))
  {
    return 0U;
  }

  switch (port)
  {
    case OMNIHAND_UART_RS485:
      buf = g_omnihand.rs485_rx_buf;
      buf_len = sizeof(g_omnihand.rs485_rx_buf);
      last_pos = &g_omnihand.rs485_rx_last_pos;
      break;
    case OMNIHAND_UART_HLS:
      buf = g_omnihand.hls_rx_buf;
      buf_len = sizeof(g_omnihand.hls_rx_buf);
      last_pos = &g_omnihand.hls_rx_last_pos;
      break;
    case OMNIHAND_UART_SCS:
      buf = g_omnihand.scs_rx_buf;
      buf_len = sizeof(g_omnihand.scs_rx_buf);
      last_pos = &g_omnihand.scs_rx_last_pos;
      break;
    default:
      break;
  }

  if ((buf == NULL) || (last_pos == NULL) || (buf_len == 0U))
  {
    return 0U;
  }

  new_pos = OmniHand_RxDmaWritePos(uart, buf_len);
  return OmniHand_ConsumeCircularRx(port, buf, buf_len, last_pos, new_pos);
}

static void OmniHand_ServoStreamFlush(OmniHandUartPort_t port)
{
  if (port != OMNIHAND_UART_RS485)
  {
    (void)OmniHand_ConsumeRxDmaNow(port);
  }
  OmniHand_ServoStreamClear(port);
}

static HAL_StatusTypeDef OmniHand_ServoRx(UART_HandleTypeDef *uart,
                                          uint8_t *data,
                                          uint16_t len,
                                          uint32_t timeout_ms)
{
  OmniHandUartPort_t port;
  uint16_t pos = 0U;
  uint32_t start_tick;

  if ((data == NULL) && (len > 0U))
  {
    return HAL_ERROR;
  }
  if (len == 0U)
  {
    return HAL_OK;
  }
  if ((OmniHand_UartPortFromHandle(uart, &port) == false) || (port == OMNIHAND_UART_RS485))
  {
    return HAL_ERROR;
  }

  start_tick = osKernelGetTickCount();
  while (pos < len)
  {
    (void)OmniHand_ConsumeRxDmaNow(port);
    if (OmniHand_ServoStreamPop(port, &data[pos]) != false)
    {
      ++pos;
      continue;
    }

    if ((osKernelGetTickCount() - start_tick) >= timeout_ms)
    {
      return HAL_TIMEOUT;
    }
    osDelay(1U);
  }

  return HAL_OK;
}

static void OmniHand_ResetSerialParser(OmniHandSerialParser_t *parser)
{
  if (parser != NULL)
  {
    memset(parser, 0, sizeof(*parser));
  }
}

static void OmniHand_QueueMessage(OmniHandHostSource_t source, uint16_t node_id, uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  OmniHandHostMessage_t msg;
  osMessageQueueId_t queue;

  queue = (source == OMNIHAND_HOST_SRC_CAN) ? g_omnihand.can_queue : g_omnihand.host_queue;
  if ((g_omnihand.initialized == 0U) || (queue == NULL))
  {
    return;
  }
  if (len > (uint8_t)sizeof(msg.payload))
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
    return;
  }

  memset(&msg, 0, sizeof(msg));
  msg.source = source;
  msg.node_id = node_id;
  msg.cmd = cmd;
  msg.len = len;
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_HOST_CMD, cmd);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_HOST_LEN, len);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_HOST_SRC, source);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_HOST_NODE, node_id);
  OmniHand_DbgBump(OMNIHAND_DBG_HOST_QUEUE_COUNT);
  if (cmd == OMNIHAND_CMD_SET_PURE_FORCE)
  {
    OmniHand_DbgBump(OMNIHAND_DBG_SET_PURE_FORCE_COUNT);
  }

  if ((payload != NULL) && (len > 0U))
  {
    memcpy(msg.payload, payload, len);
  }

  if (osMessageQueuePut(queue, &msg, 0U, 0U) != osOK)
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
  }
}

static void OmniHand_QueueDebugPacket(const OmniHandDebugPacket_t *pkt)
{
  if ((pkt == NULL) || (g_omnihand.debug_queue == NULL))
  {
    return;
  }

  if (osMessageQueuePut(g_omnihand.debug_queue, pkt, 0U, 0U) != osOK)
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
    OmniHand_DebugScopeSetError(OMNIHAND_DBG_SCOPE_ERR_OVERFLOW);
  }
}

static void OmniHand_SerialParserPush(OmniHandSerialParser_t *parser, OmniHandHostSource_t source, uint8_t byte)
{
  uint16_t calc_crc;
  uint16_t frame_crc;

  if (parser == NULL)
  {
    return;
  }

  switch (parser->stage)
  {
    case 0U:
      if ((parser->head_index == 0U) && (byte == OMNIHAND_SER_HDR0))
      {
        parser->head_index = 1U;
      }
      else if ((parser->head_index == 1U) && (byte == OMNIHAND_SER_HDR1))
      {
        parser->head_index = 0U;
        parser->stage = 1U;
      }
      else
      {
        parser->head_index = 0U;
      }
      break;

    case 1U:
      parser->node_id = byte;
      parser->stage = 2U;
      break;

    case 2U:
      parser->node_id |= (uint16_t)byte << 8U;
      parser->stage = 3U;
      break;

    case 3U:
      parser->payload_len = byte;
      if ((parser->payload_len == 0U) || (parser->payload_len > OMNIHAND_MAX_SERIAL_PAYLOAD))
      {
        OmniHand_ResetSerialParser(parser);
      }
      else
      {
        parser->payload_index = 0U;
        parser->stage = 4U;
      }
      break;

    case 4U:
      parser->payload[parser->payload_index++] = byte;
      if (parser->payload_index >= parser->payload_len)
      {
        parser->stage = 5U;
      }
      break;

    case 5U:
      parser->crc_l = byte;
      parser->stage = 6U;
      break;

    case 6U:
    {
      uint8_t crc_input[5U + OMNIHAND_MAX_SERIAL_PAYLOAD];
      uint8_t cmd;
      uint8_t crc_ok;

      frame_crc = (uint16_t)parser->crc_l | ((uint16_t)byte << 8U);
      crc_input[0] = OMNIHAND_SER_HDR0;
      crc_input[1] = OMNIHAND_SER_HDR1;
      crc_input[2] = (uint8_t)(parser->node_id & 0xFFU);
      crc_input[3] = (uint8_t)((parser->node_id >> 8U) & 0xFFU);
      crc_input[4] = parser->payload_len;
      memcpy(&crc_input[5], parser->payload, parser->payload_len);
      cmd = parser->payload[0];
      calc_crc = OmniHand_Crc16Ccitt(crc_input, (uint16_t)(parser->payload_len + 5U));
      crc_ok = (calc_crc == frame_crc) ? 1U : 0U;
      if ((crc_ok == 0U) && (cmd == OMNIHAND_CMD_OTA_CONTROL))
      {
        calc_crc = OmniHand_Crc16Modbus(crc_input, (uint16_t)(parser->payload_len + 5U));
        crc_ok = (calc_crc == frame_crc) ? 1U : 0U;
        if ((crc_ok == 0U) &&
            (frame_crc == 0x5555U) &&
            (parser->payload_len >= 2U) &&
            (parser->payload[1] == OMNIHAND_OTA_REQUEST_SUBCMD))
        {
          crc_ok = 1U;
        }
      }
      if ((crc_ok == 0U) && (cmd == OMNIHAND_CMD_GET_MODEL_VERSION) && (frame_crc == 0x5555U))
      {
        crc_ok = 1U;
      }

      if (crc_ok != 0U)
      {
        OmniHand_DbgBump(OMNIHAND_DBG_SERIAL_FRAME_OK_COUNT);
        if ((parser->node_id == OMNIHAND_SERIAL_NODE_ID) || (parser->node_id == OMNIHAND_BROADCAST_ID))
        {
          if ((g_omnihand.servo_passthrough_mode == 0U) &&
              (parser->payload[0] == OMNIHAND_CMD_ENTER_DEBUG) &&
              (parser->payload_len >= 5U) &&
              (parser->payload[1] == 'D') &&
              (parser->payload[2] == 'B') &&
              (parser->payload[3] == 'G') &&
              (parser->payload[4] == '1'))
          {
            OmniHand_DebugSessionEnter(source);
          }
          OmniHand_QueueMessage(source,
                                parser->node_id,
                                parser->payload[0],
                                &parser->payload[1],
                                (uint8_t)(parser->payload_len - 1U));
        }
      }
      else
      {
        OmniHand_DbgBump(OMNIHAND_DBG_SERIAL_CRC_ERR_COUNT);
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
      }

      OmniHand_ResetSerialParser(parser);
      break;
    }

    default:
      OmniHand_ResetSerialParser(parser);
      break;
  }
}

static void OmniHand_DebugSessionEnter(OmniHandHostSource_t source)
{
  g_debug_source = source;
  g_debug_session_until_ms = osKernelGetTickCount() + OMNIHAND_DEBUG_SESSION_TIMEOUT_MS;
}

static uint8_t OmniHand_DebugSessionActiveFor(OmniHandHostSource_t source)
{
  uint32_t until = g_debug_session_until_ms;

  if ((until == 0U) || (source != g_debug_source))
  {
    return 0U;
  }
  if ((int32_t)(osKernelGetTickCount() - until) >= 0)
  {
    g_debug_session_until_ms = 0U;
    return 0U;
  }
  return 1U;
}

static void OmniHand_DebugParserReset(void)
{
  memset(&g_debug_parser, 0, sizeof(g_debug_parser));
}

static void OmniHand_DebugScopeEmergencyStop(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  g_debug_scope.running = 0U;
  g_debug_scope.ready_mask = 0U;
  g_debug_scope.tx_active = 0U;
  g_debug_scope.tx_index = 0U;
  g_debug_scope.write_index = 0U;
  g_debug_scope.valid_count[0] = 0U;
  g_debug_scope.valid_count[1] = 0U;
  g_debug_scope.overflow = 0U;
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static void OmniHand_DebugParserPush(OmniHandHostSource_t source, uint8_t byte)
{
  if (byte == OMNIHAND_DBG_BREAK_STOP_BYTE)
  {
    if (g_debug_break_stop_count < OMNIHAND_DBG_BREAK_STOP_COUNT)
    {
      g_debug_break_stop_count++;
    }
    if (g_debug_break_stop_count >= OMNIHAND_DBG_BREAK_STOP_COUNT)
    {
      OmniHand_DebugScopeEmergencyStop();
      OmniHand_DebugParserReset();
      g_debug_session_until_ms = 0U;
      g_debug_break_stop_count = 0U;
      return;
    }
  }
  else
  {
    g_debug_break_stop_count = 0U;
  }

  switch (g_debug_parser.stage)
  {
    case 0U:
      if (byte == OMNIHAND_DBG_HDR0)
      {
        g_debug_parser.stage = 1U;
      }
      break;
    case 1U:
      if (byte == OMNIHAND_DBG_HDR1)
      {
        g_debug_parser.stage = 2U;
      }
      else
      {
        g_debug_parser.stage = (byte == OMNIHAND_DBG_HDR0) ? 1U : 0U;
      }
      break;
    case 2U:
      g_debug_parser.body_len = byte;
      g_debug_parser.stage = 3U;
      break;
    case 3U:
      g_debug_parser.body_len |= (uint16_t)byte << 8U;
      if ((g_debug_parser.body_len < 2U) || (g_debug_parser.body_len > OMNIHAND_DBG_MAX_BODY))
      {
        OmniHand_DebugParserReset();
      }
      else
      {
        g_debug_parser.body_index = 0U;
        g_debug_parser.stage = 4U;
      }
      break;
    case 4U:
      g_debug_parser.body[g_debug_parser.body_index++] = byte;
      if (g_debug_parser.body_index >= g_debug_parser.body_len)
      {
        g_debug_parser.stage = 5U;
      }
      break;
    case 5U:
      g_debug_parser.crc_l = byte;
      g_debug_parser.stage = 6U;
      break;
    case 6U:
    {
      uint8_t crc_buf[4U + OMNIHAND_DBG_MAX_BODY];
      uint16_t packet_crc = (uint16_t)g_debug_parser.crc_l | ((uint16_t)byte << 8U);
      uint16_t calc_packet_crc;

      crc_buf[0] = OMNIHAND_DBG_HDR0;
      crc_buf[1] = OMNIHAND_DBG_HDR1;
      OmniHand_WriteU16Le(&crc_buf[2], g_debug_parser.body_len);
      memcpy(&crc_buf[4], g_debug_parser.body, g_debug_parser.body_len);
      calc_packet_crc = OmniHand_Crc16Ccitt(crc_buf, (uint16_t)(4U + g_debug_parser.body_len));
      if (calc_packet_crc == packet_crc)
      {
        OmniHandDebugPacket_t pkt;
        memset(&pkt, 0, sizeof(pkt));
        pkt.source = source;
        pkt.cmd = g_debug_parser.body[0];
        pkt.seq = g_debug_parser.body[1];
        pkt.len = (uint16_t)(g_debug_parser.body_len - 2U);
        if (pkt.len > 0U)
        {
          memcpy(pkt.payload, &g_debug_parser.body[2], pkt.len);
        }
        OmniHand_DebugSessionEnter(source);
        OmniHand_QueueDebugPacket(&pkt);
      }
      else
      {
        OmniHand_DbgBump(OMNIHAND_DBG_SERIAL_CRC_ERR_COUNT);
      }
      OmniHand_DebugParserReset();
      break;
    }
    default:
      OmniHand_DebugParserReset();
      break;
  }
}

static uint32_t OmniHand_DebugTimestampUs(void)
{
  uint32_t cycle = OmniHand_CycleCount();
  uint64_t total_cycles;
  uint32_t primask;

  primask = __get_PRIMASK();
  __disable_irq();
  if (cycle < g_debug_cycle_last)
  {
    g_debug_cycle_high += (1ULL << 32U);
  }
  g_debug_cycle_last = cycle;
  total_cycles = g_debug_cycle_high + (uint64_t)cycle;
  if (primask == 0U)
  {
    __enable_irq();
  }

  return (uint32_t)(total_cycles / (uint64_t)g_cycles_per_us);
}

static HAL_StatusTypeDef OmniHand_DebugTxFrame(uint8_t cmd, const uint8_t *payload, uint16_t len)
{
  uint8_t frame[OMNIHAND_DBG_MAX_FRAME];
  uint16_t body_len = (uint16_t)(len + 2U);
  uint16_t crc;
  uint16_t frame_len;

  if ((body_len > OMNIHAND_DBG_MAX_BODY) || ((payload == NULL) && (len > 0U)))
  {
    return HAL_ERROR;
  }

  frame[0] = OMNIHAND_DBG_HDR0;
  frame[1] = OMNIHAND_DBG_HDR1;
  OmniHand_WriteU16Le(&frame[2], body_len);
  frame[4] = cmd;
  frame[5] = g_debug_tx_seq;
  if (len > 0U)
  {
    memcpy(&frame[6], payload, len);
  }
  crc = OmniHand_Crc16Ccitt(frame, (uint16_t)(4U + body_len));
  frame[4U + body_len] = (uint8_t)(crc & 0xFFU);
  frame[5U + body_len] = (uint8_t)((crc >> 8U) & 0xFFU);
  frame_len = (uint16_t)(6U + len + 2U);

  if (g_debug_source == OMNIHAND_HOST_SRC_USB)
  {
    uint8_t retries = (cmd == OMNIHAND_DBG_CMD_SCOPE_DATA) ? 1U : OMNIHAND_USB_TX_RETRY_COUNT;
    for (uint8_t retry = 0U; retry < retries; ++retry)
    {
      if (CDC_Transmit_FS(frame, frame_len) == USBD_OK)
      {
        g_debug_tx_seq++;
        return HAL_OK;
      }
      if (cmd != OMNIHAND_DBG_CMD_SCOPE_DATA)
      {
        osDelay(OMNIHAND_USB_TX_RETRY_MS);
      }
    }
    return HAL_BUSY;
  }

  if (g_debug_source == OMNIHAND_HOST_SRC_RS485)
  {
    HAL_StatusTypeDef status = OmniHand_UartTxDma(OMNIHAND_UART_RS485,
                                                  frame,
                                                  frame_len,
                                                  OMNIHAND_RS485_TIMEOUT_MS);
    if (status == HAL_OK)
    {
      g_debug_tx_seq++;
    }
    return status;
  }

  return HAL_ERROR;
}

static void OmniHand_DebugReplyStatus(uint8_t cmd, uint8_t status)
{
  uint8_t out[1];
  out[0] = status;
  (void)OmniHand_DebugTxFrame(cmd, out, sizeof(out));
}

static uint8_t OmniHand_DebugReadRegister(uint16_t addr, uint8_t *type, uint8_t *flags, uint8_t *out4)
{
  OmniHandVelocityObserverConfig_t cfg;
  uint32_t primask;

  if ((type == NULL) || (flags == NULL) || (out4 == NULL))
  {
    return OMNIHAND_DBG_STATUS_BAD_PARAM;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  cfg = g_velocity_observer_cfg;
  if (primask == 0U)
  {
    __enable_irq();
  }

  *type = OMNIHAND_DBG_REG_TYPE_F32;
  *flags = OMNIHAND_DBG_REG_FLAG_WRITABLE;
  switch (addr)
  {
    case OMNIHAND_DBG_REG_VEL_ALPHA:
      OmniHand_WriteF32Le(out4, cfg.alpha);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_VEL_BETA:
      OmniHand_WriteF32Le(out4, cfg.beta);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_VEL_QUANT_LSB:
      OmniHand_WriteF32Le(out4, cfg.quant_lsb);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_VEL_MAX_LSB:
      OmniHand_WriteF32Le(out4, cfg.max_lsb);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_OUT_LOW_GAIN:
      OmniHand_WriteF32Le(out4, cfg.report_low_gain);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_OUT_HIGH_GAIN:
      OmniHand_WriteF32Le(out4, cfg.report_high_gain);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_OUT_SWITCH_LSB:
      OmniHand_WriteF32Le(out4, cfg.report_switch_lsb);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_LOOP_HZ:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, OMNIHAND_CTRL_SERVICE_FREQ_HZ);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_HEAP_FREE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, (uint32_t)xPortGetFreeHeapSize());
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_HEAP_MIN_FREE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, (uint32_t)xPortGetMinimumEverFreeHeapSize());
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_HEAP_LARGEST_FREE:
    {
      HeapStats_t heap_stats;
      memset(&heap_stats, 0, sizeof(heap_stats));
      vPortGetHeapStats(&heap_stats);
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, (uint32_t)heap_stats.xSizeOfLargestFreeBlockInBytes);
      return OMNIHAND_DBG_STATUS_OK;
    }
    case OMNIHAND_DBG_REG_DIAG_SCOPE_ERR:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, (uint32_t)(uint16_t)g_debug_scope_error_code);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_VEL_AXIS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_velocity_diag_last_axis);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_VEL_CODE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_velocity_diag_last_code);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_VEL_DT_MS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_velocity_diag_last_dt_ms);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_VEL_DELTA:
      *flags = 0U;
      OmniHand_WriteF32Le(out4, g_velocity_diag_last_delta_counts);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_VEL_RESIDUAL:
      *flags = 0U;
      OmniHand_WriteF32Le(out4, g_velocity_diag_last_residual_counts);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_VEL_STEP_S:
      *flags = 0U;
      OmniHand_WriteF32Le(out4, g_velocity_diag_last_step_s);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_VEL_EVENTS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_velocity_diag_event_count);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_TIMER_TICK:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_servo_timer_tick_count);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_TIMER_DELTA:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_servo_timer_last_task_delta);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_TIMER_MISSED:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_servo_timer_missed_count);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_TIMER_FLAGS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_servo_timer_flag_status);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_TIMER_LOOPS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_servo_timer_loop_count);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_WAIT:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_hls_wait_count);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_TO_EXPECT:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_TIMEOUT_EXPECTED]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_TO_AVAIL:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_TIMEOUT_AVAILABLE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_TO_COPIED:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_TIMEOUT_COPIED]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_TO_PEND:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_TIMEOUT_PENDING_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_TO_LEN:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_TIMEOUT_PENDING_LEN]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_TO_READY:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_TIMEOUT_READY_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_TO_TICKS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_TIMEOUT_TIMER_AGE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_TO_RXSIZE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_TIMEOUT_RX_SIZE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_RX_EVENT:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_RX_LAST_EVENT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_RX_POS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_RX_LAST_POS]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_RX_AVAIL:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_RX_LAST_AVAILABLE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_RX_IDLE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_RX_IDLE_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_RX_TC:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_RX_TC_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_RX_HT:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_RX_HT_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_TICK:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_TIMER_TICK]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_DMA:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_DMA_POS]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_LAST:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_LAST_POS]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_AVAIL:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_AVAILABLE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_PEND:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_PENDING_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_AGE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_PENDING_AGE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_IDS0:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_PENDING_IDS0]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_IDS1:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_PENDING_IDS1]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_AX0:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_PENDING_AXES0]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_AX1:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_PENDING_AXES1]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_ISR:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_USART_ISR]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_UART_ERR_CNDTR:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_UART_ERR_DMA_COUNTER]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_CYCLE_RX0:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_CYCLE_RX_START_POS]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_CYCLE_TXLEN:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_CYCLE_TX_LEN]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_CYCLE_READ:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_CYCLE_READ_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_CYCLE_WRITE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_CYCLE_WRITE_ENABLED]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_CYCLE_TICK:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_CYCLE_TIMER_TICK]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_LINE_NOISE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_LINE_NOISE_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_LINE_ISR:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_LINE_NOISE_ISR]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_LINE_POS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_LINE_NOISE_DMA_POS]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_HLS_LINE_STATE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_HLS_LINE_NOISE_STATE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_WAIT:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_scs_wait_count);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_CTRL_TICK:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_servo_timer_last_control_tick);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_TO_AXIS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_TIMEOUT_AXIS]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_TO_INDEX:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_TIMEOUT_INDEX]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_TO_AGE_MS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_TIMEOUT_AGE_MS]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_TO_TICKS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_TIMEOUT_TIMER_AGE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_TO_AVAIL:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_TIMEOUT_AVAILABLE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_TO_READY:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_TIMEOUT_READY_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_TO_PEND:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_TIMEOUT_PENDING_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_RX_EVENT:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_RX_LAST_EVENT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_RX_POS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_RX_LAST_POS]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_RX_AVAIL:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_RX_LAST_AVAILABLE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_RX_IDLE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_RX_IDLE_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_RX_TC:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_RX_TC_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_RX_HT:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_RX_HT_COUNT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_TO_RXSIZE:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_TIMEOUT_RX_SIZE]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_TO_RXEVT:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_TIMEOUT_RX_EVENT]);
      return OMNIHAND_DBG_STATUS_OK;
    case OMNIHAND_DBG_REG_DIAG_SCS_TO_RXPOS:
      *type = OMNIHAND_DBG_REG_TYPE_U32;
      *flags = 0U;
      OmniHand_WriteU32Le(out4, g_omnihand_dbg[OMNIHAND_DBG_SCS_TIMEOUT_RX_POS]);
      return OMNIHAND_DBG_STATUS_OK;
    default:
      break;
  }

  *type = 0U;
  *flags = 0U;
  memset(out4, 0, 4U);
  return OMNIHAND_DBG_STATUS_BAD_PARAM;
}

static uint8_t OmniHand_DebugWriteRegister(uint16_t addr, uint8_t type, const uint8_t *in4)
{
  float value;
  uint32_t primask;

  if ((in4 == NULL) || (type != OMNIHAND_DBG_REG_TYPE_F32))
  {
    return OMNIHAND_DBG_STATUS_BAD_PARAM;
  }

  value = OmniHand_ReadF32Le(in4);
  if (value != value)
  {
    return OMNIHAND_DBG_STATUS_BAD_PARAM;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  switch (addr)
  {
    case OMNIHAND_DBG_REG_VEL_ALPHA:
      if (value < 0.0f) { value = 0.0f; }
      if (value > 1.0f) { value = 1.0f; }
      g_velocity_observer_cfg.alpha = value;
      break;
    case OMNIHAND_DBG_REG_VEL_BETA:
      if (value < 0.0f) { value = 0.0f; }
      if (value > 1.0f) { value = 1.0f; }
      g_velocity_observer_cfg.beta = value;
      break;
    case OMNIHAND_DBG_REG_VEL_QUANT_LSB:
      if (value < 0.0f) { value = 0.0f; }
      if (value > 64.0f) { value = 64.0f; }
      g_velocity_observer_cfg.quant_lsb = value;
      break;
    case OMNIHAND_DBG_REG_VEL_MAX_LSB:
      if (value < 1.0f) { value = 1.0f; }
      if (value > OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT)
      {
        value = OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT;
      }
      g_velocity_observer_cfg.max_lsb = value;
      break;
    case OMNIHAND_DBG_REG_OUT_LOW_GAIN:
      if (value < 0.0f) { value = 0.0f; }
      if (value > 1.0f) { value = 1.0f; }
      g_velocity_observer_cfg.report_low_gain = value;
      break;
    case OMNIHAND_DBG_REG_OUT_HIGH_GAIN:
      if (value < 0.0f) { value = 0.0f; }
      if (value > 1.0f) { value = 1.0f; }
      g_velocity_observer_cfg.report_high_gain = value;
      break;
    case OMNIHAND_DBG_REG_OUT_SWITCH_LSB:
      if (value < 0.5f) { value = 0.5f; }
      if (value > OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT)
      {
        value = OMNIHAND_VEL_OBSERVER_MAX_LSB_DEFAULT;
      }
      g_velocity_observer_cfg.report_switch_lsb = value;
      break;
    default:
      if (primask == 0U)
      {
        __enable_irq();
      }
      return OMNIHAND_DBG_STATUS_BAD_PARAM;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }
  return OMNIHAND_DBG_STATUS_OK;
}

static void OmniHand_DebugScopeClearError(void)
{
  g_debug_scope_error_code = OMNIHAND_DBG_SCOPE_ERR_NONE;
}

static void OmniHand_DebugScopeSetError(int16_t code)
{
  if ((code != OMNIHAND_DBG_SCOPE_ERR_NONE) &&
      (g_debug_scope_error_code == OMNIHAND_DBG_SCOPE_ERR_NONE))
  {
    g_debug_scope_error_code = code;
  }
}

static uint16_t OmniHand_DebugScopeMaxContinuousRate(uint8_t channel_count)
{
  uint32_t baud = (g_debug_source == OMNIHAND_HOST_SRC_USB) ? 921600UL : 460800UL;
  uint32_t bytes_per_sample;
  uint32_t bytes_per_second;
  uint32_t rate;

  if (channel_count == 0U)
  {
    channel_count = 1U;
  }
  bytes_per_sample = 4UL + ((uint32_t)channel_count * 2UL) + 2UL;
  bytes_per_second = (baud * OMNIHAND_DBG_SCOPE_BAUD_UTIL_PCT) / (100UL * 10UL);
  rate = bytes_per_second / bytes_per_sample;
  if (rate > OMNIHAND_CTRL_SERVICE_FREQ_HZ)
  {
    rate = OMNIHAND_CTRL_SERVICE_FREQ_HZ;
  }
  if (rate < 1UL)
  {
    rate = 1UL;
  }
  return (uint16_t)rate;
}

static void OmniHand_DebugScopeResetBuffers(void)
{
  uint32_t primask;

  OmniHand_DebugScopeClearError();
  primask = __get_PRIMASK();
  __disable_irq();
  g_debug_scope.running = 0U;
  if (primask == 0U)
  {
    __enable_irq();
  }

  for (uint8_t buffer = 0U; buffer < OMNIHAND_DBG_SCOPE_BUFFER_COUNT; ++buffer)
  {
    if (g_debug_scope_buf[buffer] == NULL)
    {
      g_debug_scope_buf[buffer] = g_debug_scope_storage[buffer];
    }
    memset(g_debug_scope_buf[buffer], 0,
           sizeof(OmniHandDebugScopeSample_t) * OMNIHAND_DBG_SCOPE_BUFFER_SAMPLES);
  }

  primask = __get_PRIMASK();
  __disable_irq();
  g_debug_scope.complete = 0U;
  g_debug_scope.overflow = 0U;
  g_debug_scope.captured_samples = 0U;
  g_debug_scope.sample_seq = 0U;
  g_debug_scope.dropped_samples = 0U;
  g_debug_scope.write_buffer = 0U;
  g_debug_scope.write_index = 0U;
  g_debug_scope.ready_mask = 0U;
  memset(g_debug_scope.valid_count, 0, sizeof(g_debug_scope.valid_count));
  g_debug_scope.tx_active = 0U;
  g_debug_scope.tx_buffer = 0U;
  g_debug_scope.tx_index = 0U;
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static uint8_t OmniHand_DebugScopeChannelValid(uint8_t channel)
{
  uint8_t kind = channel & OMNIHAND_DBG_SCOPE_CH_KIND_MASK;
  uint8_t index = channel & OMNIHAND_DBG_SCOPE_CH_INDEX_MASK;

  if (channel == OMNIHAND_DBG_SCOPE_CH_ERROR_CODE)
  {
    return 1U;
  }
  if ((kind == OMNIHAND_DBG_SCOPE_CH_TARGET_POS) ||
      (kind == OMNIHAND_DBG_SCOPE_CH_FEEDBACK_POS) ||
      (kind == OMNIHAND_DBG_SCOPE_CH_SPEED_COMPAT) ||
      (kind == OMNIHAND_DBG_SCOPE_CH_SPEED_STEP_S) ||
      (kind == OMNIHAND_DBG_SCOPE_CH_CURRENT) ||
      (kind == OMNIHAND_DBG_SCOPE_CH_LOAD) ||
      (kind == OMNIHAND_DBG_SCOPE_CH_TORQUE_REG) ||
      (kind == OMNIHAND_DBG_SCOPE_CH_SPEED_RAW_REG))
  {
    return (index < OMNIHAND_AXIS_COUNT) ? 1U : 0U;
  }
  return 0U;
}

static int16_t OmniHand_DebugScopeReadChannel(uint8_t channel)
{
  uint8_t kind = channel & OMNIHAND_DBG_SCOPE_CH_KIND_MASK;
  uint8_t index = channel & OMNIHAND_DBG_SCOPE_CH_INDEX_MASK;
  uint8_t axis;

  if (channel == OMNIHAND_DBG_SCOPE_CH_ERROR_CODE)
  {
    return g_debug_scope_error_code;
  }

  axis = OmniHand_HostAxisToPhysicalIndex(index);
  if (axis == 0xFFU)
  {
    return 0;
  }

  switch (kind)
  {
    case OMNIHAND_DBG_SCOPE_CH_TARGET_POS:
      return (int16_t)g_omnihand.last_position_cmd[axis];
    case OMNIHAND_DBG_SCOPE_CH_FEEDBACK_POS:
      return g_omnihand.axis_state[axis].position;
    case OMNIHAND_DBG_SCOPE_CH_SPEED_COMPAT:
      return g_omnihand.axis_state[axis].speed;
    case OMNIHAND_DBG_SCOPE_CH_SPEED_STEP_S:
      return g_omnihand.axis_state[axis].speed_step_s;
    case OMNIHAND_DBG_SCOPE_CH_SPEED_RAW_REG:
      return g_omnihand.axis_state[axis].raw_speed;
    case OMNIHAND_DBG_SCOPE_CH_CURRENT:
      return g_omnihand.axis_state[axis].current;
    case OMNIHAND_DBG_SCOPE_CH_LOAD:
      return g_omnihand.axis_state[axis].load;
    case OMNIHAND_DBG_SCOPE_CH_TORQUE_REG:
      /* Preserve the exact 16-bit value encoded into the servo 0x2C
         register. The scope transport is signed, so the host reinterprets
         these bits as uint16_t for display. */
      return (int16_t)(uint16_t)g_omnihand_dbg[OMNIHAND_DBG_AXIS_FORCE_RAW_BASE + axis];
    default:
      break;
  }
  return 0;
}

static void OmniHand_DebugScopeConfigure(const uint8_t *payload, uint16_t len)
{
  uint8_t out[32];
  uint8_t mode;
  uint16_t requested_rate;
  uint16_t requested_samples;
  uint8_t channel_count;
  uint16_t max_rate;
  uint16_t max_capture = OMNIHAND_DBG_SCOPE_BUFFER_COUNT * OMNIHAND_DBG_SCOPE_BUFFER_SAMPLES;
  uint32_t primask;

  memset(out, 0, sizeof(out));
  if ((payload == NULL) || (len < 6U))
  {
    OmniHand_DebugReplyStatus(OMNIHAND_DBG_CMD_SCOPE_CONFIG, OMNIHAND_DBG_STATUS_BAD_LEN);
    return;
  }

  mode = payload[0];
  requested_rate = OmniHand_ReadU16Le(&payload[1]);
  requested_samples = OmniHand_ReadU16Le(&payload[3]);
  channel_count = payload[5];
  if ((mode > OMNIHAND_DBG_SCOPE_MODE_CAPTURE) ||
      (channel_count == 0U) ||
      (channel_count > OMNIHAND_DBG_SCOPE_MAX_CHANNELS) ||
      (len < (uint16_t)(6U + channel_count)))
  {
    OmniHand_DebugReplyStatus(OMNIHAND_DBG_CMD_SCOPE_CONFIG, OMNIHAND_DBG_STATUS_BAD_PARAM);
    return;
  }
  for (uint8_t i = 0U; i < channel_count; ++i)
  {
    if (OmniHand_DebugScopeChannelValid(payload[6U + i]) == 0U)
    {
      OmniHand_DebugReplyStatus(OMNIHAND_DBG_CMD_SCOPE_CONFIG, OMNIHAND_DBG_STATUS_BAD_PARAM);
      return;
    }
  }

  if (requested_rate == 0U)
  {
    requested_rate = OMNIHAND_CTRL_SERVICE_FREQ_HZ;
  }
  if (requested_rate > OMNIHAND_CTRL_SERVICE_FREQ_HZ)
  {
    requested_rate = OMNIHAND_CTRL_SERVICE_FREQ_HZ;
  }
  max_rate = OmniHand_DebugScopeMaxContinuousRate(channel_count);
  if ((mode == OMNIHAND_DBG_SCOPE_MODE_CONTINUOUS) && (requested_rate > max_rate))
  {
    requested_rate = max_rate;
  }
  if (requested_rate == 0U)
  {
    requested_rate = 1U;
  }
  if ((requested_samples == 0U) || (requested_samples > max_capture))
  {
    requested_samples = max_capture;
  }

  OmniHand_DebugScopeResetBuffers();
  primask = __get_PRIMASK();
  __disable_irq();
  g_debug_scope.mode = mode;
  g_debug_scope.channel_count = channel_count;
  for (uint8_t i = 0U; i < channel_count; ++i)
  {
    g_debug_scope.channels[i] = payload[6U + i];
  }
  g_debug_scope.sample_rate_hz = requested_rate;
  g_debug_scope.requested_samples = requested_samples;
  g_debug_scope.sample_period_us = 1000000UL / (uint32_t)requested_rate;
  if (primask == 0U)
  {
    __enable_irq();
  }

  out[0] = OMNIHAND_DBG_STATUS_OK;
  out[1] = mode;
  OmniHand_WriteU16Le(&out[2], requested_rate);
  OmniHand_WriteU16Le(&out[4], requested_samples);
  out[6] = channel_count;
  out[7] = (uint8_t)(4U + (channel_count * 2U));
  OmniHand_WriteU16Le(&out[8], max_rate);
  OmniHand_WriteU16Le(&out[10], max_capture);
  memcpy(&out[12], g_debug_scope.channels, channel_count);
  (void)OmniHand_DebugTxFrame(OMNIHAND_DBG_CMD_SCOPE_CONFIG, out, (uint16_t)(12U + channel_count));
}

static void OmniHand_DebugScopeStart(void)
{
  uint8_t status = OMNIHAND_DBG_STATUS_OK;
  uint32_t now_us = OmniHand_DebugTimestampUs();
  uint32_t primask;

  primask = __get_PRIMASK();
  __disable_irq();
  if ((g_debug_scope.mode == OMNIHAND_DBG_SCOPE_MODE_STOPPED) ||
      (g_debug_scope.channel_count == 0U) ||
      (g_debug_scope.sample_rate_hz == 0U))
  {
    status = OMNIHAND_DBG_STATUS_BAD_PARAM;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }

  if (status == OMNIHAND_DBG_STATUS_OK)
  {
    OmniHand_DebugScopeResetBuffers();
    primask = __get_PRIMASK();
    __disable_irq();
    g_debug_scope.next_sample_us = now_us;
    g_debug_scope.running = 1U;
    if (primask == 0U)
    {
      __enable_irq();
    }
  }

  OmniHand_DebugReplyStatus(OMNIHAND_DBG_CMD_SCOPE_START, status);
}

static void OmniHand_DebugScopeStop(uint8_t flush_partial)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  g_debug_scope.running = 0U;
  if (flush_partial == 0U)
  {
    g_debug_scope.ready_mask = 0U;
    g_debug_scope.tx_active = 0U;
    g_debug_scope.tx_index = 0U;
    g_debug_scope.write_index = 0U;
    g_debug_scope.valid_count[0] = 0U;
    g_debug_scope.valid_count[1] = 0U;
  }
  else if ((g_debug_scope.write_index > 0U) &&
           ((g_debug_scope.ready_mask & (uint8_t)(1U << g_debug_scope.write_buffer)) == 0U))
  {
    g_debug_scope.valid_count[g_debug_scope.write_buffer] = g_debug_scope.write_index;
    g_debug_scope.ready_mask |= (uint8_t)(1U << g_debug_scope.write_buffer);
    g_debug_scope.write_index = 0U;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static void OmniHand_DebugScopeBuildStatus(uint8_t *out, uint8_t *out_len)
{
  OmniHandDebugScope_t scope;
  uint32_t primask;

  if ((out == NULL) || (out_len == NULL))
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  scope = g_debug_scope;
  if (primask == 0U)
  {
    __enable_irq();
  }

  out[0] = scope.running;
  out[1] = scope.mode;
  out[2] = scope.complete;
  out[3] = scope.overflow;
  OmniHand_WriteU16Le(&out[4], scope.sample_rate_hz);
  OmniHand_WriteU16Le(&out[6], scope.requested_samples);
  OmniHand_WriteU16Le(&out[8], scope.captured_samples);
  OmniHand_WriteU32Le(&out[10], scope.dropped_samples);
  out[14] = scope.channel_count;
  out[15] = scope.ready_mask;
  memcpy(&out[16], scope.channels, scope.channel_count);
  *out_len = (uint8_t)(16U + scope.channel_count);
}

static uint8_t OmniHand_DebugScopeMaybeSample(void)
{
  uint32_t now_us = OmniHand_DebugTimestampUs();
  uint8_t buffer;
  uint16_t index;
  uint32_t primask;

  primask = __get_PRIMASK();
  __disable_irq();
  if ((g_debug_scope.running == 0U) ||
      (g_debug_scope.channel_count == 0U) ||
      (g_debug_scope.sample_period_us == 0UL))
  {
    if (primask == 0U)
    {
      __enable_irq();
    }
    return 0U;
  }

  {
    int32_t diff = (int32_t)(now_us - g_debug_scope.next_sample_us);
    if (diff < 0)
    {
      uint32_t early_us = (uint32_t)(-diff);
      if (early_us > OMNIHAND_DBG_SCOPE_EARLY_TOL_US)
      {
        if (primask == 0U)
        {
          __enable_irq();
        }
        return 0U;
      }
      g_debug_scope.next_sample_us += g_debug_scope.sample_period_us;
    }
    else
    {
      uint32_t missed = (uint32_t)diff / g_debug_scope.sample_period_us;
      if (missed > 0U)
      {
        g_debug_scope.dropped_samples += missed;
      }
      g_debug_scope.next_sample_us += (missed + 1U) * g_debug_scope.sample_period_us;
    }
  }

  buffer = g_debug_scope.write_buffer;
  if ((g_debug_scope_buf[buffer] == NULL) ||
      ((g_debug_scope.ready_mask & (uint8_t)(1U << buffer)) != 0U))
  {
    g_debug_scope.overflow = 1U;
    g_debug_scope.dropped_samples++;
    if (primask == 0U)
    {
      __enable_irq();
    }
    return 0U;
  }

  index = g_debug_scope.write_index;
  if (index >= OMNIHAND_DBG_SCOPE_BUFFER_SAMPLES)
  {
    g_debug_scope.overflow = 1U;
    g_debug_scope.dropped_samples++;
    if (primask == 0U)
    {
      __enable_irq();
    }
    return 0U;
  }

  g_debug_scope_buf[buffer][index].t_us = now_us;
  for (uint8_t i = 0U; i < g_debug_scope.channel_count; ++i)
  {
    g_debug_scope_buf[buffer][index].value[i] =
      OmniHand_DebugScopeReadChannel(g_debug_scope.channels[i]);
  }
  g_debug_scope.write_index++;
  g_debug_scope.sample_seq++;
  if (g_debug_scope.mode == OMNIHAND_DBG_SCOPE_MODE_CAPTURE)
  {
    g_debug_scope.captured_samples++;
  }

  if ((g_debug_scope.write_index >= OMNIHAND_DBG_SCOPE_BUFFER_SAMPLES) ||
      ((g_debug_scope.mode == OMNIHAND_DBG_SCOPE_MODE_CAPTURE) &&
       (g_debug_scope.captured_samples >= g_debug_scope.requested_samples)))
  {
    uint8_t next_buffer = (uint8_t)(buffer ^ 1U);
    g_debug_scope.valid_count[buffer] = g_debug_scope.write_index;
    g_debug_scope.ready_mask |= (uint8_t)(1U << buffer);
    g_debug_scope.write_index = 0U;
    if ((g_debug_scope.mode == OMNIHAND_DBG_SCOPE_MODE_CAPTURE) &&
        (g_debug_scope.captured_samples >= g_debug_scope.requested_samples))
    {
      g_debug_scope.running = 0U;
      g_debug_scope.complete = 1U;
      if (primask == 0U)
      {
        __enable_irq();
      }
      return 1U;
    }
    if ((g_debug_scope.ready_mask & (uint8_t)(1U << next_buffer)) == 0U)
    {
      g_debug_scope.write_buffer = next_buffer;
    }
    else
    {
      g_debug_scope.overflow = 1U;
    }
  }
  if (primask == 0U)
  {
    __enable_irq();
  }
  return 1U;
}

static void OmniHand_DebugScopeServiceTx(void)
{
  uint8_t payload[OMNIHAND_DBG_MAX_PAYLOAD];
  uint8_t buffer;
  uint16_t tx_index;
  uint16_t valid_count;
  uint8_t send_count;
  uint8_t channel_count;
  uint8_t pos;
  uint8_t flags;
  HAL_StatusTypeDef tx_status;
  uint32_t primask;

  primask = __get_PRIMASK();
  __disable_irq();
  if ((g_debug_scope.tx_active == 0U) && (g_debug_scope.ready_mask != 0U))
  {
    g_debug_scope.tx_buffer = ((g_debug_scope.ready_mask & 0x01U) != 0U) ? 0U : 1U;
    g_debug_scope.tx_index = 0U;
    g_debug_scope.tx_active = 1U;
  }
  if (g_debug_scope.tx_active == 0U)
  {
    if (primask == 0U)
    {
      __enable_irq();
    }
    return;
  }
  buffer = g_debug_scope.tx_buffer;
  tx_index = g_debug_scope.tx_index;
  valid_count = g_debug_scope.valid_count[buffer];
  channel_count = g_debug_scope.channel_count;
  flags = (g_debug_scope.overflow != 0U) ? 0x02U : 0U;
  if (g_debug_scope.running != 0U)
  {
    flags |= 0x04U;
  }
  if (g_debug_scope.mode == OMNIHAND_DBG_SCOPE_MODE_CAPTURE)
  {
    flags |= 0x08U;
  }
  if ((g_debug_scope.complete != 0U) &&
      ((tx_index + OMNIHAND_DBG_SCOPE_TX_SAMPLES_PER_FRAME) >= valid_count))
  {
    flags |= 0x01U;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }

  if ((valid_count == 0U) || (tx_index >= valid_count) || (channel_count == 0U) ||
      (g_debug_scope_buf[buffer] == NULL))
  {
    primask = __get_PRIMASK();
    __disable_irq();
    g_debug_scope.ready_mask &= (uint8_t)~(1U << buffer);
    g_debug_scope.valid_count[buffer] = 0U;
    g_debug_scope.tx_active = 0U;
    g_debug_scope.tx_index = 0U;
    if (primask == 0U)
    {
      __enable_irq();
    }
    return;
  }

  send_count = (uint8_t)(valid_count - tx_index);
  if (send_count > OMNIHAND_DBG_SCOPE_TX_SAMPLES_PER_FRAME)
  {
    send_count = OMNIHAND_DBG_SCOPE_TX_SAMPLES_PER_FRAME;
  }

  memset(payload, 0, sizeof(payload));
  payload[0] = flags;
  payload[1] = g_debug_scope.mode;
  payload[2] = channel_count;
  payload[3] = send_count;
  OmniHand_WriteU32Le(&payload[4], g_debug_scope.sample_period_us);
  memcpy(&payload[8], g_debug_scope.channels, channel_count);
  pos = (uint8_t)(8U + OMNIHAND_DBG_SCOPE_MAX_CHANNELS);
  for (uint8_t s = 0U; s < send_count; ++s)
  {
    const OmniHandDebugScopeSample_t *sample = &g_debug_scope_buf[buffer][tx_index + s];
    OmniHand_WriteU32Le(&payload[pos], sample->t_us);
    pos = (uint8_t)(pos + 4U);
    for (uint8_t ch = 0U; ch < channel_count; ++ch)
    {
      OmniHand_WriteI16Le(&payload[pos], sample->value[ch]);
      pos = (uint8_t)(pos + 2U);
    }
  }

  tx_status = OmniHand_DebugTxFrame(OMNIHAND_DBG_CMD_SCOPE_DATA, payload, pos);
  if (tx_status != HAL_OK)
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  g_debug_scope.tx_index = (uint16_t)(g_debug_scope.tx_index + send_count);
  if (g_debug_scope.tx_index >= g_debug_scope.valid_count[buffer])
  {
    g_debug_scope.ready_mask &= (uint8_t)~(1U << buffer);
    g_debug_scope.valid_count[buffer] = 0U;
    g_debug_scope.tx_active = 0U;
    g_debug_scope.tx_index = 0U;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static void OmniHand_HandleDebugPacket(const OmniHandDebugPacket_t *pkt)
{
  uint8_t out[OMNIHAND_DBG_MAX_PAYLOAD];

  if (pkt == NULL)
  {
    return;
  }

  memset(out, 0, sizeof(out));
  switch (pkt->cmd)
  {
    case OMNIHAND_DBG_CMD_INFO:
      out[0] = OMNIHAND_DBG_PROTO_VERSION;
      out[1] = OMNIHAND_AXIS_COUNT;
      out[2] = 0U;
      out[3] = OMNIHAND_DBG_SCOPE_MAX_CHANNELS;
      OmniHand_WriteU16Le(&out[4], OMNIHAND_DBG_SCOPE_BUFFER_SAMPLES);
      out[6] = OMNIHAND_DBG_SCOPE_BUFFER_COUNT;
      OmniHand_WriteU16Le(&out[7], OMNIHAND_CTRL_SERVICE_FREQ_HZ);
      OmniHand_WriteU32Le(&out[9], (g_debug_source == OMNIHAND_HOST_SRC_USB) ? 0UL : 460800UL);
      OmniHand_WriteU16Le(&out[13], OMNIHAND_DBG_MAX_PAYLOAD);
      out[15] = OMNIHAND_DBG_SCOPE_TX_SAMPLES_PER_FRAME;
      (void)OmniHand_DebugTxFrame(OMNIHAND_DBG_CMD_INFO, out, 16U);
      break;

    case OMNIHAND_DBG_CMD_READ_REGS:
    {
      uint8_t count;
      uint8_t pos = 2U;
      if (pkt->len < 1U)
      {
        OmniHand_DebugReplyStatus(pkt->cmd, OMNIHAND_DBG_STATUS_BAD_LEN);
        break;
      }
      count = pkt->payload[0];
      if ((count == 0U) || (pkt->len < (uint16_t)(1U + (count * 2U))) ||
          ((2U + (count * 9U)) > sizeof(out)))
      {
        OmniHand_DebugReplyStatus(pkt->cmd, OMNIHAND_DBG_STATUS_BAD_PARAM);
        break;
      }
      out[0] = OMNIHAND_DBG_STATUS_OK;
      out[1] = count;
      for (uint8_t i = 0U; i < count; ++i)
      {
        uint16_t addr = OmniHand_ReadU16Le(&pkt->payload[1U + (i * 2U)]);
        uint8_t type = 0U;
        uint8_t flags = 0U;
        uint8_t value[4];
        uint8_t status = OmniHand_DebugReadRegister(addr, &type, &flags, value);
        OmniHand_WriteU16Le(&out[pos], addr);
        pos = (uint8_t)(pos + 2U);
        out[pos++] = type;
        out[pos++] = flags;
        out[pos++] = status;
        memcpy(&out[pos], value, sizeof(value));
        pos = (uint8_t)(pos + sizeof(value));
      }
      (void)OmniHand_DebugTxFrame(OMNIHAND_DBG_CMD_READ_REGS, out, pos);
      break;
    }

    case OMNIHAND_DBG_CMD_WRITE_REGS:
    {
      uint8_t count;
      uint8_t pos = 2U;
      if (pkt->len < 1U)
      {
        OmniHand_DebugReplyStatus(pkt->cmd, OMNIHAND_DBG_STATUS_BAD_LEN);
        break;
      }
      count = pkt->payload[0];
      if ((count == 0U) || (pkt->len < (uint16_t)(1U + (count * 7U))) ||
          ((2U + (count * 3U)) > sizeof(out)))
      {
        OmniHand_DebugReplyStatus(pkt->cmd, OMNIHAND_DBG_STATUS_BAD_PARAM);
        break;
      }
      out[0] = OMNIHAND_DBG_STATUS_OK;
      out[1] = count;
      for (uint8_t i = 0U; i < count; ++i)
      {
        uint16_t base = (uint16_t)(1U + (i * 7U));
        uint16_t addr = OmniHand_ReadU16Le(&pkt->payload[base]);
        uint8_t type = pkt->payload[base + 2U];
        uint8_t status = OmniHand_DebugWriteRegister(addr, type, &pkt->payload[base + 3U]);
        OmniHand_WriteU16Le(&out[pos], addr);
        pos = (uint8_t)(pos + 2U);
        out[pos++] = status;
      }
      (void)OmniHand_DebugTxFrame(OMNIHAND_DBG_CMD_WRITE_REGS, out, pos);
      break;
    }

    case OMNIHAND_DBG_CMD_SCOPE_CONFIG:
      OmniHand_DebugScopeConfigure(pkt->payload, pkt->len);
      break;
    case OMNIHAND_DBG_CMD_SCOPE_START:
      OmniHand_DebugScopeStart();
      break;
    case OMNIHAND_DBG_CMD_SCOPE_STOP:
      OmniHand_DebugScopeStop(0U);
      OmniHand_DebugReplyStatus(OMNIHAND_DBG_CMD_SCOPE_STOP, OMNIHAND_DBG_STATUS_OK);
      break;
    case OMNIHAND_DBG_CMD_SCOPE_STATUS:
    {
      uint8_t out_len = 0U;
      OmniHand_DebugScopeBuildStatus(out, &out_len);
      (void)OmniHand_DebugTxFrame(OMNIHAND_DBG_CMD_SCOPE_STATUS, out, out_len);
      break;
    }
    default:
      OmniHand_DebugReplyStatus(pkt->cmd, OMNIHAND_DBG_STATUS_BAD_CMD);
      break;
  }
}

static void OmniHand_UartDrain(UART_HandleTypeDef *uart)
{
  OmniHandUartPort_t port;

  if (uart == NULL)
  {
    return;
  }

  if ((OmniHand_UartPortFromHandle(uart, &port) != false) && (port != OMNIHAND_UART_RS485))
  {
    OmniHand_ServoStreamFlush(port);
  }
}

static uint8_t OmniHand_ServoChecksum(const uint8_t *frame, uint16_t len)
{
  uint8_t sum = 0U;

  for (uint16_t i = 0U; i < len; ++i)
  {
    sum = (uint8_t)(sum + frame[i]);
  }

  return (uint8_t)(~sum);
}

static uint16_t OmniHand_BuildServoSyncWriteFrame(uint8_t *frame,
                                                  uint16_t cap,
                                                  uint8_t addr,
                                                  const uint8_t *ids,
                                                  const uint8_t *data,
                                                  uint8_t count,
                                                  uint8_t data_len)
{
  uint16_t param_len;
  uint16_t pos = 0U;

  if ((frame == NULL) || (ids == NULL) || (data == NULL) || (count == 0U) || (data_len == 0U))
  {
    return 0U;
  }

  param_len = (uint16_t)(2U + ((uint16_t)count * ((uint16_t)data_len + 1U)));
  if ((uint16_t)(param_len + 6U) > cap)
  {
    return 0U;
  }

  frame[pos++] = OMNIHAND_SERVO_HDR;
  frame[pos++] = OMNIHAND_SERVO_HDR;
  frame[pos++] = OMNIHAND_SERVO_BROADCAST_ID;
  frame[pos++] = (uint8_t)(param_len + 2U);
  frame[pos++] = OMNIHAND_SERVO_INST_SYNC_WRITE;
  frame[pos++] = addr;
  frame[pos++] = data_len;

  for (uint8_t i = 0U; i < count; ++i)
  {
    frame[pos++] = ids[i];
    memcpy(&frame[pos], &data[(uint16_t)i * data_len], data_len);
    pos = (uint16_t)(pos + data_len);
  }

  frame[pos] = OmniHand_ServoChecksum(&frame[2], (uint16_t)(pos - 2U));
  ++pos;
  return pos;
}

static uint16_t OmniHand_BuildServoReadFrame(uint8_t *frame,
                                             uint16_t cap,
                                             uint8_t id,
                                             uint8_t addr,
                                             uint8_t data_len)
{
  if ((frame == NULL) || (cap < 8U) || (data_len == 0U))
  {
    return 0U;
  }

  frame[0] = OMNIHAND_SERVO_HDR;
  frame[1] = OMNIHAND_SERVO_HDR;
  frame[2] = id;
  frame[3] = 4U;
  frame[4] = OMNIHAND_SERVO_INST_READ;
  frame[5] = addr;
  frame[6] = data_len;
  frame[7] = OmniHand_ServoChecksum(&frame[2], 5U);
  return 8U;
}

static uint16_t OmniHand_BuildServoSyncReadFrame(uint8_t *frame,
                                                 uint16_t cap,
                                                 uint8_t addr,
                                                 const uint8_t *ids,
                                                 uint8_t count,
                                                 uint8_t data_len)
{
  uint16_t pos = 0U;
  uint16_t payload_len;

  if ((frame == NULL) || (ids == NULL) || (count == 0U) || (data_len == 0U))
  {
    return 0U;
  }

  payload_len = (uint16_t)(count + 4U);
  if ((uint16_t)(payload_len + 4U) > cap)
  {
    return 0U;
  }

  frame[pos++] = OMNIHAND_SERVO_HDR;
  frame[pos++] = OMNIHAND_SERVO_HDR;
  frame[pos++] = OMNIHAND_SERVO_BROADCAST_ID;
  frame[pos++] = (uint8_t)payload_len;
  frame[pos++] = OMNIHAND_SERVO_INST_SYNC_READ;
  frame[pos++] = addr;
  frame[pos++] = data_len;
  for (uint8_t i = 0U; i < count; ++i)
  {
    frame[pos++] = ids[i];
  }

  frame[pos] = OmniHand_ServoChecksum(&frame[2], (uint16_t)(pos - 2U));
  ++pos;
  return pos;
}

static HAL_StatusTypeDef OmniHand_ServoReadPacket(UART_HandleTypeDef *uart,
                                                  uint8_t expect_id,
                                                  uint8_t *data,
                                                  uint8_t data_len,
                                                  uint8_t *status)
{
  uint8_t head[3];
  uint8_t checksum;
  uint8_t calc;
  uint8_t match = 0U;

  if ((data == NULL) && (data_len > 0U))
  {
    return HAL_ERROR;
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_NONE);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_EXPECT_ID, expect_id);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_HEAD0, 0U);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_HEAD1, 0U);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_STATUS, 0U);

  while (match < 2U)
  {
    uint8_t byte;
    if (OmniHand_ServoRx(uart, &byte, 1U, OMNIHAND_SERVO_TIMEOUT_MS) != HAL_OK)
    {
      OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_WAIT_HDR_TIMEOUT);
      return HAL_TIMEOUT;
    }
    match = (byte == OMNIHAND_SERVO_HDR) ? (uint8_t)(match + 1U) : 0U;
  }

  if (OmniHand_ServoRx(uart, head, 3U, OMNIHAND_SERVO_TIMEOUT_MS) != HAL_OK)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_HEAD_TIMEOUT);
    return HAL_TIMEOUT;
  }
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_HEAD0, head[0]);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_HEAD1, head[1]);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_STATUS, head[2]);
  if (head[0] != expect_id)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_BAD_ID);
    return HAL_ERROR;
  }
  if (head[1] != (uint8_t)(data_len + 2U))
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_BAD_LEN);
    return HAL_ERROR;
  }

  if ((data_len > 0U) && (OmniHand_ServoRx(uart, data, data_len, OMNIHAND_SERVO_TIMEOUT_MS) != HAL_OK))
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_DATA_TIMEOUT);
    return HAL_TIMEOUT;
  }
  if (OmniHand_ServoRx(uart, &checksum, 1U, OMNIHAND_SERVO_TIMEOUT_MS) != HAL_OK)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_CSUM_TIMEOUT);
    return HAL_TIMEOUT;
  }

  calc = (uint8_t)(head[0] + head[1] + head[2]);
  for (uint8_t i = 0U; i < data_len; ++i)
  {
    calc = (uint8_t)(calc + data[i]);
  }
  calc = (uint8_t)(~calc);

  if (calc != checksum)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_BAD_CSUM);
    return HAL_ERROR;
  }

  if (status != NULL)
  {
    *status = head[2];
  }
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_OK);
  return HAL_OK;
}

static HAL_StatusTypeDef OmniHand_ServoReadPacketFromStream(OmniHandUartPort_t port,
                                                            uint8_t expect_id,
                                                            uint8_t *data,
                                                            uint8_t data_len,
                                                            uint8_t *status)
{
  uint8_t head[3];
  uint8_t checksum;
  uint8_t calc;
  uint8_t match = 0U;
  uint16_t guard = 0U;

  if (((data == NULL) && (data_len > 0U)) || (port == OMNIHAND_UART_RS485))
  {
    return HAL_ERROR;
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_NONE);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_EXPECT_ID, expect_id);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_HEAD0, 0U);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_HEAD1, 0U);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_STATUS, 0U);

  while (match < 2U)
  {
    uint8_t byte;
    if (OmniHand_ServoStreamPop(port, &byte) == false)
    {
      OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_WAIT_HDR_TIMEOUT);
      return HAL_TIMEOUT;
    }
    ++guard;
    if (guard > OMNIHAND_SERVO_STREAM_BUF_SIZE)
    {
      OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_BAD_CSUM);
      return HAL_ERROR;
    }
    match = (byte == OMNIHAND_SERVO_HDR) ? (uint8_t)(match + 1U) : 0U;
  }

  for (uint8_t i = 0U; i < sizeof(head); ++i)
  {
    if (OmniHand_ServoStreamPop(port, &head[i]) == false)
    {
      OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_HEAD_TIMEOUT);
      return HAL_TIMEOUT;
    }
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_HEAD0, head[0]);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_HEAD1, head[1]);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_STATUS, head[2]);
  if (head[0] != expect_id)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_BAD_ID);
    return HAL_ERROR;
  }
  if (head[1] != (uint8_t)(data_len + 2U))
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_BAD_LEN);
    return HAL_ERROR;
  }

  for (uint8_t i = 0U; i < data_len; ++i)
  {
    if (OmniHand_ServoStreamPop(port, &data[i]) == false)
    {
      OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_DATA_TIMEOUT);
      return HAL_TIMEOUT;
    }
  }
  if (OmniHand_ServoStreamPop(port, &checksum) == false)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_CSUM_TIMEOUT);
    return HAL_TIMEOUT;
  }

  calc = (uint8_t)(head[0] + head[1] + head[2]);
  for (uint8_t i = 0U; i < data_len; ++i)
  {
    calc = (uint8_t)(calc + data[i]);
  }
  calc = (uint8_t)(~calc);
  if (calc != checksum)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_BAD_CSUM);
    return HAL_ERROR;
  }

  if (status != NULL)
  {
    *status = head[2];
  }
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_OK);
  return HAL_OK;
}

static HAL_StatusTypeDef OmniHand_ServoWrite(UART_HandleTypeDef *uart,
                                              uint8_t id,
                                              uint8_t addr,
                                             const uint8_t *data,
                                             uint8_t data_len)
{
  uint8_t frame[6U + OMNIHAND_SERVO_PASSTHROUGH_MAX_DATA];
  uint8_t ack_status = 0U;
  uint8_t checksum;
  uint8_t pos = 0U;
  HAL_StatusTypeDef tx_status;
  HAL_StatusTypeDef ack_result;
  OmniHandUartPort_t port;

  if ((uart == NULL) || (data_len > OMNIHAND_SERVO_PASSTHROUGH_MAX_DATA))
  {
    return HAL_ERROR;
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_ID, id);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_ADDR, addr);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_LEN, data_len);

  OmniHand_UartDrain(uart);
  frame[pos++] = OMNIHAND_SERVO_HDR;
  frame[pos++] = OMNIHAND_SERVO_HDR;
  frame[pos++] = id;
  frame[pos++] = (uint8_t)(data_len + 3U);
  frame[pos++] = OMNIHAND_SERVO_INST_WRITE;
  frame[pos++] = addr;

  if ((data != NULL) && (data_len > 0U))
  {
    memcpy(&frame[pos], data, data_len);
    pos = (uint8_t)(pos + data_len);
  }

  checksum = OmniHand_ServoChecksum(&frame[2], (uint16_t)(pos - 2U));
  frame[pos] = checksum;
  ++pos;

  if (OmniHand_UartPortFromHandle(uart, &port) == false)
  {
    OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_SERVO_WRITE_TX_STATUS, HAL_ERROR);
    return HAL_ERROR;
  }
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_PORT, port);
  tx_status = OmniHand_UartTxDma(port, frame, pos, OMNIHAND_SERVO_TIMEOUT_MS);
  OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_SERVO_WRITE_TX_STATUS, tx_status);
  if (tx_status != HAL_OK)
  {
    return HAL_ERROR;
  }

  ack_result = OmniHand_ServoReadPacket(uart, id, NULL, 0U, &ack_status);
  if (ack_result == HAL_TIMEOUT)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_ACK_TIMEOUT_ACCEPTED);
    return HAL_OK;
  }
  if (ack_result != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (ack_status != 0U)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_ACK_STATUS_NONZERO);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_STATUS, ack_status);
    return HAL_ERROR;
  }

  return HAL_OK;
}

static HAL_StatusTypeDef OmniHand_ServoRead(UART_HandleTypeDef *uart,
                                            uint8_t id,
                                            uint8_t addr,
                                            uint8_t *data,
                                            uint8_t data_len)
{
  uint8_t frame[8];
  uint8_t status = 0U;

  if ((uart == NULL) || (data == NULL) || (data_len == 0U))
  {
    return HAL_ERROR;
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_READ_ID, id);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_READ_ADDR, addr);

  OmniHand_UartDrain(uart);
  frame[0] = OMNIHAND_SERVO_HDR;
  frame[1] = OMNIHAND_SERVO_HDR;
  frame[2] = id;
  frame[3] = 4U;
  frame[4] = OMNIHAND_SERVO_INST_READ;
  frame[5] = addr;
  frame[6] = data_len;
  frame[7] = OmniHand_ServoChecksum(&frame[2], 5U);

  {
    OmniHandUartPort_t port;
    if ((OmniHand_UartPortFromHandle(uart, &port) == false) ||
        (OmniHand_UartTxDma(port, frame, sizeof(frame), OMNIHAND_SERVO_TIMEOUT_MS) != HAL_OK))
    {
      OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_SERVO_READ_STATUS, HAL_ERROR);
      return HAL_ERROR;
    }
  }
  if (OmniHand_ServoReadPacket(uart, id, data, data_len, &status) != HAL_OK)
  {
    OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_SERVO_READ_STATUS, HAL_ERROR);
    return HAL_ERROR;
  }
  if (status != 0U)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_STATUS, status);
    OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_SERVO_READ_STATUS, HAL_ERROR);
    return HAL_ERROR;
  }

  OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_SERVO_READ_STATUS, HAL_OK);
  return HAL_OK;
}

static HAL_StatusTypeDef OmniHand_SendTorqueEnableSyncWrite(OmniHandBusType_t bus,
                                                            OmniHandUartPort_t port,
                                                            uint8_t reg,
                                                            uint8_t enable)
{
  uint8_t frame[OMNIHAND_HLS_FAST_TX_BUF_SIZE];
  uint8_t ids[OMNIHAND_AXIS_COUNT];
  uint8_t axes[OMNIHAND_AXIS_COUNT];
  uint8_t payload[OMNIHAND_AXIS_COUNT];
  uint8_t count = 0U;
  uint16_t tx_len;
  HAL_StatusTypeDef status;

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    if (k_axis_cfg[i].bus == bus)
    {
      ids[count] = k_axis_cfg[i].servo_id;
      axes[count] = i;
      payload[count] = enable ? 1U : 0U;
      ++count;
    }
  }

  if (count == 0U)
  {
    return HAL_OK;
  }

  OmniHand_ServoStreamFlush(port);
  tx_len = OmniHand_BuildServoSyncWriteFrame(frame,
                                             sizeof(frame),
                                             reg,
                                             ids,
                                             payload,
                                             count,
                                             1U);
  if (tx_len == 0U)
  {
    status = HAL_ERROR;
  }
  else
  {
    status = OmniHand_UartTxDma(port, frame, tx_len, OMNIHAND_SERVO_TIMEOUT_MS);
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_PORT, port);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_ID, OMNIHAND_SERVO_BROADCAST_ID);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_ADDR, reg);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_LEN, 1U);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_SYNC_WRITE_NO_ACK);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_STATUS, 0U);
  for (uint8_t i = 0U; i < count; ++i)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_MODE_STATUS_BASE + axes[i],
                         ((uint32_t)(enable != 0U) << 31U) |
                         (6UL << 24U) |
                         OmniHand_DbgBuildWriteTrace(status));
  }

  return status;
}

static HAL_StatusTypeDef OmniHand_SetTorqueEnable(uint8_t enable)
{
  HAL_StatusTypeDef status = HAL_OK;
  uint8_t previous_pause = 0U;

  OmniHand_PauseServoBusForDirectAccess(&previous_pause);

  if (OmniHand_SendTorqueEnableSyncWrite(OMNIHAND_BUS_HLS,
                                         OMNIHAND_UART_HLS,
                                         OMNIHAND_HLS_REG_TORQUE_ENABLE,
                                         enable) != HAL_OK)
  {
    status = HAL_ERROR;
  }

  if (OmniHand_SendTorqueEnableSyncWrite(OMNIHAND_BUS_SCS,
                                         OMNIHAND_UART_SCS,
                                         OMNIHAND_SCS_REG_TORQUE_ENABLE,
                                         enable) != HAL_OK)
  {
    status = HAL_ERROR;
  }

  OmniHand_ResumeServoBusAfterDirectAccess(previous_pause);

  OmniHand_DbgStoreControlState();
  if (status != HAL_OK)
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_ACTUATOR);
  }

  OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_TORQUE_ENABLE_STATUS, status);
  return status;
}

static void OmniHand_PauseServoBusForDirectAccess(uint8_t *previous_pause)
{
  uint32_t primask;

  if (previous_pause == NULL)
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  *previous_pause = g_omnihand.servo_bus_pause;
  g_omnihand.servo_bus_pause = 1U;
  g_omnihand.hls_pending_count = 0U;
  g_omnihand.hls_ready_count = 0U;
  g_omnihand.hls_ready_rd = 0U;
  g_omnihand.hls_ready_wr = 0U;
  g_omnihand.scs_pending_valid = 0U;
  g_omnihand.scs_pending_count = 0U;
  g_omnihand.scs_deferred_write_len = 0U;
  if (primask == 0U)
  {
    __enable_irq();
  }

  osDelay(OMNIHAND_SCS_SERVICE_PERIOD_MS + 1U);
  OmniHand_ServoStreamFlush(OMNIHAND_UART_HLS);
  OmniHand_ServoStreamFlush(OMNIHAND_UART_SCS);
}

static void OmniHand_ResumeServoBusAfterDirectAccess(uint8_t previous_pause)
{
  g_omnihand.servo_bus_pause = previous_pause;
}

static HAL_StatusTypeDef OmniHand_BroadcastTorqueDisable(void)
{
  HAL_StatusTypeDef status = HAL_OK;
  uint8_t reg_value = 0U;

  if (OmniHand_ServoWrite(g_omnihand.hw.hls_uart,
                          OMNIHAND_SERVO_BROADCAST_ID,
                          OMNIHAND_HLS_REG_TORQUE_ENABLE,
                          &reg_value,
                          1U) != HAL_OK)
  {
    status = HAL_ERROR;
  }

  if (OmniHand_ServoWrite(g_omnihand.hw.scs_uart,
                          OMNIHAND_SERVO_BROADCAST_ID,
                          OMNIHAND_SCS_REG_TORQUE_ENABLE,
                          &reg_value,
                          1U) != HAL_OK)
  {
    status = HAL_ERROR;
  }

  OmniHand_DbgStoreStatus(OMNIHAND_DBG_LAST_TORQUE_ENABLE_STATUS, status);
  return status;
}

static HAL_StatusTypeDef OmniHand_StartupTorqueDisable(uint8_t attempts)
{
  HAL_StatusTypeDef status = HAL_OK;
  uint8_t count = (attempts == 0U) ? 1U : attempts;

  for (uint8_t i = 0U; i < count; ++i)
  {
    if (OmniHand_BroadcastTorqueDisable() != HAL_OK)
    {
      status = HAL_ERROR;
    }

    if ((i + 1U) < count)
    {
      osDelay(2U);
    }
  }

  return status;
}

static void OmniHand_BuildScsRuntimeLimitPayload(uint8_t axis_index, uint8_t *out)
{
  OmniHandAxisLimit_t limit;

  if (out == NULL)
  {
    return;
  }

  OmniHand_GetAxisLimit(axis_index, &limit);
  OmniHand_WriteU16Be(&out[0], (uint16_t)OmniHand_ClampI16(limit.physical_min, 0, (int16_t)OMNIHAND_SCS_PHYSICAL_MAX_POSITION));
  OmniHand_WriteU16Be(&out[2], (uint16_t)OmniHand_ClampI16(limit.physical_max, 0, (int16_t)OMNIHAND_SCS_PHYSICAL_MAX_POSITION));
}

static HAL_StatusTypeDef OmniHand_ScsSetPwmMode(uint8_t enable)
{
  HAL_StatusTypeDef status = HAL_OK;
  uint8_t lock = 1U;
  uint8_t zero_limits[4] = { 0U, 0U, 0U, 0U };

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t runtime_limits[4];
    const uint8_t *limits = zero_limits;
    HAL_StatusTypeDef step_status;
    uint32_t trace = ((uint32_t)(enable != 0U) << 31U);

    if (k_axis_cfg[i].bus != OMNIHAND_BUS_SCS)
    {
      continue;
    }

    if (enable == 0U)
    {
      OmniHand_BuildScsRuntimeLimitPayload(i, runtime_limits);
      limits = runtime_limits;
    }

    /* Keep LOCK=1 here: SCSCL applies writes to EEPROM addresses at runtime
       without burning them into EEPROM, matching the vendor PWMMode() usage. */
    step_status = OmniHand_ServoWrite(g_omnihand.hw.scs_uart, k_axis_cfg[i].servo_id, OMNIHAND_SCS_REG_LOCK, &lock, 1U);
    if (step_status != HAL_OK)
    {
      trace |= (1UL << 24U) | OmniHand_DbgBuildWriteTrace(step_status);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_MODE_STATUS_BASE + i, trace);
      status = HAL_ERROR;
      continue;
    }
    step_status = OmniHand_ServoWrite(g_omnihand.hw.scs_uart, k_axis_cfg[i].servo_id, OMNIHAND_SCS_REG_MIN_ANGLE_LIMIT, limits, 4U);
    if (step_status != HAL_OK)
    {
      trace |= (2UL << 24U) | OmniHand_DbgBuildWriteTrace(step_status);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_MODE_STATUS_BASE + i, trace);
      status = HAL_ERROR;
    }
    else if ((trace & 0x7F000000UL) == 0U)
    {
      uint8_t verify_limits[4] = { 0U };
      step_status = OmniHand_ServoRead(g_omnihand.hw.scs_uart,
                                       k_axis_cfg[i].servo_id,
                                       OMNIHAND_SCS_REG_MIN_ANGLE_LIMIT,
                                       verify_limits,
                                       sizeof(verify_limits));
      if ((step_status != HAL_OK) || (memcmp(verify_limits, limits, sizeof(verify_limits)) != 0))
      {
        trace |= (4UL << 24U) | OmniHand_DbgBuildWriteTrace(step_status);
        status = HAL_ERROR;
      }
      else
      {
        trace |= (3UL << 24U) | OmniHand_DbgBuildWriteTrace(step_status);
      }
      OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_MODE_STATUS_BASE + i, trace);
    }
  }

  if (status != HAL_OK)
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_ACTUATOR);
  }

  return status;
}

static HAL_StatusTypeDef OmniHand_ClearPureForceTargets(void)
{
  HAL_StatusTypeDef status = HAL_OK;
  uint8_t zero_hls[2] = { 0U, 0U };
  uint8_t zero_scs[2] = { 0U, 0U };

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    HAL_StatusTypeDef axis_status;
    if (k_axis_cfg[i].bus == OMNIHAND_BUS_HLS)
    {
      axis_status = OmniHand_ServoWrite(g_omnihand.hw.hls_uart,
                                        k_axis_cfg[i].servo_id,
                                        OMNIHAND_HLS_REG_TARGET_TORQUE,
                                        zero_hls,
                                        sizeof(zero_hls));
      OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_CLEAR_STATUS_BASE + i, OmniHand_DbgBuildWriteTrace(axis_status));
      if (axis_status != HAL_OK)
      {
        status = HAL_ERROR;
      }
    }
    else
    {
      axis_status = OmniHand_ServoWrite(g_omnihand.hw.scs_uart,
                                        k_axis_cfg[i].servo_id,
                                        OMNIHAND_SCS_REG_GOAL_TIME,
                                        zero_scs,
                                        sizeof(zero_scs));
      OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_CLEAR_STATUS_BASE + i, OmniHand_DbgBuildWriteTrace(axis_status));
      if (axis_status != HAL_OK)
      {
        status = HAL_ERROR;
      }
    }
  }

  OmniHand_DbgStoreStatus(OMNIHAND_DBG_CLEAR_TARGETS_STATUS, status);
  return status;
}

static HAL_StatusTypeDef OmniHand_VerifyHlsMode(uint8_t expected_mode)
{
  HAL_StatusTypeDef status = HAL_OK;

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t mode = 0xFFU;
    HAL_StatusTypeDef axis_status;

    if (k_axis_cfg[i].bus != OMNIHAND_BUS_HLS)
    {
      continue;
    }

    axis_status = OmniHand_ServoRead(g_omnihand.hw.hls_uart,
                                     k_axis_cfg[i].servo_id,
                                     OMNIHAND_HLS_REG_MODE,
                                     &mode,
                                     1U);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_MODE_STATUS_BASE + i,
                         ((uint32_t)(expected_mode == OMNIHAND_HLS_MODE_CONST_CURRENT) << 31U) |
                         (5UL << 24U) |
                         ((uint32_t)mode << 16U) |
                         (OmniHand_DbgBuildWriteTrace(axis_status) & 0x0000FFFFUL));
    if ((axis_status != HAL_OK) || (mode != expected_mode))
    {
      status = HAL_ERROR;
    }
  }

  if (status != HAL_OK)
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_ACTUATOR);
  }
  return status;
}

static HAL_StatusTypeDef OmniHand_PreloadPositionTargets(void)
{
  HAL_StatusTypeDef status = HAL_OK;

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint16_t logical_position = OmniHand_ClampU16(g_omnihand.last_position_cmd[i],
                                                  k_axis_cfg[i].min_position,
                                                  k_axis_cfg[i].max_position);
    uint16_t physical_position = (g_control.calibration_mode != 0U) ?
                                 OmniHand_ClampU16(logical_position, 0U, OmniHand_PhysicalPositionMax(k_axis_cfg[i].bus)) :
                                 OmniHand_LogicalToPhysicalPosition(i, logical_position);

    if (k_axis_cfg[i].bus == OMNIHAND_BUS_HLS)
    {
      uint8_t payload[7];
      uint16_t current_limit = OmniHand_HlsTargetCurrentLimit(i);
      uint16_t torque_raw = OmniHand_ClampU16(g_omnihand.last_torque_limit[i], 0U, current_limit);
      uint16_t speed_raw = OmniHand_PositionSpeedRaw(OMNIHAND_BUS_HLS, g_omnihand.last_speed_cmd[i]);
      HAL_StatusTypeDef axis_status;

      payload[0] = g_cfg.pos_mode_accel;
      OmniHand_WriteU16Le(&payload[1], physical_position);
      OmniHand_WriteU16Le(&payload[3], torque_raw);
      OmniHand_WriteU16Le(&payload[5], speed_raw);
      axis_status = OmniHand_ServoWrite(g_omnihand.hw.hls_uart,
                                        k_axis_cfg[i].servo_id,
                                        OMNIHAND_HLS_REG_ACC,
                                        payload,
                                        sizeof(payload));
      OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_FORCE_WRITE_STATUS_BASE + i,
                           OmniHand_DbgBuildWriteTrace(axis_status));
      if (axis_status != HAL_OK)
      {
        status = HAL_ERROR;
      }
    }
    else
    {
      uint8_t payload[6];
      uint16_t speed_raw = OmniHand_PositionSpeedRaw(OMNIHAND_BUS_SCS, g_omnihand.last_speed_cmd[i]);
      HAL_StatusTypeDef axis_status;

      OmniHand_WriteU16Be(&payload[0], physical_position);
      OmniHand_WriteU16Be(&payload[2], 0U);
      OmniHand_WriteU16Be(&payload[4], speed_raw);
      axis_status = OmniHand_ServoWrite(g_omnihand.hw.scs_uart,
                                        k_axis_cfg[i].servo_id,
                                        OMNIHAND_SCS_REG_GOAL_POSITION,
                                        payload,
                                        sizeof(payload));
      OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_FORCE_WRITE_STATUS_BASE + i,
                           OmniHand_DbgBuildWriteTrace(axis_status));
      if (axis_status != HAL_OK)
      {
        status = HAL_ERROR;
      }
    }
  }

  if (status != HAL_OK)
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_ACTUATOR);
  }
  return status;
}

static HAL_StatusTypeDef OmniHand_SetPureForceMode(uint8_t enable)
{
  HAL_StatusTypeDef status = HAL_OK;
  uint8_t hls_mode = (enable != 0U) ? OMNIHAND_HLS_MODE_CONST_CURRENT : OMNIHAND_HLS_MODE_POSITION;
  uint8_t restore_torque = ((g_control.torque_enable != 0U) || (g_omnihand.enable_state != 0U)) ? 1U : 0U;
  uint8_t previous_pause = 0U;

  OmniHand_DbgStoreU32(OMNIHAND_DBG_FORCE_MODE_REQUEST, enable);
  OmniHand_PauseServoBusForDirectAccess(&previous_pause);

  if (restore_torque != 0U)
  {
    if (OmniHand_SetTorqueEnable(0U) != HAL_OK)
    {
      status = HAL_ERROR;
    }
  }

  /* Zero all output targets before switching modes so HLS 0x2C does not
     momentarily reuse the old position-mode torque limit as a current command. */
  if (OmniHand_ClearPureForceTargets() != HAL_OK)
  {
    status = HAL_ERROR;
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    HAL_StatusTypeDef axis_status;
    if (k_axis_cfg[i].bus != OMNIHAND_BUS_HLS)
    {
      continue;
    }

    axis_status = OmniHand_ServoWrite(g_omnihand.hw.hls_uart, k_axis_cfg[i].servo_id, OMNIHAND_HLS_REG_MODE, &hls_mode, 1U);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_MODE_STATUS_BASE + i,
                         ((uint32_t)(enable != 0U) << 31U) | (1UL << 24U) | OmniHand_DbgBuildWriteTrace(axis_status));
    if (axis_status != HAL_OK)
    {
      status = HAL_ERROR;
    }
  }

  if (OmniHand_ScsSetPwmMode(enable) != HAL_OK)
  {
    status = HAL_ERROR;
  }

  if ((status == HAL_OK) && (OmniHand_VerifyHlsMode(hls_mode) != HAL_OK))
  {
    status = HAL_ERROR;
  }

  if ((enable != 0U) && (status == HAL_OK) && (OmniHand_ClearPureForceTargets() != HAL_OK))
  {
    status = HAL_ERROR;
  }
  else if ((enable == 0U) && (status == HAL_OK) && (OmniHand_PreloadPositionTargets() != HAL_OK))
  {
    status = HAL_ERROR;
  }

  if (status == HAL_OK)
  {
    g_omnihand.pure_force_mode = enable ? 1U : 0U;
    if (restore_torque != 0U)
    {
      g_control.torque_enable = 1U;
    }
  }
  else
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_ACTUATOR);
  }

  if (restore_torque != 0U)
  {
    g_control.torque_enable = 1U;
    g_control.torque_sync_pending = 1U;
  }

  OmniHand_ResumeServoBusAfterDirectAccess(previous_pause);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_PURE_FORCE_MODE, g_omnihand.pure_force_mode);
  OmniHand_DbgStoreControlState();
  OmniHand_DbgStoreStatus(OMNIHAND_DBG_SET_PURE_FORCE_STATUS, status);
  return status;
}

static int16_t OmniHand_ComputeFrictionComp(int16_t speed, float coeff)
{
  float comp_f;
  int32_t comp;

  if (coeff <= 0.0f)
  {
    return 0;
  }

  if ((speed > -OMNIHAND_FRICTION_COMP_SPEED_DEADBAND) &&
      (speed < OMNIHAND_FRICTION_COMP_SPEED_DEADBAND))
  {
    return 0;
  }

  comp_f = (float)speed * coeff;
  comp = (int32_t)((comp_f >= 0.0f) ? (comp_f + 0.5f) : (comp_f - 0.5f));
  if (comp < -2047L)
  {
    comp = -2047L;
  }
  else if (comp > 2047L)
  {
    comp = 2047L;
  }

  return (int16_t)comp;
}

static int16_t OmniHand_ApplyFrictionComp(uint8_t axis_index, int16_t command, int16_t limit)
{
  int16_t comp;
  int32_t out;
  int16_t abs_limit;

  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return command;
  }

  abs_limit = (limit < 0) ? (int16_t)(-limit) : limit;
  comp = OmniHand_ComputeFrictionComp(g_omnihand.axis_state[axis_index].speed,
                                      g_control.friction_comp_coeff[axis_index]);
  out = (int32_t)command + (int32_t)comp;
  if (out < -(int32_t)abs_limit)
  {
    out = -(int32_t)abs_limit;
  }
  else if (out > (int32_t)abs_limit)
  {
    out = (int32_t)abs_limit;
  }

  return (int16_t)out;
}

static void OmniHand_SyncPositionTargetsToCurrentMask(uint32_t mask)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    if ((mask & (1UL << i)) == 0U)
    {
      continue;
    }

    if (g_omnihand.axis_state[i].online == 0U)
    {
      continue;
    }

    g_omnihand.last_position_cmd[i] =
      (uint16_t)OmniHand_ClampI16(g_omnihand.axis_state[i].position,
                                  (int16_t)OMNIHAND_LOGICAL_MIN_POSITION,
                                  (int16_t)OMNIHAND_LOGICAL_MAX_POSITION);
  }
}

static void OmniHand_SyncPositionTargetsToCurrent(void)
{
  OmniHand_SyncPositionTargetsToCurrentMask((1UL << OMNIHAND_AXIS_COUNT) - 1UL);
}

static HAL_StatusTypeDef OmniHand_HlsWriteEeprom(UART_HandleTypeDef *uart, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t data_len)
{
  uint8_t unlock = 0U;
  uint8_t lock = 1U;
  HAL_StatusTypeDef status;
  HAL_StatusTypeDef lock_status;

  status = OmniHand_ServoWrite(uart, id, OMNIHAND_HLS_REG_EEPROM_LOCK, &unlock, 1U);
  if (status == HAL_OK)
  {
    status = OmniHand_ServoWrite(uart, id, addr, data, data_len);
  }
  lock_status = OmniHand_ServoWrite(uart, id, OMNIHAND_HLS_REG_EEPROM_LOCK, &lock, 1U);

  return ((status == HAL_OK) && (lock_status == HAL_OK)) ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef OmniHand_ScsWriteEeprom(UART_HandleTypeDef *uart, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t data_len)
{
  uint8_t unlock = 0U;
  uint8_t lock = 1U;
  HAL_StatusTypeDef status;
  HAL_StatusTypeDef lock_status;

  status = OmniHand_ServoWrite(uart, id, OMNIHAND_SCS_REG_LOCK, &unlock, 1U);
  if (status == HAL_OK)
  {
    status = OmniHand_ServoWrite(uart, id, addr, data, data_len);
  }
  lock_status = OmniHand_ServoWrite(uart, id, OMNIHAND_SCS_REG_LOCK, &lock, 1U);

  return ((status == HAL_OK) && (lock_status == HAL_OK)) ? HAL_OK : HAL_ERROR;
}

static uint8_t OmniHand_SetServoPassthroughMode(uint8_t enable, uint8_t bus, uint8_t servo_id)
{
  uint8_t previous_pause = 1U;
  HAL_StatusTypeDef disable_status;

  if (enable != 0U)
  {
    if (bus > (uint8_t)OMNIHAND_BUS_SCS)
    {
      return OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_BUS;
    }
    if (servo_id >= OMNIHAND_SERVO_BROADCAST_ID)
    {
      return OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_ID;
    }

    /* Publish the exclusive mode before waiting so both timer ISRs stop
     * starting new bus transactions immediately. */
    g_omnihand.servo_passthrough_mode = 1U;
    g_omnihand.servo_bus_pause = 1U;
    OmniHand_PauseServoBusForDirectAccess(&previous_pause);

    g_omnihand.enable_state = 0U;
    g_omnihand.pure_force_mode = 0U;
    g_control.torque_enable = 0U;
    g_control.torque_sync_pending = 0U;
    g_control.mode_sync_pending = 0U;
    g_control.calibration_mode = 0U;
    g_control.servo_mode = OMNIHAND_HLS_MODE_POSITION;
    g_control.position_dirty_mask = 0U;
    g_control.force_dirty_mask = 0U;
    memset(g_omnihand.last_force_cmd, 0, sizeof(g_omnihand.last_force_cmd));
    g_debug_session_until_ms = 0U;
    OmniHand_DebugScopeEmergencyStop();
    g_omnihand.servo_passthrough_bus = bus;
    g_omnihand.servo_passthrough_id = servo_id;
    OmniHand_PublishCommandCache();

    disable_status = OmniHand_BroadcastTorqueDisable();
    OmniHand_ServoStreamFlush(OMNIHAND_UART_HLS);
    OmniHand_ServoStreamFlush(OMNIHAND_UART_SCS);
    return (disable_status == HAL_OK) ?
           OMNIHAND_SERVO_PASSTHROUGH_RESULT_OK :
           OMNIHAND_SERVO_PASSTHROUGH_RESULT_IO;
  }

  if (g_omnihand.servo_passthrough_mode == 0U)
  {
    return OMNIHAND_SERVO_PASSTHROUGH_RESULT_OK;
  }

  OmniHand_PauseServoBusForDirectAccess(&previous_pause);
  disable_status = OmniHand_BroadcastTorqueDisable();
  g_omnihand.enable_state = 0U;
  g_omnihand.pure_force_mode = 0U;
  g_control.torque_enable = 0U;
  g_control.servo_mode = OMNIHAND_HLS_MODE_POSITION;
  OmniHand_SyncPositionTargetsToCurrent();
  g_control.position_dirty_mask = 0U;
  g_control.force_dirty_mask = 0U;
  g_control.mode_sync_pending = 1U;
  g_control.pos_mode_profile_sync_pending = 1U;
  g_control.torque_sync_pending = 1U;
  g_omnihand.servo_passthrough_mode = 0U;
  g_omnihand.servo_bus_pause = 1U;
  OmniHand_PublishCommandCache();

  return (disable_status == HAL_OK) ?
         OMNIHAND_SERVO_PASSTHROUGH_RESULT_OK :
         OMNIHAND_SERVO_PASSTHROUGH_RESULT_IO;
}

static uint8_t OmniHand_ServoPassthroughRead(const OmniHandHostMessage_t *msg,
                                             uint8_t *out,
                                             uint8_t *reply_len)
{
  uint8_t addr = 0U;
  uint8_t data_len = 0U;
  HAL_StatusTypeDef io_status = HAL_ERROR;
  UART_HandleTypeDef *uart = NULL;
  uint8_t result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_OK;

  if ((msg == NULL) || (out == NULL) || (reply_len == NULL))
  {
    return OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_LEN;
  }
  if (msg->len >= 1U)
  {
    addr = msg->payload[0];
  }
  if (msg->len >= 2U)
  {
    data_len = msg->payload[1];
  }

  if (g_omnihand.servo_passthrough_mode == 0U)
  {
    result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_INACTIVE;
  }
  else if (msg->len != 2U)
  {
    result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_LEN;
  }
  else if ((data_len == 0U) || (data_len > OMNIHAND_SERVO_PASSTHROUGH_MAX_DATA))
  {
    result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_DATA_LEN;
  }
  else
  {
    uart = (g_omnihand.servo_passthrough_bus == (uint8_t)OMNIHAND_BUS_HLS) ?
           g_omnihand.hw.hls_uart : g_omnihand.hw.scs_uart;
    io_status = OmniHand_ServoRead(uart,
                                   g_omnihand.servo_passthrough_id,
                                   addr,
                                   &out[8],
                                   data_len);
    if (io_status != HAL_OK)
    {
      result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_IO;
    }
  }

  out[0] = result;
  out[1] = g_omnihand.servo_passthrough_bus;
  out[2] = g_omnihand.servo_passthrough_id;
  out[3] = addr;
  out[4] = data_len;
  out[5] = (uint8_t)io_status;
  out[6] = (uint8_t)(g_omnihand_dbg[OMNIHAND_DBG_LAST_SERVO_PKT_RESULT] & 0xFFU);
  out[7] = (uint8_t)(g_omnihand_dbg[OMNIHAND_DBG_LAST_SERVO_PKT_STATUS] & 0xFFU);
  *reply_len = (result == OMNIHAND_SERVO_PASSTHROUGH_RESULT_OK) ? (uint8_t)(8U + data_len) : 8U;
  return result;
}

static uint8_t OmniHand_ServoPassthroughWrite(const OmniHandHostMessage_t *msg,
                                              uint8_t *out,
                                              uint8_t *reply_len)
{
  uint8_t addr = 0U;
  uint8_t flags = 0U;
  uint8_t data_len = 0U;
  uint8_t original_id;
  uint8_t active_id;
  uint8_t lock_addr;
  uint8_t unlock = 0U;
  uint8_t lock = 1U;
  HAL_StatusTypeDef io_status = HAL_ERROR;
  HAL_StatusTypeDef relock_status = HAL_OK;
  UART_HandleTypeDef *uart = NULL;
  uint8_t result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_OK;

  if ((msg == NULL) || (out == NULL) || (reply_len == NULL))
  {
    return OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_LEN;
  }
  if (msg->len >= 1U)
  {
    addr = msg->payload[0];
  }
  if (msg->len >= 2U)
  {
    flags = msg->payload[1];
  }
  if (msg->len >= 3U)
  {
    data_len = msg->payload[2];
  }

  if (g_omnihand.servo_passthrough_mode == 0U)
  {
    result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_INACTIVE;
  }
  else if ((flags & (uint8_t)~OMNIHAND_SERVO_PASSTHROUGH_FLAG_EEPROM) != 0U)
  {
    result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_FLAGS;
  }
  else if ((data_len == 0U) || (data_len > OMNIHAND_SERVO_PASSTHROUGH_MAX_DATA))
  {
    result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_DATA_LEN;
  }
  else if ((msg->len != (uint8_t)(3U + data_len)))
  {
    result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_LEN;
  }
  else
  {
    uart = (g_omnihand.servo_passthrough_bus == (uint8_t)OMNIHAND_BUS_HLS) ?
           g_omnihand.hw.hls_uart : g_omnihand.hw.scs_uart;
    lock_addr = (g_omnihand.servo_passthrough_bus == (uint8_t)OMNIHAND_BUS_HLS) ?
                OMNIHAND_HLS_REG_EEPROM_LOCK : OMNIHAND_SCS_REG_LOCK;
    original_id = g_omnihand.servo_passthrough_id;
    active_id = original_id;

    if ((flags & OMNIHAND_SERVO_PASSTHROUGH_FLAG_EEPROM) != 0U)
    {
      io_status = OmniHand_ServoWrite(uart, original_id, lock_addr, &unlock, 1U);
      if (io_status == HAL_OK)
      {
        io_status = OmniHand_ServoWrite(uart, original_id, addr, &msg->payload[3], data_len);
        if ((io_status == HAL_OK) && (addr == 0x05U) && (data_len == 1U) &&
            (msg->payload[3] < OMNIHAND_SERVO_BROADCAST_ID))
        {
          active_id = msg->payload[3];
        }
      }
      relock_status = OmniHand_ServoWrite(uart, active_id, lock_addr, &lock, 1U);
      if ((io_status == HAL_OK) && (relock_status != HAL_OK))
      {
        io_status = relock_status;
      }
    }
    else
    {
      io_status = OmniHand_ServoWrite(uart, original_id, addr, &msg->payload[3], data_len);
      if ((io_status == HAL_OK) && (addr == 0x05U) && (data_len == 1U) &&
          (msg->payload[3] < OMNIHAND_SERVO_BROADCAST_ID))
      {
        active_id = msg->payload[3];
      }
    }

    if (io_status == HAL_OK)
    {
      g_omnihand.servo_passthrough_id = active_id;
    }
    else
    {
      result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_IO;
    }
  }

  out[0] = result;
  out[1] = g_omnihand.servo_passthrough_bus;
  out[2] = g_omnihand.servo_passthrough_id;
  out[3] = addr;
  out[4] = flags;
  out[5] = data_len;
  out[6] = (uint8_t)io_status;
  out[7] = (uint8_t)(g_omnihand_dbg[OMNIHAND_DBG_LAST_SERVO_PKT_RESULT] & 0xFFU);
  out[8] = (uint8_t)(g_omnihand_dbg[OMNIHAND_DBG_LAST_SERVO_PKT_STATUS] & 0xFFU);
  *reply_len = 9U;
  return result;
}

static HAL_StatusTypeDef OmniHand_WriteAxisTorqueLimitCurrent(uint8_t axis_index, uint16_t value)
{
  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return HAL_ERROR;
  }

  if (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_HLS)
  {
    uint8_t payload[2];
    (void)value;
    OmniHand_WriteU16Le(payload, OMNIHAND_PWM_LIMIT_FULL);
    return OmniHand_ServoWrite(g_omnihand.hw.hls_uart, k_axis_cfg[axis_index].servo_id, OMNIHAND_HLS_REG_TORQUE_LIMIT, payload, sizeof(payload));
  }

  {
    uint8_t lock = 1U;
    uint8_t payload[2];

    (void)value;
    OmniHand_WriteU16Be(payload, OmniHand_ScsTargetPwmLimit(axis_index));
    if (OmniHand_ServoWrite(g_omnihand.hw.scs_uart,
                            k_axis_cfg[axis_index].servo_id,
                            OMNIHAND_SCS_REG_LOCK,
                            &lock,
                            sizeof(lock)) != HAL_OK)
    {
      return HAL_ERROR;
    }
    return OmniHand_ServoWrite(g_omnihand.hw.scs_uart,
                               k_axis_cfg[axis_index].servo_id,
                               OMNIHAND_SCS_REG_MAX_TORQUE,
                               payload,
                               sizeof(payload));
  }
}

static void OmniHand_ServiceControl(void)
{
  OmniHandPendingFeedback_t hls_feedback;
  uint8_t hls_rx_snapshot[OMNIHAND_SERVO_STREAM_BUF_SIZE];
  uint16_t hls_rx_len = 0U;
  uint8_t hls_feedback_valid;

  if (g_omnihand.servo_passthrough_mode != 0U)
  {
    return;
  }

  OmniHand_ServiceScsRxIdle();
  OmniHand_ServiceScsFastTimeout();

  hls_feedback_valid = OmniHand_TakePendingHlsFeedback(&hls_feedback,
                                                       hls_rx_snapshot,
                                                       sizeof(hls_rx_snapshot),
                                                       &hls_rx_len);
  if ((hls_feedback_valid == 0U) &&
      (g_control.mode_sync_pending == 0U) &&
      (g_control.torque_sync_pending == 0U))
  {
    ++g_hls_wait_count;
    OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_WAIT_COUNT, g_hls_wait_count);
    OmniHand_DebugScopeSetError(OMNIHAND_DBG_SCOPE_ERR_HLS_WAIT);
    return;
  }

  if (g_control.mode_sync_pending != 0U)
  {
    HAL_StatusTypeDef mode_status;

    g_omnihand.servo_bus_pause = 1U;
    if (g_control.servo_mode == OMNIHAND_HLS_MODE_CONST_CURRENT)
    {
      mode_status = OmniHand_SetPureForceMode(1U);
    }
    else
    {
      mode_status = OmniHand_SetPureForceMode(0U);
    }

    if (mode_status == HAL_OK)
    {
      g_control.mode_sync_pending = 0U;
      if (g_control.torque_enable != 0U)
      {
        g_control.torque_sync_pending = 1U;
        g_omnihand.servo_bus_pause = 1U;
      }
      else
      {
        g_omnihand.servo_bus_pause = 0U;
      }
    }
    else
    {
      g_omnihand.servo_bus_pause = 0U;
    }
    OmniHand_DbgStoreControlState();
    goto maintenance_done;
  }

  if (g_control.torque_sync_pending != 0U)
  {
    if (OmniHand_SetTorqueEnable(g_control.torque_enable) == HAL_OK)
    {
      g_control.torque_sync_pending = 0U;
      g_omnihand.servo_bus_pause = 0U;
      OmniHand_DbgStoreControlState();
    }
    else
    {
      g_omnihand.servo_bus_pause = 0U;
      OmniHand_DbgStoreControlState();
    }
    goto maintenance_done;
  }

  if (g_control.torque_limit_dirty_mask != 0U)
  {
    uint32_t pending = g_control.torque_limit_dirty_mask;
    for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
    {
      if ((pending & (1UL << i)) == 0U)
      {
        continue;
      }
      if (OmniHand_WriteAxisTorqueLimitCurrent(i, g_control.torque_limit_current[i]) == HAL_OK)
      {
        g_control.torque_limit_dirty_mask &= ~(1UL << i);
      }
    }
  }

maintenance_done:
  if (hls_feedback_valid != 0U)
  {
    OmniHand_ParseHlsFeedbackSnapshot(&hls_feedback, hls_rx_snapshot, hls_rx_len);
  }
  if (OmniHand_DebugScopeMaybeSample() != 0U)
  {
    OmniHand_DebugScopeClearError();
  }
}

static HAL_StatusTypeDef OmniHand_SetAxisPosition(uint8_t axis_index, uint16_t position, int16_t speed, uint16_t torque_limit)
{
  HAL_StatusTypeDef status;
  uint16_t logical_position;
  uint16_t physical_position;

  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return HAL_ERROR;
  }

  logical_position = OmniHand_ClampU16(position, k_axis_cfg[axis_index].min_position, k_axis_cfg[axis_index].max_position);
  physical_position = (g_control.calibration_mode != 0U) ?
                        OmniHand_ClampU16(logical_position, 0U, OmniHand_PhysicalPositionMax(k_axis_cfg[axis_index].bus)) :
                        OmniHand_LogicalToPhysicalPosition(axis_index, logical_position);

  if (g_omnihand.pure_force_mode != 0U)
  {
    (void)OmniHand_SetPureForceMode(0U);
  }

  if (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_HLS)
  {
    uint8_t payload[7];
    uint16_t current_limit = OmniHand_HlsTargetCurrentLimit(axis_index);
    uint16_t torque_raw = OmniHand_ClampU16(torque_limit, 0U, current_limit);
    uint16_t speed_raw = OmniHand_PositionSpeedRaw(OMNIHAND_BUS_HLS, speed);

    payload[0] = g_cfg.pos_mode_accel;
    OmniHand_WriteU16Le(&payload[1], physical_position);
    OmniHand_WriteU16Le(&payload[3], torque_raw);
    OmniHand_WriteU16Le(&payload[5], speed_raw);
    status = OmniHand_ServoWrite(g_omnihand.hw.hls_uart, k_axis_cfg[axis_index].servo_id, OMNIHAND_HLS_REG_ACC, payload, sizeof(payload));
  }
  else
  {
    uint8_t payload[6];
    uint16_t speed_raw = OmniHand_PositionSpeedRaw(OMNIHAND_BUS_SCS, speed);

    OmniHand_WriteU16Be(&payload[0], physical_position);
    OmniHand_WriteU16Be(&payload[2], 0U);
    OmniHand_WriteU16Be(&payload[4], speed_raw);
    status = OmniHand_ServoWrite(g_omnihand.hw.scs_uart, k_axis_cfg[axis_index].servo_id, OMNIHAND_SCS_REG_GOAL_POSITION, payload, sizeof(payload));
  }

  if (status == HAL_OK)
  {
    g_omnihand.last_position_cmd[axis_index] = logical_position;
    g_omnihand.last_speed_cmd[axis_index] = speed;
    g_omnihand.last_torque_limit[axis_index] = OmniHand_ClampU16(torque_limit, 0U, 2047U);
    OmniHand_PublishCommandCache();
  }
  else
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_ACTUATOR);
  }

  return status;
}

static void OmniHand_ParseHlsFullFeedback(const uint8_t *raw,
                                          uint32_t now_tick,
                                          OmniHandAxisState_t *state)
{
  uint16_t raw_pos = OmniHand_ReadU16Le(&raw[0]);
  uint16_t raw_speed = OmniHand_ReadU16Le(&raw[2]);
  uint16_t raw_load = OmniHand_ReadU16Le(&raw[4]);
  uint16_t raw_current = OmniHand_ReadU16Le(&raw[13]);
  uint16_t torque_abs;

  state->raw_position = OmniHand_DecodeSigned15(raw_pos);
  state->raw_speed = OmniHand_DecodeSigned15(raw_speed);
  state->raw_load = OmniHand_DecodeLoad(raw_load);
  state->raw_current = OmniHand_DecodeSigned15(raw_current);
  state->position = state->raw_position;
  state->speed = state->raw_speed;
  state->load = state->raw_load;
  state->current = state->raw_current;
  state->temperature = raw[7];
  state->status = raw[9];
  state->online = 1U;
  state->position_valid = 1U;
  state->update_tick = now_tick;

  torque_abs = (uint16_t)((state->current < 0) ? -state->current : state->current);
  state->torque_feedback = OmniHand_ClampU8((uint16_t)((torque_abs * 255U) / 1000U));
}

static void OmniHand_ParseScsFeedback(const uint8_t *raw, uint32_t now_tick, OmniHandAxisState_t *state)
{
  /* SCSCL has END=1: multi-byte registers are high-byte first at the lower address. */
  uint16_t raw_pos = OmniHand_ReadU16Be(&raw[0]);
  uint16_t raw_speed = OmniHand_ReadU16Be(&raw[2]);
  uint16_t raw_load = OmniHand_ReadU16Be(&raw[4]);
  uint16_t torque_abs;

  state->raw_position = (int16_t)raw_pos;
  state->raw_speed = OmniHand_DecodeSigned15(raw_speed);
  state->raw_load = OmniHand_DecodeLoad(raw_load);
  state->raw_current = 0;
  state->position = state->raw_position;
  state->speed = state->raw_speed;
  state->load = state->raw_load;
  state->current = state->raw_current;
  state->temperature = raw[7];
  state->status = raw[9];
  state->online = 1U;
  state->position_valid = 1U;
  state->update_tick = now_tick;

  torque_abs = (uint16_t)((state->load < 0) ? -state->load : state->load);
  state->torque_feedback = OmniHand_ClampU8((uint16_t)((torque_abs * 255U) / 1000U));
}

static void OmniHand_MarkAxisFeedbackError(uint8_t axis_index)
{
  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return;
  }

  g_omnihand.axis_state[axis_index].online = 0U;
  g_omnihand.axis_state[axis_index].status |= 0x80U;
  g_velocity_valid_mask &= ~(1UL << axis_index);
  OmniHand_DebugScopeSetError(OmniHand_DebugScopeAxisError(OMNIHAND_DBG_SCOPE_ERR_FEEDBACK, axis_index));
  OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_FEEDBACK_FLAGS_BASE + axis_index,
                       ((uint32_t)g_omnihand.axis_state[axis_index].status << 8U) |
                       (uint32_t)g_omnihand.axis_state[axis_index].online);
}

static void OmniHand_ApplyAxisFeedback(uint8_t axis_index, const uint8_t *raw, uint8_t raw_len, uint8_t raw_addr)
{
  uint32_t now_tick;

  if ((axis_index >= OMNIHAND_AXIS_COUNT) || (raw == NULL))
  {
    return;
  }

  now_tick = osKernelGetTickCount();
  if (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_HLS)
  {
    if ((raw_addr == OMNIHAND_HLS_REG_PRESENT_POS) && (raw_len >= OMNIHAND_HLS_FULL_FEEDBACK_LEN))
    {
      OmniHand_ParseHlsFullFeedback(raw, now_tick, &g_omnihand.axis_state[axis_index]);
    }
    else
    {
      OmniHand_MarkAxisFeedbackError(axis_index);
      return;
    }
  }
  else
  {
    if (raw_len < OMNIHAND_SCS_FEEDBACK_LEN)
    {
      OmniHand_MarkAxisFeedbackError(axis_index);
      return;
    }
    OmniHand_ParseScsFeedback(raw, now_tick, &g_omnihand.axis_state[axis_index]);
  }

  if (g_control.calibration_mode == 0U)
  {
    g_omnihand.axis_state[axis_index].position =
      (int16_t)OmniHand_PhysicalToLogicalPosition(axis_index, g_omnihand.axis_state[axis_index].raw_position);
    g_omnihand.axis_state[axis_index].speed =
      OmniHand_MapPhysicalToLogicalSigned(axis_index, g_omnihand.axis_state[axis_index].raw_speed);
    g_omnihand.axis_state[axis_index].load =
      OmniHand_MapServoSignedToLogicalForce(axis_index, g_omnihand.axis_state[axis_index].raw_load);
    g_omnihand.axis_state[axis_index].current =
      OmniHand_MapServoSignedToLogicalForce(axis_index, g_omnihand.axis_state[axis_index].raw_current);
  }
  else
  {
    g_omnihand.axis_state[axis_index].position = g_omnihand.axis_state[axis_index].raw_position;
    g_omnihand.axis_state[axis_index].speed = g_omnihand.axis_state[axis_index].raw_speed;
    g_omnihand.axis_state[axis_index].load = g_omnihand.axis_state[axis_index].raw_load;
    g_omnihand.axis_state[axis_index].current = g_omnihand.axis_state[axis_index].raw_current;
  }
  OmniHand_UpdateAxisVelocity(axis_index);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_FEEDBACK_POS_BASE + axis_index, (uint16_t)g_omnihand.axis_state[axis_index].position);
  OmniHand_DbgStoreI16(OMNIHAND_DBG_AXIS_FEEDBACK_LOAD_BASE + axis_index, g_omnihand.axis_state[axis_index].load);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_FEEDBACK_FLAGS_BASE + axis_index,
                       ((uint32_t)g_omnihand.axis_state[axis_index].status << 8U) |
                       (uint32_t)g_omnihand.axis_state[axis_index].online);
}

static HAL_StatusTypeDef OmniHand_RefreshAxisState(uint8_t axis_index)
{
  uint8_t raw[OMNIHAND_HLS_FULL_FEEDBACK_LEN] = { 0U };
  uint8_t data_len;
  uint8_t read_addr;

  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return HAL_ERROR;
  }

  read_addr = (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_HLS) ? OMNIHAND_HLS_REG_PRESENT_POS : OMNIHAND_SCS_REG_PRESENT_POS;
  data_len = (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_HLS) ? OMNIHAND_HLS_FULL_FEEDBACK_LEN : OMNIHAND_SCS_FEEDBACK_LEN;

  if (OmniHand_ServoRead(OmniHand_AxisUart(axis_index),
                         k_axis_cfg[axis_index].servo_id,
                         read_addr,
                         raw,
                         data_len) != HAL_OK)
  {
    OmniHand_MarkAxisFeedbackError(axis_index);
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
    return HAL_ERROR;
  }

  OmniHand_ApplyAxisFeedback(axis_index, raw, data_len, read_addr);
  return HAL_OK;
}

static void OmniHand_RefreshAllState(void)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    OmniHand_RefreshAxisState(i);
  }
}

static void OmniHand_RecordHlsTimeoutDiag(uint16_t expected_len,
                                          uint16_t available,
                                          uint16_t copied)
{
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_TIMEOUT_EXPECTED, expected_len);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_TIMEOUT_AVAILABLE, available);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_TIMEOUT_COPIED, copied);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_TIMEOUT_PENDING_COUNT,
                       g_omnihand.hls_pending_count);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_TIMEOUT_PENDING_LEN,
                       g_omnihand.hls_pending_len);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_TIMEOUT_READY_COUNT,
                       g_omnihand.hls_ready_count);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_TIMEOUT_TIMER_AGE,
                       g_servo_timer_tick_count - g_omnihand.hls_pending_timer_tick);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_TIMEOUT_RX_SIZE,
                       g_omnihand_dbg[OMNIHAND_DBG_HLS_RX_LAST_CHUNK]);
}

static uint8_t OmniHand_QueuePendingHlsFeedbackFromIsr(void)
{
  uint16_t expected_len;
  uint16_t available;
  uint16_t copied;
  uint16_t copy_len;
  uint32_t timer_age;
  uint8_t wr;

  if (g_omnihand.hls_pending_count == 0U)
  {
    (void)OmniHand_ConsumeRxDmaNow(OMNIHAND_UART_HLS);
    OmniHand_ServoStreamClear(OMNIHAND_UART_HLS);
    return 1U;
  }

  (void)OmniHand_ConsumeRxDmaNow(OMNIHAND_UART_HLS);
  expected_len = (uint16_t)(g_omnihand.hls_pending_count *
                            (uint8_t)(g_omnihand.hls_pending_len + 6U));
  available = OmniHand_ServoStreamAvailable(OMNIHAND_UART_HLS);
  if (available < expected_len)
  {
    timer_age = g_servo_timer_tick_count - g_omnihand.hls_pending_timer_tick;
    OmniHand_RecordHlsTimeoutDiag(expected_len, available, 0U);
    if (timer_age <= 1U)
    {
      return 0U;
    }
    if (available == 0U)
    {
      ++g_hls_wait_count;
      OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_WAIT_COUNT, g_hls_wait_count);
      OmniHand_DebugScopeSetError(OMNIHAND_DBG_SCOPE_ERR_HLS_WAIT);
      for (uint8_t i = 0U; i < g_omnihand.hls_pending_count; ++i)
      {
        OmniHand_MarkAxisFeedbackError(g_omnihand.hls_pending_axes[i]);
      }
      OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
      g_omnihand.hls_pending_count = 0U;
      OmniHand_ServoStreamClear(OMNIHAND_UART_HLS);
      return 0U;
    }
  }

  if (g_omnihand.hls_ready_count >= OMNIHAND_HLS_READY_DEPTH)
  {
    ++g_hls_wait_count;
    OmniHand_RecordHlsTimeoutDiag(expected_len, available, 0U);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_WAIT_COUNT, g_hls_wait_count);
    OmniHand_DebugScopeSetError(OMNIHAND_DBG_SCOPE_ERR_HLS_WAIT);
    for (uint8_t i = 0U; i < g_omnihand.hls_pending_count; ++i)
    {
      OmniHand_MarkAxisFeedbackError(g_omnihand.hls_pending_axes[i]);
    }
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
    g_omnihand.hls_pending_count = 0U;
    OmniHand_ServoStreamClear(OMNIHAND_UART_HLS);
    return 0U;
  }

  wr = g_omnihand.hls_ready_wr;
  copy_len = available;
  if (copy_len > sizeof(g_omnihand.hls_ready_rx[wr]))
  {
    copy_len = sizeof(g_omnihand.hls_ready_rx[wr]);
  }

  copied = OmniHand_ServoStreamRead(OMNIHAND_UART_HLS,
                                    g_omnihand.hls_ready_rx[wr],
                                    copy_len);
  if (copied != copy_len)
  {
    ++g_hls_wait_count;
    OmniHand_RecordHlsTimeoutDiag(expected_len, available, copied);
    OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_WAIT_COUNT, g_hls_wait_count);
    OmniHand_DebugScopeSetError(OMNIHAND_DBG_SCOPE_ERR_HLS_WAIT);
    for (uint8_t i = 0U; i < g_omnihand.hls_pending_count; ++i)
    {
      OmniHand_MarkAxisFeedbackError(g_omnihand.hls_pending_axes[i]);
    }
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
    g_omnihand.hls_pending_count = 0U;
    OmniHand_ServoStreamClear(OMNIHAND_UART_HLS);
    return 0U;
  }

  g_omnihand.hls_ready[wr].count = g_omnihand.hls_pending_count;
  g_omnihand.hls_ready[wr].addr = g_omnihand.hls_pending_addr;
  g_omnihand.hls_ready[wr].len = g_omnihand.hls_pending_len;
  for (uint8_t i = 0U; i < g_omnihand.hls_pending_count; ++i)
  {
    g_omnihand.hls_ready[wr].ids[i] = g_omnihand.hls_pending_ids[i];
    g_omnihand.hls_ready[wr].axes[i] = g_omnihand.hls_pending_axes[i];
  }
  g_omnihand.hls_ready_rx_len[wr] = copied;
  g_omnihand.hls_ready_tick[wr] = g_omnihand.hls_pending_tick;
  g_omnihand.hls_ready_timer_tick[wr] = g_omnihand.hls_pending_timer_tick;
  g_omnihand.hls_ready_wr = (uint8_t)((wr + 1U) % OMNIHAND_HLS_READY_DEPTH);
  g_omnihand.hls_ready_count = (uint8_t)(g_omnihand.hls_ready_count + 1U);
  g_omnihand.hls_pending_count = 0U;
  return 1U;
}

static uint8_t OmniHand_TakePendingHlsFeedback(OmniHandPendingFeedback_t *pending,
                                               uint8_t *rx_snapshot,
                                               uint16_t rx_snapshot_size,
                                               uint16_t *rx_len)
{
  uint8_t rd;
  uint16_t ready_len;
  uint32_t primask;

  if ((pending == NULL) || (rx_snapshot == NULL) || (rx_len == NULL))
  {
    return 0U;
  }

  memset(pending, 0, sizeof(*pending));
  *rx_len = 0U;

  primask = __get_PRIMASK();
  __disable_irq();
  if (g_omnihand.hls_ready_count == 0U)
  {
    if (primask == 0U)
    {
      __enable_irq();
    }
    return 1U;
  }

  rd = g_omnihand.hls_ready_rd;
  *pending = g_omnihand.hls_ready[rd];
  ready_len = g_omnihand.hls_ready_rx_len[rd];
  if (primask == 0U)
  {
    __enable_irq();
  }

  if (ready_len > rx_snapshot_size)
  {
    ready_len = rx_snapshot_size;
  }
  memcpy(rx_snapshot, g_omnihand.hls_ready_rx[rd], ready_len);
  *rx_len = ready_len;

  primask = __get_PRIMASK();
  __disable_irq();
  g_omnihand.hls_ready_rd = (uint8_t)((g_omnihand.hls_ready_rd + 1U) % OMNIHAND_HLS_READY_DEPTH);
  g_omnihand.hls_ready_count = (uint8_t)(g_omnihand.hls_ready_count - 1U);
  if (primask == 0U)
  {
    __enable_irq();
  }

  return 1U;
}

static void OmniHand_ParseHlsFeedbackSnapshot(const OmniHandPendingFeedback_t *pending,
                                              const uint8_t *rx_snapshot,
                                              uint16_t rx_len)
{
  uint8_t seen[OMNIHAND_HLS_FEEDBACK_GROUP_SIZE] = { 0U };
  uint16_t offset = 0U;
  uint16_t frame_len;

  if ((pending == NULL) || (rx_snapshot == NULL) || (pending->count == 0U))
  {
    return;
  }

  frame_len = (uint16_t)(pending->len + 6U);
  if ((pending->len > OMNIHAND_HLS_FULL_FEEDBACK_LEN) || (frame_len > rx_len))
  {
    for (uint8_t i = 0U; i < pending->count; ++i)
    {
      OmniHand_MarkAxisFeedbackError(pending->axes[i]);
    }
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
    return;
  }

  while ((uint16_t)(rx_len - offset) >= frame_len)
  {
    uint8_t id;
    uint8_t len;
    uint8_t status_byte;
    uint8_t checksum;
    uint8_t calc;
    uint8_t match = 0xFFU;

    if ((rx_snapshot[offset] != OMNIHAND_SERVO_HDR) ||
        (rx_snapshot[offset + 1U] != OMNIHAND_SERVO_HDR))
    {
      ++offset;
      continue;
    }

    id = rx_snapshot[offset + 2U];
    len = rx_snapshot[offset + 3U];
    status_byte = rx_snapshot[offset + 4U];
    if (len != (uint8_t)(pending->len + 2U))
    {
      ++offset;
      continue;
    }

    calc = (uint8_t)(id + len + status_byte);
    for (uint8_t i = 0U; i < pending->len; ++i)
    {
      calc = (uint8_t)(calc + rx_snapshot[offset + 5U + i]);
    }
    calc = (uint8_t)(~calc);
    checksum = rx_snapshot[offset + 5U + pending->len];
    if (calc != checksum)
    {
      ++offset;
      continue;
    }

    for (uint8_t i = 0U; i < pending->count; ++i)
    {
      if (pending->ids[i] == id)
      {
        match = i;
        break;
      }
    }
    if (match < pending->count)
    {
      uint8_t axis = pending->axes[match];
      seen[match] = 1U;
      if (status_byte == 0U)
      {
        OmniHand_ApplyAxisFeedback(axis,
                                   &rx_snapshot[offset + 5U],
                                   pending->len,
                                   pending->addr);
      }
      else
      {
        OmniHand_MarkAxisFeedbackError(axis);
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
      }
    }

    offset = (uint16_t)(offset + frame_len);
  }

  for (uint8_t i = 0U; i < pending->count; ++i)
  {
    if (seen[i] == 0U)
    {
      OmniHand_MarkAxisFeedbackError(pending->axes[i]);
      OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
    }
  }

  OmniHand_ServiceScsRxIdle();
}

static HAL_StatusTypeDef OmniHand_StartFastHlsCycle(uint8_t from_isr)
{
  const OmniHandCommandCache_t *cmd = OmniHand_ReadCommandCache();
  uint8_t ids[OMNIHAND_HLS_AXIS_COUNT];
  uint8_t axes[OMNIHAND_HLS_AXIS_COUNT];
  uint8_t payload[OMNIHAND_HLS_AXIS_COUNT * 7U];
  uint8_t read_ids[OMNIHAND_HLS_FEEDBACK_GROUP_SIZE];
  uint8_t read_axes[OMNIHAND_HLS_FEEDBACK_GROUP_SIZE];
  uint8_t tx_read_ids[OMNIHAND_HLS_FEEDBACK_GROUP_SIZE + 1U];
  uint8_t count = 0U;
  uint8_t read_count = 0U;
  uint8_t tx_read_count = 0U;
  uint8_t write_addr;
  uint8_t write_len;
  uint8_t read_addr;
  uint8_t read_len;
  uint16_t tx_len;
  uint16_t add_len;
  HAL_StatusTypeDef status;
  uint8_t force_mode = (cmd->servo_mode == OMNIHAND_HLS_MODE_CONST_CURRENT) ? 1U : 0U;
  uint8_t write_enabled;

  write_addr = (force_mode != 0U) ? OMNIHAND_HLS_REG_TARGET_TORQUE : OMNIHAND_HLS_REG_ACC;
  write_len = (force_mode != 0U) ? 2U : 7U;
  read_addr = OMNIHAND_HLS_REG_PRESENT_POS;
  read_len = OMNIHAND_HLS_FULL_FEEDBACK_LEN;
  write_enabled = ((cmd->torque_enable != 0U) &&
                   (g_control.mode_sync_pending == 0U) &&
                   (g_control.torque_sync_pending == 0U)) ? 1U : 0U;

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    if (k_axis_cfg[i].bus == OMNIHAND_BUS_HLS)
    {
      uint8_t offset = (uint8_t)(count * write_len);
      ids[count] = k_axis_cfg[i].servo_id;
      axes[count] = i;
      if (force_mode != 0U)
      {
        int16_t current_limit = (int16_t)OmniHand_HlsTargetCurrentLimit(i);
        int16_t force_cmd = OmniHand_ApplyFrictionComp(i, cmd->force[i], current_limit);
        int16_t servo_cmd = OmniHand_MapLogicalForceToServoSigned(i, force_cmd);
        uint16_t torque_raw = OmniHand_EncodeSigned15(servo_cmd);
        OmniHand_WriteU16Le(&payload[offset], torque_raw);
        OmniHand_DbgStoreI16(OMNIHAND_DBG_AXIS_FORCE_CMD_BASE + i, force_cmd);
        OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_FORCE_RAW_BASE + i, torque_raw);
      }
      else
      {
        uint16_t logical_position = OmniHand_ClampU16(cmd->position[i],
                                                     k_axis_cfg[i].min_position,
                                                     k_axis_cfg[i].max_position);
        uint16_t physical_position = (cmd->calibration_mode != 0U) ?
                                     OmniHand_ClampU16(logical_position, 0U, OmniHand_PhysicalPositionMax(k_axis_cfg[i].bus)) :
                                     OmniHand_LogicalToPhysicalPosition(i, logical_position);
        uint16_t current_limit = OmniHand_HlsTargetCurrentLimit(i);
        uint16_t torque_raw = OmniHand_ClampU16(cmd->torque_limit[i], 0U, current_limit);
        uint16_t speed_raw = OmniHand_PositionSpeedRaw(OMNIHAND_BUS_HLS, cmd->speed[i]);
        payload[offset] = g_cfg.pos_mode_accel;
        OmniHand_WriteU16Le(&payload[offset + 1U], physical_position);
        OmniHand_WriteU16Le(&payload[offset + 3U], torque_raw);
        OmniHand_WriteU16Le(&payload[offset + 5U], speed_raw);
      }
      ++count;
    }
  }

  if (count == 0U)
  {
    return HAL_OK;
  }

  tx_len = 0U;
  if (write_enabled != 0U)
  {
    tx_len = OmniHand_BuildServoSyncWriteFrame(g_omnihand.hls_fast_tx_buf,
                                               sizeof(g_omnihand.hls_fast_tx_buf),
                                               write_addr,
                                               ids,
                                               payload,
                                               count,
                                               write_len);
    if (tx_len == 0U)
    {
      return HAL_ERROR;
    }
  }

  {
    uint8_t start = (uint8_t)(g_omnihand.hls_feedback_index % count);
#if (OMNIHAND_HLS_SYNC_READ_GUARD_ENABLE != 0U)
    uint8_t guard_enabled = 1U;
    for (uint8_t i = 0U; i < count; ++i)
    {
      if (ids[i] == OMNIHAND_HLS_SYNC_READ_GUARD_ID)
      {
        guard_enabled = 0U;
        break;
      }
    }
    if (guard_enabled != 0U)
    {
      tx_read_ids[tx_read_count++] = OMNIHAND_HLS_SYNC_READ_GUARD_ID;
    }
#endif
    while ((read_count < OMNIHAND_HLS_FEEDBACK_GROUP_SIZE) && (read_count < count))
    {
#if (OMNIHAND_HLS_READ_REVERSE_DIAG != 0U)
      uint8_t src = (uint8_t)((start + count - 1U - read_count) % count);
#else
      uint8_t src = (uint8_t)((start + read_count) % count);
#endif
      read_ids[read_count] = ids[src];
      read_axes[read_count] = axes[src];
      tx_read_ids[tx_read_count++] = ids[src];
      ++read_count;
    }
    g_omnihand.hls_feedback_index = (uint8_t)((start + read_count) % count);
  }

  add_len = OmniHand_BuildServoSyncReadFrame(&g_omnihand.hls_fast_tx_buf[tx_len],
                                             (uint16_t)(sizeof(g_omnihand.hls_fast_tx_buf) - tx_len),
                                             read_addr,
                                             tx_read_ids,
                                             tx_read_count,
                                             read_len);
  if (add_len == 0U)
  {
    return HAL_ERROR;
  }
  tx_len = (uint16_t)(tx_len + add_len);

  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_CYCLE_RX_START_POS,
                       OmniHand_RxDmaWritePos(OmniHand_UartHandle(OMNIHAND_UART_HLS),
                                              sizeof(g_omnihand.hls_rx_buf)));
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_CYCLE_TX_LEN, tx_len);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_CYCLE_READ_COUNT, read_count);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_CYCLE_WRITE_ENABLED, write_enabled);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_CYCLE_TIMER_TICK, g_servo_timer_tick_count);

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_PORT, OMNIHAND_UART_HLS);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_ID, OMNIHAND_SERVO_BROADCAST_ID);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_ADDR, (write_enabled != 0U) ? write_addr : read_addr);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_LEN, (write_enabled != 0U) ? write_len : read_len);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, OMNIHAND_DBG_PKT_SYNC_WRITE_NO_ACK);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_STATUS, 0U);

  status = (from_isr != 0U) ?
           OmniHand_UartTxDmaStartFromIsr(OMNIHAND_UART_HLS, g_omnihand.hls_fast_tx_buf, tx_len) :
           OmniHand_UartTxDmaStart(OMNIHAND_UART_HLS, g_omnihand.hls_fast_tx_buf, tx_len);
  for (uint8_t i = 0U; i < count; ++i)
  {
    OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_FORCE_WRITE_STATUS_BASE + axes[i],
                         OmniHand_DbgBuildWriteTrace(status));
  }

  if (status == HAL_OK)
  {
    g_omnihand.hls_pending_count = read_count;
    g_omnihand.hls_pending_addr = read_addr;
    g_omnihand.hls_pending_len = read_len;
    g_omnihand.hls_pending_tick = osKernelGetTickCount();
    g_omnihand.hls_pending_timer_tick = g_servo_timer_tick_count;
    for (uint8_t i = 0U; i < read_count; ++i)
    {
      g_omnihand.hls_pending_ids[i] = read_ids[i];
      g_omnihand.hls_pending_axes[i] = read_axes[i];
    }
  }
  else
  {
    g_omnihand.hls_pending_count = 0U;
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_ACTUATOR);
  }

  return status;
}

static HAL_StatusTypeDef OmniHand_StartScsPendingRead(uint8_t pending_index, uint8_t from_isr)
{
  uint16_t tx_len;
  HAL_StatusTypeDef status;
  uint8_t id;
  uint8_t axis;

  if (pending_index >= g_omnihand.scs_pending_count)
  {
    return HAL_ERROR;
  }

  id = g_omnihand.scs_pending_ids[pending_index];
  axis = g_omnihand.scs_pending_axes[pending_index];
  tx_len = OmniHand_BuildServoReadFrame(g_omnihand.scs_fast_tx_buf,
                                        sizeof(g_omnihand.scs_fast_tx_buf),
                                        id,
                                        OMNIHAND_SCS_REG_PRESENT_POS,
                                        OMNIHAND_SCS_FEEDBACK_LEN);
  if (tx_len == 0U)
  {
    return HAL_ERROR;
  }

  g_omnihand.scs_pending_index = pending_index;
  g_omnihand.scs_pending_id = id;
  g_omnihand.scs_pending_axis = axis;
  g_omnihand.scs_pending_valid = 1U;
  g_omnihand.scs_pending_tick = osKernelGetTickCount();
  g_omnihand.scs_pending_timer_tick = g_scs_timer_tick_count;

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_READ_ID, id);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_READ_ADDR, OMNIHAND_SCS_REG_PRESENT_POS);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_PORT, OMNIHAND_UART_SCS);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_ID, id);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_ADDR, OMNIHAND_SCS_REG_PRESENT_POS);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_LEN, OMNIHAND_SCS_FEEDBACK_LEN);

  status = (from_isr != 0U) ?
           OmniHand_UartTxDmaStartFromIsr(OMNIHAND_UART_SCS, g_omnihand.scs_fast_tx_buf, tx_len) :
           OmniHand_UartTxDmaStart(OMNIHAND_UART_SCS, g_omnihand.scs_fast_tx_buf, tx_len);
  if (status != HAL_OK)
  {
    g_omnihand.scs_pending_valid = 0U;
    OmniHand_MarkAxisFeedbackError(axis);
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_ACTUATOR);
  }

  return status;
}

static void OmniHand_AdvanceScsPending(uint8_t from_isr, uint8_t feedback_ok)
{
  uint8_t next_index = (uint8_t)(g_omnihand.scs_pending_index + 1U);

  g_omnihand.scs_pending_valid = 0U;
  if (next_index < g_omnihand.scs_pending_count)
  {
    if (OmniHand_StartScsPendingRead(next_index, from_isr) != HAL_OK)
    {
      g_omnihand.scs_pending_count = 0U;
      g_omnihand.scs_deferred_write_len = 0U;
    }
  }
  else
  {
    (void)feedback_ok;
    g_omnihand.scs_pending_count = 0U;
  }
}

static void OmniHand_ServiceScsRxIdle(void)
{
  uint8_t raw[OMNIHAND_SCS_FEEDBACK_LEN] = { 0U };
  uint8_t status_byte = 0U;
  uint8_t ids[OMNIHAND_SCS_AXIS_COUNT];
  uint8_t axes[OMNIHAND_SCS_AXIS_COUNT];
  uint8_t parse_count;
  uint8_t ready_count;
  uint16_t available;
  uint32_t primask;

  do
  {
    available = OmniHand_ServoStreamAvailable(OMNIHAND_UART_SCS);

    primask = __get_PRIMASK();
    __disable_irq();
    ready_count = g_omnihand.scs_ready_count;
    parse_count = (uint8_t)(available / OMNIHAND_SCS_FAST_REPLY_LEN);
    if (parse_count > ready_count)
    {
      parse_count = ready_count;
    }
    if (parse_count > OMNIHAND_SCS_AXIS_COUNT)
    {
      parse_count = OMNIHAND_SCS_AXIS_COUNT;
    }
    for (uint8_t i = 0U; i < parse_count; ++i)
    {
      ids[i] = g_omnihand.scs_ready_ids[i];
      axes[i] = g_omnihand.scs_ready_axes[i];
    }
    for (uint8_t i = parse_count; i < ready_count; ++i)
    {
      g_omnihand.scs_ready_ids[i - parse_count] = g_omnihand.scs_ready_ids[i];
      g_omnihand.scs_ready_axes[i - parse_count] = g_omnihand.scs_ready_axes[i];
    }
    g_omnihand.scs_ready_count = (uint8_t)(ready_count - parse_count);
    if (primask == 0U)
    {
      __enable_irq();
    }

    for (uint8_t i = 0U; i < parse_count; ++i)
    {
      HAL_StatusTypeDef result = OmniHand_ServoReadPacketFromStream(OMNIHAND_UART_SCS,
                                                                    ids[i],
                                                                    raw,
                                                                    OMNIHAND_SCS_FEEDBACK_LEN,
                                                                    &status_byte);
      if ((result == HAL_OK) && (status_byte == 0U))
      {
        OmniHand_ApplyAxisFeedback(axes[i], raw, OMNIHAND_SCS_FEEDBACK_LEN, OMNIHAND_SCS_REG_PRESENT_POS);
      }
      else
      {
        OmniHand_MarkAxisFeedbackError(axes[i]);
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
        if (g_omnihand.scs_pending_count == 0U)
        {
          OmniHand_ServoStreamClear(OMNIHAND_UART_SCS);
        }
      }
    }
  } while (parse_count > 0U);
}

static void OmniHand_NotifyScsRxIdleFromIsr(void)
{
  uint8_t ready_index;

  if (g_omnihand.scs_pending_valid != 0U)
  {
    ready_index = g_omnihand.scs_ready_count;
    if (ready_index < OMNIHAND_SCS_READY_DEPTH)
    {
      g_omnihand.scs_ready_ids[ready_index] = g_omnihand.scs_pending_id;
      g_omnihand.scs_ready_axes[ready_index] = g_omnihand.scs_pending_axis;
      g_omnihand.scs_ready_count = (uint8_t)(ready_index + 1U);
      OmniHand_AdvanceScsPending(1U, 1U);
    }
    else
    {
      g_omnihand.scs_pending_valid = 0U;
      g_omnihand.scs_pending_count = 0U;
      OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
    }
  }

  if (g_omnihand.task_handle != NULL)
  {
    (void)osThreadFlagsSet(g_omnihand.task_handle, OMNIHAND_TASK_FLAG_SCS_RX_IDLE);
  }
}

static void OmniHand_ServiceScsFastTimeout(void)
{
  uint32_t now = osKernelGetTickCount();
  uint32_t primask;
  uint8_t expired = 0U;
  uint8_t axis = 0U;
  uint8_t pending_index = 0U;
  uint8_t pending_count = 0U;
  uint8_t ready_count = 0U;
  uint32_t pending_tick = 0U;
  uint32_t pending_timer_tick = 0U;
  uint32_t timer_tick = 0U;
  uint16_t available;

  primask = __get_PRIMASK();
  __disable_irq();
  if ((g_omnihand.scs_pending_valid != 0U) &&
      ((now - g_omnihand.scs_pending_tick) >= OMNIHAND_FAST_FEEDBACK_WAIT_MS))
  {
    axis = g_omnihand.scs_pending_axis;
    pending_index = g_omnihand.scs_pending_index;
    pending_count = g_omnihand.scs_pending_count;
    ready_count = g_omnihand.scs_ready_count;
    pending_tick = g_omnihand.scs_pending_tick;
    pending_timer_tick = g_omnihand.scs_pending_timer_tick;
    timer_tick = g_scs_timer_tick_count;
    g_omnihand.scs_pending_valid = 0U;
    expired = 1U;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }

  if (expired == 0U)
  {
    return;
  }

  available = OmniHand_ServoStreamAvailable(OMNIHAND_UART_SCS);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_TIMEOUT_AXIS,
                       (axis < OMNIHAND_AXIS_COUNT) ? k_axis_cfg[axis].servo_id : 0U);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_TIMEOUT_INDEX, pending_index);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_TIMEOUT_AGE_MS, now - pending_tick);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_TIMEOUT_TIMER_AGE, timer_tick - pending_timer_tick);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_TIMEOUT_AVAILABLE, available);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_TIMEOUT_READY_COUNT, ready_count);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_TIMEOUT_PENDING_COUNT, pending_count);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_TIMEOUT_RX_SIZE,
                       g_omnihand_dbg[OMNIHAND_DBG_SCS_RX_LAST_CHUNK]);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_TIMEOUT_RX_EVENT,
                       g_omnihand_dbg[OMNIHAND_DBG_SCS_RX_LAST_EVENT]);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_TIMEOUT_RX_POS,
                       g_omnihand_dbg[OMNIHAND_DBG_SCS_RX_LAST_POS]);
  OmniHand_ServoStreamClear(OMNIHAND_UART_SCS);
  ++g_scs_wait_count;
  OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_WAIT_COUNT, g_scs_wait_count);
  OmniHand_DebugScopeSetError(OmniHand_DebugScopeAxisError(OMNIHAND_DBG_SCOPE_ERR_SCS_WAIT, axis));
  OmniHand_MarkAxisFeedbackError(axis);
  OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
  OmniHand_AdvanceScsPending(0U, 0U);
}

static HAL_StatusTypeDef OmniHand_StartFastScsCycle(uint8_t from_isr)
{
  const OmniHandCommandCache_t *cmd = OmniHand_ReadCommandCache();
  uint8_t ids[OMNIHAND_SCS_AXIS_COUNT];
  uint8_t axes[OMNIHAND_SCS_AXIS_COUNT];
  uint8_t payload[OMNIHAND_SCS_AXIS_COUNT * 6U];
  uint8_t count = 0U;
  uint8_t write_addr;
  uint8_t write_len;
  uint16_t tx_len;
  HAL_StatusTypeDef status;
  uint8_t force_mode = (cmd->servo_mode == OMNIHAND_HLS_MODE_CONST_CURRENT) ? 1U : 0U;
  uint8_t write_enabled = ((cmd->torque_enable != 0U) &&
                           (g_control.mode_sync_pending == 0U) &&
                           (g_control.torque_sync_pending == 0U)) ? 1U : 0U;

  write_addr = (force_mode != 0U) ? OMNIHAND_SCS_REG_GOAL_TIME : OMNIHAND_SCS_REG_GOAL_POSITION;
  write_len = (force_mode != 0U) ? 2U : 6U;

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    if (k_axis_cfg[i].bus == OMNIHAND_BUS_SCS)
    {
      uint8_t offset = (uint8_t)(count * write_len);
      ids[count] = k_axis_cfg[i].servo_id;
      axes[count] = i;
      if (force_mode != 0U)
      {
        int16_t force_cmd = OmniHand_ApplyFrictionComp(i, cmd->force[i], 2047);
        int16_t servo_cmd = OmniHand_MapLogicalForceToServoSigned(i, force_cmd);
        int16_t physical = OmniHand_ScaleSigned2047ToScsPwm(servo_cmd);
        int16_t pwm_limit = (int16_t)OmniHand_ScsTargetPwmLimit(i);
        uint16_t raw;

        physical = OmniHand_ClampI16(physical, (int16_t)-pwm_limit, pwm_limit);
        raw = (uint16_t)((physical < 0) ? ((-physical) | (1 << 10)) : physical);
        OmniHand_WriteU16Be(&payload[offset], raw);
        OmniHand_DbgStoreI16(OMNIHAND_DBG_AXIS_FORCE_CMD_BASE + i, force_cmd);
        OmniHand_DbgStoreU32(OMNIHAND_DBG_AXIS_FORCE_RAW_BASE + i, raw);
      }
      else
      {
        uint16_t logical_position = OmniHand_ClampU16(cmd->position[i],
                                                     k_axis_cfg[i].min_position,
                                                     k_axis_cfg[i].max_position);
        uint16_t physical_position = (cmd->calibration_mode != 0U) ?
                                     OmniHand_ClampU16(logical_position, 0U, OmniHand_PhysicalPositionMax(k_axis_cfg[i].bus)) :
                                     OmniHand_LogicalToPhysicalPosition(i, logical_position);
        uint16_t speed_raw = OmniHand_PositionSpeedRaw(OMNIHAND_BUS_SCS, cmd->speed[i]);

        OmniHand_WriteU16Be(&payload[offset], physical_position);
        OmniHand_WriteU16Be(&payload[offset + 2U], 0U);
        OmniHand_WriteU16Be(&payload[offset + 4U], speed_raw);
      }
      ++count;
    }
  }

  if (count == 0U)
  {
    return HAL_OK;
  }

  tx_len = 0U;
  if (write_enabled != 0U)
  {
    uint16_t write_tx_len = OmniHand_BuildServoSyncWriteFrame(g_omnihand.scs_fast_tx_buf,
                                                              sizeof(g_omnihand.scs_fast_tx_buf),
                                                              write_addr,
                                                              ids,
                                                              payload,
                                                              count,
                                                              write_len);
    if (write_tx_len == 0U)
    {
      return HAL_ERROR;
    }
    tx_len = write_tx_len;
  }

  for (uint8_t i = 0U; i < count; ++i)
  {
    g_omnihand.scs_pending_ids[i] = ids[i];
    g_omnihand.scs_pending_axes[i] = axes[i];
  }
  g_omnihand.scs_ready_count = 0U;
  g_omnihand.scs_pending_count = count;
  g_omnihand.scs_pending_index = 0U;
  g_omnihand.scs_pending_valid = 1U;
  g_omnihand.scs_pending_id = ids[0];
  g_omnihand.scs_pending_axis = axes[0];
  g_omnihand.scs_pending_tick = osKernelGetTickCount();
  g_omnihand.scs_pending_timer_tick = g_scs_timer_tick_count;

  {
    uint16_t read_tx_len = OmniHand_BuildServoReadFrame(&g_omnihand.scs_fast_tx_buf[tx_len],
                                                        (uint16_t)(sizeof(g_omnihand.scs_fast_tx_buf) - tx_len),
                                                        ids[0],
                                                        OMNIHAND_SCS_REG_PRESENT_POS,
                                                        OMNIHAND_SCS_FEEDBACK_LEN);
    if (read_tx_len == 0U)
    {
      g_omnihand.scs_pending_count = 0U;
      g_omnihand.scs_pending_valid = 0U;
      g_omnihand.scs_deferred_write_len = 0U;
      return HAL_ERROR;
    }
    tx_len = (uint16_t)(tx_len + read_tx_len);
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_PORT, OMNIHAND_UART_SCS);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_ID, (write_enabled != 0U) ? OMNIHAND_SERVO_BROADCAST_ID : ids[0]);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_ADDR, (write_enabled != 0U) ? write_addr : OMNIHAND_SCS_REG_PRESENT_POS);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_WRITE_LEN, (write_enabled != 0U) ? write_len : OMNIHAND_SCS_FEEDBACK_LEN);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_RESULT, (write_enabled != 0U) ? OMNIHAND_DBG_PKT_SYNC_WRITE_NO_ACK : OMNIHAND_DBG_PKT_NONE);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SERVO_PKT_STATUS, 0U);

  OmniHand_ServoStreamClear(OMNIHAND_UART_SCS);
  status = (from_isr != 0U) ?
           OmniHand_UartTxDmaStartFromIsr(OMNIHAND_UART_SCS, g_omnihand.scs_fast_tx_buf, tx_len) :
           OmniHand_UartTxDmaStart(OMNIHAND_UART_SCS, g_omnihand.scs_fast_tx_buf, tx_len);
  if (status != HAL_OK)
  {
    g_omnihand.scs_pending_count = 0U;
    g_omnihand.scs_pending_valid = 0U;
    g_omnihand.scs_deferred_write_len = 0U;
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_ACTUATOR);
  }

  return status;
}

static HAL_StatusTypeDef OmniHand_ServiceFastServoCycle(uint8_t from_isr)
{
  HAL_StatusTypeDef status = HAL_OK;

  if (from_isr != 0U)
  {
    if (OmniHand_QueuePendingHlsFeedbackFromIsr() == 0U)
    {
      return HAL_BUSY;
    }
  }

  if (OmniHand_StartFastHlsCycle(from_isr) != HAL_OK)
  {
    status = HAL_ERROR;
  }

  return status;
}

static HAL_StatusTypeDef OmniHand_ServiceFastScsCycle(uint8_t from_isr)
{
  if (from_isr == 0U)
  {
    OmniHand_ServiceScsRxIdle();
    OmniHand_ServiceScsFastTimeout();
  }

  if (g_omnihand.scs_pending_count > 0U)
  {
    return HAL_BUSY;
  }
  if (g_omnihand.scs_ready_count > (OMNIHAND_SCS_READY_DEPTH - OMNIHAND_SCS_AXIS_COUNT))
  {
    g_omnihand.scs_ready_count = 0U;
    OmniHand_ServoStreamClear(OMNIHAND_UART_SCS);
    ++g_scs_wait_count;
    OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_WAIT_COUNT, g_scs_wait_count);
    OmniHand_DebugScopeSetError(OMNIHAND_DBG_SCOPE_ERR_SCS_WAIT);
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
  }

  return OmniHand_StartFastScsCycle(from_isr);
}

static HAL_StatusTypeDef OmniHand_WriteAxisCachedTarget(uint8_t axis_index)
{
  if (axis_index >= OMNIHAND_AXIS_COUNT)
  {
    return HAL_ERROR;
  }

  if (g_control.servo_mode == OMNIHAND_HLS_MODE_CONST_CURRENT)
  {
    int16_t cmd = g_omnihand.last_force_cmd[axis_index];
    if (k_axis_cfg[axis_index].bus == OMNIHAND_BUS_HLS)
    {
      uint8_t payload[2];
      int16_t current_limit = (int16_t)OmniHand_HlsTargetCurrentLimit(axis_index);
      uint16_t raw;

      cmd = OmniHand_ApplyFrictionComp(axis_index, cmd, current_limit);
      cmd = OmniHand_MapLogicalForceToServoSigned(axis_index, cmd);
      raw = OmniHand_EncodeSigned15(cmd);
      OmniHand_WriteU16Le(payload, raw);
      return OmniHand_ServoWrite(g_omnihand.hw.hls_uart,
                                 k_axis_cfg[axis_index].servo_id,
                                 OMNIHAND_HLS_REG_TARGET_TORQUE,
                                 payload,
                                 sizeof(payload));
    }
    else
    {
      uint8_t payload[2];
      uint16_t raw;
      int16_t physical;
      int16_t pwm_limit = (int16_t)OmniHand_ScsTargetPwmLimit(axis_index);
      cmd = OmniHand_ApplyFrictionComp(axis_index, cmd, 2047);
      cmd = OmniHand_MapLogicalForceToServoSigned(axis_index, cmd);
      physical = OmniHand_ScaleSigned2047ToScsPwm(cmd);
      physical = OmniHand_ClampI16(physical, (int16_t)-pwm_limit, pwm_limit);
      raw = (uint16_t)((physical < 0) ? ((-physical) | (1 << 10)) : physical);
      OmniHand_WriteU16Be(payload, raw);
      return OmniHand_ServoWrite(g_omnihand.hw.scs_uart,
                                 k_axis_cfg[axis_index].servo_id,
                                 OMNIHAND_SCS_REG_GOAL_TIME,
                                 payload,
                                 sizeof(payload));
    }
  }

  return OmniHand_SetAxisPosition(axis_index,
                                  g_omnihand.last_position_cmd[axis_index],
                                  g_omnihand.last_speed_cmd[axis_index],
                                  g_omnihand.last_torque_limit[axis_index]);
}

static void OmniHand_BuildAllPosition(uint8_t *out)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    uint16_t position = (uint16_t)OmniHand_ClampI16(g_omnihand.axis_state[physical_axis].position,
                                                    (int16_t)OMNIHAND_LOGICAL_MIN_POSITION,
                                                    (int16_t)OMNIHAND_LOGICAL_MAX_POSITION);
    OmniHand_WriteU16Le(&out[i * 2U], position);
  }
}

static void OmniHand_BuildAllCurrent(uint8_t *out)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    int16_t value = (k_axis_cfg[physical_axis].bus == OMNIHAND_BUS_HLS) ?
                    g_omnihand.axis_state[physical_axis].current :
                    g_omnihand.axis_state[physical_axis].load;
    uint16_t abs_value = (uint16_t)((value < 0) ? -value : value);
    OmniHand_WriteU16Le(&out[i * 2U], abs_value);
  }
}

static void OmniHand_BuildSignedForceFeedback(uint8_t *out)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    int16_t value = (k_axis_cfg[physical_axis].bus == OMNIHAND_BUS_HLS) ?
                    g_omnihand.axis_state[physical_axis].current :
                    g_omnihand.axis_state[physical_axis].load;
    OmniHand_WriteI16Le(&out[i * 2U], value);
  }
}

static void OmniHand_BuildAllSpeed(uint8_t *out)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    OmniHand_WriteI16Le(&out[i * 2U], g_omnihand.axis_state[physical_axis].speed);
  }
}

static void OmniHand_BuildAllSpeedCurrent(uint8_t *out)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    OmniHand_WriteI16Le(&out[i * 2U], g_omnihand.axis_state[physical_axis].speed_step_s);
  }
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    int16_t value = (k_axis_cfg[physical_axis].bus == OMNIHAND_BUS_HLS) ?
                    g_omnihand.axis_state[physical_axis].current :
                    g_omnihand.axis_state[physical_axis].load;
    OmniHand_WriteI16Le(&out[(OMNIHAND_AXIS_COUNT * 2U) + (i * 2U)], value);
  }
}

static void OmniHand_BuildAllTemp(uint8_t *out)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    out[i] = g_omnihand.axis_state[physical_axis].temperature;
  }
}

static uint8_t OmniHand_BuildFullState(uint8_t *out)
{
  OmniHand_BuildAllPosition(out);
  OmniHand_BuildAllSpeed(&out[20]);

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    out[40U + i] = g_omnihand.axis_state[physical_axis].torque_feedback;
    out[50U + i] = g_omnihand.axis_state[physical_axis].status;
  }

  return 60U;
}

static void OmniHand_BuildAllStatus(uint8_t *out)
{
  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    out[i] = g_omnihand.axis_state[physical_axis].status;
  }
}

static void OmniHand_BuildFrictionComp(uint8_t *out, uint8_t *out_len)
{
  if ((out == NULL) || (out_len == NULL))
  {
    return;
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    OmniHand_WriteF32Le(&out[i * 4U], g_control.friction_comp_coeff[physical_axis]);
  }
  *out_len = (uint8_t)(OMNIHAND_AXIS_COUNT * 4U);
}

static void OmniHand_BuildCalibrationPayload(uint8_t mode, uint8_t *out, uint8_t *out_len)
{
  if ((out == NULL) || (out_len == NULL))
  {
    return;
  }

  if (mode == 0U)
  {
    for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
    {
      uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
      OmniHand_WriteI16Le(&out[i * 2U], g_cfg.center_offset[physical_axis]);
    }
    *out_len = (uint8_t)(OMNIHAND_AXIS_COUNT * 2U);
    return;
  }

  if (mode == 2U)
  {
    for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
    {
      uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
      out[i] = g_cfg.reverse_dir[physical_axis];
    }
    *out_len = OMNIHAND_AXIS_COUNT;
    return;
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    OmniHand_WriteU16Le(&out[i * 4U], g_cfg.min_limit[physical_axis]);
    OmniHand_WriteU16Le(&out[(i * 4U) + 2U], g_cfg.max_limit[physical_axis]);
  }
  *out_len = (uint8_t)(OMNIHAND_AXIS_COUNT * 4U);
}

static HAL_StatusTypeDef OmniHand_CalibrateCenter(uint32_t axis_mask)
{
  HAL_StatusTypeDef status = HAL_OK;
  uint8_t previous_pause = 0U;

  if (axis_mask == 0UL)
  {
    axis_mask = (1UL << OMNIHAND_AXIS_COUNT) - 1UL;
  }

  OmniHand_PauseServoBusForDirectAccess(&previous_pause);
  OmniHand_RefreshAllState();
  for (uint8_t host_axis = 0U; host_axis < OMNIHAND_AXIS_COUNT; ++host_axis)
  {
    uint8_t i = OmniHand_HostAxisToPhysicalIndex(host_axis);
    int16_t current_raw;
    int16_t default_center;
    if ((i == 0xFFU) || ((axis_mask & (1UL << host_axis)) == 0UL))
    {
      continue;
    }
    current_raw = g_omnihand.axis_state[i].raw_position;
    default_center = (int16_t)OmniHand_PhysicalCenterDefault(k_axis_cfg[i].bus);
    if (k_axis_cfg[i].bus == OMNIHAND_BUS_HLS)
    {
      uint8_t offset_raw[2];
      int16_t old_offset = 0;
      int16_t delta;
      int16_t new_offset;
      uint16_t encoded;

      if (OmniHand_ServoRead(g_omnihand.hw.hls_uart,
                             k_axis_cfg[i].servo_id,
                             OMNIHAND_HLS_REG_POSITION_OFFSET,
                             offset_raw,
                             sizeof(offset_raw)) != HAL_OK)
      {
        status = HAL_ERROR;
        break;
      }
      old_offset = OmniHand_DecodeSigned15(OmniHand_ReadU16Le(offset_raw));
      delta = (int16_t)(current_raw - default_center);
      new_offset = OmniHand_NormalizeHlsPositionOffset((int32_t)old_offset + (int32_t)delta);
      encoded = OmniHand_EncodeSigned15(new_offset);
      OmniHand_WriteU16Le(offset_raw, encoded);
      if (OmniHand_HlsWriteEeprom(g_omnihand.hw.hls_uart,
                                  k_axis_cfg[i].servo_id,
                                  OMNIHAND_HLS_REG_POSITION_OFFSET,
                                  offset_raw,
                                  sizeof(offset_raw)) != HAL_OK)
      {
        status = HAL_ERROR;
        break;
      }
      g_cfg.center_offset[i] = new_offset;
    }
    else
    {
      g_cfg.center_offset[i] = (int16_t)(current_raw - default_center);
    }
  }
  OmniHand_ResumeServoBusAfterDirectAccess(previous_pause);

  if (status != HAL_OK)
  {
    return status;
  }

  OmniHand_CopyConfigToAxisLimits();
  return OmniHand_SaveConfigToFlash();
}

static HAL_StatusTypeDef OmniHand_SetCalibrationLimits(const uint8_t *payload, uint8_t len)
{
  uint16_t min_limits[OMNIHAND_AXIS_COUNT];
  uint16_t max_limits[OMNIHAND_AXIS_COUNT];
  OmniHandAxisLimit_t limits[OMNIHAND_AXIS_COUNT];
  uint32_t changed_mask = 0UL;
  uint8_t previous_pause = 0U;
  HAL_StatusTypeDef write_status = HAL_OK;

  if ((payload == NULL) || (len < (uint8_t)(OMNIHAND_AXIS_COUNT * 4U)))
  {
    return HAL_ERROR;
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    uint16_t min_limit = OmniHand_ReadU16Le(&payload[i * 4U]);
    uint16_t max_limit = OmniHand_ReadU16Le(&payload[(i * 4U) + 2U]);
    uint16_t physical_max = OmniHand_PhysicalPositionMax(k_axis_cfg[physical_axis].bus);

    min_limit = OmniHand_ClampU16(min_limit, 0U, (physical_max > 0U) ? (uint16_t)(physical_max - 1U) : 0U);
    max_limit = OmniHand_ClampU16(max_limit, 1U, physical_max);
    if (min_limit >= max_limit)
    {
      return HAL_ERROR;
    }

    min_limits[physical_axis] = min_limit;
    max_limits[physical_axis] = max_limit;
    if ((g_cfg.min_limit[physical_axis] != min_limit) ||
        (g_cfg.max_limit[physical_axis] != max_limit))
    {
      changed_mask |= (1UL << physical_axis);
    }
    limits[physical_axis].physical_min = (int16_t)min_limit;
    limits[physical_axis].physical_max = (int16_t)max_limit;
    limits[physical_axis].physical_center = (int16_t)(((int32_t)min_limit + (int32_t)max_limit) / 2L);
    limits[physical_axis].valid = 1U;
    if (OmniHand_AxisLimitIsValid(physical_axis, &limits[physical_axis]) == 0U)
    {
      return HAL_ERROR;
    }
  }

  if (changed_mask != 0UL)
  {
    OmniHand_PauseServoBusForDirectAccess(&previous_pause);
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    if ((changed_mask & (1UL << i)) == 0UL)
    {
      continue;
    }

    if (k_axis_cfg[i].bus == OMNIHAND_BUS_HLS)
    {
      uint8_t raw[4];
      OmniHand_WriteU16Le(&raw[0], min_limits[i]);
      OmniHand_WriteU16Le(&raw[2], max_limits[i]);
      if (OmniHand_HlsWriteEeprom(g_omnihand.hw.hls_uart, k_axis_cfg[i].servo_id, OMNIHAND_HLS_REG_MIN_ANGLE_LIMIT, raw, sizeof(raw)) != HAL_OK)
      {
        write_status = HAL_ERROR;
      }
    }
    else
    {
      uint8_t raw[4];
      OmniHand_WriteU16Be(&raw[0], min_limits[i]);
      OmniHand_WriteU16Be(&raw[2], max_limits[i]);
      if (OmniHand_ScsWriteEeprom(g_omnihand.hw.scs_uart, k_axis_cfg[i].servo_id, OMNIHAND_SCS_REG_MIN_ANGLE_LIMIT, raw, sizeof(raw)) != HAL_OK)
      {
        write_status = HAL_ERROR;
      }
    }
  }

  if (changed_mask != 0UL)
  {
    OmniHand_ResumeServoBusAfterDirectAccess(previous_pause);
  }
  if (write_status != HAL_OK)
  {
    return HAL_ERROR;
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    g_cfg.min_limit[i] = min_limits[i];
    g_cfg.max_limit[i] = max_limits[i];
    g_omnihand.axis_limit[i] = limits[i];
  }
  g_omnihand.axis_limits_loaded_from_servo = 1U;

  return OmniHand_SaveConfigToFlash();
}

static HAL_StatusTypeDef OmniHand_SetCalibrationReverse(const uint8_t *payload, uint8_t len)
{
  if ((payload == NULL) || (len < OMNIHAND_AXIS_COUNT))
  {
    return HAL_ERROR;
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    g_cfg.reverse_dir[physical_axis] = (payload[i] != 0U) ? 1U : 0U;
  }

  return OmniHand_SaveConfigToFlash();
}

static HAL_StatusTypeDef OmniHand_SetOutputMax(const uint8_t *payload, uint8_t len)
{
  uint32_t target_mask = 0U;

  if ((payload == NULL) || (len < (uint8_t)(OMNIHAND_AXIS_COUNT * 2U)))
  {
    return HAL_ERROR;
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    uint16_t value = OmniHand_NormalizeProtectCurrentForAxis(physical_axis, OmniHand_ReadU16Le(&payload[i * 2U]));
    g_cfg.protect_current[physical_axis] = value;
    g_control.torque_limit_current[physical_axis] = OMNIHAND_PWM_LIMIT_FULL;
    target_mask |= (1UL << physical_axis);
  }

  g_control.torque_limit_dirty_mask |= target_mask;
  g_control.force_dirty_mask |= target_mask;
  return OmniHand_SaveConfigToFlash();
}

static HAL_StatusTypeDef OmniHand_BuildOutputMaxPayload(uint8_t *out, uint8_t *out_len)
{
  if ((out == NULL) || (out_len == NULL))
  {
    return HAL_ERROR;
  }

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
    uint16_t value = g_cfg.protect_current[physical_axis];
    value = OmniHand_NormalizeProtectCurrentForAxis(physical_axis, value);
    g_cfg.protect_current[physical_axis] = value;
    OmniHand_WriteU16Le(&out[i * 2U], value);
  }
  *out_len = (uint8_t)(OMNIHAND_AXIS_COUNT * 2U);
  return HAL_OK;
}

static void OmniHand_BuildServoBusMapPayload(uint8_t *out, uint8_t *out_len)
{
  if ((out == NULL) || (out_len == NULL))
  {
    return;
  }

  memcpy(out, g_cfg.servo_bus_map, sizeof(g_cfg.servo_bus_map));
  *out_len = (uint8_t)sizeof(g_cfg.servo_bus_map);
}

static void OmniHand_BuildCanMasterIdPayload(uint8_t *out)
{
  uint16_t active_id = OmniHand_NormalizeCanMasterId(g_omnihand.can_master_id);
  uint16_t stored_id = OmniHand_NormalizeCanMasterId(g_cfg.can_master_id);

  if (out == NULL)
  {
    return;
  }

  OmniHand_WriteU16Le(&out[0], active_id);
  OmniHand_WriteU16Le(&out[2], stored_id);
  out[4] = (active_id != stored_id) ? 1U : 0U;
}

static HAL_StatusTypeDef OmniHand_RescanServoBusMapAndSave(uint8_t *reason)
{
  uint8_t bus_map[OMNIHAND_SERVO_BUS_GROUPS * OMNIHAND_SERVO_BUS_GROUP_SIZE];

  if (reason != NULL)
  {
    *reason = OMNIHAND_RESCAN_REASON_OK;
  }

  OmniHand_RefreshAllState();
  OmniHand_FillDefaultServoBusMap(bus_map);
  bus_map[0] = 0U;
  bus_map[6] = 0U;
  bus_map[12] = 0U;

  if (g_omnihand.axis_state[0].online != 0U) { bus_map[0]++; }
  if (g_omnihand.axis_state[1].online != 0U) { bus_map[0]++; }
  if (g_omnihand.axis_state[2].online != 0U) { bus_map[0]++; }
  if (g_omnihand.axis_state[4].online != 0U) { bus_map[0]++; }
  if (g_omnihand.axis_state[5].online != 0U) { bus_map[0]++; }
  if (g_omnihand.axis_state[7].online != 0U) { bus_map[6]++; }
  if (g_omnihand.axis_state[9].online != 0U) { bus_map[6]++; }
  if (g_omnihand.axis_state[3].online != 0U) { bus_map[12]++; }
  if (g_omnihand.axis_state[6].online != 0U) { bus_map[12]++; }
  if (g_omnihand.axis_state[8].online != 0U) { bus_map[12]++; }

  memcpy(g_cfg.servo_bus_map, bus_map, sizeof(bus_map));
  if (OmniHand_SaveConfigToFlash() != HAL_OK)
  {
    if (reason != NULL)
    {
      *reason = OMNIHAND_RESCAN_REASON_FLASH_FAIL;
    }
    return HAL_ERROR;
  }

  return HAL_OK;
}

static uint32_t OmniHand_CanLenToDlc(uint8_t len)
{
  switch (len)
  {
    case 0U: return FDCAN_DLC_BYTES_0;
    case 1U: return FDCAN_DLC_BYTES_1;
    case 2U: return FDCAN_DLC_BYTES_2;
    case 3U: return FDCAN_DLC_BYTES_3;
    case 4U: return FDCAN_DLC_BYTES_4;
    case 5U: return FDCAN_DLC_BYTES_5;
    case 6U: return FDCAN_DLC_BYTES_6;
    case 7U: return FDCAN_DLC_BYTES_7;
    case 8U: return FDCAN_DLC_BYTES_8;
    default: break;
  }
  if (len <= 12U)
  {
    return FDCAN_DLC_BYTES_12;
  }
  if (len <= 16U)
  {
    return FDCAN_DLC_BYTES_16;
  }
  if (len <= 20U)
  {
    return FDCAN_DLC_BYTES_20;
  }
  if (len <= 24U)
  {
    return FDCAN_DLC_BYTES_24;
  }
  if (len <= 32U)
  {
    return FDCAN_DLC_BYTES_32;
  }
  if (len <= 48U)
  {
    return FDCAN_DLC_BYTES_48;
  }
  return FDCAN_DLC_BYTES_64;
}

static uint8_t OmniHand_CanDlcToLen(uint32_t dlc)
{
  switch (dlc)
  {
    case FDCAN_DLC_BYTES_0:  return 0U;
    case FDCAN_DLC_BYTES_1:  return 1U;
    case FDCAN_DLC_BYTES_2:  return 2U;
    case FDCAN_DLC_BYTES_3:  return 3U;
    case FDCAN_DLC_BYTES_4:  return 4U;
    case FDCAN_DLC_BYTES_5:  return 5U;
    case FDCAN_DLC_BYTES_6:  return 6U;
    case FDCAN_DLC_BYTES_7:  return 7U;
    case FDCAN_DLC_BYTES_8:  return 8U;
    case FDCAN_DLC_BYTES_12: return 12U;
    case FDCAN_DLC_BYTES_16: return 16U;
    case FDCAN_DLC_BYTES_20: return 20U;
    case FDCAN_DLC_BYTES_24: return 24U;
    case FDCAN_DLC_BYTES_32: return 32U;
    case FDCAN_DLC_BYTES_48: return 48U;
    case FDCAN_DLC_BYTES_64: return 64U;
    default:                 return 0U;
  }
}

static HAL_StatusTypeDef OmniHand_SendSerialFrame(OmniHandHostSource_t source,
                                                  uint16_t node_id,
                                                  uint8_t cmd,
                                                  const uint8_t *payload,
                                                  uint8_t len)
{
  uint8_t frame[2U + 2U + 1U + 1U + OMNIHAND_MAX_SERIAL_PAYLOAD + 2U];
  uint16_t crc;
  uint16_t frame_len;

  if ((len + 1U) > OMNIHAND_MAX_SERIAL_PAYLOAD)
  {
    return HAL_ERROR;
  }

  frame[0] = OMNIHAND_SER_HDR0;
  frame[1] = OMNIHAND_SER_HDR1;
  frame[2] = (uint8_t)(node_id & 0xFFU);
  frame[3] = (uint8_t)((node_id >> 8U) & 0xFFU);
  frame[4] = (uint8_t)(len + 1U);
  frame[5] = cmd;

  if ((payload != NULL) && (len > 0U))
  {
    memcpy(&frame[6], payload, len);
  }

  crc = OmniHand_Crc16Ccitt(frame, (uint16_t)(6U + len));
  frame[6U + len] = (uint8_t)(crc & 0xFFU);
  frame[7U + len] = (uint8_t)((crc >> 8U) & 0xFFU);
  frame_len = (uint16_t)(8U + len);

  if (source == OMNIHAND_HOST_SRC_USB)
  {
    for (uint8_t retry = 0U; retry < OMNIHAND_USB_TX_RETRY_COUNT; ++retry)
    {
      if (CDC_Transmit_FS(frame, frame_len) == USBD_OK)
      {
        return HAL_OK;
      }
      osDelay(OMNIHAND_USB_TX_RETRY_MS);
    }
    return HAL_BUSY;
  }

  if (OmniHand_UartTxDma(OMNIHAND_UART_RS485, frame, frame_len, OMNIHAND_RS485_TIMEOUT_MS) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}

static void OmniHand_Reply(OmniHandHostSource_t source, uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  if (source == OMNIHAND_HOST_SRC_CAN)
  {
    FDCAN_TxHeaderTypeDef header;
    uint8_t frame[64];
    uint8_t total_len = (uint8_t)(len + 1U);

    if (total_len > 64U)
    {
      OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
      return;
    }

    memset(&header, 0, sizeof(header));
    memset(frame, 0, sizeof(frame));
    frame[0] = cmd;
    if ((payload != NULL) && (len > 0U))
    {
      memcpy(&frame[1], payload, len);
    }

    header.Identifier = OmniHand_NormalizeCanMasterId(g_omnihand.can_master_id);
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = OmniHand_CanLenToDlc(total_len);
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_ON;
    header.FDFormat = FDCAN_FD_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;

    if (HAL_FDCAN_GetTxFifoFreeLevel(g_omnihand.hw.fdcan) == 0U)
    {
      OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
      return;
    }

    if (HAL_FDCAN_AddMessageToTxFifoQ(g_omnihand.hw.fdcan, &header, frame) != HAL_OK)
    {
      OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
    }
    return;
  }

  if (OmniHand_SendSerialFrame(source, OMNIHAND_SERIAL_NODE_ID, cmd, payload, len) != HAL_OK)
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
  }
}

static void OmniHand_HandleMessage(const OmniHandHostMessage_t *msg)
{
  uint8_t out[OMNIHAND_REPLY_DATA_MAX];

  if (msg == NULL)
  {
    return;
  }

  if ((g_omnihand.host_command_mutex == NULL) ||
      (osMutexAcquire(g_omnihand.host_command_mutex, osWaitForever) != osOK))
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
    return;
  }

  memset(out, 0, sizeof(out));

  if ((g_omnihand.servo_passthrough_mode != 0U) &&
      (msg->cmd != OMNIHAND_CMD_SET_SERVO_PASSTHROUGH) &&
      (msg->cmd != OMNIHAND_CMD_GET_SERVO_PASSTHROUGH) &&
      (msg->cmd != OMNIHAND_CMD_SERVO_RAW_READ) &&
      (msg->cmd != OMNIHAND_CMD_SERVO_RAW_WRITE) &&
      (msg->cmd != OMNIHAND_CMD_GET_ERROR) &&
      (msg->cmd != OMNIHAND_CMD_CLR_ERROR) &&
      (msg->cmd != OMNIHAND_CMD_GET_SERIAL) &&
      (msg->cmd != OMNIHAND_CMD_GET_MODEL_VERSION))
  {
    out[0] = OMNIHAND_SERVO_PASSTHROUGH_RESULT_BLOCKED;
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
    OmniHand_Reply(msg->source, msg->cmd, out, 1U);
    (void)osMutexRelease(g_omnihand.host_command_mutex);
    return;
  }

  switch (msg->cmd)
  {
    case OMNIHAND_CMD_ENTER_DEBUG:
      if (((msg->source == OMNIHAND_HOST_SRC_USB) || (msg->source == OMNIHAND_HOST_SRC_RS485)) &&
          (msg->len >= 4U) &&
          (msg->payload[0] == 'D') &&
          (msg->payload[1] == 'B') &&
          (msg->payload[2] == 'G') &&
          (msg->payload[3] == '1'))
      {
        OmniHand_DebugSessionEnter(msg->source);
        out[0] = 'D';
        out[1] = 'B';
        out[2] = 'G';
        out[3] = '1';
        out[4] = OMNIHAND_DBG_PROTO_VERSION;
        OmniHand_Reply(msg->source, msg->cmd, out, 5U);
      }
      else
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
      }
      break;

    case OMNIHAND_CMD_OTA_CONTROL:
      if ((msg->len >= 7U) && (msg->payload[0] == OMNIHAND_OTA_REQUEST_SUBCMD))
      {
        OmniHand_RequestOtaBoot();
      }
      break;

    case OMNIHAND_CMD_SET_ENABLE:
    {
      uint8_t result = 1U;
      uint8_t was_enabled = g_control.torque_enable;
      OmniHand_DbgStoreU32(OMNIHAND_DBG_LAST_SET_ENABLE_VALUE, (msg->len >= 1U) ? msg->payload[0] : 0xFFFFFFFFUL);

      if (msg->len >= 1U)
      {
        if (msg->payload[0] == 0U)
        {
          g_omnihand.servo_bus_pause = 1U;
          g_omnihand.enable_state = 0U;
          g_control.torque_enable = 0U;
          if (g_control.servo_mode == OMNIHAND_HLS_MODE_CONST_CURRENT)
          {
            memset(g_omnihand.last_force_cmd, 0, sizeof(g_omnihand.last_force_cmd));
            g_control.force_dirty_mask = (1UL << OMNIHAND_AXIS_COUNT) - 1UL;
          }
          g_control.torque_sync_pending = 1U;
        }
        else if ((msg->payload[0] == 1U) || (msg->payload[0] == 2U))
        {
          g_omnihand.servo_bus_pause = 1U;
          g_omnihand.enable_state = msg->payload[0];
          g_control.torque_enable = 1U;
          if ((was_enabled == 0U) && (g_control.servo_mode != OMNIHAND_HLS_MODE_CONST_CURRENT))
          {
            uint32_t full_mask = (1UL << OMNIHAND_AXIS_COUNT) - 1UL;
            uint32_t pending_mask = g_control.position_dirty_mask & full_mask;

            OmniHand_SyncPositionTargetsToCurrentMask(full_mask & ~pending_mask);
            if (pending_mask == 0U)
            {
              g_control.position_dirty_mask |= full_mask;
            }
          }
          g_control.torque_sync_pending = 1U;
        }
        else
        {
          result = 0U;
          OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
        }
      }
      else
      {
        result = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
      }

      out[0] = result;
      OmniHand_PublishCommandCache();
      OmniHand_DbgStoreControlState();
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;
    }

    case OMNIHAND_CMD_GET_ENABLE:
      OmniHand_DbgStoreControlState();
      out[0] = g_omnihand.enable_state;
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;

    case OMNIHAND_CMD_SET_SINGLE_POS:
      if (msg->len >= 3U)
      {
        uint8_t axis = OmniHand_AxisIndex(msg->payload[0]);
        uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(axis);
        if (physical_axis != 0xFFU)
        {
          uint16_t position = OmniHand_ReadU16Le(&msg->payload[1]);
          if ((g_control.servo_mode != OMNIHAND_HLS_MODE_POSITION) ||
              (g_omnihand.pure_force_mode != 0U))
          {
            g_control.mode_sync_pending = 1U;
            g_control.pos_mode_profile_sync_pending = 1U;
            g_omnihand.servo_bus_pause = 1U;
          }
          g_control.servo_mode = OMNIHAND_HLS_MODE_POSITION;
          g_omnihand.last_position_cmd[physical_axis] = position;
          g_control.position_dirty_mask |= (1UL << physical_axis);
          OmniHand_PublishCommandCache();
          out[0] = msg->payload[0];
          OmniHand_WriteU16Le(&out[1], (uint16_t)g_omnihand.axis_state[physical_axis].position);
          OmniHand_Reply(msg->source, msg->cmd, out, 3U);
        }
      }
      break;

    case OMNIHAND_CMD_GET_SINGLE_POS:
      if (msg->len >= 1U)
      {
        uint8_t axis = OmniHand_AxisIndex(msg->payload[0]);
        uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(axis);
        if (physical_axis != 0xFFU)
        {
          out[0] = msg->payload[0];
          OmniHand_WriteU16Le(&out[1],
                              (uint16_t)OmniHand_ClampI16(g_omnihand.axis_state[physical_axis].position,
                                                          (int16_t)OMNIHAND_LOGICAL_MIN_POSITION,
                                                          (int16_t)OMNIHAND_LOGICAL_MAX_POSITION));
          OmniHand_Reply(msg->source, msg->cmd, out, 3U);
        }
      }
      break;

    case OMNIHAND_CMD_SET_ALL_POS:
      if (msg->len >= 20U)
      {
        if ((g_control.servo_mode != OMNIHAND_HLS_MODE_POSITION) ||
            (g_omnihand.pure_force_mode != 0U))
        {
          g_control.mode_sync_pending = 1U;
          g_control.pos_mode_profile_sync_pending = 1U;
          g_omnihand.servo_bus_pause = 1U;
        }
        g_control.servo_mode = OMNIHAND_HLS_MODE_POSITION;
        for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
        {
          uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
          if (physical_axis != 0xFFU)
          {
            g_omnihand.last_position_cmd[physical_axis] = OmniHand_ReadU16Le(&msg->payload[i * 2U]);
          }
        }
        g_control.position_dirty_mask = (1UL << OMNIHAND_AXIS_COUNT) - 1UL;
        OmniHand_PublishCommandCache();
      }
      else
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, OmniHand_BuildFullState(out));
      break;

    case OMNIHAND_CMD_GET_ALL_POS:
      OmniHand_BuildAllPosition(out);
      OmniHand_Reply(msg->source, msg->cmd, out, 20U);
      break;

    case OMNIHAND_CMD_GET_ALL_CURRENT:
      OmniHand_BuildAllCurrent(out);
      OmniHand_Reply(msg->source, msg->cmd, out, 20U);
      break;

    case OMNIHAND_CMD_GET_SIGNED_FORCE_FEEDBACK:
      OmniHand_BuildSignedForceFeedback(out);
      OmniHand_Reply(msg->source, msg->cmd, out, 20U);
      break;

    case OMNIHAND_CMD_GET_ALL_SPEED:
      OmniHand_BuildAllSpeed(out);
      OmniHand_Reply(msg->source, msg->cmd, out, 20U);
      break;

    case OMNIHAND_CMD_GET_ALL_SPEED_CURRENT:
      OmniHand_BuildAllSpeedCurrent(out);
      OmniHand_Reply(msg->source, msg->cmd, out, 40U);
      break;

    case OMNIHAND_CMD_GET_ALL_TEMP:
      OmniHand_BuildAllTemp(out);
      OmniHand_Reply(msg->source, msg->cmd, out, 10U);
      break;

    case OMNIHAND_CMD_GET_ERROR:
      OmniHand_WriteU16Le(out, g_omnihand.protocol_error);
      OmniHand_Reply(msg->source, msg->cmd, out, 2U);
      break;

    case OMNIHAND_CMD_CLR_ERROR:
      g_omnihand.protocol_error = OMNIHAND_PROTO_ERR_NONE;
      OmniHand_DbgStoreU32(OMNIHAND_DBG_PROTOCOL_ERROR, OMNIHAND_PROTO_ERR_NONE);
      OmniHand_ClearVelocityDiagnostics();
      OmniHand_DebugScopeClearError();
      out[0] = 1U;
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;

    case OMNIHAND_CMD_TOUCH_SINGLE:
    {
      uint8_t reply_len = 0U;
      if (msg->len >= 1U)
      {
        reply_len = OmniHand_BuildTouchSinglePayload(msg->payload[0], out, (uint8_t)sizeof(out));
      }
      if (reply_len == 0U)
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      break;
    }

    case OMNIHAND_CMD_TOUCH_GROUP1:
    {
      uint8_t reply_len = OmniHand_BuildTouchGroupPayload(0U, 3U, out, (uint8_t)sizeof(out));
      OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      break;
    }

    case OMNIHAND_CMD_TOUCH_GROUP2:
    {
      uint8_t reply_len = OmniHand_BuildTouchGroupPayload(3U, 2U, out, (uint8_t)sizeof(out));
      OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      break;
    }

    case OMNIHAND_CMD_TOUCH_GROUP3:
    {
      uint8_t reply_len = OmniHand_BuildTouchGroupPayload(5U, 2U, out, (uint8_t)sizeof(out));
      OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      break;
    }

    case OMNIHAND_CMD_SET_ALL_MIXED:
      if (msg->len >= 50U)
      {
        if ((g_control.servo_mode != OMNIHAND_HLS_MODE_POSITION) ||
            (g_omnihand.pure_force_mode != 0U))
        {
          g_control.mode_sync_pending = 1U;
          g_omnihand.servo_bus_pause = 1U;
        }
        g_control.servo_mode = OMNIHAND_HLS_MODE_POSITION;
        for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
        {
          uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
          if (physical_axis != 0xFFU)
          {
            g_omnihand.last_position_cmd[physical_axis] = OmniHand_ReadU16Le(&msg->payload[i * 2U]);
            g_omnihand.last_speed_cmd[physical_axis] = OmniHand_ReadI16Le(&msg->payload[20U + (i * 2U)]);
            g_omnihand.last_torque_limit[physical_axis] = OmniHand_PosTorqueFromU8(msg->payload[40U + i]);
            g_cfg.pos_target_torque[physical_axis] = g_omnihand.last_torque_limit[physical_axis];
          }
        }
        g_control.position_dirty_mask = (1UL << OMNIHAND_AXIS_COUNT) - 1UL;
        g_control.pos_mode_profile_sync_pending = 1U;
        OmniHand_PublishCommandCache();
      }
      else
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, OmniHand_BuildFullState(out));
      break;

    case OMNIHAND_CMD_GET_FULL_STATE:
      OmniHand_Reply(msg->source, msg->cmd, out, OmniHand_BuildFullState(out));
      break;

    case OMNIHAND_CMD_GET_PASSIVE_RAW:
      OmniHand_Reply(msg->source, msg->cmd, out, 0U);
      break;

    case OMNIHAND_CMD_GET_STATUS_PASSIVE:
      OmniHand_BuildAllStatus(out);
      OmniHand_Reply(msg->source, msg->cmd, out, 10U);
      break;

    case OMNIHAND_CMD_SET_FRICTION_COMP:
    {
      HAL_StatusTypeDef status = HAL_OK;
      uint8_t reply_len = 0U;
      if (msg->len >= (uint8_t)(OMNIHAND_AXIS_COUNT * 4U))
      {
        for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
        {
          uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
          g_control.friction_comp_coeff[physical_axis] = OmniHand_ReadF32Le(&msg->payload[i * 4U]);
          g_cfg.friction_comp_coeff[physical_axis] = g_control.friction_comp_coeff[physical_axis];
        }
        status = OmniHand_SaveConfigToFlash();
      }
      if (status != HAL_OK)
      {
        out[0] = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 1U);
        break;
      }
      OmniHand_BuildFrictionComp(out, &reply_len);
      OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      break;
    }

    case OMNIHAND_CMD_GET_FRICTION_COMP:
    {
      uint8_t reply_len = 0U;
      OmniHand_BuildFrictionComp(out, &reply_len);
      OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      break;
    }

    case OMNIHAND_CMD_CALIB_CENTER:
    {
      HAL_StatusTypeDef status;
      uint32_t mask = (msg->len >= 2U) ? OmniHand_ReadU16Le(msg->payload) : 0UL;
      if (g_control.calibration_mode == 0U)
      {
        out[0] = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 1U);
        break;
      }
      status = OmniHand_CalibrateCenter(mask);
      out[0] = (status == HAL_OK) ? 1U : 0U;
      if (status != HAL_OK)
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;
    }

    case OMNIHAND_CMD_SET_CALIB_LIMITS:
    {
      HAL_StatusTypeDef status;
      if (g_control.calibration_mode == 0U)
      {
        out[0] = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 1U);
        break;
      }
      status = OmniHand_SetCalibrationLimits(msg->payload, msg->len);
      out[0] = (status == HAL_OK) ? 1U : 0U;
      if (status != HAL_OK)
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;
    }

    case OMNIHAND_CMD_GET_CALIB:
    {
      uint8_t reply_len = 0U;
      uint8_t mode = (msg->len >= 1U) ? msg->payload[0] : 1U;
      OmniHand_BuildCalibrationPayload(mode, out, &reply_len);
      OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      break;
    }

    case OMNIHAND_CMD_SET_CALIB_REVERSE:
    {
      HAL_StatusTypeDef status;
      if (g_control.calibration_mode == 0U)
      {
        out[0] = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 1U);
        break;
      }
      status = OmniHand_SetCalibrationReverse(msg->payload, msg->len);
      out[0] = (status == HAL_OK) ? 1U : 0U;
      if (status != HAL_OK)
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;
    }

    case OMNIHAND_CMD_SET_CALIB_MODE:
      if (msg->len >= 1U)
      {
        g_control.calibration_mode = msg->payload[0] ? 1U : 0U;
        OmniHand_PublishCommandCache();
      }
      out[0] = g_control.calibration_mode;
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;

    case OMNIHAND_CMD_GET_CALIB_MODE:
      out[0] = g_control.calibration_mode;
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;

    case OMNIHAND_CMD_SET_GLOBAL_ACCEL:
      if (msg->len >= 1U)
      {
        g_cfg.pos_mode_accel = msg->payload[0];
        g_control.pos_mode_profile_sync_pending = 1U;
      }
      out[0] = g_cfg.pos_mode_accel;
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;

    case OMNIHAND_CMD_GET_GLOBAL_ACCEL:
      out[0] = g_cfg.pos_mode_accel;
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;

    case OMNIHAND_CMD_SET_OUTPUT_MAX:
    {
      HAL_StatusTypeDef status;
      uint8_t reply_len = 0U;
      if (g_control.calibration_mode == 0U)
      {
        out[0] = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 1U);
        break;
      }
      status = OmniHand_SetOutputMax(msg->payload, msg->len);
      if (status != HAL_OK)
      {
        out[0] = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 1U);
        break;
      }
      if (OmniHand_BuildOutputMaxPayload(out, &reply_len) != HAL_OK)
      {
        out[0] = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      }
      else
      {
        OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      }
      break;
    }

    case OMNIHAND_CMD_GET_OUTPUT_MAX:
    {
      uint8_t reply_len = 0U;
      if (OmniHand_BuildOutputMaxPayload(out, &reply_len) != HAL_OK)
      {
        out[0] = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      }
      else
      {
        OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      }
      break;
    }

    case OMNIHAND_CMD_SET_POS_TARGET_TORQUE:
      if (msg->len >= (uint8_t)(OMNIHAND_AXIS_COUNT * 2U))
      {
        for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
        {
          uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
          int16_t value = OmniHand_ReadI16Le(&msg->payload[i * 2U]);
          if (value < 0)
          {
            value = (int16_t)(-value);
          }
          g_omnihand.last_torque_limit[physical_axis] = OmniHand_ClampU16((uint16_t)value, 0U, 2047U);
          g_cfg.pos_target_torque[physical_axis] = g_omnihand.last_torque_limit[physical_axis];
        }
        if (g_control.servo_mode != OMNIHAND_HLS_MODE_CONST_CURRENT)
        {
          g_control.position_dirty_mask = (1UL << OMNIHAND_AXIS_COUNT) - 1UL;
        }
        OmniHand_PublishCommandCache();
      }
      for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
      {
        uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
        OmniHand_WriteU16Le(&out[i * 2U], g_omnihand.last_torque_limit[physical_axis]);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, 20U);
      break;

    case OMNIHAND_CMD_GET_POS_TARGET_TORQUE:
      for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
      {
        uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
        OmniHand_WriteU16Le(&out[i * 2U], g_omnihand.last_torque_limit[physical_axis]);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, 20U);
      break;

    case OMNIHAND_CMD_GET_SERVO_BUS_MAP:
    {
      uint8_t reply_len = 0U;
      OmniHand_BuildServoBusMapPayload(out, &reply_len);
      OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      break;
    }

    case OMNIHAND_CMD_RESCAN_SERVO_BUS_MAP:
    {
      uint8_t reason = OMNIHAND_RESCAN_REASON_OK;
      HAL_StatusTypeDef status;
      if (g_control.calibration_mode == 0U)
      {
        out[0] = 0U;
        out[1] = OMNIHAND_RESCAN_REASON_NOT_CALIB;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 2U);
        break;
      }
      status = OmniHand_RescanServoBusMapAndSave(&reason);
      out[0] = (status == HAL_OK) ? 1U : 0U;
      out[1] = reason;
      if (status != HAL_OK)
      {
        OmniHand_SetProtocolError((reason == OMNIHAND_RESCAN_REASON_FLASH_FAIL) ? OMNIHAND_PROTO_ERR_CALIB : OMNIHAND_PROTO_ERR_COMM);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, 2U);
      break;
    }

    case OMNIHAND_CMD_GET_FLASH_CONFIG:
    {
      uint16_t offset = 0U;
      uint8_t requested_len = OMNIHAND_CONFIG_CHUNK_MAX_LEN;
      uint8_t reply_len = 0U;
      if (msg->len >= 2U)
      {
        offset = OmniHand_ReadU16Le(msg->payload);
      }
      if (msg->len >= 3U)
      {
        requested_len = msg->payload[2];
      }
      OmniHand_BuildFlashConfigPayload(offset, requested_len, out, &reply_len);
      if (reply_len == 0U)
      {
        out[0] = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
        OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      }
      else
      {
        OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      }
      break;
    }

    case OMNIHAND_CMD_SET_FLASH_CONFIG:
    {
      uint8_t reason = OMNIHAND_FLASH_IMPORT_OK;
      uint16_t next_offset = 0U;
      HAL_StatusTypeDef status;
      if (g_control.calibration_mode == 0U)
      {
        out[0] = 0U;
        out[1] = OMNIHAND_FLASH_IMPORT_NOT_CALIB;
        OmniHand_WriteU16Le(&out[2], 0U);
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 4U);
        break;
      }
      status = OmniHand_HandleFlashConfigImportChunk(msg->payload, msg->len, &reason, &next_offset);
      out[0] = (status == HAL_OK) ? 1U : 0U;
      out[1] = reason;
      OmniHand_WriteU16Le(&out[2], next_offset);
      if (status != HAL_OK)
      {
        OmniHand_SetProtocolError((reason == OMNIHAND_FLASH_IMPORT_FLASH_FAIL) ? OMNIHAND_PROTO_ERR_CALIB : OMNIHAND_PROTO_ERR_PARAM);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, 4U);
      break;
    }

    case OMNIHAND_CMD_GET_VENDOR_INFO:
    {
      uint16_t offset = 0U;
      uint8_t requested_len = OMNIHAND_CONFIG_CHUNK_MAX_LEN;
      uint8_t reply_len = 0U;
      if (msg->len >= 2U)
      {
        offset = OmniHand_ReadU16Le(msg->payload);
      }
      if (msg->len >= 3U)
      {
        requested_len = msg->payload[2];
      }
      OmniHand_BuildVendorInfoPayload(offset, requested_len, out, &reply_len);
      if (reply_len == 0U)
      {
        out[0] = 0U;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
        OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      }
      else
      {
        OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      }
      break;
    }

    case OMNIHAND_CMD_SET_VENDOR_INFO:
    {
      uint8_t reason = OMNIHAND_VENDOR_INFO_REASON_OK;
      uint16_t applied_flags = 0U;
      HAL_StatusTypeDef status;
      if (g_control.calibration_mode == 0U)
      {
        out[0] = 0U;
        out[1] = OMNIHAND_VENDOR_INFO_REASON_NOT_CALIB;
        OmniHand_WriteU16Le(&out[2], 0U);
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
        OmniHand_Reply(msg->source, msg->cmd, out, 4U);
        break;
      }
      status = OmniHand_HandleVendorInfoSet(msg->payload, msg->len, &reason, &applied_flags);
      out[0] = (status == HAL_OK) ? 1U : 0U;
      out[1] = reason;
      OmniHand_WriteU16Le(&out[2], applied_flags);
      if (status != HAL_OK)
      {
        OmniHand_SetProtocolError((reason == OMNIHAND_VENDOR_INFO_REASON_FLASH_FAIL) ?
                                  OMNIHAND_PROTO_ERR_CALIB :
                                  OMNIHAND_PROTO_ERR_PARAM);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, 4U);
      break;
    }

    case OMNIHAND_CMD_SET_SERVO_PASSTHROUGH:
    {
      uint8_t result;
      if ((msg->len == 1U) && (msg->payload[0] == 0U))
      {
        result = OmniHand_SetServoPassthroughMode(0U, 0U, 0U);
      }
      else if ((msg->len == 3U) && (msg->payload[0] == 1U))
      {
        result = OmniHand_SetServoPassthroughMode(1U, msg->payload[1], msg->payload[2]);
      }
      else
      {
        result = OMNIHAND_SERVO_PASSTHROUGH_RESULT_BAD_LEN;
      }
      out[0] = result;
      out[1] = g_omnihand.servo_passthrough_mode;
      out[2] = g_omnihand.servo_passthrough_bus;
      out[3] = g_omnihand.servo_passthrough_id;
      if (result != OMNIHAND_SERVO_PASSTHROUGH_RESULT_OK)
      {
        OmniHand_SetProtocolError((result == OMNIHAND_SERVO_PASSTHROUGH_RESULT_IO) ?
                                  OMNIHAND_PROTO_ERR_COMM : OMNIHAND_PROTO_ERR_PARAM);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, 4U);
      break;
    }

    case OMNIHAND_CMD_GET_SERVO_PASSTHROUGH:
      out[0] = g_omnihand.servo_passthrough_mode;
      out[1] = g_omnihand.servo_passthrough_bus;
      out[2] = g_omnihand.servo_passthrough_id;
      OmniHand_Reply(msg->source, msg->cmd, out, 3U);
      break;

    case OMNIHAND_CMD_SERVO_RAW_READ:
    {
      uint8_t reply_len = 0U;
      uint8_t result = OmniHand_ServoPassthroughRead(msg, out, &reply_len);
      if (result != OMNIHAND_SERVO_PASSTHROUGH_RESULT_OK)
      {
        OmniHand_SetProtocolError((result == OMNIHAND_SERVO_PASSTHROUGH_RESULT_IO) ?
                                  OMNIHAND_PROTO_ERR_COMM : OMNIHAND_PROTO_ERR_PARAM);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      break;
    }

    case OMNIHAND_CMD_SERVO_RAW_WRITE:
    {
      uint8_t reply_len = 0U;
      uint8_t result = OmniHand_ServoPassthroughWrite(msg, out, &reply_len);
      if (result != OMNIHAND_SERVO_PASSTHROUGH_RESULT_OK)
      {
        OmniHand_SetProtocolError((result == OMNIHAND_SERVO_PASSTHROUGH_RESULT_IO) ?
                                  OMNIHAND_PROTO_ERR_COMM : OMNIHAND_PROTO_ERR_PARAM);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, reply_len);
      break;
    }

    case OMNIHAND_CMD_SET_CAN_MASTER_ID:
    {
      uint8_t success = 0U;
      uint16_t old_can_master_id = g_cfg.can_master_id;
      if (g_control.calibration_mode == 0U)
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
      }
      else if (msg->len >= 2U)
      {
        uint16_t can_master_id = OmniHand_ReadU16Le(msg->payload);
        if (OmniHand_CanMasterIdIsValid(can_master_id) != 0U)
        {
          g_cfg.can_master_id = can_master_id;
          g_cfg.reserved = 0U;
          if (OmniHand_SaveConfigToFlash() == HAL_OK)
          {
            success = 1U;
          }
          else
          {
            g_cfg.can_master_id = old_can_master_id;
            OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_CALIB);
          }
        }
        else
        {
          OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
        }
      }
      else
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
      }

      out[0] = success;
      OmniHand_BuildCanMasterIdPayload(&out[1]);
      OmniHand_Reply(msg->source, msg->cmd, out, 6U);
      break;
    }

    case OMNIHAND_CMD_GET_CAN_MASTER_ID:
      OmniHand_BuildCanMasterIdPayload(out);
      OmniHand_Reply(msg->source, msg->cmd, out, 5U);
      break;

    case OMNIHAND_CMD_SERVO_LATENCY_TEST:
    {
      uint8_t host_axis = (msg->len >= 1U) ? msg->payload[0] : 4U;
      uint8_t op = (msg->len >= 2U) ? msg->payload[1] : OMNIHAND_SERVO_LATENCY_READ;
      uint8_t host_axis_index = OmniHand_AxisIndex(host_axis);
      uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(host_axis_index);
      HAL_StatusTypeDef write_status = HAL_OK;
      HAL_StatusTypeDef read_status = HAL_OK;
      uint32_t write_us = 0U;
      uint32_t read_us = 0U;
      uint8_t success = 0U;
      uint8_t previous_pause = 0U;

      if ((host_axis_index == 0xFFU) ||
          (physical_axis == 0xFFU) ||
          (op > OMNIHAND_SERVO_LATENCY_WRITE_READ))
      {
        write_status = HAL_ERROR;
        read_status = HAL_ERROR;
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
      }
      else
      {
        OmniHand_PauseServoBusForDirectAccess(&previous_pause);
        if ((op == OMNIHAND_SERVO_LATENCY_WRITE) ||
            (op == OMNIHAND_SERVO_LATENCY_WRITE_READ))
        {
          uint32_t start = OmniHand_CycleCount();
          write_status = OmniHand_WriteAxisCachedTarget(physical_axis);
          write_us = OmniHand_ElapsedUs(start);
        }

        if ((op == OMNIHAND_SERVO_LATENCY_READ) ||
            (op == OMNIHAND_SERVO_LATENCY_WRITE_READ))
        {
          uint32_t start = OmniHand_CycleCount();
          read_status = OmniHand_RefreshAxisState(physical_axis);
          read_us = OmniHand_ElapsedUs(start);
        }
        OmniHand_ResumeServoBusAfterDirectAccess(previous_pause);

        success = ((write_status == HAL_OK) && (read_status == HAL_OK)) ? 1U : 0U;
      }

      out[0] = success;
      out[1] = host_axis;
      out[2] = (physical_axis == 0xFFU) ? 0xFFU : (uint8_t)k_axis_cfg[physical_axis].bus;
      out[3] = (physical_axis == 0xFFU) ? 0xFFU : k_axis_cfg[physical_axis].servo_id;
      out[4] = op;
      out[5] = (uint8_t)write_status;
      out[6] = (uint8_t)read_status;
      OmniHand_WriteU32Le(&out[7], write_us);
      OmniHand_WriteU32Le(&out[11], read_us);
      out[15] = (uint8_t)(g_omnihand_dbg[OMNIHAND_DBG_LAST_SERVO_PKT_RESULT] & 0xFFU);
      out[16] = (uint8_t)(g_omnihand_dbg[OMNIHAND_DBG_LAST_SERVO_PKT_STATUS] & 0xFFU);
      OmniHand_Reply(msg->source, msg->cmd, out, 17U);
      break;
    }

    case OMNIHAND_CMD_SET_CONTROL_SOURCE:
      if (msg->len >= 1U)
      {
        if (msg->payload[0] <= 1U)
        {
          g_omnihand.control_source = msg->payload[0];
        }
        else
        {
          OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
        }
      }
      else
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
      }
      out[0] = g_omnihand.control_source;
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;

    case OMNIHAND_CMD_GET_CONTROL_SOURCE:
      out[0] = g_omnihand.control_source;
      OmniHand_Reply(msg->source, msg->cmd, out, 1U);
      break;

    case OMNIHAND_CMD_SET_PURE_FORCE:
    {
      int16_t force_cmd[OMNIHAND_AXIS_COUNT];
      uint8_t valid = 0U;

      OmniHand_DbgBump(OMNIHAND_DBG_FORCE_MSG_SEQ);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_HANDLER_STAGE, 0x8900UL);
      memset(force_cmd, 0, sizeof(force_cmd));

      if (msg->len >= 20U)
      {
        for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
        {
          uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
          if (physical_axis != 0xFFU)
          {
            force_cmd[physical_axis] = OmniHand_ReadI16Le(&msg->payload[i * 2U]);
          }
        }
        valid = 1U;
      }
      else if (msg->len >= 15U)
      {
        for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
        {
          uint8_t physical_axis = OmniHand_HostAxisToPhysicalIndex(i);
          if (physical_axis != 0xFFU)
          {
            force_cmd[physical_axis] = OmniHand_ReadPackedI12(msg->payload, i);
          }
        }
        valid = 1U;
      }
      else
      {
        OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
      }
      OmniHand_DbgStoreU32(OMNIHAND_DBG_FORCE_FRAME_VALID, valid);

      if (valid != 0U)
      {
        uint32_t dirty_mask = 0U;
        uint8_t need_mode_sync;
        uint8_t requested_enable = (g_omnihand.enable_state != 0U) ? 1U : 0U;

        OmniHand_DbgStoreU32(OMNIHAND_DBG_HANDLER_STAGE, 0x8901UL);
        need_mode_sync = (g_control.servo_mode != OMNIHAND_HLS_MODE_CONST_CURRENT) ? 1U : 0U;
        if (need_mode_sync != 0U)
        {
          dirty_mask = (1UL << OMNIHAND_AXIS_COUNT) - 1UL;
          g_control.mode_sync_pending = 1U;
          g_omnihand.servo_bus_pause = 1U;
        }
        if (requested_enable != 0U)
        {
          g_control.torque_enable = 1U;
          g_control.torque_sync_pending = 1U;
        }
        g_control.servo_mode = OMNIHAND_HLS_MODE_CONST_CURRENT;
        for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
        {
          if (g_omnihand.last_force_cmd[i] != force_cmd[i])
          {
            dirty_mask |= (1UL << i);
          }
          g_omnihand.last_force_cmd[i] = force_cmd[i];
          OmniHand_DbgStoreI16(OMNIHAND_DBG_AXIS_FORCE_CMD_BASE + i, force_cmd[i]);
        }
        g_control.force_dirty_mask |= dirty_mask;
        OmniHand_PublishCommandCache();
        OmniHand_DbgStoreU32(OMNIHAND_DBG_HANDLER_STAGE, 0x8905UL);
      }
      else
      {
        OmniHand_DbgStoreU32(OMNIHAND_DBG_HANDLER_STAGE, 0x89E1UL);
      }
      OmniHand_Reply(msg->source, msg->cmd, out, OmniHand_BuildFullState(out));
      break;
    }

    case OMNIHAND_CMD_GET_SERIAL:
      OmniHand_BuildSerialPayload(out);
      OmniHand_Reply(msg->source, msg->cmd, out, OMNIHAND_VENDOR_INFO_SERIAL_LEN);
      break;

    case OMNIHAND_CMD_GET_MODEL_VERSION:
      OmniHand_BuildModelVersionPayload(out);
      OmniHand_Reply(msg->source, msg->cmd, out, OMNIHAND_MODEL_VERSION_PAYLOAD_LEN);
      break;

    default:
      OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_PARAM);
      break;
  }

  (void)osMutexRelease(g_omnihand.host_command_mutex);
}

static void OmniHand_TouchTask(void *argument)
{
  uint8_t sensor_index = 0U;
  uint32_t next_tick;

  (void)argument;
  next_tick = osKernelGetTickCount();

  for (;;)
  {
    const OmniHandTouchSensor_t *sensor;
    uint8_t raw[OMNIHAND_TOUCH_MAX_RAW_LEN];
    uint8_t raw_len = 0U;
    HAL_StatusTypeDef status;
    uint32_t now = osKernelGetTickCount();

    if (OmniHand_TickDelta(now, g_omnihand.touch_ready_tick) < 0)
    {
      next_tick = (uint32_t)(now + OMNIHAND_TOUCH_SCAN_PERIOD_MS);
      osDelay(OMNIHAND_TOUCH_SCAN_PERIOD_MS);
      continue;
    }

    sensor = &k_touch_sensors[sensor_index];
    memset(raw, 0, sizeof(raw));
    status = OmniHand_ReadTouchSensor(sensor, raw, &raw_len);
    OmniHand_UpdateTouchCache(sensor, status, raw, raw_len);

    sensor_index = (uint8_t)(sensor_index + 1U);
    if (sensor_index >= OMNIHAND_TOUCH_SENSOR_COUNT)
    {
      sensor_index = 0U;
    }

    next_tick = (uint32_t)(next_tick + OMNIHAND_TOUCH_SCAN_PERIOD_MS);
    now = osKernelGetTickCount();
    if (OmniHand_TickDelta(now, next_tick) < 0)
    {
      osDelay((uint32_t)(next_tick - now));
    }
    else
    {
      next_tick = now;
      osDelay(1U);
    }
  }
}

static uint32_t OmniHand_Apb1TimerClockHz(void)
{
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  uint32_t ppre1 = READ_BIT(RCC->CFGR, RCC_CFGR_PPRE1);

  return (ppre1 == RCC_HCLK_DIV1) ? pclk1 : (pclk1 * 2U);
}

static HAL_StatusTypeDef OmniHand_ConfigBasicTimer(TIM_TypeDef *timer, uint32_t period_ms)
{
  uint32_t timer_clock = OmniHand_Apb1TimerClockHz();
  uint32_t prescaler;
  uint32_t period;

  if ((timer == NULL) || (timer_clock < 1000000U) || (period_ms == 0U))
  {
    return HAL_ERROR;
  }

  prescaler = (timer_clock / 1000000U) - 1U;
  period = (period_ms * 1000U) - 1U;
  if ((prescaler > 0xFFFFU) || (period > 0xFFFFU))
  {
    return HAL_ERROR;
  }

  timer->CR1 = 0U;
  timer->CR2 = 0U;
  timer->DIER = 0U;
  timer->SR = 0U;
  timer->PSC = (uint16_t)prescaler;
  timer->ARR = (uint16_t)period;
  timer->EGR = TIM_EGR_UG;
  timer->SR = 0U;
  return HAL_OK;
}

static void OmniHand_ConfigureRuntimeIrqPriorities(void)
{
  HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn, OMNIHAND_RUNTIME_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(FDCAN2_IT1_IRQn, OMNIHAND_RUNTIME_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(SPI1_IRQn, OMNIHAND_RUNTIME_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(USART1_IRQn, OMNIHAND_RUNTIME_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(USART2_IRQn, OMNIHAND_SERVO_UART_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(USART3_IRQn, OMNIHAND_SERVO_UART_IRQ_PRIORITY, 0U);

  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, OMNIHAND_RUNTIME_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, OMNIHAND_RUNTIME_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, OMNIHAND_SERVO_UART_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, OMNIHAND_SERVO_UART_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, OMNIHAND_SERVO_UART_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, OMNIHAND_SERVO_UART_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, OMNIHAND_RUNTIME_IRQ_PRIORITY, 0U);
}

static HAL_StatusTypeDef OmniHand_ServoTimerStart(void)
{
  __HAL_RCC_TIM6_CLK_ENABLE();
  __HAL_RCC_TIM7_CLK_ENABLE();

  OmniHand_ConfigureRuntimeIrqPriorities();

  if (OmniHand_ConfigBasicTimer(TIM6, OMNIHAND_CTRL_SERVICE_PERIOD_MS) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (OmniHand_ConfigBasicTimer(TIM7, OMNIHAND_SCS_SERVICE_PERIOD_MS) != HAL_OK)
  {
    return HAL_ERROR;
  }

  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, OMNIHAND_HLS_TIMER_IRQ_PRIORITY, 0U);
  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
  HAL_NVIC_SetPriority(TIM7_DAC_IRQn, OMNIHAND_SCS_TIMER_IRQ_PRIORITY, 0U);
  HAL_NVIC_EnableIRQ(TIM7_DAC_IRQn);

  TIM6->DIER = TIM_DIER_UIE;
  TIM6->CR1 = TIM_CR1_CEN;
  TIM7->DIER = TIM_DIER_UIE;
  TIM7->CR1 = TIM_CR1_CEN;
  return HAL_OK;
}

void OmniHand_ServoTimerIrqHandler(void)
{
  uint32_t result;

  if ((TIM6->SR & TIM_SR_UIF) == 0U)
  {
    return;
  }

  TIM6->SR &= ~TIM_SR_UIF;
  ++g_servo_timer_tick_count;
  OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_TICK, g_servo_timer_tick_count);

  if (g_omnihand.task_handle == NULL)
  {
    ++g_servo_timer_missed_count;
    OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_MISSED, g_servo_timer_missed_count);
    return;
  }

  if (g_omnihand.servo_bus_pause == 0U)
  {
    (void)OmniHand_ServiceFastServoCycle(1U);
  }

  result = osThreadFlagsSet(g_omnihand.task_handle, OMNIHAND_TASK_FLAG_SERVO_TIMER);
  g_servo_timer_flag_status = result;
  OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_FLAGS, result);
  if ((result & osFlagsError) != 0U)
  {
    ++g_servo_timer_missed_count;
    OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_MISSED, g_servo_timer_missed_count);
  }
}

void OmniHand_ScsTimerIrqHandler(void)
{
  uint32_t result;

  if ((TIM7->SR & TIM_SR_UIF) == 0U)
  {
    return;
  }

  TIM7->SR &= ~TIM_SR_UIF;
  ++g_scs_timer_tick_count;

  if (g_omnihand.task_handle == NULL)
  {
    ++g_servo_timer_missed_count;
    OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_MISSED, g_servo_timer_missed_count);
    return;
  }

  if (g_omnihand.servo_bus_pause == 0U)
  {
    (void)OmniHand_ServiceFastScsCycle(1U);
  }

  result = osThreadFlagsSet(g_omnihand.task_handle, OMNIHAND_TASK_FLAG_SCS_TIMER);
  g_servo_timer_flag_status = result;
  OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_FLAGS, result);
  if ((result & osFlagsError) != 0U)
  {
    ++g_servo_timer_missed_count;
    OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_MISSED, g_servo_timer_missed_count);
  }
}

static void OmniHand_Task(void *argument)
{
  uint32_t last_timer_tick = 0U;
  uint32_t last_scs_timer_tick = 0U;
  uint32_t last_limit_retry = 0U;
  HAL_StatusTypeDef startup_torque_status;
  uint32_t now;

  (void)argument;
  g_omnihand.enable_state = 0U;
  g_control.torque_enable = 0U;
  startup_torque_status = OmniHand_StartupTorqueDisable(3U);
  if (OmniHand_SetTorqueEnable(0U) != HAL_OK)
  {
    startup_torque_status = HAL_ERROR;
  }
  g_control.torque_sync_pending = (startup_torque_status == HAL_OK) ? 0U : 1U;
  OmniHand_BackfillAxisLimitsFromServo();
  if (OmniHand_StartupTorqueDisable(1U) != HAL_OK)
  {
    g_control.torque_sync_pending = 1U;
  }
  OmniHand_RefreshAllState();
  OmniHand_SyncPositionTargetsToCurrent();
  if (g_control.mode_sync_pending != 0U)
  {
    if (OmniHand_SetPureForceMode(0U) != HAL_OK)
    {
      OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_ACTUATOR);
    }
    g_control.mode_sync_pending = 0U;
    g_omnihand.servo_bus_pause = 0U;
    OmniHand_DbgStoreControlState();
  }
  OmniHand_PublishCommandCache();
  if (OmniHand_ServoTimerStart() != HAL_OK)
  {
    OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
  }

  for (;;)
  {
    uint32_t flags;

    flags = osThreadFlagsWait(OMNIHAND_TASK_FLAG_SCS_RX_IDLE |
                              OMNIHAND_TASK_FLAG_SERVO_TIMER |
                              OMNIHAND_TASK_FLAG_SCS_TIMER,
                              osFlagsWaitAny,
                              1U);
    if ((flags & osFlagsError) != 0UL)
    {
      flags = 0U;
    }

    if ((flags & OMNIHAND_TASK_FLAG_SCS_RX_IDLE) != 0UL)
    {
      OmniHand_ServiceScsRxIdle();
    }
    OmniHand_ServiceScsFastTimeout();

    if ((flags & OMNIHAND_TASK_FLAG_SERVO_TIMER) != 0UL)
    {
      uint32_t timer_tick = g_servo_timer_tick_count;
      uint32_t timer_delta = timer_tick - last_timer_tick;

      if ((last_timer_tick != 0U) && (timer_delta > 1U))
      {
        g_servo_timer_missed_count += (timer_delta - 1U);
      }
      last_timer_tick = timer_tick;
      g_servo_timer_last_task_delta = timer_delta;
      ++g_servo_timer_loop_count;
      g_servo_timer_last_control_tick = osKernelGetTickCount();
      OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_TICK, timer_tick);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_DELTA, timer_delta);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_MISSED, g_servo_timer_missed_count);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_LOOPS, g_servo_timer_loop_count);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_CTRL_TICK, g_servo_timer_last_control_tick);
      OmniHand_ServiceControl();
    }
    if ((flags & OMNIHAND_TASK_FLAG_SCS_TIMER) != 0UL)
    {
      uint32_t timer_tick = g_scs_timer_tick_count;
      uint32_t timer_delta = timer_tick - last_scs_timer_tick;

      if ((last_scs_timer_tick != 0U) && (timer_delta > 1U))
      {
        g_servo_timer_missed_count += (timer_delta - 1U);
        OmniHand_DbgStoreU32(OMNIHAND_DBG_TIMER_MISSED, g_servo_timer_missed_count);
      }
      last_scs_timer_tick = timer_tick;
      g_scs_timer_last_task_delta = timer_delta;
      ++g_scs_timer_loop_count;
    }

    now = osKernelGetTickCount();
    if ((g_omnihand.servo_passthrough_mode == 0U) &&
        (g_omnihand.axis_limits_loaded_from_servo == 0U) &&
        ((now - last_limit_retry) >= OMNIHAND_LIMIT_RETRY_PERIOD_MS))
    {
      OmniHand_BackfillAxisLimitsFromServo();
      last_limit_retry = now;
    }

    OmniHand_DebugScopeServiceTx();
  }
}

static void OmniHand_HostTask(void *argument)
{
  OmniHandHostMessage_t msg;
  OmniHandDebugPacket_t debug_pkt;

  (void)argument;

  for (;;)
  {
    if (osMessageQueueGet(g_omnihand.host_queue, &msg, NULL, 1U) == osOK)
    {
      OmniHand_HandleMessage(&msg);
    }

    while (osMessageQueueGet(g_omnihand.debug_queue, &debug_pkt, NULL, 0U) == osOK)
    {
      OmniHand_DebugSessionEnter(debug_pkt.source);
      OmniHand_HandleDebugPacket(&debug_pkt);
    }
  }
}

static void OmniHand_CanTask(void *argument)
{
  OmniHandHostMessage_t msg;

  (void)argument;

  for (;;)
  {
    if (osMessageQueueGet(g_omnihand.can_queue, &msg, NULL, osWaitForever) == osOK)
    {
      OmniHand_HandleMessage(&msg);
    }
  }
}

HAL_StatusTypeDef OmniHand_ControllerInit(const OmniHandHwIf_t *hw)
{
  FDCAN_FilterTypeDef filter;
  uint16_t dbg_i;

  if ((hw == NULL) ||
      (hw->fdcan == NULL) ||
      (hw->touch_i2c == NULL) ||
      (hw->rs485_uart == NULL) ||
      (hw->hls_uart == NULL) ||
      (hw->scs_uart == NULL))
  {
    return HAL_ERROR;
  }

  memset(&g_omnihand, 0, sizeof(g_omnihand));
  memset(&g_control, 0, sizeof(g_control));
  memset(&g_cfg, 0, sizeof(g_cfg));
  memset(&g_debug_parser, 0, sizeof(g_debug_parser));
  memset(&g_debug_scope, 0, sizeof(g_debug_scope));
  memset(&g_flash_export_image, 0, sizeof(g_flash_export_image));
  memset(g_flash_import_buf, 0, sizeof(g_flash_import_buf));
  memset(g_vendor_info_page_buf, 0, sizeof(g_vendor_info_page_buf));
  memset(g_debug_scope_storage, 0, sizeof(g_debug_scope_storage));
  for (uint8_t buffer = 0U; buffer < OMNIHAND_DBG_SCOPE_BUFFER_COUNT; ++buffer)
  {
    g_debug_scope_buf[buffer] = g_debug_scope_storage[buffer];
  }
  g_debug_scope_error_code = OMNIHAND_DBG_SCOPE_ERR_NONE;
  g_flash_import_total_len = 0U;
  g_flash_import_received = 0U;
  g_debug_session_until_ms = 0U;
  g_debug_source = OMNIHAND_HOST_SRC_USB;
  g_debug_tx_seq = 0U;
  g_debug_break_stop_count = 0U;
  g_debug_cycle_last = 0U;
  g_debug_cycle_high = 0ULL;
  g_servo_timer_tick_count = 0U;
  g_servo_timer_last_task_delta = 0U;
  g_servo_timer_missed_count = 0U;
  g_servo_timer_flag_status = 0U;
  g_servo_timer_loop_count = 0U;
  g_servo_timer_last_control_tick = 0U;
  g_scs_timer_tick_count = 0U;
  g_scs_timer_last_task_delta = 0U;
  g_scs_timer_loop_count = 0U;
  g_hls_wait_count = 0U;
  g_scs_wait_count = 0U;
  OmniHand_InitVelocityObserver();
  for (dbg_i = 0U; dbg_i < OMNIHAND_DBG_WORDS; ++dbg_i)
  {
    g_omnihand_dbg[dbg_i] = 0U;
  }
  OmniHand_CycleCounterInit();
  OmniHand_DbgStoreU32(OMNIHAND_DBG_MAGIC, 0x4F4D4442UL);
  memcpy(&g_omnihand.hw, hw, sizeof(g_omnihand.hw));
  g_omnihand.touch_ready_tick = OMNIHAND_TOUCH_STARTUP_DELAY_MS;
  OmniHand_InitTouchCache();
  OmniHand_ResetSerialParser(&g_omnihand.rs485_parser);
  OmniHand_ResetSerialParser(&g_omnihand.usb_parser);
  g_omnihand.enable_state = 0U;
  g_omnihand.control_source = 0U;
  g_omnihand.protocol_error = OMNIHAND_PROTO_ERR_NONE;
  g_control.servo_mode = OMNIHAND_HLS_MODE_POSITION;
  g_control.mode_sync_pending = 1U;
  OmniHand_DbgStoreU32(OMNIHAND_DBG_PURE_FORCE_MODE, 0U);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_PROTOCOL_ERROR, OMNIHAND_PROTO_ERR_NONE);

  for (uint8_t i = 0U; i < OMNIHAND_AXIS_COUNT; ++i)
  {
    g_omnihand.last_position_cmd[i] = k_axis_cfg[i].default_position;
    g_omnihand.last_speed_cmd[i] = OMNIHAND_DEFAULT_POSITION_SPEED;
    g_omnihand.last_torque_limit[i] = OMNIHAND_DEFAULT_POSITION_TORQUE;
  }
  OmniHand_ResetAxisLimits();
  OmniHand_LoadAxisLimitsFromFlash();
  g_cfg.can_master_id = OmniHand_NormalizeCanMasterId(g_cfg.can_master_id);
  g_omnihand.can_master_id = g_cfg.can_master_id;
  OmniHand_PublishCommandCache();

  g_omnihand.host_queue = osMessageQueueNew(OMNIHAND_HOST_QUEUE_DEPTH, sizeof(OmniHandHostMessage_t), NULL);
  g_omnihand.can_queue = osMessageQueueNew(OMNIHAND_CAN_QUEUE_DEPTH, sizeof(OmniHandHostMessage_t), NULL);
  g_omnihand.debug_queue = osMessageQueueNew(OMNIHAND_DEBUG_QUEUE_DEPTH, sizeof(OmniHandDebugPacket_t), NULL);
  if ((g_omnihand.host_queue == NULL) ||
      (g_omnihand.can_queue == NULL) ||
      (g_omnihand.debug_queue == NULL))
  {
    return HAL_ERROR;
  }
  g_omnihand.touch_cache_mutex = osMutexNew(NULL);
  g_omnihand.host_command_mutex = osMutexNew(NULL);
  g_omnihand.rs485_tx_done_sem = osSemaphoreNew(1U, 0U, NULL);
  g_omnihand.hls_tx_done_sem = osSemaphoreNew(1U, 0U, NULL);
  g_omnihand.scs_tx_done_sem = osSemaphoreNew(1U, 0U, NULL);
  if ((g_omnihand.touch_cache_mutex == NULL) ||
      (g_omnihand.host_command_mutex == NULL) ||
      (g_omnihand.rs485_tx_done_sem == NULL) ||
      (g_omnihand.hls_tx_done_sem == NULL) ||
      (g_omnihand.scs_tx_done_sem == NULL))
  {
    return HAL_ERROR;
  }

  memset(&filter, 0, sizeof(filter));
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterIndex = 0U;
  filter.FilterID1 = OMNIHAND_CAN_NODE_ID;
  filter.FilterID2 = 0x7FFU;
  if (HAL_FDCAN_ConfigFilter(g_omnihand.hw.fdcan, &filter) != HAL_OK)
  {
    return HAL_ERROR;
  }

  filter.FilterIndex = 1U;
  filter.FilterID1 = OMNIHAND_BROADCAST_ID;
  filter.FilterID2 = 0x7FFU;
  if (HAL_FDCAN_ConfigFilter(g_omnihand.hw.fdcan, &filter) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_FDCAN_ConfigGlobalFilter(g_omnihand.hw.fdcan,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE,
                                   FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (HAL_FDCAN_ActivateNotification(g_omnihand.hw.fdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (HAL_FDCAN_Start(g_omnihand.hw.fdcan) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if ((OmniHand_StartUartRxDma(OMNIHAND_UART_RS485) != HAL_OK) ||
      (OmniHand_StartUartRxDma(OMNIHAND_UART_HLS) != HAL_OK) ||
      (OmniHand_StartUartRxDma(OMNIHAND_UART_SCS) != HAL_OK))
  {
    return HAL_ERROR;
  }

  g_omnihand.touch_task_handle = osThreadNew(OmniHand_TouchTask, NULL, &k_touch_task_attr);
  if (g_omnihand.touch_task_handle == NULL)
  {
    return HAL_ERROR;
  }

  g_omnihand.host_task_handle = osThreadNew(OmniHand_HostTask, NULL, &k_host_task_attr);
  g_omnihand.can_task_handle = osThreadNew(OmniHand_CanTask, NULL, &k_can_task_attr);
  if ((g_omnihand.host_task_handle == NULL) || (g_omnihand.can_task_handle == NULL))
  {
    return HAL_ERROR;
  }

  g_omnihand.task_handle = osThreadNew(OmniHand_Task, NULL, &k_ctrl_task_attr);
  if (g_omnihand.task_handle == NULL)
  {
    return HAL_ERROR;
  }

  g_omnihand.initialized = 1U;
  return HAL_OK;
}

void OmniHand_UsbCdcReceive(const uint8_t *data, uint32_t len)
{
  if ((g_omnihand.initialized == 0U) || (data == NULL))
  {
    return;
  }

  for (uint32_t i = 0U; i < len; ++i)
  {
    if (OmniHand_DebugSessionActiveFor(OMNIHAND_HOST_SRC_USB) != 0U)
    {
      OmniHand_DebugParserPush(OMNIHAND_HOST_SRC_USB, data[i]);
    }
    else
    {
      OmniHand_SerialParserPush(&g_omnihand.usb_parser, OMNIHAND_HOST_SRC_USB, data[i]);
    }
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo0_it)
{
  if ((g_omnihand.initialized == 0U) || (hfdcan != g_omnihand.hw.fdcan))
  {
    return;
  }
  if ((rx_fifo0_it & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
  {
    return;
  }

  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
  {
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64];
    uint8_t len;

    memset(&header, 0, sizeof(header));
    memset(data, 0, sizeof(data));

    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
    {
      OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
      break;
    }

    len = OmniHand_CanDlcToLen(header.DataLength);
    if ((header.IdType != FDCAN_STANDARD_ID) ||
        (header.RxFrameType != FDCAN_DATA_FRAME) ||
        (header.FDFormat != FDCAN_FD_CAN) ||
        (header.BitRateSwitch != FDCAN_BRS_ON) ||
        (len == 0U))
    {
      OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
      continue;
    }

    if ((header.Identifier == OMNIHAND_CAN_NODE_ID) || (header.Identifier == OMNIHAND_BROADCAST_ID))
    {
      OmniHand_QueueMessage(OMNIHAND_HOST_SRC_CAN,
                            (uint16_t)header.Identifier,
                            data[0],
                            &data[1],
                            (uint8_t)(len - 1U));
    }
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  OmniHandUartPort_t port;
  HAL_UART_RxEventTypeTypeDef rx_event;
  uint16_t consumed;
  uint16_t scs_available;
  uint16_t hls_available;

  if ((g_omnihand.initialized == 0U) || (OmniHand_UartPortFromHandle(huart, &port) == false))
  {
    return;
  }

  rx_event = HAL_UARTEx_GetRxEventType(huart);
  switch (port)
  {
    case OMNIHAND_UART_RS485:
      OmniHand_DbgStoreU32(OMNIHAND_DBG_RS485_RX_LAST_CHUNK, size);
      OmniHand_ConsumeCircularRx(port,
                                 g_omnihand.rs485_rx_buf,
                                 sizeof(g_omnihand.rs485_rx_buf),
                                 &g_omnihand.rs485_rx_last_pos,
                                 size);
      break;
    case OMNIHAND_UART_HLS:
      OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_RX_LAST_CHUNK, size);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_RX_LAST_EVENT, (uint32_t)rx_event);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_RX_LAST_POS, size);
      if (rx_event == HAL_UART_RXEVENT_IDLE)
      {
        OmniHand_DbgBump(OMNIHAND_DBG_HLS_RX_IDLE_COUNT);
      }
      else if (rx_event == HAL_UART_RXEVENT_TC)
      {
        OmniHand_DbgBump(OMNIHAND_DBG_HLS_RX_TC_COUNT);
      }
      else if (rx_event == HAL_UART_RXEVENT_HT)
      {
        OmniHand_DbgBump(OMNIHAND_DBG_HLS_RX_HT_COUNT);
      }
      OmniHand_ConsumeCircularRx(port,
                                 g_omnihand.hls_rx_buf,
                                 sizeof(g_omnihand.hls_rx_buf),
                                 &g_omnihand.hls_rx_last_pos,
                                 size);
      hls_available = OmniHand_ServoStreamAvailable(OMNIHAND_UART_HLS);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_RX_LAST_AVAILABLE, hls_available);
      break;
    case OMNIHAND_UART_SCS:
      OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_RX_LAST_CHUNK, size);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_RX_LAST_EVENT, (uint32_t)rx_event);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_RX_LAST_POS, size);
      if (rx_event == HAL_UART_RXEVENT_IDLE)
      {
        OmniHand_DbgBump(OMNIHAND_DBG_SCS_RX_IDLE_COUNT);
      }
      else if (rx_event == HAL_UART_RXEVENT_TC)
      {
        OmniHand_DbgBump(OMNIHAND_DBG_SCS_RX_TC_COUNT);
      }
      else if (rx_event == HAL_UART_RXEVENT_HT)
      {
        OmniHand_DbgBump(OMNIHAND_DBG_SCS_RX_HT_COUNT);
      }
      consumed = OmniHand_ConsumeCircularRx(port,
                                            g_omnihand.scs_rx_buf,
                                            sizeof(g_omnihand.scs_rx_buf),
                                            &g_omnihand.scs_rx_last_pos,
                                            size);
      scs_available = OmniHand_ServoStreamAvailable(OMNIHAND_UART_SCS);
      OmniHand_DbgStoreU32(OMNIHAND_DBG_SCS_RX_LAST_AVAILABLE, scs_available);
      if ((g_omnihand.servo_bus_pause == 0U) &&
          (consumed > 0U) &&
          (scs_available >= OMNIHAND_SCS_FAST_REPLY_LEN))
      {
        OmniHand_NotifyScsRxIdleFromIsr();
      }
      break;
    default:
      break;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  OmniHandUartPort_t port;

  if ((g_omnihand.initialized == 0U) || (OmniHand_UartPortFromHandle(huart, &port) == false))
  {
    return;
  }

  OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_PORT, port);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_UART_ERR_CODE, huart->ErrorCode);
  OmniHand_RecordUartErrorDiag(port, huart);

  switch (port)
  {
    case OMNIHAND_UART_RS485:
      g_omnihand.rs485_rx_last_pos = 0U;
      HAL_GPIO_WritePin(g_omnihand.hw.rs485_de_port, g_omnihand.hw.rs485_de_pin, GPIO_PIN_RESET);
      break;
    case OMNIHAND_UART_HLS:
      g_omnihand.hls_rx_last_pos = 0U;
      g_omnihand.hls_pending_count = 0U;
      g_omnihand.hls_ready_count = 0U;
      g_omnihand.hls_ready_rd = 0U;
      g_omnihand.hls_ready_wr = 0U;
      OmniHand_ServoStreamClear(port);
      break;
    case OMNIHAND_UART_SCS:
      g_omnihand.scs_rx_last_pos = 0U;
      g_omnihand.scs_pending_valid = 0U;
      g_omnihand.scs_pending_count = 0U;
      g_omnihand.scs_ready_count = 0U;
      g_omnihand.scs_deferred_write_len = 0U;
      OmniHand_ServoStreamClear(port);
      break;
    default:
      break;
  }

  (void)OmniHand_StartUartRxDma(port);
  {
    osSemaphoreId_t sem = OmniHand_UartTxSemaphore(port);
    if (sem != NULL)
    {
      (void)osSemaphoreRelease(sem);
    }
  }
  OmniHand_SetProtocolError(OMNIHAND_PROTO_ERR_COMM);
}

void OmniHand_FilterHlsLineNoiseIrq(UART_HandleTypeDef *huart)
{
  uint32_t isr;
  uint32_t clear = 0U;

  if ((g_omnihand.initialized == 0U) ||
      (huart == NULL) ||
      (huart != g_omnihand.hw.hls_uart))
  {
    return;
  }

  isr = huart->Instance->ISR;
  if ((isr & (USART_ISR_ORE | USART_ISR_PE | USART_ISR_RTOF)) != 0U)
  {
    return;
  }
  if ((isr & USART_ISR_FE) != 0U)
  {
    clear |= UART_CLEAR_FEF;
  }
  if ((isr & USART_ISR_NE) != 0U)
  {
    clear |= UART_CLEAR_NEF;
  }
  if (clear == 0U)
  {
    return;
  }

  OmniHand_DbgBump(OMNIHAND_DBG_HLS_LINE_NOISE_COUNT);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_LINE_NOISE_ISR, isr);
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_LINE_NOISE_DMA_POS,
                       OmniHand_RxDmaWritePos(huart, sizeof(g_omnihand.hls_rx_buf)));
  OmniHand_DbgStoreU32(OMNIHAND_DBG_HLS_LINE_NOISE_STATE, huart->gState);
  __HAL_UART_CLEAR_FLAG(huart, clear);
  huart->ErrorCode &= ~(HAL_UART_ERROR_FE | HAL_UART_ERROR_NE);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  OmniHandUartPort_t port;
  osSemaphoreId_t sem;

  if ((g_omnihand.initialized == 0U) || (OmniHand_UartPortFromHandle(huart, &port) == false))
  {
    return;
  }

  if (port == OMNIHAND_UART_RS485)
  {
    HAL_GPIO_WritePin(g_omnihand.hw.rs485_de_port, g_omnihand.hw.rs485_de_pin, GPIO_PIN_RESET);
  }

  sem = OmniHand_UartTxSemaphore(port);
  if (sem != NULL)
  {
    (void)osSemaphoreRelease(sem);
  }
}
