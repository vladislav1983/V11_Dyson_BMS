//
// dsn_protocol.c
//
// Dyson vacuum UART protocol, dynamic TLV implementation: a pair dispatcher
// parses incoming TLV requests and builds responses at runtime, handles:
//   - rolling counters echoed from the request
//   - variable-length TLV payloads
//   - all message types via a single generic frame analyser
//   - CRC32 with 4-byte alignment padding
//   - CRC8 header checksum (poly 0xE0, reflected)
//   - byte stuffing: 0x12 -> 0xDB 0xDE, 0xDB -> 0xDB 0xDD
//
// wire format:
//   [0x12] [stuffed frame] [0x12]
//
// unstuffed frame:
//   [SIZE_LO] [SIZE_HI] [HDR_CRC8] [DIR] [0xC0] [SRC] [CLASS] [PAYLOAD...] [CRC32 x4]
//
// Author : Vladislav Gyurov
// License: GNU GPL v3 or later
//

//-----------------------------------------------------------------------------
//    INCLUDE FILES
//-----------------------------------------------------------------------------
#include "dsn_protocol.h"
#include "sw_timer.h"
#include "string.h"
#include "serial.h"
#include "crc.h"
#include "bms.h"
#include "bms_adc.h"
#include "bq7693.h"
#include "dio.h"
#include "config.h"

//-----------------------------------------------------------------------------
//    DECLARATION OF LOCAL MACROS/#DEFINES
//-----------------------------------------------------------------------------

#if PROT_DEBUG_PRINT
#include "serial_debug.h"
#define DSN_PRINT(...) \
  { \
    char _dbg_tmp[DEBUG_MSG_BUFFER_SIZE]; \
    snprintf(_dbg_tmp, sizeof(_dbg_tmp), __VA_ARGS__); \
    serial_debug_send_message(_dbg_tmp);  \
  }
#else
  #define DSN_PRINT(...)
#endif

// frame structure
#define FRAME_DELIM             0x12
#define FRAME_MARKER            0xC0
#define FRAME_DIR_DATA          0x01   // DIR byte for data direction
#define FRAME_CLASS_RESPONSE    0x01   // CLASS byte: response

// byte offsets within unstuffed frame (after start delimiter removed)
#define OFF_SIZE_LO             0
#define OFF_SIZE_HI             1
#define OFF_HDR_CRC8            2
#define OFF_DIR                 3
#define OFF_MARKER              4
#define OFF_SRC                 5
#define OFF_CLASS               6
#define OFF_PAYLOAD             7
#define FRAME_HDR_OVERHEAD      4      // in-frame header (DIR+MARKER+SRC+CLASS) = CRC32 size

// byte stuffing
#define STUFF_ESCAPE            0xDB
#define STUFF_DELIM_REPLACE     0xDE   // 0xDB 0xDE -> 0x12
#define STUFF_ESCAPE_REPLACE    0xDD   // 0xDB 0xDD -> 0xDB

// little-endian byte order helpers (wire format is LE)
#define LE16TOH(buf)        ((uint16_t)(buf)[0] | ((uint16_t)(buf)[1] << 8))

#define LE32TOH(buf)        ((uint32_t)(buf)[0]        | ((uint32_t)(buf)[1] << 8)   | \
                            ((uint32_t)(buf)[2] << 16) | ((uint32_t)(buf)[3] << 24))

#define HTOLE16(buf, val)   do { (buf)[0] = (uint8_t)( (val)       & 0xFF); \
                                 (buf)[1] = (uint8_t)(((val) >> 8) & 0xFF); } while (0)

#define HTOLE32(buf, val)   do { (buf)[0] = (uint8_t)((val) >>  0); \
                                 (buf)[1] = (uint8_t)((val) >>  8); \
                                 (buf)[2] = (uint8_t)((val) >> 16); \
                                 (buf)[3] = (uint8_t)((val) >> 24); } while (0)

// buffer sizes
#define RX_BUF_SIZE             128
#define TX_BUF_SIZE             160
#define MAX_RESPONSE_PAYLOAD    120    // max payload bytes in response

// protocol timing
#define TX_WAIT_TICKS           (10 / SW_TIMER_TICK_MS)
#define SESSION_TIMEOUT_MS      2000
#define RX_TIMEOUT_MS           5
#define MOTOR_SPEED_WDT_MS      2000
#define POWER_CYCLE_MS          1000

// TLV pair IDs used in analyze_frame response logic
#define PAIR_TLV_READ           0x1002
#define PAIR_TLV_READ_RES       0x1001
#define PAIR_MASKED_WRITE       0x8216

// TLV register keys: (TYPE << 8) | REG
#define TLV_TRIGGER_STATE       0x8100   // 1 byte: trigger on/off
#define TLV_CHARGER_CONNECTED   0x2101   // 1 byte: charger bool
#define TLV_SOC                 0x250D   // 2 bytes: percent * 100
#define TLV_RUNTIME             0x2202   // 4 bytes: seconds (aliased from 0x22)
#define TLV_SOC2                0x8105   // 2 bytes: filtered SOC percent * 100
#define TLV_BMS_STATUS          0x8106   // 1 byte: status enum
#define TLV_CELL_V_FIRST        0x2301   // 2 bytes each: cell 1 voltage mV
#define TLV_CELL_V_LAST         (TLV_CELL_V_FIRST + PACK_CELL_COUNT - 1u)
#define TLV_MAX_CELL_V          0x250B   // 2 bytes: max pack cell mV
#define TLV_MIN_CELL_V          0x250C   // 2 bytes: min pack cell mV
#define TLV_MIN_PACK_V          0x8114   // 2 bytes: min pack voltage mV
#define TLV_MAX_PACK_V          0x8115   // 2 bytes: max pack voltage mV
#define TLV_BATTERY_TYPE        0x8102   // 2 bytes: battery type ID
#define TLV_FULL_CHARGE_CAP     0x0201   // 4 bytes: capacity in 0.01 mAh
#define TLV_WAKEUP_SOURCE       0x810A   // 1 byte: wakeup source

// handshake configuration
#define HANDSHAKE_MIN_CELL_MV   2650
#define HANDSHAKE_MAX_CELL_MV   4200
#define V11_BATTERY_TYPE        0x001F

// firmware version string (22 bytes, queried by pair 0x0306)
#define FW_VERSION_STR_LEN      22
static const char fw_version_str[FW_VERSION_STR_LEN] = FIRMWARE_VERSION_STR;
_Static_assert(sizeof(FIRMWARE_VERSION_STR) <= sizeof(fw_version_str), "Firmware version string is too long");

// motor speed thresholds from trigger messages
#define MOTOR_SPEED_OFF         0
#define MOTOR_SPEED_IDLE        15000
#define MOTOR_SPEED_ON          660000

//-----------------------------------------------------------------------------
//    DEFINITION OF LOCAL TYPES
//-----------------------------------------------------------------------------
typedef enum
{
  DSN_INIT,
  DSN_IDLE,
  DSN_WAIT_HANDSHAKE,
  DSN_WAIT_FRAME,
  DSN_TX_FRAME,
  DSN_WAIT_TX,
  DSN_SLEEP_PENDING,
  DSN_SLEEP,
  DSN_POWER_CYCLE,
} dsn_state_t;

typedef enum
{
  RX_INIT,
  RX_RECEIVING,
  RX_COMPLETE,
} rx_state_t;

// processing context for frame analyzer — tracks input/output cursors
typedef struct
{
  const uint8_t *in_ptr;
  uint16_t       in_remaining;
  uint8_t       *out_ptr;
  uint16_t       out_remaining;
} proc_ctx_t;

//-----------------------------------------------------------------------------
//    DEFINITION OF LOCAL VARIABLES
//-----------------------------------------------------------------------------
static uint8_t    rx_buf[RX_BUF_SIZE];
static uint8_t    rx_level;
static rx_state_t rx_state;

static uint8_t    tx_buf[TX_BUF_SIZE];
static uint8_t    tx_length;

static dsn_state_t dsn_state;
static sw_timer    wait_timer;
static sw_timer    session_timer;

static bool        trigger_state;
static bool        sleep_flag;
static bool        vacuum_connected;

static uint32_t    last_motor_speed;
static bool        pending_sleep;
static bool        charger_at_sleep;   // latch charger state when entering DSN_SLEEP
static sw_timer    motor_speed_timer;
static bool        motor_speed_seen;
static bool        handshake_key_seen;
static uint32_t    wakeup_source;
static uint16_t   *tlv_cell_voltages;
static bool        tlv_cells_loaded;

//-----------------------------------------------------------------------------
//    DEFINITION OF LOCAL FUNCTIONS PROTOTYPES
//-----------------------------------------------------------------------------
static void     frame_unstuff(uint8_t *buf, uint8_t *len);
static uint8_t  frame_stuff(uint8_t *buf, uint8_t frame_len, uint8_t buf_size);
static bool     frame_verify_hdr_crc8(const uint8_t *buf, uint8_t len);
static bool     frame_verify_crc32(const uint8_t *buf);
static void     frame_append_crc32(uint8_t *buf);
static uint8_t  frame_compute_hdr_crc8(const uint8_t *buf);

static bool     rx_byte_handler(uint8_t ch);
static bool     process_rx_frame(void);
static uint16_t analyze_frame(proc_ctx_t *ctx);
static bool     dispatch_pair(proc_ctx_t *in_ctx, uint16_t pair, uint8_t *out_data, uint16_t out_size, uint16_t *out_len);
static bool     dispatch_tlv_read(uint16_t key, uint8_t *out_data, uint16_t *out_len);
static bool     load_tlv_cell_voltages(void);
static void     build_trigger_response(uint8_t *out_data, uint16_t *out_len);
static void     handle_sleep(void);

//-----------------------------------------------------------------------------
//    DEFINITION OF GLOBAL FUNCTIONS
//-----------------------------------------------------------------------------

/** @brief reset protocol state and flags */
void dsn_prot_init(void)
{
  dsn_state = DSN_INIT;
  rx_state  = RX_INIT;
  rx_level  = 0;
  trigger_state    = false;
  sleep_flag       = false;
  vacuum_connected = false;
  last_motor_speed = 0;
  pending_sleep    = false;
  motor_speed_seen = false;
  wakeup_source    = 0;
}

/**
 * @brief set the trigger flag returned in protocol responses
 * @param state  new trigger state
 */
void dsn_prot_set_trigger(bool state)
{
  trigger_state = state;

  if (state)
    pending_sleep = false;
}

/** @brief soft reset: drop session state but keep init-time configuration */
void dsn_prot_reset(void)
{
  dsn_state        = DSN_INIT;
  sleep_flag       = false;
  vacuum_connected = false;
  pending_sleep    = false;
  motor_speed_seen = false;
}

/** @brief true if the vacuum has requested sleep */
bool dsn_prot_get_sleep_flag(void)
{
  return sleep_flag;
}

/** @brief true if the vacuum is currently in session */
bool dsn_prot_get_vacuum_connected(void)
{
  return vacuum_connected;
}

/** @brief protocol main loop, polls UART, processes frames, manages session timeout */
void dsn_prot_mainloop(void)
{
  // session timeout: no messages for SESSION_TIMEOUT_MS means the vacuum is gone
  if (sw_timer_is_elapsed(&session_timer, SESSION_TIMEOUT_MS))
  {
    if (vacuum_connected)
    {
      if (!bq7693_disable_discharge())
        bms_force_fault(BMS_ERR_I2C_FAIL);
    }
    vacuum_connected = false;
  }

  switch (dsn_state)
  {
    //------------------------------------------------------------------------
    case DSN_INIT:
      if (sleep_flag)
        DSN_PRINT("PROT:WAKE\r\n");
      port_pin_set_output_level(PRECHARGE_PIN, true);
      port_pin_set_output_level(MODE_BUTTON_PULLUP_ENABLE_PIN, true);
      rx_level  = 0;
      rx_state  = RX_INIT;
      sleep_flag       = false;
      vacuum_connected = false;
      motor_speed_seen = false;
      sw_timer_start(&session_timer);
      sw_timer_start(&motor_speed_timer);
      dsn_state = DSN_WAIT_HANDSHAKE;
      break;

    //------------------------------------------------------------------------
    case DSN_WAIT_HANDSHAKE:
    case DSN_WAIT_FRAME:
    {
      uint8_t ch;

      while (serial_rx_byte(&ch))
      {
        if (rx_byte_handler(ch))
        {
          if (process_rx_frame())
          {
            sw_timer_start(&wait_timer);
            dsn_state = DSN_WAIT_TX;
          }
          rx_level = 0;
          rx_state = RX_RECEIVING;
          break;
        }
      }

      // motor-speed watchdog: nothing for a while → vacuum is gone
      if (motor_speed_seen &&
          sw_timer_is_elapsed(&motor_speed_timer, MOTOR_SPEED_WDT_MS))
      {
        DSN_PRINT("PROT:MS_WDT\r\n");
        port_pin_set_output_level(PRECHARGE_PIN, false);

        if (!bq7693_disable_discharge())
          bms_force_fault(BMS_ERR_I2C_FAIL);
        vacuum_connected = false;
        motor_speed_seen = false;
        sw_timer_start(&session_timer);
        dsn_state = DSN_POWER_CYCLE;
      }
      break;
    }

    //------------------------------------------------------------------------
    case DSN_WAIT_TX:
    {
      if (sw_timer_is_elapsed(&wait_timer, TX_WAIT_TICKS))
        dsn_state = DSN_TX_FRAME;
      break;
    }

    //------------------------------------------------------------------------
    case DSN_TX_FRAME:
      serial_send(tx_buf, tx_length);
      // flush RX state
      rx_level = 0;
      rx_state = RX_INIT;

      if (pending_sleep && vacuum_connected && !trigger_state)
      {
        pending_sleep = false;
        handle_sleep();
      }
      else if (vacuum_connected)
      {
        dsn_state = DSN_WAIT_FRAME;
      }
      else
      {
        // drop a sleep request that arrived before handshake completed
        pending_sleep = false;
        // restart the motor-speed watchdog
        motor_speed_seen = false;
        sw_timer_start(&motor_speed_timer);
        dsn_state = DSN_WAIT_HANDSHAKE;
      }
      break;

    //------------------------------------------------------------------------
    case DSN_POWER_CYCLE:
      // hold off long enough for the vacuum to fully disconnect
      if (sw_timer_is_elapsed(&session_timer, POWER_CYCLE_MS))
        dsn_state = DSN_INIT;
      break;

    //------------------------------------------------------------------------
    case DSN_SLEEP_PENDING:
      // keep servicing the coulomb counter during the sleep handshake
      if (sw_timer_is_elapsed(&wait_timer, 300))
      {
        sleep_flag = true;
        dsn_state = DSN_SLEEP;
        DSN_PRINT("PROT:SLEEP\r\n");
      }
      break;

    //------------------------------------------------------------------------
    case DSN_SLEEP:
      if (dio_read(DIO_MODE_BUTTON) ||
          dio_read(DIO_TRIGGER_PRESSED) ||
          (charger_at_sleep && !dio_read(DIO_CHARGER_CONNECTED)))
      {
        dsn_state = DSN_INIT;
      }
      break;

    default:
      dsn_state = DSN_INIT;
      break;
  }
}

//-----------------------------------------------------------------------------
//    DEFINITION OF LOCAL FUNCTIONS
//-----------------------------------------------------------------------------

/**
 * @brief  accumulate one RX byte, detects delimiter as end-of-frame
 * @param  ch  received byte
 * @return true once a complete frame is in rx_buf
 */
static bool rx_byte_handler(uint8_t ch)
{
  bool complete = false;

  switch (rx_state)
  {
    //-------------------------------------------------------------------------
    case RX_INIT:
    case RX_COMPLETE:
      // drop bytes until the next delimiter to re-sync
      if (ch == FRAME_DELIM)
      {
        rx_level = 0;
        rx_state = RX_RECEIVING;
      }
      break;
    //-------------------------------------------------------------------------
    case RX_RECEIVING:
      if (rx_level >= RX_BUF_SIZE)
      {
        DSN_PRINT("RX:OVERFLOW\r\n");
        rx_level = 0;
        rx_state = RX_INIT;
      }
      else if (ch == FRAME_DELIM)
      {
        if (rx_level > (OFF_PAYLOAD + 1))
        {
          rx_state = RX_COMPLETE;
          complete = true;
        }
        else
        {
          if (rx_level > 0)
            DSN_PRINT("RX:SHORT len=%u hdr=%02X%02X%02X%02X\r\n", rx_level, rx_buf[0], rx_buf[1], rx_buf[2], rx_buf[3]);
          rx_level = 0;
        }
      }
      else
      {
        rx_buf[rx_level++] = ch;
      }
      break;
  }

  return complete;
}

/**
 * @brief  in-place unstuffing: 0xDB 0xDE -> 0x12, 0xDB 0xDD -> 0xDB
 * @param  buf  stuffed frame, no delimiters
 * @param  len  in/out length, updated to the unstuffed length
 */
static void frame_unstuff(uint8_t *buf, uint8_t *len)
{
  uint8_t dst = 0;
  uint8_t src;
  bool esc = false;

  for (src = 0; src < *len; src++)
  {
    if (esc)
    {
      if (buf[src] == STUFF_DELIM_REPLACE)
        buf[dst++] = FRAME_DELIM;
      else if (buf[src] == STUFF_ESCAPE_REPLACE)
        buf[dst++] = STUFF_ESCAPE;
      esc = false;
    }
    else if (buf[src] == STUFF_ESCAPE)
    {
      esc = true;
    }
    else
    {
      buf[dst++] = buf[src];
    }
  }

  *len = dst;
}

/**
 * @brief  verify CRC8 over the 2-byte SIZE field
 * @param  buf      pointer to frame buffer
 * @param  len  length of frame buffer
 * @return true if valid
 */
static bool frame_verify_hdr_crc8(const uint8_t *buf, uint8_t len)
{
  if (len < 4)
    return false;

  return calc_crc8(&buf[OFF_SIZE_LO], 2) == buf[OFF_HDR_CRC8];
}

/**
 * @brief  CRC8 over the 2-byte SIZE field of a response frame
 * @param  buf  frame buffer
 * @return CRC8
 */
static uint8_t frame_compute_hdr_crc8(const uint8_t *buf)
{
  return calc_crc8(&buf[OFF_SIZE_LO], 2);
}

/**
 * @brief  verify CRC32 covering DIR through end of payload
 * @param  buf  frame buffer
 * @return true if valid
 */
static bool frame_verify_crc32(const uint8_t *buf)
{
  uint16_t size = LE16TOH(&buf[OFF_SIZE_LO]);
  uint32_t computed = calc_crc32(&buf[OFF_DIR], size - FRAME_HDR_OVERHEAD);
  uint32_t stored = LE32TOH(&buf[size - 1]);
  return (computed == stored);
}

/**
 * @brief  compute CRC32 and write it into the frame's trailing CRC slot
 * @param  buf  frame buffer
 */
static void frame_append_crc32(uint8_t *buf)
{
  uint16_t size = LE16TOH(&buf[OFF_SIZE_LO]);
  uint32_t crc = calc_crc32(&buf[OFF_DIR], size - FRAME_HDR_OVERHEAD);

  HTOLE32(&buf[size - 1], crc);
}

/**
 * @brief  byte-stuff a frame in place and wrap it with delimiters
 * @param  buf       buffer holding the frame, on return holds the stuffed wire frame
 * @param  frame_len unstuffed frame length
 * @param  buf_size  buffer capacity
 * @return total stuffed length, or 0 on overflow
 */
static uint8_t frame_stuff(uint8_t *buf, uint8_t frame_len, uint8_t buf_size)
{
  uint16_t extra = 0;
  uint16_t total;
  uint16_t dst;
  uint8_t i;
  int16_t src;

  // The unstuffed bytes and both delimiters must fit before reading the frame.
  if (frame_len < 2 || (uint16_t)frame_len + 2u > buf_size)
    return 0;

  for (i = 0; i < frame_len; i++)
  {
    if (buf[i] == FRAME_DELIM || buf[i] == STUFF_ESCAPE)
      extra++;
  }

  total = 1 + frame_len + extra + 1;

  if (total > buf_size)
    return 0;

  dst = (total - 1);
  buf[dst--] = FRAME_DELIM;

  for (src = (frame_len - 1); src >= 0; src--)
  {
    if (buf[src] == FRAME_DELIM)
    {
      buf[dst--] = STUFF_DELIM_REPLACE;
      buf[dst--] = STUFF_ESCAPE;
    }
    else if (buf[src] == STUFF_ESCAPE)
    {
      buf[dst--] = STUFF_ESCAPE_REPLACE;
      buf[dst--] = STUFF_ESCAPE;
    }
    else
    {
      buf[dst--] = buf[src];
    }
  }
  buf[0] = FRAME_DELIM;

  return (uint8_t)total;
}

/**
 * @brief  process a complete RX frame: unstuff, verify CRCs, dispatch TLV pairs, build response
 * @return true if a response is ready in tx_buf
 */
static bool process_rx_frame(void)
{
  uint16_t size;
  uint8_t  req_class;
  uint16_t payload_len;
  proc_ctx_t ctx;
  uint16_t resp_payload_len;
  uint16_t resp_size;

  frame_unstuff(rx_buf, &rx_level);

  if (!frame_verify_hdr_crc8(rx_buf, rx_level))
  {
    DSN_PRINT("RX:BAD_CRC8 len=%u hdr=%02X%02X%02X%02X\r\n", rx_level, rx_buf[0], rx_buf[1], rx_buf[2], rx_buf[3]);
    return false;
  }

  // check the size field matches the actual frame length
  size = LE16TOH(&rx_buf[OFF_SIZE_LO]);

  if (size < 8 || rx_level != (size + OFF_DIR))
  {
    DSN_PRINT("RX:BAD_SIZE sz=%u lvl=%u\r\n", size, rx_level);
    return false;
  }

  if (!frame_verify_crc32(rx_buf))
  {
    DSN_PRINT("RX:BAD_CRC32\r\n");
    return false;
  }

  // discovery broadcast (SRC=0xFF): record source and stay silent
  if (rx_buf[OFF_SRC] == 0xFF)
  {
    payload_len = size - FRAME_HDR_OVERHEAD - 4;

    if (payload_len >= 4)
    {
      const uint8_t *p = &rx_buf[OFF_PAYLOAD];
      wakeup_source = LE32TOH(p);
      DSN_PRINT("PROT:DISC 0x%08lX\r\n", wakeup_source);
    }
    return false;
  }

  // only the standard data source (0x01) is addressed to us
  if (rx_buf[OFF_SRC] != 0x01)
  {
    DSN_PRINT("RX:BAD_SRC 0x%02X\r\n", rx_buf[OFF_SRC]);
    return false;
  }

  // any valid frame keeps the session alive
  sw_timer_start(&session_timer);

  // 0x02 = data request, 0x03 = control request
  req_class = rx_buf[OFF_CLASS];

  // payload sits after the 4-byte in-frame header and ends before the 4-byte CRC32
  payload_len = size - FRAME_HDR_OVERHEAD - 4;

  ctx.in_ptr       = &rx_buf[OFF_PAYLOAD];
  ctx.in_remaining = payload_len;

  // assemble the response frame directly in tx_buf
  tx_buf[OFF_DIR]    = FRAME_DIR_DATA;
  tx_buf[OFF_MARKER] = FRAME_MARKER;
  tx_buf[OFF_SRC]    = req_class;             // Dyson convention: response SRC = request CLASS
  tx_buf[OFF_CLASS]  = FRAME_CLASS_RESPONSE;

  ctx.out_ptr       = &tx_buf[OFF_PAYLOAD];
  ctx.out_remaining = MAX_RESPONSE_PAYLOAD;

  handshake_key_seen = false;
  tlv_cell_voltages = NULL;
  tlv_cells_loaded = false;

  resp_payload_len = analyze_frame(&ctx);

  // the startup battery-type query completes the handshake
  if (!vacuum_connected && handshake_key_seen)
  {
    DSN_PRINT("PROT:HS\r\n");
    vacuum_connected = true;
  }

  if (resp_payload_len == 0)
  {
    DSN_PRINT("RX:EMPTY_RESP cls=0x%02X\r\n", req_class);
    return false;
  }

  // size = payload + 4-byte in-frame header + 4-byte CRC32
  resp_size = resp_payload_len + 4 + 4;
  HTOLE16(&tx_buf[OFF_SIZE_LO], resp_size);

  tx_buf[OFF_HDR_CRC8] = frame_compute_hdr_crc8(tx_buf);

  frame_append_crc32(tx_buf);

  // stuff in place and wrap with delimiters
  tx_length = frame_stuff(tx_buf, (uint8_t)(resp_size + OFF_DIR), TX_BUF_SIZE);

  if (tx_length == 0)
  {
    DSN_PRINT("TX:STUFF_OVERFLOW\r\n");
    return false;
  }

  return true;
}

/**
 * @brief  walk the TLV pair payload, dispatch each pair and write the response
 * @param  ctx        processing context (in/out cursors)
 * @return bytes written to the response payload
 */
static uint16_t analyze_frame(proc_ctx_t *ctx)
{
  uint16_t total_written = 0;
  uint16_t pair;
  uint8_t  resp_data[24];
  uint16_t resp_len;
  bool     ok;
  uint16_t needed;
  uint16_t resp_pair;

  if (ctx->in_remaining == 0 || ctx->out_remaining == 0)
    return 0;

  // echo the rolling counter (first byte of payload) into the response
  *ctx->out_ptr = *ctx->in_ptr;
  ctx->out_ptr++;
  ctx->out_remaining--;
  ctx->in_ptr++;
  ctx->in_remaining--;
  total_written++;

  // pair loop: read the 2-byte pair ID, dispatch, append response
  while (ctx->in_remaining >= 2 && ctx->out_remaining >= 2)
  {
    pair = LE16TOH(ctx->in_ptr);
    ctx->in_ptr       += 2;
    ctx->in_remaining -= 2;

    resp_len = 0;
    ok = dispatch_pair(ctx, pair, resp_data, sizeof(resp_data), &resp_len);

    if (!ok)
    {
      // unknown pair: we don't know its length, so we can't safely skip it,
      // stop here to avoid corrupting subsequent pairs
      DSN_PRINT("RX:UNK_PAIR 0x%04X\r\n", pair);
      break;
    }

    if (pair == PAIR_MASKED_WRITE)
    {
      if (ctx->out_remaining < 2)
        break;
      HTOLE16(ctx->out_ptr, 0x0001);
      ctx->out_ptr       += 2;
      ctx->out_remaining -= 2;
      total_written      += 2;
      continue;
    }

    if (resp_len == 0)
      continue;                             // silent ack

    needed = 2 + resp_len;

    if (ctx->out_remaining < needed)
      break;

    // response pair ID is request + 1 by convention
    resp_pair = pair + 1;
    // exception: TLV read 0x1002 → response 0x1001
    if (pair == PAIR_TLV_READ)
      resp_pair = PAIR_TLV_READ_RES;

    HTOLE16(ctx->out_ptr, resp_pair);
    ctx->out_ptr       += 2;
    ctx->out_remaining -= 2;
    total_written      += 2;

    memcpy(ctx->out_ptr, resp_data, resp_len);
    ctx->out_ptr       += resp_len;
    ctx->out_remaining -= resp_len;
    total_written      += resp_len;
  }

  return total_written;
}

/**
 * @brief  dispatch one TLV pair: consume input bytes, produce response bytes
 *
 * @param in_ctx    context, input cursor is advanced only on success
 * @param pair      16-bit pair ID
 * @param out_data  destination buffer
 * @param out_size  capacity of out_data
 * @param out_len   bytes written to out_data
 * @return true if the pair is known, false aborts the rest of the frame
 */
static bool dispatch_pair(proc_ctx_t *in_ctx, uint16_t pair, uint8_t *out_data, uint16_t out_size, uint16_t *out_len)
{
  const uint8_t *in;
  uint8_t  reg;
  uint8_t  type;
  uint16_t key;
  uint8_t  val_buf[4];
  uint16_t val_len;

  *out_len = 0;

  switch (pair)
  {
    //---------------------------------------------------------------------------------------------
    // ECHO_REQ: [0x07 0x10] [BYTE] -> [0x08 0x10] [BYTE]
    case 0x1007:
      if (in_ctx->in_remaining < 1)
        return false;

      in = in_ctx->in_ptr;
      in_ctx->in_ptr       += 1;
      in_ctx->in_remaining -= 1;

      if (out_size >= 1)
      {
        out_data[0] = in[0];
        *out_len = 1;
      }
      return true;

    //---------------------------------------------------------------------------------------------
    // TLV_READ: [0x02 0x10] [REG] [TYPE] -> [0x01 0x10] [REG] [TYPE] [LEN_LO] [LEN_HI] [DATA...]
    case 0x1002:
      if (in_ctx->in_remaining < 2)
        return false;

      in = in_ctx->in_ptr;
      in_ctx->in_ptr       += 2;
      in_ctx->in_remaining -= 2;
      reg  = in[0];
      type = in[1];
      key = ((uint16_t)type << 8) | reg;
      val_len = 0;

      if (!dispatch_tlv_read(key, val_buf, &val_len) || out_size < 4 + val_len)
        return true;

      // output format: [REG] [TYPE] [LEN_LO] [LEN_HI] [DATA...]
      out_data[0] = reg;
      out_data[1] = type;
      HTOLE16(&out_data[2], val_len);
      memcpy(&out_data[4], val_buf, val_len);
      *out_len = 4 + val_len;
      return true;

    //---------------------------------------------------------------------------------------------
    // FW_VERSION_STR: [0x06 0x03] [OFFSET] [REQ_LEN] -> [0x07 0x03] [ACTUAL_LEN] [DATA...]
    case 0x0306:
    {
      uint8_t offset;
      uint8_t req_len;

      if (in_ctx->in_remaining < 2)
        return false;

      in = in_ctx->in_ptr;
      in_ctx->in_ptr       += 2;
      in_ctx->in_remaining -= 2;
      offset = in[0];
      req_len = in[1];

      if (offset >= FW_VERSION_STR_LEN)
        req_len = 0;
      else if (req_len > FW_VERSION_STR_LEN - offset)
        req_len = FW_VERSION_STR_LEN - offset;

      if (1 + req_len <= out_size)
      {
        out_data[0] = req_len;

        if (req_len > 0)
          memcpy(&out_data[1], &fw_version_str[offset], req_len);
        *out_len = 1 + req_len;
      }
      return true;
    }

    //---------------------------------------------------------------------------------------------
    // BMS_MASKED_WRITE: [0x16 0x82] [VAL_LO] [VAL_HI] [MASK_LO] [MASK_HI] -> raw 0x0001 ack
    case PAIR_MASKED_WRITE:
      if (in_ctx->in_remaining < 4)
        return false;

      in_ctx->in_ptr       += 4;
      in_ctx->in_remaining -= 4;
      return true;

    //---------------------------------------------------------------------------------------------
    // CONNECTION_ACK: [0x02 0x82] (no payload, no response)
    case 0x8202:
      return true;

    //---------------------------------------------------------------------------------------------
    // MOTOR_SPEED: [0x00 0x82] [SPEED LE 4B] -> [0x01 0x82] [ACK_SPEED LE 4B] [0x00] [FLAGS]
    case 0x8200:
      if (in_ctx->in_remaining < 4)
        return false;

      in = in_ctx->in_ptr;
      in_ctx->in_ptr       += 4;
      in_ctx->in_remaining -= 4;
      last_motor_speed = LE32TOH(in);
      motor_speed_seen = true;
      sw_timer_start(&motor_speed_timer);

      if (last_motor_speed == MOTOR_SPEED_OFF)
        pending_sleep = true;

      if (out_size >= 6)
        build_trigger_response(out_data, out_len);
      return true;

    //---------------------------------------------------------------------------------------------
    default:
      return false;
  }
}

/**
 * @brief  map a (TYPE<<8)|REG key to a BMS sensor value
 * @return true if the key is known
 */
static bool dispatch_tlv_read(uint16_t key, uint8_t *out_data, uint16_t *out_len)
{
  uint16_t soc;
  uint16_t val;
  uint32_t val32;

  *out_len = 0;

  if (key >= TLV_CELL_V_FIRST && key <= TLV_CELL_V_LAST)
  {
    if (!load_tlv_cell_voltages())
      return false;

    HTOLE16(out_data, tlv_cell_voltages[key - TLV_CELL_V_FIRST]);
    *out_len = 2;
    return true;
  }

  switch (key)
  {
    //--- 1-byte registers ---

    case TLV_TRIGGER_STATE:  // 0x8100: trigger on/off
      out_data[0] = trigger_state ? 1 : 0;
      *out_len = 1;
      return true;

    case TLV_CHARGER_CONNECTED:  // 0x2101: charger connected bool
      out_data[0] = dio_read(DIO_CHARGER_CONNECTED) ? 1 : 0;
      *out_len = 1;
      return true;

    case TLV_BMS_STATUS:  // 0x8106: BMS status byte
      out_data[0] = 0x01;  // 1 = OK
      *out_len = 1;
      return true;

    case TLV_WAKEUP_SOURCE:  // 0x810A: wakeup source (from discovery)
      out_data[0] = (uint8_t)wakeup_source;
      *out_len = 1;
      return true;

    //--- 2-byte registers ---

    case TLV_SOC:  // 0x250D: SOC in percent * 100
      soc = bms_get_soc_x100();
      HTOLE16(out_data, soc);
      *out_len = 2;
      return true;

    case TLV_SOC2:  // 0x8105: filtered SOC percent * 100
      soc = bms_get_soc_x100();
      HTOLE16(out_data, soc);
      *out_len = 2;
      return true;

    case TLV_MAX_CELL_V:  // 0x250B: max cell voltage mV
      if (!load_tlv_cell_voltages())
        return false;

      val = tlv_cell_voltages[0];

      for (uint8_t i = 1; i < PACK_CELL_COUNT; ++i)
      {
        if (tlv_cell_voltages[i] > val)
          val = tlv_cell_voltages[i];
      }

      HTOLE16(out_data, val);
      *out_len = 2;
      return true;

    case TLV_MIN_CELL_V:  // 0x250C: min cell voltage mV
      if (!load_tlv_cell_voltages())
        return false;

      val = tlv_cell_voltages[0];

      for (uint8_t i = 1; i < PACK_CELL_COUNT; ++i)
      {
        if (tlv_cell_voltages[i] < val)
          val = tlv_cell_voltages[i];
      }

      HTOLE16(out_data, val);
      *out_len = 2;
      return true;

    case TLV_MIN_PACK_V:  // 0x8114: min pack voltage mV
      HTOLE16(out_data, HANDSHAKE_MIN_CELL_MV * PACK_CELL_COUNT);
      *out_len = 2;
      return true;

    case TLV_MAX_PACK_V:  // 0x8115: max pack voltage mV
      HTOLE16(out_data, HANDSHAKE_MAX_CELL_MV * PACK_CELL_COUNT);
      *out_len = 2;
      return true;

    case TLV_BATTERY_TYPE:  // 0x8102: battery type ID
      val = V11_BATTERY_TYPE;
      HTOLE16(out_data, val);
      *out_len = 2;
      handshake_key_seen = true;
      return true;

    //--- 4-byte registers ---
    case TLV_RUNTIME:  // 0x2202: runtime in seconds
      val32 = bms_get_runtime_seconds();
      HTOLE32(out_data, val32);
      *out_len = 4;
      return true;

    case TLV_FULL_CHARGE_CAP:  // 0x0201: full charge capacity (0.01 mAh)
      val32 = bms_get_full_charge_capacity_001mah();
      HTOLE32(out_data, val32);
      *out_len = 4;
      return true;

    default:
      return false;
  }
}

/** @brief load all seven cell voltages at most once while processing a frame */
static bool load_tlv_cell_voltages(void)
{
  if (!tlv_cells_loaded)
  {
    tlv_cell_voltages = bq7693_get_cell_voltages();
    tlv_cells_loaded = true;

    if (tlv_cell_voltages == NULL)
      bms_force_fault(BMS_ERR_I2C_FAIL);
  }

  return tlv_cell_voltages != NULL;
}

/**
 * @brief  build the 6-byte motor-speed response: [ack_speed LE 4B] [0x00] [flags 1B]
 */
static void build_trigger_response(uint8_t *out_data, uint16_t *out_len)
{
  uint32_t ack_speed;
  bool charger_connected = dio_read(DIO_CHARGER_CONNECTED);

  if (last_motor_speed == MOTOR_SPEED_OFF)
  {
    ack_speed = MOTOR_SPEED_OFF;
  }
  else if (!charger_connected && trigger_state)
  {
    ack_speed = MOTOR_SPEED_ON;
  }
  else
  {
    ack_speed = MOTOR_SPEED_IDLE;
  }

  HTOLE32(out_data, ack_speed);
  out_data[4] = 0x00;
  out_data[5] = 0x00;
  *out_len = 6;
}

/** @brief drop precharge and let the cleaner settle before sleep */
static void handle_sleep(void)
{
  vacuum_connected = false;
  charger_at_sleep = dio_read(DIO_CHARGER_CONNECTED);

  if (!bq7693_disable_discharge())
    bms_force_fault(BMS_ERR_I2C_FAIL);

  port_pin_set_output_level(PRECHARGE_PIN, false);
  port_pin_set_output_level(MODE_BUTTON_PULLUP_ENABLE_PIN, false);
  sw_timer_start(&wait_timer);
  dsn_state = DSN_SLEEP_PENDING;
}

//-----------------------------------------------------------------------------
//    END OF MODULE
//-----------------------------------------------------------------------------
