/*********************************************************************************************
    *   Filename        : app_main.c

    *   Description     :

    *   Copyright:(c)JIELI  2011-2019  @ , All Rights Reserved.
*********************************************************************************************/
#include "system/includes.h"
#include "app_config.h"
#include "app_action.h"
#include "app_main.h"
#include "update.h"
#include "update_loader_download.h"
#include "app_charge.h"
#include "app_power_manage.h"
#include "asm/charge.h"

#include "examples/trans_data/ble_trans.h"

#if TCFG_KWS_VOICE_RECOGNITION_ENABLE
#include "jl_kws/jl_kws_api.h"
#endif /* #if TCFG_KWS_VOICE_RECOGNITION_ENABLE */

#define LOG_TAG_CONST       APP
#define LOG_TAG             "[APP]"
#define LOG_ERROR_ENABLE
#define LOG_DEBUG_ENABLE
#define LOG_INFO_ENABLE
/* #define LOG_DUMP_ENABLE */
#define LOG_CLI_ENABLE
#include "debug.h"

#include "asm/iic_hw.h"
#define MMC5603_ADDR        0x30
#define MMC5603_REG_XOUT0   0x00
#define MMC5603_REG_ODR    0x1A
#define MMC5603_REG_CTRL0  0x1B
#define MMC5603_REG_CTRL1  0x1C
#define MMC5603_REG_CTRL2  0x1D // Required to enable CMM
#define MMC5603_CTRL0_TM    0x01   // Trigger one-shot measurement
//#define MMC5603_CTRL0_TM    0x03   // Read temp as well, not working for continues mode
#define RAW_DATA_LEN         9      // X, Y, Z as 24-bit each
//#define RAW_DATA_LEN         6      // Only read 16 bits to fit inside BLE 20 bytes payload
//Update MMC5603_RAW_SIZE in ble_trans.c as well

// Initialize I2C as master
hw_iic_dev i2c_dev = 0; // Use I2C hardware instance 0


/*任务列表   */
const struct task_info task_info_table[] = {
#if CONFIG_APP_FINDMY
    {"app_core",            1,     0,   640 * 2,   128  },
#else
    {"app_core",            1,     0,   640,   128  },
#endif

    {"sys_event",           7,     0,   256,   0    },
    {"btctrler",            4,     0,   512,   256  },
    {"btencry",             1,     0,   512,   128  },
    {"btstack",             3,     0,   768,   256   },
    {"systimer",		    7,	   0,   128,   0	},
    {"update",				1,	   0,   512,   0    },
    {"dw_update",		 	2,	   0,   256,   128  },
#if (RCSP_BTMATE_EN)
    {"rcsp_task",		    2,	   0,   640,	0},
#endif
#if(USER_UART_UPDATE_ENABLE)
    {"uart_update",	        1,	   0,   256,   128	},
#endif
#if (XM_MMA_EN)
    {"xm_mma",   		    2,	   0,   640,   256	},
#endif
    {"usb_msd",           	1,     0,   512,   128  },
#if TCFG_AUDIO_ENABLE
    {"audio_dec",           3,     0,   768,   128  },
    {"audio_enc",           4,     0,   512,   128  },
#endif/*TCFG_AUDIO_ENABLE*/
#if TCFG_KWS_VOICE_RECOGNITION_ENABLE
    {"kws",                 2,     0,   256,   64   },
#endif /* #if TCFG_KWS_VOICE_RECOGNITION_ENABLE */
#if (TUYA_DEMO_EN)
    {"user_deal",           2,     0,   512,   512  },//定义线程 tuya任务调度
#endif
#if (CONFIG_APP_HILINK)
    {"hilink_task",         2,     0,   1024,   0},//定义线程 hilink任务调度
#endif
    {0, 0},
};

APP_VAR app_var;

void app_var_init(void)
{
    app_var.play_poweron_tone = 1;

    app_var.auto_off_time =  TCFG_AUTO_SHUT_DOWN_TIME;
    app_var.warning_tone_v = 340;
    app_var.poweroff_tone_v = 330;
}

__attribute__((weak))
u8 get_charge_online_flag(void)
{
    return 0;
}

void clr_wdt(void);
void check_power_on_key(void)
{
#if TCFG_POWER_ON_NEED_KEY

    u32 delay_10ms_cnt = 0;
    while (1) {
        clr_wdt();
        os_time_dly(1);

        extern u8 get_power_on_status(void);
        if (get_power_on_status()) {
            log_info("+");
            delay_10ms_cnt++;
            if (delay_10ms_cnt > 70) {
                /* extern void set_key_poweron_flag(u8 flag); */
                /* set_key_poweron_flag(1); */
                return;
            }
        } else {
            log_info("-");
            delay_10ms_cnt = 0;
            log_info("enter softpoweroff\n");
            power_set_soft_poweroff();
        }
    }
#endif
}

// Helper to store u16/u32 into the byte array (Little Endian)
static void pack_u16(u8 *buf, u16 val) {
    buf[0] = (u8)(val & 0xFF);
    buf[1] = (u8)((val >> 8) & 0xFF);
}

static void pack_u32(u8 *buf, u32 val) {
    buf[0] = (u8)(val & 0xFF);
    buf[1] = (u8)((val >> 8) & 0xFF);
    buf[2] = (u8)((val >> 16) & 0xFF);
    buf[3] = (u8)((val >> 24) & 0xFF);
}

static s32 parse_numeric_signed(const char *s, u8 scale) {
    s32 res = 0;
    u8 dot_found = 0, digits_after_dot = 0;
    s8 sign = 1;

    if (*s == '-') { sign = -1; s++; }

    while ((*s >= '0' && *s <= '9') || *s == '.') {
        if (*s == '.') {
            dot_found = 1;
        } else {
            if (!dot_found) {
                // Integer part: always accumulate
                res = res * 10 + (*s - '0');
            } else if (digits_after_dot < scale) {
                // Fractional part: limit to 'scale' digits
                res = res * 10 + (*s - '0');
                digits_after_dot++;
            }
            // else: ignore extra fractional digits
        }
        s++;
    }

    // Scale up if not enough fractional digits
    while (digits_after_dot < scale) {
        res *= 10;
        digits_after_dot++;
    }

    return res * sign;
}


#if GPS
static u8 gps_pkt[17];

void parse_to_gps_pkt(const char *s) {
    u8 field = 0;
    // Check indices 3/4 and 3/6 specifically
    bool is_rmc = (s[3] == 'R' && s[4] == 'M');
    bool is_tar = (s[3] == 'T' && s[6] == 'A');
    s32 temp_lat = 0, temp_lon = 0;

    memset(gps_pkt, 0, 17);
    if(is_rmc)      gps_pkt[0] = 0xA3;
    else if(is_tar) gps_pkt[0] = 0xA2;
    else return;

    while (*s && *s != '*') {
        if (*s == ',') {
            field++;
            // CRITICAL: Point to the start of the numeric data (the char after the comma)
            const char *d = s + 1;

            if (is_rmc) {
                switch (field) {
                    case 1: pack_u32(&gps_pkt[1], (u32)parse_numeric_signed(d, 3)); break;
                    case 3: temp_lat = parse_numeric_signed(d, 4); break;
                    case 4:
                        if (*d == 'S') temp_lat = -temp_lat;
                        pack_u32(&gps_pkt[5], (u32)temp_lat);
                        if (temp_lat != 0) printf("DEBUG Lat: %d\r\n", (int)temp_lat);
                        break;
                    case 5: temp_lon = parse_numeric_signed(d, 4); break;
                    case 6:
                        if (*d == 'W') temp_lon = -temp_lon;
                        pack_u32(&gps_pkt[9], (u32)temp_lon);
                        //if (temp_lon != 0) printf("DEBUG Lon: %d\r\n", (int)temp_lon);
                        break;
                    case 7: pack_u16(&gps_pkt[13], (u16)parse_numeric_signed(d, 2)); break;
                    case 8: pack_u16(&gps_pkt[15], (u16)parse_numeric_signed(d, 2)); break;
                }
            } else if (is_tar) {
                switch (field) {
                    case 2:  pack_u32(&gps_pkt[1],  (u32)parse_numeric_signed(d, 3)); break;    // Time
                    case 3:  gps_pkt[5]            = (u8)(*d - '0');                   break;   // Quality
                    case 5:  pack_u16(&gps_pkt[6],  (u16)parse_numeric_signed(d, 3)); break;    //baseline
                    case 6:  pack_u16(&gps_pkt[8],  (s16)parse_numeric_signed(d, 2)); break;    // Pitch
                    case 7:  pack_u16(&gps_pkt[10], (s16)parse_numeric_signed(d, 2)); break;    // Roll
                    case 8:  pack_u16(&gps_pkt[12], (u16)parse_numeric_signed(d, 2)); break;    // Heading
                    case 11: pack_u16(&gps_pkt[14], (u16)parse_numeric_signed(d, 3)); break;    // Acc_heading
                    case 12: gps_pkt[16]           = (u8)parse_numeric_signed(d, 0);   break;   //SV
                }
            }
        }
        s++; // This s++ is what was causing the pointer to move during parsing
    }
}

#define MAX_NMEA_LEN 96
static char g_nmea_buf[MAX_NMEA_LEN];
static u8 g_buf_idx = 0;

// Create a semaphore for RX notification
UT_Semaphore rx_semaphore;

static void my_uart_rx_callback(void *bus, u32 status){
    if (status == UT_RX) {
        // Notify a waiting task that data is ready
        UT_OSSemPost(&rx_semaphore);
    }
}

static uint8_t rx_buffer[512];   // must be 2^n (e.g., 64, 128, 256...)

struct uart_platform_data_t uart_cfg = {
    .tx_pin       = IO_PORTA_01 ,
    //.tx_pin       = NO_CONFIG_PORT ,
    .rx_pin       = IO_PORTA_02 ,
    .rx_cbuf      = rx_buffer,
    .rx_cbuf_size = sizeof(rx_buffer),
    //.frame_length = 1,          // interrupt after each byte (or desired threshold)
    .frame_length = 16,
    .rx_timeout   = 10,         // timeout in ms (for OT interrupt)
    .isr_cbfun    = my_uart_rx_callback,
    .argv         = NULL,       // optional user data passed to callback
    .is_9bit      = 0,
    .baud         = 115200,
    // other fields (if any) should be zeroed
};

static void uart_rx_task(void *p_arg) {
    uart_bus_t *bus = (uart_bus_t *)p_arg;
    u8 byte;
    bool capture = true;

    while (1) {
        UT_OSSemPend(&rx_semaphore, 0);

        while (bus->getbyte(&byte, 0)) {
            if (byte == '$') {
                g_buf_idx = 0;
                capture = true;
                //printf("Start of frame detected\n");
            }

            if (capture && g_buf_idx < sizeof(g_nmea_buf) - 1) {
                g_nmea_buf[g_buf_idx++] = byte;

                // Index 3 check: Must be 'R' (GNRMC) or 'T' (PQTMTAR)
                if (g_buf_idx == 4) {
                    if (g_nmea_buf[3] != 'R' && g_nmea_buf[3] != 'T') {
                        capture = false;
                    }
                }

                // Index 6 check: If it was 'T', must be 'A' (PQTMTAR)
                if (capture && g_buf_idx == 7 && g_nmea_buf[3] == 'T') {
                    if (g_nmea_buf[6] != 'A') {
                        capture = false;
                    }
                }
            }

            if (capture && (byte == '\n' || byte == '\r')) {
                g_nmea_buf[g_buf_idx] = '\0';
                if (g_buf_idx > 10) {
                    parse_to_gps_pkt(g_nmea_buf);
                    trans_send_sensor_data(gps_pkt, 17);
                }
                g_buf_idx = 0;
                capture = false;
            }
        }
    }
}
#endif // GPS

#if MMC5603
int retval = -1;

uint16_t readMS = 50;
// Definition (storage allocated here)
volatile uint8_t mmc5603_raw[RAW_DATA_LEN];
volatile uint8_t sensor_valid = 0;
static u8 mmc5603_read_counter = 0;

/* Global packed BLE packet */
static u8  ble_pkt[11];
static u8  ble_seq = 0;

/* MMC5603 decoded values shared between read and pack */
static int16_t mx_raw, my_raw, mz_raw;

/* Update process_mmc5603_full to save raw values */
void process_mmc5603_full(uint8_t *raw) {
    uint16_t ux = ((uint16_t)raw[0] << 8) | raw[1];
    uint16_t uy = ((uint16_t)raw[2] << 8) | raw[3];
    uint16_t uz = ((uint16_t)raw[4] << 8) | raw[5];
    mx_raw = (int16_t)(ux - 32768);
    my_raw = (int16_t)(uy - 32768);
    mz_raw = (int16_t)(uz - 32768);
}

/* Pack all sensor data into BLE packet */
static void pack_ble_packet()
{
    ble_pkt[0] = 0xA5;
    ble_pkt[1] = ble_seq++;

    // Copy raw MMC5603 bytes into BLE packet
    for (int i = 0; i < RAW_DATA_LEN; i++) {
        ble_pkt[2 + i] = mmc5603_raw[i];
    }
}

// Write one byte to a register
static int mmc5603_write_reg(u8 reg, u8 data) {
    hw_iic_start(i2c_dev);
    if (!hw_iic_tx_byte(i2c_dev, (MMC5603_ADDR << 1) | 0)) { // Write bit
        hw_iic_stop(i2c_dev);
        return -1;
    }
    if (!hw_iic_tx_byte(i2c_dev, reg)) {
        hw_iic_stop(i2c_dev);
        return -1;
    }
    if (!hw_iic_tx_byte(i2c_dev, data)) {
        hw_iic_stop(i2c_dev);
        return -1;
    }
    hw_iic_stop(i2c_dev);
    return 0;
}

// Read multiple bytes starting from a register
static int mmc5603_read_regs(u8 reg, u8 *buf, int len) {
    hw_iic_start(i2c_dev);
    // Write register address
    if (!hw_iic_tx_byte(i2c_dev, (MMC5603_ADDR << 1) | 0)) {
        hw_iic_stop(i2c_dev);
        return -1;
    }
    if (!hw_iic_tx_byte(i2c_dev, reg)) {
        hw_iic_stop(i2c_dev);
        return -1;
    }
    // Repeated start (use stop/start if restart not supported)
    hw_iic_stop(i2c_dev);
    hw_iic_start(i2c_dev);
    // Send read address
    if (!hw_iic_tx_byte(i2c_dev, (MMC5603_ADDR << 1) | 1)) {
        hw_iic_stop(i2c_dev);
        return -1;
    }
    // Read data
    int read_len = hw_iic_read_buf(i2c_dev, buf, len);
    hw_iic_stop(i2c_dev);
    return read_len;
}

static inline int mmc5603_read_raw() {
    return mmc5603_read_regs(MMC5603_REG_XOUT0, mmc5603_raw, RAW_DATA_LEN);
}

static inline int mmc5603_read_raw_fast(u8 *buf)
{
    hw_iic_start(i2c_dev);

    if (!hw_iic_tx_byte(i2c_dev, (MMC5603_ADDR << 1) | 0)) goto err;
    if (!hw_iic_tx_byte(i2c_dev, MMC5603_REG_XOUT0)) goto err;

    hw_iic_start(i2c_dev);  // repeated start (better than stop/start if supported)

    if (!hw_iic_tx_byte(i2c_dev, (MMC5603_ADDR << 1) | 1)) goto err;

    for (int i = 0; i < RAW_DATA_LEN; i++) {
        u8 ack = (i < RAW_DATA_LEN - 1) ? 1 : 0;
        buf[i] = hw_iic_rx_byte(i2c_dev, ack);
    }

    hw_iic_stop(i2c_dev);
    return RAW_DATA_LEN;

err:
    hw_iic_stop(i2c_dev);
    return -1;
}

void init_mmc5603(){
    // 1. Set Bandwidth to BW=01 (~4ms measurement time)
    mmc5603_write_reg(MMC5603_REG_CTRL1, 0x01);
    os_time_dly(1);

    // 2. Disable CMM in CTRL2 (Set bit 4 to 0)
    //mmc5603_write_reg(MMC5603_REG_CTRL2, 0x00);
    mmc5603_write_reg(MMC5603_REG_CTRL2, 0x10); // CMM ON, Enable Continuous Mode
    os_time_dly(1);

    mmc5603_write_reg(MMC5603_REG_CTRL0, 0x08);
    delay_2ms(1);

    //mmc5603_write_reg(MMC5603_REG_ODR, 0x32);  // ~50 Hz
    // CHANGE: Set ODR to 10 Hz (0x0A) instead of 50 Hz (0x32)
    mmc5603_write_reg(MMC5603_REG_ODR, 0x0A);  // ~10 Hz (was 0x32 for 50Hz)
    delay_2ms(1);

    // Configure CTRL0: Enable Auto Set/Reset (0x20) but keep CMM bits (0x10, 0x80) OFF
    mmc5603_write_reg(MMC5603_REG_CTRL0, 0x20);
    os_time_dly(1);
}


u8 read_mmc5603_to_buffer()
{
    //u8 raw[RAW_DATA_LEN];
    //int ret = mmc5603_read_raw(raw);
    int ret = mmc5603_read_raw_fast(mmc5603_raw);
    clr_wdt();
    if (ret == RAW_DATA_LEN) {
        sensor_valid = 1;
        //process_mmc5603_full(raw);  /* updates mx_raw/my_raw/mz_raw */
    } else {
        sensor_valid = 0;
        printf("mmc5603 read failed, ret=%d\n", ret);
    }
    return sensor_valid;
}

static void sensor_timer_cb(void *priv)
{
    clr_wdt();

    read_mmc5603_to_buffer();  /* updates mx_raw/my_raw/mz_raw */

    /* 3. Pack MMC5603 into 12-byte BLE packet */
    pack_ble_packet();

    /* 4. Send only if MMC5603 also succeeded */
    if (sensor_valid)
        trans_send_sensor_data(ble_pkt, sizeof(ble_pkt));
}

#endif

#if Torqeedo
/*
UT_Semaphore rx_semaphore0;
static uint8_t rx_buffer0[32];

static void uart0_rx_callback(void *bus, u32 status){
    if (status == UT_RX) {
        UT_OSSemPost(&rx_semaphore0);
    }
}

static void uart0_rx_task(void *p_arg) {
    //uart_bus_t *bus = (uart_bus_t *)p_arg;
    //u8 byte;
}

// UART0
struct uart_platform_data_t uart0_cfg = {
    .tx_pin       = IO_PORT_DP,
    //.rx_pin       = IO_PORT_DM,
    .rx_pin       = NO_CONFIG_PORT,

    .rx_cbuf      = rx_buffer0,
    .rx_cbuf_size = sizeof(rx_buffer0),

    .frame_length = 16,
    .rx_timeout   = 10,

    .isr_cbfun    = uart0_rx_callback,
    .argv         = NULL,

    .is_9bit      = 0,
    .baud         = 19200,
};
*/

// TX only UART for now

struct uart_platform_data_t uart0_cfg = {
    .tx_pin       = IO_PORT_DP,
    .rx_pin       = NO_CONFIG_PORT,

    .rx_cbuf      = NULL,
    .rx_cbuf_size = 0,

    .frame_length = 0,
    .rx_timeout   = 0,

    .isr_cbfun    = NULL,
    .argv         = NULL,

    .is_9bit      = 0,
    .baud         = 19200,
};

#endif

void app_main()
{
    gpio_set_pull_up(IO_PORTA_00, 0);gpio_set_pull_down(IO_PORTA_00, 1);
    gpio_set_pull_up(IO_PORTB_07, 0);gpio_set_pull_down(IO_PORTB_07, 1);

//#if GPS
    clk_set("sys",96*1000000);

#if Torqeedo
    //UT_OSSemCreate(&rx_semaphore0, 0);
    /*
    os_task_create(
        uart0_rx_task,
        (void *)uart0_bus,
        5,
        64,
        0,
        "uart0_rx"
    );
    */
    //uart0_bus->write("UART0\r\n",7);
    const uart_bus_t *uart0_bus = uart_dev_open(&uart0_cfg);
    ble_trans_init(uart0_bus);
#endif // Torqeedo

#if GPS
    UT_OSSemCreate(&rx_semaphore, 0);
    const uart_bus_t *uart_bus = uart_dev_open(&uart_cfg);
    int ret = os_task_create(
        uart_rx_task,
        (void *)uart_bus,
        5,
        128,                    // stack size in bytes (or words? check SDK docs)
        0,                      // queue size (0 if not used)
        "uart_rx"               // task name (for debugging)
    );
    //uart_bus->write("UART1\r\n",7);   //Write something to make sure works.
    //printf("UART0\n");
#endif // GPS



#if MMC5603
    void *timer_handle = NULL;
    //hw_iic_bus_recover();
    retval = hw_iic_init(i2c_dev);
    if (retval != 0) {
        printf("hw_iic_init failed with code %d\n", retval);
        // Optionally, blink an LED or halt
    } else {
        printf("hw_iic_init OK\n");
        //printf("[IIC] CON0=0x%04X BAUD=0x%02X\n", JL_IIC->CON0, JL_IIC->BAUD);
        init_mmc5603();
        os_time_dly(1);

        timer_handle = sys_timer_add(NULL, sensor_timer_cb, readMS); // 50 ms period
        if (timer_handle == NULL) {
            retval = 11;
            printf("Failed to create sensor timer");
        }
    }
#endif

    struct intent it;

    if (!UPDATE_SUPPORT_DEV_IS_NULL()) {
        int update = 0;
        update = update_result_deal();
    }

    //printf(">>>>>>>>>>>>>>>>>app_main...\n");
    //printf(">>> v220,2022-11-23 >>>\n");

    if (get_charge_online_flag()) {
#if(TCFG_SYS_LVD_EN == 1)
        vbat_check_init();
#endif
    } else {
        check_power_on_voltage();
    }

#if TCFG_POWER_ON_NEED_KEY
    check_power_on_key();
#endif

#if TCFG_AUDIO_ENABLE
    extern int audio_dec_init();
    extern int audio_enc_init();
    audio_dec_init();
    audio_enc_init();
#endif/*TCFG_AUDIO_ENABLE*/

#if TCFG_KWS_VOICE_RECOGNITION_ENABLE
    jl_kws_main_user_demo();
#endif /* #if TCFG_KWS_VOICE_RECOGNITION_ENABLE */

    init_intent(&it);

#if CONFIG_APP_SPP_LE
    it.name = "spp_le";
    it.action = ACTION_SPPLE_MAIN;

#elif CONFIG_APP_AT_COM || CONFIG_APP_AT_CHAR_COM
    it.name = "at_com";
    it.action = ACTION_AT_COM;

#elif CONFIG_APP_DONGLE
    it.name = "dongle";
    it.action = ACTION_DONGLE_MAIN;

#elif CONFIG_APP_MULTI
    it.name = "multi_conn";
    it.action = ACTION_MULTI_MAIN;

#elif CONFIG_APP_NONCONN_24G
    it.name = "nonconn_24g";
    it.action = ACTION_NOCONN_24G_MAIN;

#elif CONFIG_APP_HILINK
    it.name = "hilink";
    it.action = ACTION_HILINK_MAIN;

#elif CONFIG_APP_LL_SYNC
    it.name = "ll_sync";
    it.action = ACTION_LL_SYNC;

#elif CONFIG_APP_TUYA
    it.name = "tuya";
    it.action = ACTION_TUYA;

#elif CONFIG_APP_CENTRAL
    it.name = "central";
    it.action = ACTION_CENTRAL_MAIN;

#elif CONFIG_APP_DONGLE
    it.name = "dongle";
    it.action = ACTION_DONGLE_MAIN;

#elif CONFIG_APP_BEACON
    it.name = "beacon";
    it.action = ACTION_BEACON_MAIN;

#elif CONFIG_APP_IDLE
    it.name = "idle";
    it.action = ACTION_IDLE_MAIN;

#elif CONFIG_APP_CONN_24G
    it.name = "conn_24g";
    it.action = ACTION_CONN_24G_MAIN;

#elif CONFIG_APP_FINDMY
    it.name = "findmy";
    it.action = ACTION_FINDMY;

#elif CONFIG_APP_FTMS
    it.name = "ftms";
    it.action = ACTION_FTMS;

#else
    while (1) {
        printf("no app!!!");
    }
#endif


    log_info("run app>>> %s", it.name);
    log_info("%s,%s", __DATE__, __TIME__);

    start_app(&it);

#if TCFG_CHARGE_ENABLE
    set_charge_event_flag(1);
#endif
}

/*
 * app模式切换
 */
void app_switch(const char *name, int action)
{
    struct intent it;
    struct application *app;

    log_info("app_exit\n");

    init_intent(&it);
    app = get_current_app();
    if (app) {
        /*
         * 退出当前app, 会执行state_machine()函数中APP_STA_STOP 和 APP_STA_DESTORY
         */
        it.name = app->name;
        it.action = ACTION_BACK;
        start_app(&it);
    }

    /*
     * 切换到app (name)并执行action分支
     */
    it.name = name;
    it.action = action;
    start_app(&it);
}

int eSystemConfirmStopStatus(void)
{
    /* 系统进入在未来时间里，无任务超时唤醒，可根据用户选择系统停止，或者系统定时唤醒(100ms) */
    //1:Endless Sleep
    //0:100 ms wakeup
    /* log_info("100ms wakeup"); */
    return 1;
}

__attribute__((used)) int *__errno()
{
    static int err;
    return &err;
}


