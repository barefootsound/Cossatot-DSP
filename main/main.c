/*--------------------------------------------------------------------------
Program: Cossatot DSP Firmware (LFE Gen2 @ 96 kHz)
Version: v1.0.260727
Purpose: ESP32 Firmware for use with ADAU1701 DSP.

Author: Abram Morphew
Date: 2026.02.06
----------------------------------------------------------------------------*/
#include "bt_app_av.h"
#include "bt_app_core.h"
#include "driver/gpio.h"
#include "driver/adc.h"
#include "driver/i2c.h"
#include "driver/i2s.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "cossatot_rev1a.h"
//#include "sigma/cossatot-rev1a_IC_1.h"
#include "sigma/cossatot-rev1a_IC_1_PARAM.h"
#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_crc.h"
#include "esp_event.h"
#include "esp_flash_partitions.h"
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_ota_ops.h"
#include "esp_https_ota.h"
#include "esp_http_client.h"
#include "esp_partition.h"
#include "esp_spp_api.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_adc_cal.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include "mbedtls/aes.h"
#include "mdns.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sys/time.h"
#include "time.h"
#include "mbedtls/sha256.h"
#include "cJSON.h"
//#include "optime.h"
#include <lwip/netdb.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <inttypes.h>

static const char *I2C_TAG = "I2C";
static const char *GPIO_TAG = "GPIO";
static const char *DSP_TAG = "DSP";
static const char *TCP_TAG = "TCP";
static const char *UDP_TAG = "UDP";
static const char *WIFI_TAG = "WIFI";
static const char *MDNS_TAG = "MDNS";
static const char *RTP_TAG = "RTP";
static const char *NVS_TAG = "NVS";
static const char *UART_TAG = "UART";
static const char *SPP_TAG = "SPP";
static const char *BT_TAG = "BT";
static const char *TAG = "MAIN";

// I2C Parameters
#define I2C_MASTER_SCL_IO 19        /*!< gpio number for I2C master clock */
#define I2C_MASTER_SDA_IO 18        /*!< gpio number for I2C master data  */
#define I2C_MASTER_NUM 1            /*!< I2C port number for master dev */
#define I2C_MASTER_FREQ_HZ 100000   /*!< I2C master clock frequency */
#define I2C_MASTER_TX_BUF_DISABLE 0 /*!< I2C master doesn't need buffer */
#define I2C_MASTER_RX_BUF_DISABLE 0 /*!< I2C master doesn't need buffer */

// ADAU1701 Parameters
#define DSP_PROG_VER 26081801			// DSP Program compilation date + build number
#define I2C_ADAU1701_WRITE 0x68
#define I2C_ADAU1701_READ 0x69
#define I2C_EEPROM_WRITE 0xA0
#define ACK_CHECK_EN 0x1					/*!< I2C master will check ack from slave*/
#define ACK_CHECK_DIS 0x0					/*!< I2C master will not check ack from slave */
#define ACK_VAL 0x0								/*!< I2C ack value */
#define NACK_VAL 0x1							/*!< I2C nack value */
#define DSP_CCR 0x081C						// ADAU1701 Core Control Register value
#define DSP_SLD 0x0810						// ADAU1701 Safeload Data Register
#define DSP_SLA 0x0815						// ADAU1701 Safeload Address Register
#define AUDIO_SAMPLE_RATE 96000		// Audio sample rate in Hz
#define DSP_MCLK_FREQ 12288000		// Master clock frequency in Hz
#define DSP_OVERCLK 0							// Boolean for overclocking
#define MAX_VOLUME 8388608				// Max signed 28-bit value (+1 in 5.23 format)
#define DSP_INVERT_VALUE 8388608	// Max signed 28-bit value (+1 in 5.23 format)
#define DSP_EQ_FILTERS 0					// Number of filters in the TweakEQ (deprecated with 96 kHz)
#define DSP_MEME_VOICES	1					// Allows the use of the MemeEQ block, but single mode (HiFI?)
#define DSP_MEME_FILTERS 10				// Number of filters in the TweakEQ
#define DSP_LIMITERS 1						// Number of limiters in the program
#define DSP_XOVR_FILTERS 4				// Number of crossover filters
#define DSP_LOW 0									// Logic LOW for ADAU1701
#define DSP_HIGH 8388608					// Logic HIGH for ADAU1701
#define LOG_BUFFER_SIZE 4096

// TCAL6408 Parameters
#define I2C_TCAL6408_WRITE 0x40
#define I2C_TCAL6408_READ 0x41
#define I2C_TCAL6408_INPUT 0x00
#define I2C_TCAL6408_OUTPUT 0x01
#define I2C_TCAL6408_INVERT 0x02
#define I2C_TCAL6408_CONFIG 0x03
#define I2C_TCAL6408_INTMASK 0x45
#define I2C_TCAL6408_INTSTAT 0x46

// I/O Control Masks (4-bits)
#define LFE_EN_MASK			 0b00001
#define BST_EN_MASK			 0b00010
#define GAIN_SEL_MASK		 0b00100
#define FLTR_SEL_MASK		 0b01000

// WIFI SoftAP parameters
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1
#define RAW_PKT_QUEUE_SIZE 32
#define HEADER_LEN   24							// WiFi testing...
#define PAYLOAD_LEN  32							// WiFi testing... 
#define FRAME_LEN    (HEADER_LEN + PAYLOAD_LEN)	// WiFi testing... 
#define TCP_CLI_PORT 8180
#define BEACON_PORT     45678
#define BEACON_PERIOD_MS 1000

// taps at bit positions 9 and 5 (1‑based), mask into a 16‑bit register
static uint16_t lfsr9 = 0x01FF;  // nonzero seed: 0x1FF = all ones
char wifi_tx_channel = 1;
char wifi_rx_channel = 1;
char wifi_tx_power = 20;
char wifi_tx_protocol = 2;		// 0 => 11b, 1 => 11g, 2=> 11n
char wifi_tx_bw = 20;		
int wifi_tx_phy_rate= 0;		
// Index rate_table[ mbps ] → enum, with unused slots = -1
static const wifi_phy_rate_t phy_rate_table[] = {
	//[0 ... 72] = WIFI_PHY_RATE_MAX,
	[1]  = WIFI_PHY_RATE_1M_L,
	[2]  = WIFI_PHY_RATE_2M_L,
	[6]  = WIFI_PHY_RATE_6M,
	[7]  = WIFI_PHY_RATE_MCS0_LGI,
	[8]  = WIFI_PHY_RATE_MCS0_SGI,
	[9]  = WIFI_PHY_RATE_9M,
	[11] = WIFI_PHY_RATE_11M_S,
	[12] = WIFI_PHY_RATE_12M,
	[13] = WIFI_PHY_RATE_MCS1_LGI,
	[14] = WIFI_PHY_RATE_MCS1_SGI,
	[18] = WIFI_PHY_RATE_18M,
	[20] = WIFI_PHY_RATE_MCS2_LGI,
	[22] = WIFI_PHY_RATE_MCS2_SGI,
	[24] = WIFI_PHY_RATE_24M,
	[26] = WIFI_PHY_RATE_MCS3_LGI,
	[29] = WIFI_PHY_RATE_MCS3_SGI,
	[36] = WIFI_PHY_RATE_36M,
	[39] = WIFI_PHY_RATE_MCS4_LGI,
	[43] = WIFI_PHY_RATE_MCS4_SGI,
	[48] = WIFI_PHY_RATE_48M,
	[52] = WIFI_PHY_RATE_MCS5_LGI,
	[54] = WIFI_PHY_RATE_54M,
	[57] = WIFI_PHY_RATE_MCS5_SGI,
	[58] = WIFI_PHY_RATE_MCS6_LGI,
	[65] = WIFI_PHY_RATE_MCS6_SGI,
	[66] = WIFI_PHY_RATE_MCS7_LGI,
	[72] = WIFI_PHY_RATE_MCS7_SGI,
};

typedef struct {
    uint8_t *buf;               // Copy of the packet payload.
    uint16_t len;               // Length of the packet.
    wifi_pkt_rx_ctrl_t rx_ctrl; // RX control information (RSSI, rate, etc.).
} raw_pkt_item_t;

typedef enum {
		NET_MODE_BT,
		NET_MODE_WIFI
} net_mode_t;

typedef struct {
		net_mode_t mode;
		bool enable;
		const char *ssid;
		const char *password;
} net_ctl_t;

static QueueHandle_t net_ctl_queue;
static QueueHandle_t raw_pkt_queue = NULL;

// LEDC Control Parameters
#define LEDC_TIMER LEDC_TIMER_0
#define LEDC_MODE LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL LEDC_CHANNEL_0
#define LEDC_DUTY_RES LEDC_TIMER_8_BIT
#define LEDC_DUTY (0)
#define LEDC_FREQUENCY (100)

// SPP Paramters and declarations
static const esp_spp_mode_t esp_spp_mode = ESP_SPP_MODE_CB;
static const esp_spp_sec_t sec_mask = ESP_SPP_SEC_AUTHENTICATE;
static const esp_spp_role_t role_slave = ESP_SPP_ROLE_SLAVE;
static struct timeval time_old; // time_new,
static esp_netif_t *s_netif = NULL;
static bool vhci_ready = false; // Global flag indicating that the VHCI is ready to send
EventBits_t bits;
esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
void bt_start(esp_bt_controller_config_t bt_cfg);
void bt_stop();
void nvs_write_int8(char *name, int8_t value);
char ble_tx_channel = 1;
uint8_t ble_rx_channel = 0;  // Adjust this value as required.

// GPIO Pin pins
#define GPIO_VOICE0 2					// FPS -> Voice select in | XS -> TCAL Reset
#define GPIO_VOICE1 4					// FPS -> Voice select in | XS -> TCAL interrupt
#define GPIO_VMON 5
#define GPIO_TWT_FAULT 13
#define GPIO_TWT_CLIP 14
#define GPIO_LIMITER 15
#define GPIO_PROT 17
#define GPIO_GP0 32
#define GPIO_GP1 33
#define GPIO_GP2 34
#define GPIO_GP3 35
#define GPIO_OUTPUT_MUTE 27
#define GPIO_OUTPUT_RST 21      // DSP Reset Pin
#define GPIO_OUTPUT_LED0 23     // Green/Blue LED
#define GPIO_OUTPUT_LED1 16     // Red LED
#define ESP_INTR_FLAG_DEFAULT 0

#define GPIO_OUTPUT_PIN_LFE (1ULL << GPIO_OUTPUT_MUTE | 1ULL << GPIO_OUTPUT_RST)
#define GPIO_INPUT_PIN_LFE (1ULL << GPIO_VOICE0 | 1ULL << GPIO_VOICE1 | 1ULL << GPIO_TWT_FAULT | 1ULL << GPIO_LIMITER | 1ULL << GPIO_PROT | 1ULL << GPIO_GP0 | 1ULL << GPIO_GP1 | 1ULL << GPIO_GP2 | 1ULL << GPIO_GP3)
#define GPIO_OUTPUT_PIN_XS (1ULL << GPIO_VOICE0 | 1ULL << GPIO_OUTPUT_MUTE | 1ULL << GPIO_OUTPUT_RST)
#define GPIO_INPUT_PIN_XS (1ULL << GPIO_VOICE1 | 1ULL << GPIO_TWT_FAULT | 1ULL << GPIO_TWT_CLIP | 1ULL << GPIO_LIMITER | 1ULL << GPIO_PROT)

static xQueueHandle gpio_evt_queue = NULL;

// Define ADC parameters
/*
static esp_adc_cal_characteristics_t *adc_chars;
static const adc_channel_t adc_level = ADC_CHANNEL_8;				// GPIO32 if ADC1 (??)
static const adc_bits_width_t adc_res = ADC_WIDTH_BIT_12;		// Bit resolution of the ADC
static const adc_atten_t adc_att = ADC_ATTEN_DB_0;
static const adc_unit_t adc_unit = ADC_UNIT_1;
*/

// Define UART parameters
#define EX_UART_NUM UART_NUM_0
#define PATTERN_CHR_NUM (3) /*!< Set the number of consecutive and identical characters received by receiver which defines a UART pattern*/
#define BUF_SIZE (1024)
#define RD_BUF_SIZE (BUF_SIZE)
#define SPP_BUF_SIZE 1024
static QueueHandle_t uart0_queue;

// OTA Variables
#define OTA_PAGE_SIZE 64
uint8_t ack[4] = {0x1a, 0x01, 0x79, 0x5d};
uint8_t ota_end_cmd[4] = {0x4F, 0x54, 0x41, 0x45};
esp_err_t ota_err;
esp_ota_handle_t ota_handle = 0;
const esp_partition_t *update_partition = NULL;
const esp_partition_t *configured; // = esp_ota_get_boot_partition();
const esp_partition_t *running;    // = esp_ota_get_running_partition();
int binary_file_length = 0;
static bool binary_upload_started = false;
uint32_t calculated_checksum = 0;
bool image_header_was_checked = false;
esp_app_desc_t new_app_info;
uint32_t ota_incoming_checksum = 0; // the checksum passed from the uploader
uint32_t ota_running_checksum = 0xFFFFFFFF;             // the running checksum as each page is uploaded
int ota_incoming_bytes = 0; // bytes to be uploaded
int16_t brightness = 250;    // default LED brightness (8-bit 255 max)

/* ----- SYSTEM ENUM TYPES ----- */
// UART State
typedef enum { STATE_ASCII, STATE_BINARY } uart_state_t;

// Define LED modes
typedef enum {
  LED_MODE_GREEN = 0,
  LED_MODE_RED,
  LED_MODE_OFF,
  LED_MODE_STARTUP,
  LED_MODE_PARTY,
  LED_MODE_LIMITER,
  LED_MODE_MUTE,
	LED_MODE_DIM,
} led_mode_t;

static TaskHandle_t ledStartupTaskHandle = NULL;
static TaskHandle_t ledPartyTaskHandle = NULL;
static TaskHandle_t ledLimiterTaskHandle = NULL;
static TaskHandle_t ledMuteTaskHandle = NULL;
static uart_state_t uart_state = STATE_ASCII;

// WiFi Parameters
typedef struct {
  char ssid[32];
  char password[64];
} wifi_params_t;
static TaskHandle_t rtp_task_handle = NULL;
static TaskHandle_t s_beacon_task = NULL;
static volatile bool s_beacon_run = false;

// Global DSP System Variables
char dev_name[60]; // "Footprint03 (XXXXXXXXXXXX)";   // SPP parameter
char spp_buffer[SPP_BUF_SIZE] = {0};
int spp_index = 0;
char tx_flag = 0;
int sock = 0;
char tcp_status = 0;
int voice_sel = 0;
int bst_en = 1;
int lfe_en = 1;
int sublvl = 0;
char mute_status = 1;						 // initialize in a mute state
int limiter_status = 0;					 // Limiter status variable
int limiter_led_delay = 15; 		 // Limiter LED delay variable in ms
int limiter_led_mode = 5; 			 // Limiter LED mode
char dsp_status = 0;						 // DSP ready status flag. 0 => not ready, 1 => ready
int8_t bt_status = 0;						 // Bluetooth status flag
int8_t wifi_status = 0;					 // WiFi status flag
char debug = 0;									 // debug enable flag (0 <= disabled, 1 <= enabled)
char test_mode = 0;							 // test mode enable flag (0 <= disabled, 1 <= enabled)
int lock = 0;										 // lock enable flag (0 <= disabled, 1 <= enabled)
double pi = 3.14159265359;       // Pi!
int inv1 = DSP_INVERT_VALUE;     // invert WFR0 channel value				(5.23 format)
int inv2 = DSP_INVERT_VALUE;     // invert WFR1 channel value				(5.23 format)
double xvol = 0;								 // combined level block (dB)
double boost_ch = 0;             // current BOOST level parameter		(dB)
double lfe_ch = 0;							 // current LFE level parameter		(dB)
double i2s_ch = 0;							 // current I2S level parameter		(dB)
double sw_current_level = 0;  	 // current Switch Level parameter	(dB)
double sw_gain_adj = 0;					 // current gain adjust (0 or +10 dB)
double current_level = 0;				 // current Level set by user				(dB)
char dim_enable = 0;						 // -20 dB "DIM" pad enabled (0 => False, 1 => True)
TickType_t start_time = 0;

/* event for handler "bt_av_hdl_stack_up */
enum {
  BT_APP_EVT_STACK_UP = 0,
};

// ---- PROTOTYPES ---- //
static void led_ctl(led_mode_t mode);
static void tcp_transmit(const int sock, char *buf);
static void tcp_cli(const int sock);
static void tcp_cli_task(void *arg);
static void ble_tx_test_task(void *pvParameter);
static void ble_rx_test_task(void *pvParameter);
static void ledc_init(void);
static void beacon_start(void);
static void beacon_stop(void);
void nvs_write(char *name, int32_t value);
esp_err_t nvs_read_int(const char *name, int type);
int i2c_tcal_write(i2c_port_t i2c_num, uint8_t reg, uint8_t data);
int i2c_tcal_read(i2c_port_t i2c_num, uint8_t reg);
void set_dev_name(char *dev_name, int mn, int sn);
void set_dsp_sub_level(double db);
void dsp_mute(led_mode_t mode);
void wifi_start(const char *ssid, const char *password);
void print_log_buffer();
char *cli(char *rx_buffer);
char txt_buffer[128];
char txt_flag = 0;

/* =========================================== */
/* ============= OTA FUNCTIONS =============== */
/* =========================================== */
#define OTA_URL_SIZE 256
typedef struct {
    char url[OTA_URL_SIZE];
} ota_args_t;
    
esp_err_t _http_event_handler(esp_http_client_event_t *evt) {
	switch (evt->event_id) {                                                                                       
		case HTTP_EVENT_ERROR:
			ESP_LOGD(TAG, "HTTP_EVENT_ERROR");
				break;
    case HTTP_EVENT_ON_CONNECTED:
			ESP_LOGD(TAG, "HTTP_EVENT_ON_CONNECTED");
      break;
    case HTTP_EVENT_HEADER_SENT:
			ESP_LOGD(TAG, "HTTP_EVENT_HEADER_SENT");
			break;
    case HTTP_EVENT_ON_HEADER:
			ESP_LOGD(TAG, "HTTP_EVENT_ON_HEADER, key=%s, value=%s", evt->header_key, evt->header_value);
      break;
    case HTTP_EVENT_ON_DATA:
      ESP_LOGD(TAG, "HTTP_EVENT_ON_DATA, len=%d", evt->data_len);
      break;
    case HTTP_EVENT_ON_FINISH:
      ESP_LOGD(TAG, "HTTP_EVENT_ON_FINISH");
      break;
    case HTTP_EVENT_DISCONNECTED:
      ESP_LOGD(TAG, "HTTP_EVENT_DISCONNECTED");
      break;
    }   
  return ESP_OK;
}

static const char* ota_state_str(esp_ota_img_states_t s) {
    switch (s) {
        case ESP_OTA_IMG_NEW: return "NEW";
        case ESP_OTA_IMG_PENDING_VERIFY: return "PENDING_VERIFY";
        case ESP_OTA_IMG_VALID: return "VALID";
        case ESP_OTA_IMG_INVALID: return "INVALID";
        case ESP_OTA_IMG_ABORTED: return "ABORTED";
        case ESP_OTA_IMG_UNDEFINED: default: return "UNDEFINED";
    }
}

static void dump_ota_partitions(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *boot    = esp_ota_get_boot_partition();

    esp_ota_img_states_t run_state = ESP_OTA_IMG_UNDEFINED;
    esp_ota_img_states_t boot_state = ESP_OTA_IMG_UNDEFINED;

    esp_ota_get_state_partition(running, &run_state);
    esp_ota_get_state_partition(boot, &boot_state);

    ESP_LOGI(TAG, "running: %s @0x%lx state=%s",
             running ? running->label : "NULL",
             running ? (unsigned long)running->address : 0UL,
             ota_state_str(run_state));

    ESP_LOGI(TAG, "boot:    %s @0x%lx state=%s",
             boot ? boot->label : "NULL",
             boot ? (unsigned long)boot->address : 0UL,
             ota_state_str(boot_state));
}

/*
static void dump_otadata_raw(const char *label) {
    const esp_partition_t *otadata =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                 ESP_PARTITION_SUBTYPE_DATA_OTA,
                                 NULL);

    if (!otadata) {
        ESP_LOGE("OTA", "[%s] otadata partition NOT FOUND", label);
        return;
    }

    if(debug) { 
			ESP_LOGI("OTA", "[%s] otadata @0x%06" PRIx32 " size=0x%06" PRIx32,
				label, otadata->address, otadata->size);
		}

    uint8_t buf[64] = {0};
    esp_err_t err = esp_partition_read(otadata, 0, buf, sizeof(buf));
    if (err != ESP_OK) {
        ESP_LOGE("OTA", "[%s] otadata read failed: %s", label, esp_err_to_name(err));
        return;
    }

    // Hex dump first 64 bytes (otadata contains two entries; this usually covers both headers)
    char line[3*16 + 1];
    for (int i = 0; i < 64; i += 16) {
        int p = 0;
        for (int j = 0; j < 16; j++) p += snprintf(line + p, sizeof(line) - p, "%02x ", buf[i+j]);
				if (debug) { ESP_LOGI("OTA", "[%s] %02d: %s", label, i, line); }
    }
}
*/

void ota_mark_valid_if_pending(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;

    if (running && esp_ota_get_state_partition(running, &st) == ESP_OK) {
        if (st == ESP_OTA_IMG_PENDING_VERIFY) {
            ESP_LOGW(TAG, "Image pending verify -> marking VALID");
            esp_ota_mark_app_valid_cancel_rollback();
        }
    }
}

static void restart(int t) {
	led_ctl(LED_MODE_STARTUP);
  gpio_set_level(GPIO_OUTPUT_MUTE, 0);
	dsp_mute(LED_MODE_STARTUP);
  vTaskDelay(t / portTICK_RATE_MS);
  esp_restart();
}

static void ota_task(void *pv) {
    ota_args_t *args = (ota_args_t *)pv;
		led_ctl(LED_MODE_MUTE);
	  // dump_otadata_raw("Before set_boot...");

    ESP_LOGI(TAG, "OTA URL: %s", args->url);
    esp_http_client_config_t cfg = {
        .url = args->url,
        .timeout_ms = 20000,
        .keep_alive_enable = true,
    };

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) {
        ESP_LOGE(TAG, "esp_http_client_init failed");
        goto done;
    }

    esp_err_t err = esp_http_client_open(client, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "http open failed: %s", esp_err_to_name(err));
        esp_http_client_cleanup(client);
        goto done;
    }

		// int content_length = 
		esp_http_client_fetch_headers(client);
    int status = esp_http_client_get_status_code(client);
    if (status != 200) {
        ESP_LOGE(TAG, "HTTP status %d", status);
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        goto done;
    }

    // Pick OTA partition + begin
    const esp_partition_t *update_part = esp_ota_get_next_update_partition(NULL);
		if (debug) {
			ESP_LOGI("OTA", "next update: %s @0x%lx size=0x%lx",
         update_part ? update_part->label : "NULL",
         update_part ? (unsigned long)update_part->address : 0UL,
         update_part ? (unsigned long)update_part->size : 0UL);
		}
    if (!update_part) {
        ESP_LOGE(TAG, "No OTA partition");
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        goto done;
    }

    esp_ota_handle_t ota_handle = 0;
    err = esp_ota_begin(update_part, OTA_SIZE_UNKNOWN, &ota_handle);
		if (debug) { ESP_LOGI("OTA", "ota_begin: %s", esp_err_to_name(err)); }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        goto done;
    }

    uint8_t buf[1024];
    while (1) {
        int r = esp_http_client_read(client, (char *)buf, sizeof(buf));
        if (r < 0) {
            ESP_LOGE(TAG, "http read error");
            esp_ota_abort(ota_handle);
            err = ESP_FAIL;
            break;
        }
        if (r == 0) {
            err = ESP_OK;
            break;
        }
        err = esp_ota_write(ota_handle, buf, r);
        // err = esp_ota_write_with_offset(
        //          ota_handle, (const void *)buf, sizeof(buf), r);
        if (err != ESP_OK) {
            if (debug) { ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err)); }
            esp_ota_abort(ota_handle);
            break;
        }
    }

    esp_http_client_close(client);
    esp_http_client_cleanup(client);

    if (err != ESP_OK) goto done;

    err = esp_ota_end(ota_handle);
		if (debug) { ESP_LOGI("OTA", "ota_end: %s", esp_err_to_name(err)); }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end failed: %s", esp_err_to_name(err));
        goto done;
    }

    err = esp_ota_set_boot_partition(update_part);
		if (debug) { ESP_LOGI("OTA", "set_boot_partition: %s", esp_err_to_name(err)); }
		// dump_otadata_raw("After set_boot...");
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set boot partition failed: %s", esp_err_to_name(err));
        goto done;
    }

		const esp_partition_t *boot = esp_ota_get_boot_partition();
		if (debug) {
			ESP_LOGI("OTA", "boot partition now: %s @0x%lx",
         boot ? boot->label : "NULL",
         boot ? (unsigned long)boot->address : 0UL);
		}

    ESP_LOGI(TAG, "OTA OK -> reboot");
		print_log_buffer();
    restart(4000);

done:
    free(args);
		print_log_buffer();
    vTaskDelete(NULL);

}

/* =========================================== */
/* =========== OPTIME FUNCTIONS ============== */
/* =========================================== */
uint32_t optime = 0;

void save_optime() {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);

  // save op time
  if (err != ESP_OK) {
    ESP_LOGE(DSP_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
  } else {
    err = nvs_set_u32(my_handle, "OpTime", optime);
    if (err != ESP_OK) {
      ESP_LOGE(DSP_TAG, "Error (%s) saving operation time!\n",
               esp_err_to_name(err));
    }
    err = nvs_commit(my_handle);
    if (err != ESP_OK) {
      ESP_LOGE(DSP_TAG, "Error (%s) committing operation time!\n",
               esp_err_to_name(err));
    }
    nvs_close(my_handle);
  }
}

void load_optime() {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);

  // retrieve op time
  if (err != ESP_OK) {
    ESP_LOGE(DSP_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
  } else {
    err = nvs_get_u32(my_handle, "OpTime", &optime);
    switch (err) {
    case ESP_OK:
      ESP_LOGI(DSP_TAG, "Operation time loaded: %u seconds\n", optime);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      ESP_LOGE(DSP_TAG, "Operation time not initialized.");
      save_optime();
      break;
    default:
      ESP_LOGE(DSP_TAG, "Error (%s) reading NVS!", esp_err_to_name(err));
    }
  }
  nvs_close(my_handle);
}

void reset_optime() {
  ESP_LOGI(DSP_TAG, "Resetting operation time counter...");
  optime = 0;
  save_optime();
}

void print_optime(uint32_t time) {
  uint32_t days, hours, minutes, seconds;
  days = time / (24 * 3600);
  time = time % (24 * 3600);
  hours = time / 3600;
  time %= 3600;
  minutes = time / 60;
  seconds = time % 60;
  ESP_LOGI(DSP_TAG, "Total operation time: %u days, %u hrs, %u min, %u s (%u)",
           days, hours, minutes, seconds, optime);
}

void optime_task() {
  while (1) {
    vTaskDelay(pdMS_TO_TICKS(1000)); // Delay for 1 second
    optime++;
    if (optime % 60 == 0) { // Store time every 300 seconds
      save_optime();
    }
  }
}

/* =========================================== */
/* ======== LOG BUFFER FUNCTIONS ============= */
/* =========================================== */
static char log_buffer[LOG_BUFFER_SIZE];
static int log_index = 0;

int custom_log_handler(const char *fmt, va_list args) {
  int len =
      vsnprintf(log_buffer + log_index, LOG_BUFFER_SIZE - log_index, fmt, args);
  if (len > 0) {
    log_index += len;

    // Append a carriage return character '\r' followed by newline character
    // '\n'
    if (log_index < LOG_BUFFER_SIZE - 1) {
      log_buffer[log_index] = '\r';
      log_index++;
    }

    // Ensure the buffer is null-terminated
    log_buffer[log_index] = '\0';
  }
  return len;
}

void set_custom_log_handler() { esp_log_set_vprintf(custom_log_handler); }

void reset_log_buffer() {
  memset(log_buffer, 0, LOG_BUFFER_SIZE);
  log_index = 0;
}

char *get_log_buffer() { return log_buffer; }

void print_log_buffer() {
  // Write buffer to UART and reset it
  uart_write_bytes(EX_UART_NUM, get_log_buffer(), strlen(get_log_buffer())); 
  reset_log_buffer();
	return;
}

/* =========================================== */
/* ======== ENCRYPTION FUNCTIONS ============= */
/* =========================================== */
void encrypt_one_time_pad(int32_t input, char *key, int32_t *encrypted) {
  int key_len = strlen(key); // Length of key string
  int32_t key_int = 0;       // integer value after conversion
  for (int i = 0; i < key_len; i++) {
    key_int = abs((1 + key_int) * (int32_t)key[i]);
  }
  *encrypted = input ^ key_int;
}

void set_key(char *key) {
  int32_t otp = 0; // encrypted output using s/n and key_int
  int32_t sn = 0;  // the serial number
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);

  // retrieve SN
  strcpy(nvs_name, "SerialNumber");
  err = nvs_get_i32(my_handle, nvs_name, &sn);
  switch (err) {
  case ESP_OK:
    encrypt_one_time_pad(sn, key, &otp); // get the one time pad
    if (otp > 0) {
      err = nvs_set_i32(my_handle, "OneTimePad", otp);
    } // write the OTP to NVS
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "OTP written to NVS.");
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }
    break;
		case ESP_ERR_NVS_NOT_FOUND:
    if (debug) {
      ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
    }
    break;
  default:
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
    }
  }

  nvs_close(my_handle);
  free(nvs_name);
  return;
}

void set_lock(char *key) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  int32_t stored_otp = 0;
  int32_t sn = 0;
  int32_t otp = 0;

  // get the otp (one time pad)
  strcpy(nvs_name, "OneTimePad");
  err = nvs_get_i32(my_handle, nvs_name, &stored_otp);
  // ESP_LOGI(NVS_TAG, "Stored OTP: %d", stored_otp);
  if (err == ESP_OK) {
    // get the otp (one time pad)
    strcpy(nvs_name, "SerialNumber");
    err = nvs_get_i32(my_handle, nvs_name, &sn);
    // ESP_LOGI(NVS_TAG, "Stored OTP: %d", stored_otp);
    if (err == ESP_OK) {
      // ESP_LOGI(NVS_TAG, "SerialNumber: %d", sn);
      encrypt_one_time_pad(sn, key, &otp);
      if (otp == stored_otp) {
        lock = !lock;
        if (debug) {
          ESP_LOGI(dev_name, "Lock status: %d", lock);
        }
        err = nvs_set_i32(my_handle, "LockStatus", lock);
        if (err == ESP_OK) {
          if (debug) {
            ESP_LOGI(dev_name, "Lock status saved.");
          }
        }
      } else {
        if (debug) {
          ESP_LOGW(dev_name, "Invalid key.");
        }
      }
    }
  } else {
    if (debug) {
      ESP_LOGW(dev_name, "Lock not configured.");
    }
  }

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  return;
}

/* =========================================== */
/* ============= I2C FUNCTIONS =============== */
/* =========================================== */
static esp_err_t i2c_master_init(void) {
  int i2c_master_port = I2C_MASTER_NUM;
  i2c_config_t conf;
  conf.mode = I2C_MODE_MASTER;
  conf.sda_io_num = I2C_MASTER_SDA_IO;
  conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
  conf.scl_io_num = I2C_MASTER_SCL_IO;
  conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
  conf.master.clk_speed = I2C_MASTER_FREQ_HZ;
  conf.clk_flags = 0;
  i2c_param_config(i2c_master_port, &conf);
  return i2c_driver_install(i2c_master_port, conf.mode,
                            I2C_MASTER_RX_BUF_DISABLE,
                            I2C_MASTER_TX_BUF_DISABLE, 0);
}

static esp_err_t i2c_dsp_param_write(i2c_port_t i2c_num, uint16_t subaddr,
                                     int value) {
  uint8_t subaddr_h = (uint8_t)(subaddr >> 8);     // first 8 bits
  uint8_t subaddr_l = (uint8_t)(subaddr & 0x00FF); // last 8 bits
  // ESP_LOGI(I2C_TAG, "Input value: %d", value);

  uint8_t data[4];
  data[0] = (uint8_t)(value >> 24);
  data[1] = (uint8_t)((value & 0x00FF0000) >> 16);
  data[2] = (uint8_t)((value & 0x0000FF00) >> 8);
  data[3] = (uint8_t)(value & 0x000000FF);
  /* ---- spit out the bytes to the log
  for (int i=0; i<sizeof(data);i++) {
          ESP_LOGI(I2C_TAG, "Data read: %d...", data[i]);
  }
  */
  i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  // 1). Load data into DSP_SLD register
  i2c_master_start(cmd);
  i2c_master_write_byte(
      cmd, I2C_ADAU1701_WRITE,
      ACK_CHECK_EN); // ADAU1701 register address (Read bit enabled)
  i2c_master_write_byte(cmd, (uint8_t)(DSP_SLD >> 8), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, (uint8_t)(DSP_SLD & 0x00FF), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN); // null value
  for (int i = 0; i < sizeof(data); i++) {
    i2c_master_write_byte(cmd, data[i], ACK_CHECK_EN);
  }
  i2c_master_stop(cmd);
  esp_err_t ret = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
  i2c_cmd_link_delete(cmd);

  // 2). Load data into DSP_SLA register
  cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(
      cmd, I2C_ADAU1701_WRITE,
      ACK_CHECK_EN); // ADAU1701 register address (Read bit enabled)
  i2c_master_write_byte(cmd, (uint8_t)(DSP_SLA >> 8), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, (uint8_t)(DSP_SLA & 0x00FF), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, subaddr_h, ACK_CHECK_EN); // sub address high
  i2c_master_write_byte(cmd, subaddr_l, ACK_CHECK_EN); // sub address low
  i2c_master_stop(cmd);
  ret = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
  i2c_cmd_link_delete(cmd);

  // 3). Update DSP_CCR register to load data
  cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(
      cmd, I2C_ADAU1701_WRITE,
      ACK_CHECK_EN); // ADAU1701 register address (Read bit enabled)
  i2c_master_write_byte(cmd, (uint8_t)(DSP_CCR >> 8), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, (uint8_t)(DSP_CCR & 0x00FF), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN); // sub address high
  if (AUDIO_SAMPLE_RATE == 96000) {
    if (DSP_OVERCLK == 0) {
      i2c_master_write_byte(
          cmd, 0x3D,
          ACK_CHECK_EN); // sub address low (3C for 48kHz, 3D for 96kHz)
    } else {
      i2c_master_write_byte(
          cmd, 0x3C,
          ACK_CHECK_EN); // sub address low (3C for 48kHz, 3D for 96kHz)
    }
  } else {
    i2c_master_write_byte(
        cmd, 0x3C,
        ACK_CHECK_EN); // sub address low (3C for 48kHz, 3D for 96kHz)
  }

  i2c_master_stop(cmd);
  ret = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
  i2c_cmd_link_delete(cmd);

  if (ret == ESP_OK) {
    if (debug) {
      ESP_LOGI(DSP_TAG, "Addr: %d Value: %d", subaddr, value);
    /* --- Display each byte for debug -------
                  ESP_LOGI(I2C_TAG, "Data[3]: 0x%02x...", data[3]);
                  ESP_LOGI(I2C_TAG, "Data[2]: 0x%02x...", data[2]);
                  ESP_LOGI(I2C_TAG, "Data[1]: 0x%02x...", data[1]);
                  ESP_LOGI(I2C_TAG, "Data[0]: 0x%02x...", data[0]);
    //----------------------------------------- */
    }
  } else {
    if (debug) {
      ESP_LOGE(DSP_TAG, "WR ERR Addr: %d Value: %d", subaddr, value);
    }
  }
  return ret;
}

static esp_err_t i2c_dsp_filter_write(i2c_port_t i2c_num, uint16_t subaddr, int *value, int size) {
  esp_err_t ret;
  i2c_cmd_handle_t cmd;
  uint8_t subaddr_h = 0;
  uint8_t subaddr_l = 0;
  uint8_t data[4];

  for (int i = 0; i < size; i++) {
    subaddr_h = (uint8_t)((subaddr + i) >> 8);     // first 8 bits
    subaddr_l = (uint8_t)((subaddr + i) & 0x00FF); // last 8 bits
    // ESP_LOGI(I2C_TAG, "Input value: %d", value);

    data[0] = (uint8_t)(value[i] >> 24);
    data[1] = (uint8_t)((value[i] & 0x00FF0000) >> 16);
    data[2] = (uint8_t)((value[i] & 0x0000FF00) >> 8);
    data[3] = (uint8_t)(value[i] & 0x000000FF);
    /* ---- spit out the bytes to the log
    for (int i=0; i<sizeof(data);i++) {
            ESP_LOGI(I2C_TAG, "Data read: %d...", data[i]);
    }
    */

    // 1). Load data into DSP_SLD register
    cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(
        cmd, I2C_ADAU1701_WRITE,
        ACK_CHECK_EN); // ADAU1701 register address (Read bit enabled)
    i2c_master_write_byte(cmd, (uint8_t)((DSP_SLD + i) >> 8), ACK_CHECK_EN);
    i2c_master_write_byte(cmd, (uint8_t)((DSP_SLD + i) & 0x00FF), ACK_CHECK_EN);
    i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN); // null value
    for (int i = 0; i < sizeof(data); i++) {
      i2c_master_write_byte(cmd, data[i], ACK_CHECK_EN);
    }
    i2c_master_stop(cmd);
    ret = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
    i2c_cmd_link_delete(cmd);

    // 2). Load data into DSP_SLA register
    cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(
        cmd, I2C_ADAU1701_WRITE,
        ACK_CHECK_EN); // ADAU1701 register address (Read bit enabled)
    i2c_master_write_byte(cmd, (uint8_t)((DSP_SLA + i) >> 8), ACK_CHECK_EN);
    i2c_master_write_byte(cmd, (uint8_t)((DSP_SLA + i) & 0x00FF), ACK_CHECK_EN);
    i2c_master_write_byte(cmd, subaddr_h, ACK_CHECK_EN); // WFR address high
    i2c_master_write_byte(cmd, subaddr_l, ACK_CHECK_EN); // WFR address low
    i2c_master_stop(cmd);
    ret = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
    i2c_cmd_link_delete(cmd);
  }

  // 3). Update DSP_CCR register to load data
  cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(
      cmd, I2C_ADAU1701_WRITE,
      ACK_CHECK_EN); // ADAU1701 register address (Read bit enabled)
  i2c_master_write_byte(cmd, (uint8_t)(DSP_CCR >> 8), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, (uint8_t)(DSP_CCR & 0x00FF), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN); 
  if (AUDIO_SAMPLE_RATE == 96000) {
    if (DSP_OVERCLK == 0) {
      i2c_master_write_byte(
          cmd, 0x3D,
          ACK_CHECK_EN); // sub address low (3C for 48kHz, 3D for 96kHz)
    } else {
      i2c_master_write_byte(
          cmd, 0x3C,
          ACK_CHECK_EN); // sub address low (3C for 48kHz, 3D for 96kHz)
    }
  } else {
    i2c_master_write_byte(
        cmd, 0x3C,
        ACK_CHECK_EN); // sub address low (3C for 48kHz, 3D for 96kHz)
  }

  i2c_master_stop(cmd);
  ret = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
  i2c_cmd_link_delete(cmd);

  if (ret == ESP_OK) {
    if (debug) {
      ESP_LOGI(DSP_TAG, "Wrote 20 bytes at starting Addr: 0x%x", (int) subaddr);
    }
  } else {
    if (debug) {
      ESP_LOGE(DSP_TAG, "WR ERR Addr: 0x%x Value: 0x%x", (int) subaddr, (int) value[0]);
    }
  }

  return ret;
}

/* ----- 
static esp_err_t i2c_dsp_xovr_write(i2c_port_t i2c_num, uint16_t subaddr, int *value, int size) {
  esp_err_t ret;
  i2c_cmd_handle_t cmd;
  uint8_t subaddr_h = 0;
  uint8_t subaddr_l = 0;
  uint8_t data[4];
  int temp[size];

  for (int i = 0; i < size; i++) {
    // rearrange the order of the coefficients for the Xover block
    if (i == 2) {
      // store A1 into this value
      temp[(i + 1)] = value[i];
    } else if (i == 3) {
      temp[(i - 1)] = value[i];
    } else {
      temp[i] = value[i];
    }
  }

  for (int i = 0; i < size; i++) {
    subaddr_h = (uint8_t)((subaddr + i) >> 8);     // first 8 bits
    subaddr_l = (uint8_t)((subaddr + i) & 0x00FF); // last 8 bits
    // ESP_LOGI(I2C_TAG, "Coeff %d: %d", i, temp[i]);

    data[0] = (uint8_t)(temp[i] >> 24);
    data[1] = (uint8_t)((temp[i] & 0x00FF0000) >> 16);
    data[2] = (uint8_t)((temp[i] & 0x0000FF00) >> 8);
    data[3] = (uint8_t)(temp[i] & 0x000000FF);
    // spit out the bytes to the log
    for (int i=0; i<sizeof(data);i++) {
            ESP_LOGI(I2C_TAG, "Data read: %d...", data[i]);
    }
    
    // 1). Load data into DSP_SLD register
    cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(
        cmd, I2C_ADAU1701_WRITE,
        ACK_CHECK_EN); // ADAU1701 register address (Read bit enabled)
    i2c_master_write_byte(cmd, (uint8_t)((DSP_SLD + i) >> 8), ACK_CHECK_EN);
    i2c_master_write_byte(cmd, (uint8_t)((DSP_SLD + i) & 0x00FF), ACK_CHECK_EN);
    i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN); // null value
    for (int i = 0; i < sizeof(data); i++) {
      i2c_master_write_byte(cmd, data[i], ACK_CHECK_EN);
    }
    i2c_master_stop(cmd);
    ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
    i2c_cmd_link_delete(cmd);

    // 2). Load data into DSP_SLA register
    cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(
        cmd, I2C_ADAU1701_WRITE,
        ACK_CHECK_EN); // ADAU1701 register address (Read bit enabled)
    i2c_master_write_byte(cmd, (uint8_t)((DSP_SLA + i) >> 8), ACK_CHECK_EN);
    i2c_master_write_byte(cmd, (uint8_t)((DSP_SLA + i) & 0x00FF), ACK_CHECK_EN);
    i2c_master_write_byte(cmd, subaddr_h, ACK_CHECK_EN); // WFR address high
    i2c_master_write_byte(cmd, subaddr_l, ACK_CHECK_EN); // WFR address low
    i2c_master_stop(cmd);
    ret = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
    i2c_cmd_link_delete(cmd);
  }

  // 3). Update DSP_CCR register to load data
  cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(
      cmd, I2C_ADAU1701_WRITE,
      ACK_CHECK_EN); // ADAU1701 register address (Read bit enabled)
  i2c_master_write_byte(cmd, (uint8_t)(DSP_CCR >> 8), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, (uint8_t)(DSP_CCR & 0x00FF), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN); // sub address high
  if (AUDIO_SAMPLE_RATE == 96000) {
    if (DSP_OVERCLK == 0) {
      i2c_master_write_byte(
          cmd, 0x3D,
          ACK_CHECK_EN); // sub address low (3C for 48kHz, 3D for 96kHz)
    } else {
      i2c_master_write_byte(
          cmd, 0x3C,
          ACK_CHECK_EN); // sub address low (3C for 48kHz, 3D for 96kHz)
    }
  } else {
    i2c_master_write_byte(
        cmd, 0x3C,
        ACK_CHECK_EN); // sub address low (3C for 48kHz, 3D for 96kHz)
  }

  i2c_master_stop(cmd);
  ret = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
  i2c_cmd_link_delete(cmd);

  if (ret == ESP_OK) {
    // ESP_LOGI(DSP_TAG, "Addr: %d Value: %d", subaddr, value);
    if (debug) {
      // ESP_LOGI(DSP_TAG, "Wrote 20 bytes at starting Addr: %d", subaddr);
    }
    // Uncomment for Debug Info ---
    ESP_LOGI(I2C_TAG, "Data[3]: 0x%02x...", data[3]);
    ESP_LOGI(I2C_TAG, "Data[2]: 0x%02x...", data[2]);
    ESP_LOGI(I2C_TAG, "Data[1]: 0x%02x...", data[1]);
    ESP_LOGI(I2C_TAG, "Data[0]: 0x%02x...", data[0]);
    
  } else {
    if (debug) {
      ESP_LOGE(DSP_TAG, "WR ERR Addr: %d Value: %d", subaddr, value[0]);
    }
  }
  return ret;
}
*/

static esp_err_t i2c_eeprom_write(i2c_port_t i2c_num, char *buff, int buff_size) {
  // buff: pointer to array containing the program data
  int b = 0; // byte count per page
  i2c_cmd_handle_t cmd;
  esp_err_t ret = 0;

  for (int i = 0; i < buff_size; i++) {
    if (b == 0) {
      // ESP_LOGI(I2C_TAG, "EEPROM: Setting up new page of %d bytes.",
      // (buff_size - 2));
      uint8_t subaddr_h = (uint8_t)buff[0]; // first 8 bits
      uint8_t subaddr_l = (uint8_t)buff[1]; // last 8 bits

      // 1) First time through the buffer, so lets write start a write to the
      // EEPROM
      cmd = i2c_cmd_link_create();
      i2c_master_start(cmd);
      i2c_master_write_byte(
          cmd, I2C_EEPROM_WRITE,
          ACK_CHECK_EN); // ADAU1701 register address (Read bit enabled)
      i2c_master_write_byte(cmd, (uint8_t)subaddr_h, ACK_CHECK_EN);
      i2c_master_write_byte(cmd, (uint8_t)subaddr_l, ACK_CHECK_EN);
      b++;
    } else if (b == 1) {
      b++; // just increment and move on since this byte is already accounted
           // for where b == 0
    } else if ((b > 1) && (b < 33)) {
      // 2) Write the WFRsequent byte for this page
      // ESP_LOGI(I2C_TAG, "EEPROM - Adding byte (0x%02x)", buff[i]);
      i2c_master_write_byte(cmd, (uint8_t)buff[i], ACK_CHECK_EN);
      b++;
    } else if (b == 33) {
      i2c_master_write_byte(cmd, (uint8_t)buff[i], ACK_CHECK_EN); // 34th byte
      // ESP_LOGI(I2C_TAG, "EEPROM: Finishing page...");
      //  3) 32 bytes have been transmitted, so let's start another page
      i2c_master_stop(cmd);
      ret = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
      i2c_cmd_link_delete(cmd);
      b = 0; // reset the byte counter
    } else {
      ret = 0;
    }
  }

  if (ret == ESP_OK) {
    if (debug) {
      ESP_LOGI(I2C_TAG, "EEPROM: Write successful...");
    }
  } else {
    if (debug) {
      ESP_LOGE(I2C_TAG, "Error writing to EEPROM...");
    }
  }

  return ret;
}

int i2c_tcal_write(i2c_port_t i2c_num, uint8_t reg, uint8_t data) {
	i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  esp_err_t err = 0;

	// write command byte to select the register
	i2c_master_start(cmd);
	i2c_master_write_byte(cmd, I2C_TCAL6408_WRITE, ACK_CHECK_EN);
	i2c_master_write_byte(cmd, reg, ACK_CHECK_EN);
	i2c_master_write_byte(cmd, data, ACK_CHECK_EN);
	i2c_master_stop(cmd);

  err = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
  i2c_cmd_link_delete(cmd);

	return (err == ESP_OK) ? 0 : -(int)err;
}

int i2c_tcal_read(i2c_port_t i2c_num, uint8_t reg) {
	i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  esp_err_t err = 0;
	uint8_t data = 0;

	// write command byte to select the register
	i2c_master_start(cmd);
	i2c_master_write_byte(cmd, I2C_TCAL6408_WRITE, ACK_CHECK_EN);
	i2c_master_write_byte(cmd, reg, ACK_CHECK_EN);
	
	// repeat start, then read 1 byte
	i2c_master_start(cmd);
	i2c_master_write_byte(cmd, I2C_TCAL6408_READ, ACK_CHECK_EN);
	i2c_master_read_byte(cmd, &data, NACK_VAL);
	i2c_master_stop(cmd);

  err = i2c_master_cmd_begin(i2c_num, cmd, 20 / portTICK_RATE_MS);
  i2c_cmd_link_delete(cmd);

	if (err != ESP_OK) {
		return -(int)err;
	}

	return (int) data;
}

/* =========================================== */
/* ========= FILTER COEFF FUNCTIONS ========== */
/* =========================================== */
int fixtoint(double input) {
  // convert AD 5.23 fixed value to 28-bit signed integer value
  int convert = 0;
  convert = (input * pow(2, 23));
  return convert;
}

void firstord_lpf(int *coeff, double f0, double gain) {
	double x = exp(-2*pi*(f0/AUDIO_SAMPLE_RATE));
	double Ag = pow(10, (gain/20));

	coeff[0] = fixtoint((double) Ag*(1-x));
	coeff[1] = fixtoint((double) 0);
	coeff[2] = fixtoint((double) 0);
	coeff[3] = fixtoint((double) x);
	coeff[4] = fixtoint((double) 0);
}

void butter12_hpf(int *coeff, double f0, double gain) {
  double w = (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double alpha = sn * sqrt(2) / 2; // 1/sqrt(2) is Q of 0.7071106781187
  double a0 = 1 + alpha;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double)(1 + cs) * (Ag / (2 * a0))); // B0
  coeff[1] = fixtoint((double)-(1 + cs) * Ag / a0);        // B1
  coeff[2] = fixtoint((double)(1 + cs) * (Ag / (2 * a0))); // B2
  coeff[3] = fixtoint((double)(2 / a0) * cs);              // A1
  coeff[4] = fixtoint((double)-(1 - alpha) / a0);          // A2
}

void butter12_lpf(int *coeff, double f0, double gain) {
  double w = (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double alpha = sn * sqrt(2) / 2; // 1/sqrt(2) is Q of 0.7071106781187
  double a0 = 1 + alpha;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double)(1 - cs) * (Ag / (2 * a0))); // B0
  coeff[1] = fixtoint((double)(1 - cs) * Ag / a0);         // B1
  coeff[2] = fixtoint((double)(1 - cs) * (Ag / (2 * a0))); // B2
  coeff[3] = fixtoint((double)(2 / a0) * cs);              // A1
  coeff[4] = fixtoint((double)-(1 - alpha) / a0);          // A2
}

void linkwitz12_hpf(int *coeff, double f0, double gain) {
  // Linkwitz-Riley – 12 dB/oct = 2 cascaded 1st order butterworths (2 biquads)
  double w = (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double a0 = sn + cs + 1;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double)Ag * (1 + cs) / a0);  // B0
  coeff[1] = fixtoint((double)-Ag * (1 + cs) / a0); // B1
  coeff[2] = fixtoint((double)-(sn - cs - 1) / a0); // A1
  coeff[3] = fixtoint((double)Ag * (1 + cs) / a0);  // B0
  coeff[4] = fixtoint((double)-Ag * (1 + cs) / a0); // B1
  coeff[5] = fixtoint((double)-(sn - cs - 1) / a0); // A1
}

void linkwitz12_lpf(int *coeff, double f0, double gain) {
  // Linkwitz-Riley – 12 dB/oct = 2 cascaded 1st order butterworths (2 biquads)
  double w = (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double a0 = sn + cs + 1;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double)Ag * sn / a0);       // B0
  coeff[1] = fixtoint((double)Ag * sn / a0);       // B1
  coeff[2] = fixtoint((double)(sn - cs - 1) / a0); // A1
  coeff[3] = fixtoint((double)Ag * sn / a0);       // B0
  coeff[4] = fixtoint((double)Ag * sn / a0);       // B1
  coeff[5] = fixtoint((double)(sn - cs - 1) / a0); // A1
}

void linkwitz24_hpf(int *coeff, double f0, double gain) {
  // Linkwitz-Riley – 24 dB/oct = 2 cascaded 2nd order butterworths (2 biquads)
  double w = (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double alpha = sn * sqrt(2) / 2; // 1/sqrt(2) is Q of 0.7071106781187
  double a0 = 1 + alpha;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double)(1 + cs) * Ag / (2 * a0));   // B0
  coeff[1] = fixtoint((double)-(1 + cs) * Ag / a0);        // B1
  coeff[2] = fixtoint((double)(2 * cs) / a0);              // A1
  coeff[3] = fixtoint((double)(1 + cs) * (Ag / (2 * a0))); // B2
  coeff[4] = fixtoint((double)-(1 - alpha) / a0);          // A2
}

void linkwitz24_lpf(int *coeff, double f0, double gain) {
  // Linkwitz-Riley – 24 dB/oct = 2 cascaded 2nd order butterworths (2 biquads)
  double w = (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double alpha = sn * sqrt(2) / 2; // 1/sqrt(2) is Q of 0.7071106781187
  double a0 = 1 + alpha;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double)(1 - cs) * (Ag / (2 * a0))); // B0
  coeff[1] = fixtoint((double)(1 - cs) * Ag / a0);         // B1
  coeff[2] = fixtoint((double)(2 / a0) * cs);              // A1
  coeff[3] = fixtoint((double)(1 - cs) * (Ag / (2 * a0))); // B2
  coeff[4] = fixtoint((double)-(1 - alpha) / a0);          // A2
}

void peak_eq(int *coeff, double f0, double q, double gain, double boost) {
  // intermediate value calculation
  double Ax = pow(10, (boost / 40));
  double w = (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double alpha = sn / (2 * q);
  double a0 = 1 + (alpha / Ax);
  double Ag = pow(10, (gain / 20)) / a0;

  // ---- Calculate the coefficients (parametric EQ) ---- //
  if (Ax != 1) {
    coeff[0] = fixtoint((double)(1 + (alpha * Ax)) * Ag);  // B0
    coeff[1] = fixtoint((double)-(2 * cs) * Ag);           // B1
    coeff[2] = fixtoint((double)(1 - (alpha * Ax)) * Ag);  // B2
    coeff[3] = fixtoint((double)(2 * cs) / a0);            // A1
    coeff[4] = fixtoint((double)-(1 - (alpha / Ax)) / a0); // A2
  } else {
    coeff[0] = fixtoint((double)1);
    coeff[1] = fixtoint((double)0);
    coeff[2] = fixtoint((double)0);
    coeff[3] = fixtoint((double)0);
    coeff[4] = fixtoint((double)0);
  }
}

void low_shelf(int *coeff, double f0, double slope, double gain, double boost) {
  double Ax = pow(10, (boost / 40));
  double w = (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
	double alpha = (sn/2) * sqrtf((1/Ax + Ax) * (1/slope-1) + 2);
	double a0 = (Ax + 1) + cs * (Ax - 1) + 2 * alpha * sqrtf(Ax);
	double Ag = pow(10, (gain/20)) / a0;
	double beta = sn * sqrtf((Ax*Ax + 1) * (1/slope - 1) + 2*Ax);

  // ---- Calculate the coefficients (parametric EQ) ---- //
  if (Ax != 1) {
    coeff[0] = fixtoint((double)(Ax * ((Ax + 1) - cs*(Ax - 1) + beta)) * Ag); // B0
    coeff[1] = fixtoint((double) 2 * Ax * ((Ax - 1) - cs*(Ax + 1)) * Ag);			// B1
    coeff[2] = fixtoint((double) Ax * ((Ax + 1) - cs*(Ax - 1) - beta) * Ag);  // B2
    coeff[3] = fixtoint((double)-2 * ((Ax - 1) + cs*(Ax + 1)) / a0);				  // A1
    coeff[4] = fixtoint((double)(Ax + 1 + cs*(Ax - 1) - beta) / a0);					// A2
  } else {
    coeff[0] = fixtoint((double)1);
    coeff[1] = fixtoint((double)0);
    coeff[2] = fixtoint((double)0);
    coeff[3] = fixtoint((double)0);
    coeff[4] = fixtoint((double)0);
  }
}

void high_shelf(int *coeff, double f0, double slope, double gain, double boost) {
  double Ax = pow(10, (boost / 40));
  double w = (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
	double beta = sn * sqrtf((Ax*Ax + 1) * (1/slope - 1) + 2*Ax);
	double a0 = (Ax + 1) + cs*(1 - Ax) + beta;
	double Ag = pow(10, (gain/20)) / a0;

  // ---- Calculate the coefficients (parametric EQ) ---- //
  if (Ax != 1) {
    coeff[0] = fixtoint((double)(Ax * ((Ax + 1) + cs*(Ax - 1) + beta)) * Ag); // B0
    coeff[1] = fixtoint((double)-2 * Ax * ((Ax - 1) + cs*(Ax + 1)) * Ag);			// B1
    coeff[2] = fixtoint((double) Ax * ((Ax + 1) + cs*(Ax - 1) - beta) * Ag);  // B2
    coeff[3] = fixtoint((double) 2 * ((Ax - 1) - cs*(Ax + 1)) / a0);				  // A1
    coeff[4] = fixtoint((double)(Ax + 1 + cs*(1 - Ax) - beta) / a0);					// A2
  } else {
    coeff[0] = (double)1;
    coeff[1] = (double)0;
    coeff[2] = (double)0;
    coeff[3] = (double)0;
    coeff[4] = (double)0;
  }
}

void allpass(int *coeff, double f0, double q, double gain) {
	double Ag = pow(10, (gain/20));
	double w = 2 * pi * f0 / AUDIO_SAMPLE_RATE;
	double s = sin(w);
	double c = cos(w);
	double alpha = s / (2 * q);

	double norm = 1 + alpha;

	coeff[0] = fixtoint((double) Ag * (1 - alpha) / norm);	// B0
	coeff[1] = fixtoint((double) Ag * (-2 * c) / norm);			// B1
	coeff[2] = fixtoint((double) Ag * (1 + alpha) / norm);	// B2
	coeff[3] = fixtoint((double) 2 * c /norm);							// A1
	coeff[4] = fixtoint((double) -(1 - alpha) / norm);			// A2
}

void unity_gain_bypass(int *coeff) {
  coeff[0] = fixtoint((double)1); // B0
  coeff[1] = fixtoint((double)0); // B1
  coeff[2] = fixtoint((double)0); // B2
  coeff[3] = fixtoint((double)0); // A1
  coeff[4] = fixtoint((double)0); // A2
}

/* =========================================== */
/* ============= DSP FUNCTIONS =============== */
/* =========================================== */
void set_dsp_info(char *param, int32_t value) {
  char *nvs_name = malloc(128);
  nvs_handle_t my_handle;
  esp_err_t err = 0;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);

  strcpy(nvs_name, param);
  err = nvs_set_i32(my_handle, nvs_name, value);
  if (err != ESP_OK) {
    ESP_LOGE(NVS_TAG, "Write failed!");
  } else {
    ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, value);
  }

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    ESP_LOGE(NVS_TAG, "Commit Failed!");
  } else {
    ESP_LOGI(NVS_TAG, "Commit complete.");
  }

  nvs_close(my_handle);
  free(nvs_name);
  return;
}

/* ---- Limiter LED functions ---- */
void set_limiter_led_delay(int delay) {
  char *nvs_name = malloc(128);
  nvs_handle_t my_handle;
  esp_err_t err = 0;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);

  strcpy(nvs_name, "LimiterDelay");
  err = nvs_set_i32(my_handle, nvs_name, delay);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, delay);
    }
    limiter_led_delay = delay; // Set the global var for limiter delay time
  }

  if (debug) {
    ESP_LOGI(DSP_TAG, "Updating limiter delay time (%d ms) on DSP.", delay);
  }

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Commit complete.");
    }
  }

  nvs_close(my_handle);
  free(nvs_name);
  return;
}

void set_limiter_led_mode(int mode) {
  char *nvs_name = malloc(128);
  nvs_handle_t my_handle;
  esp_err_t err = 0;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);

  strcpy(nvs_name, "LimiterMode");
  err = nvs_set_i32(my_handle, nvs_name, mode);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, mode);
    }
    limiter_led_mode = mode; // Set the global var for limiter LED mode
  }

  if (debug) {
    ESP_LOGI(DSP_TAG, "Updating limiter delay mode (%d) on DSP.", mode);
  }

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Commit complete.");
    }
  }

  nvs_close(my_handle);
  free(nvs_name);
  return;
}

/* ---- DSP delay functions ---- */
void set_dsp_ch_delay(int ch, int samples, int select) {
  char *nvs_name = malloc(128);
  char *voice = malloc(36);
  nvs_handle_t my_handle;
  esp_err_t err = 0;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);

	// limit channel to 0 or 1
	if (ch > 1) {
		ch = 1;
	} else if (ch < 0) {
		ch = 0;
	}

  // Select voice and load distortion characteristics
  switch (select) {
  case 0:
    strcpy(voice, "HiFi");
    break;
  case 1:
    strcpy(voice, "OldScl");
    break;
  case 2:
    strcpy(voice, "Cube");
    break;
  case 3:
    strcpy(voice, "Flat");
    break;
  default:
    sprintf(voice, "EQ%dN", select); // Extensible custom EQ settings above MEME settings 0-3
    break;
  }

	if (debug) {
		ESP_LOGI(NVS_TAG, "Voice type: %s", voice);
	}

	if (select != 3 && select != 0) {			
		sprintf(nvs_name, "%s_LFE%dDelay", voice, ch); // create string from the filter num																	//
	} else {
		//strcpy(nvs_name, "Delay");
		sprintf(nvs_name, "LFE%dDelay", ch); // create string from the filter num																	//
	}

  err = nvs_set_i32(my_handle, nvs_name, samples);
  if (samples < 1) {
    samples = 1;
  }
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, samples);
    }
  }

  if (debug) {
    ESP_LOGI(DSP_TAG, "Updating LFE%d delay by %d samples.", ch, samples);
  }

	// update the delay block based on channel specification.
	if (ch == 1) {
		i2c_dsp_param_write(1, MOD_LFE1_DELAY_DELAYAMT_ADDR, samples);
	} else {
		i2c_dsp_param_write(1, MOD_LFE0_DELAY_DELAYAMT_ADDR, samples);
	}
	
  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Commit complete.");
    }
  }
  nvs_close(my_handle);
  free(nvs_name);
	free(voice);
  return;
}

void set_dsp_gain_level(int ch, double db) {
	/* --------------------------
	 *		CHANNEL		|		MODE		|
	 * --------------------------
	 *			0				|		LFE			|
	 *			1				|		BST			|
	 *			2				|		I2S			|
	 *			3				|		LVL			|
	 * --------------------------  */
  double ratio = pow(10, (((double)db) / 20));
  int gain = floor(ratio * MAX_VOLUME);
  char *nvs_name = malloc(128);
  int multiplier = 1e3;

	switch(ch) {
		case 0:
			strcpy(nvs_name, "GainLFE");
			nvs_write(nvs_name, (int32_t)(db * multiplier));
			i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLTWO_ADDR, gain);
			lfe_ch = db;
			break;
		case 1:
			strcpy(nvs_name, "GainBST");
			nvs_write(nvs_name, (int32_t)(db * multiplier));
			i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLONE_ADDR, gain);
			boost_ch = db;
			break;
		case 2:
			strcpy(nvs_name, "GainI2S");
			nvs_write(nvs_name, (int32_t)(db * multiplier));
			i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLTHREE_ADDR, gain);
			i2s_ch = db;
			break;
		case 3:
			strcpy(nvs_name, "GainLVL");
			nvs_write(nvs_name, (int32_t)(db * multiplier));
			i2c_dsp_param_write(1, MOD_LFE_LVL_GAIN1940ALGNS2_ADDR, gain);
			xvol = db;
			break;
	}

	free(nvs_name);
  return;
}

void set_dsp_limiter(int num, int addr, double thresh, uint32_t rmstc, int decay) {
  // NVS Filter variables
  char *nvs_name = malloc(128);
  char *nvs_prefix = malloc(36);
  char *tmpstr = malloc(32);

  // calculate parameter address from filter number
  int multiplier = 1e3; // multiplier for decimal values to be written to NVS

  // Limiter parameter values
  int param[4] = {0, 0, 0, 0}; // {thresh, rmstc, decay, dcomp}

  // Write filter parameters to NVS
  strcpy(nvs_prefix, "Limiter"); // "Limiter"
  sprintf(tmpstr, "%d", num);    // create string from the filter num
  strcat(nvs_prefix, tmpstr);    // e.g. "Limiter1"

  nvs_handle_t my_handle;
  esp_err_t err = 0;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);

  for (int i = 0; i < 4; i++) {
    if (i == 0) {
      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_addr"); // starting address
      err = nvs_set_i32(my_handle, nvs_name, addr);

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int)addr);
        }
      }
    } else if (i == 1) {
      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_thresh"); // treshold
      err = nvs_set_i32(my_handle, nvs_name, (thresh * multiplier));

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name,
                   (int)(thresh * multiplier));
        }
      }
    } else if (i == 2) {
      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_rmstc"); // rmstc
      err = nvs_set_i32(my_handle, nvs_name,
                        (uint32_t)rmstc); // whole int no multiplier needed

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name,
                   (uint32_t)rmstc);
        }
      }
    } else if (i == 3) {
      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_decay"); // decay
      err = nvs_set_i32(my_handle, nvs_name, (decay * multiplier));

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name,
                   (int)(decay * multiplier));
        }
      }
    }
  }

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Commit complete.");
    }
  }
  nvs_close(my_handle);

  // ---- Calculate the coefficients (parametric EQ) ---- //
  param[0] = fixtoint((double)pow(10, thresh / (20))); // threshold
  param[1] = fixtoint((double)fabs(
      1.0 - pow(10, ((int)rmstc * 1e3) / (10 * AUDIO_SAMPLE_RATE)))); // RMS TC
  param[2] = fixtoint((double)pow(2, (-1 * decay)));                  // decay
  param[3] =
      fixtoint((double)(1.0 - pow(2, -1.0 * (23 - decay)))); // decay complement

  if (debug) {
    ESP_LOGI(NVS_TAG, "Threshold: \t %d", (int)param[0]);
    ESP_LOGI(NVS_TAG, "RMSTC: \t\t %d ", (int)param[1]);
    ESP_LOGI(NVS_TAG, "Decay: \t\t %d", (int)param[2]);
    ESP_LOGI(NVS_TAG, "Decay Comp: \t %d ", (int)param[3]);
  }

  i2c_dsp_filter_write(1, addr, param, 4);

  free(nvs_name);
  free(nvs_prefix);
  free(tmpstr);
  return;
}

// Writes BST filter settings to memory (no NVS storage atm)
void write_dsp_bst_filter(double f0) {
  // BST is a 1st order filter. No exceptions
  if (debug) { ESP_LOGI(NVS_TAG, "---- write_dsp_bst_filter(f0 = %f) ---- ", (double) f0);}
	int coeff[5] = {};											
	firstord_lpf(coeff, f0, 0);
	if (debug) {
		for (int i=0; i<5; i++) {
			ESP_LOGI(NVS_TAG, "coeff[%d]: \t 0x%x", i, coeff[i]);
		}
	}
  if (debug) { ESP_LOGI(NVS_TAG, "BST Filter Addr1: \t %d", (int) MOD_BST_FILTER_ALG0_STAGE0_B0_ADDR);}
	i2c_dsp_filter_write(1, MOD_BST_FILTER_ALG0_STAGE0_B0_ADDR, coeff, 5);
  vTaskDelay(10 / portTICK_RATE_MS);
	unity_gain_bypass(coeff);
  if (debug) { ESP_LOGI(NVS_TAG, "BST Filter Addr2: \t %d", (int) MOD_BST_FILTER_ALG0_STAGE1_B0_ADDR);}
	i2c_dsp_filter_write(1, MOD_BST_FILTER_ALG0_STAGE1_B0_ADDR, coeff, 5);
}

// Writes BST filter settings to memory (no NVS storage atm)
void write_dsp_lfe_filter(int idx, double f0) {
	int offset = MOD_LFE_FILTER_ALG0_STAGE0_B0_ADDR;
	int addr = 0;
	int coeff[5] = {0,0,0,0,0};

  if (debug) { ESP_LOGI(NVS_TAG, "---- write_dsp_lfe_filter(f0 = %f) ---- ", (double) f0);}
	if (f0 == 0) {
		unity_gain_bypass(coeff);
	} else {
		butter12_lpf(coeff, f0, 0);
	}
	for (int i=1; i<=idx; i++) { 
		addr = ((i * 5) - 5) + offset;
		if (debug) { ESP_LOGI(NVS_TAG, "LFE Filter Addr%d: \t 0x%x", i, (int) addr);}
		if (debug) {
			for (int c=0; c<5; c++) {
				ESP_LOGI(NVS_TAG, "coeff[%d]: \t 0x%x", c, coeff[c]);
			}
		}
		i2c_dsp_filter_write(1, addr, coeff, 5);
		vTaskDelay(10 / portTICK_RATE_MS);
	}
  if (debug) {
    ESP_LOGI(NVS_TAG, "LFE Filter: \t %d", (int) f0);
	}
}

void write_dsp_phase_adj(int path, double f0, double q, double gain) {
  char *nvs_name = malloc(128);
	double multiplier = 1e3;
  if (debug) { ESP_LOGI(NVS_TAG, "---- write_dsp_phase_adj(f0 = %f) ---- ", (double) f0);}
	strcpy(nvs_name, "PhaseAdj_path");
	nvs_write_int8(nvs_name, (int8_t) path);
	strcpy(nvs_name, "PhaseAdj_f0");
	nvs_write(nvs_name, (int) f0);
	strcpy(nvs_name, "PhaseAdj_q");
	nvs_write(nvs_name, (int) (q * multiplier));
	strcpy(nvs_name, "PhaseAdj_gain");
	nvs_write(nvs_name, (int) (gain * multiplier));

	int coeff[5] = {};											
	allpass(coeff, f0, q, gain);				// Get the filter coefficients 
	if (debug) {
		for (int i=0; i<5; i++) {
			ESP_LOGI(NVS_TAG, "coeff[%d]: \t 0x%x", i, coeff[i]);
		}
	}

	// Set the H(t) output: 0 => Real (0 deg), 1 => Imag (+90 deg)
	if (path >= 1) { 
		path = 1;
		i2c_dsp_param_write(1, MOD_HT_SELECT_MONOSWSLEW_ADDR, (int) 1);
		if (debug) { ESP_LOGI(DSP_TAG, "H(t) IMAG Addr: \t %d", (int) MOD_HT_SELECT_MONOSWSLEW_ADDR);}
	} else { 
		path = 0; 
		if (debug) { ESP_LOGI(DSP_TAG, "H(t) REAL Addr: \t %d", (int) MOD_HT_SELECT_MONOSWSLEW_ADDR);}
		i2c_dsp_param_write(1, MOD_HT_SELECT_MONOSWSLEW_ADDR, (int) 0);
	}

	// Write the filter coefficients to memory
  if (debug) { ESP_LOGI(DSP_TAG, "ALLPASS Filter Addr1: \t %d", (int) MOD_H0_FILTER_ALG0_STAGE0_B0_ADDR);}
	i2c_dsp_filter_write(1, MOD_H0_FILTER_ALG0_STAGE0_B0_ADDR, coeff, 5);
  vTaskDelay(10 / portTICK_RATE_MS);
	free(nvs_name);
}

void load_dsp_phase_adj() {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  double multiplier = 1e3;

	int8_t path = 0;
  int32_t f0 = 0;
  int32_t q = 0;
  int32_t gain = 0;

	// ---- Load Phase Adj Parameters ---- //
	strcpy(nvs_name, "PhaseAdj_path");
	err = nvs_get_i8(my_handle, nvs_name, &path);
	switch (err) {
	case ESP_OK:
		break;
	case ESP_ERR_NVS_NOT_FOUND:
		if (debug) {
			ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
		}
		nvs_write_int8(nvs_name, path);	// default to 0
		break;
	default:
		if (debug) {
			ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
		}
	}

	strcpy(nvs_name, "PhaseAdj_f0");
	err = nvs_get_i32(my_handle, nvs_name, &f0);
	switch (err) {
	case ESP_OK:
		break;
	case ESP_ERR_NVS_NOT_FOUND:
		if (debug) {
			ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
		}
		f0 = 1000;
		nvs_write(nvs_name, (int32_t) f0);
		break;
	default:
		if (debug) {
			ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
		}
	}

	strcpy(nvs_name, "PhaseAdj_q"); 
	err = nvs_get_i32(my_handle, nvs_name, &q);
	switch (err) {
	case ESP_OK:
		break;
	case ESP_ERR_NVS_NOT_FOUND:
		if (debug) {
			ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
		}
		q = 707;
		nvs_write(nvs_name, (int32_t) q);
		break;
	default:
		if (debug) {
			ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
		}
	}

	strcpy(nvs_name, "PhaseAdj_gain"); 
	err = nvs_get_i32(my_handle, nvs_name, &gain);
	switch (err) {
	case ESP_OK:
		if (debug) {
			ESP_LOGI(
				DSP_TAG,
				"PhaseAdj: Path: %d \t  f0: %d Hz\t Q: %.3f\t Gain: %0.3f dB",
				path, f0, (double)(q / multiplier), (double)(gain / multiplier));
		}
		break;
	case ESP_ERR_NVS_NOT_FOUND:
		if (debug) {
			ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
		}
		gain = 0;
		nvs_write(nvs_name, (int32_t) gain);
		break;
	default:
		if (debug) {
			ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
		}
	}

	write_dsp_phase_adj((int) path, (double) f0, (double) (q / multiplier), (double) gain);
	free(nvs_name);
}

void print_dsp_phase_adj() {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  double multiplier = 1e3;

  int32_t f0 = 1000;
  int32_t q = 1000;
  int32_t gain = 0;
  int8_t path = 0;
	
	strcpy(nvs_name, "PhaseAdj_path");
	err = nvs_get_i8(my_handle, nvs_name, &path);
	switch (err) {
	case ESP_OK:
		if (debug) {
			ESP_LOGI(DSP_TAG,"PhaseAdj_Path: %d", path);	
    }
		break;
	case ESP_ERR_NVS_NOT_FOUND:
		if (debug) {
			ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
		}
		break;
	default:
		if (debug) {
			ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
		}
	}

	strcpy(nvs_name, "PhaseAdj_f0");
	err = nvs_get_i32(my_handle, nvs_name, &f0);
	switch (err) {
	case ESP_OK:
		if (debug) {
			ESP_LOGI(DSP_TAG,"PhaseAdj_f0: %d", f0);	
    }
		break;
	case ESP_ERR_NVS_NOT_FOUND:
		if (debug) {
			ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
		}
		break;
	default:
		if (debug) {
			ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
		}
	}

	strcpy(nvs_name, "PhaseAdj_q"); 
	err = nvs_get_i32(my_handle, nvs_name, &q);
	switch (err) {
	case ESP_OK:
		if (debug) {
			ESP_LOGI(DSP_TAG,"PhaseAdj_Q: %.3f", (q / multiplier) );	
    }
		break;
	case ESP_ERR_NVS_NOT_FOUND:
		if (debug) {
			ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
		}
		break;
	default:
		if (debug) {
			ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
		}
	}

	strcpy(nvs_name, "PhaseAdj_gain"); 
	err = nvs_get_i32(my_handle, nvs_name, &gain);
	switch (err) {
	case ESP_OK:
		if (debug) {
			//ESP_LOGI(DSP_TAG, "PhaseAdj: Path: %d \t  f0: %d Hz\t Q: %.3f\t Gain: %0.3f dB", path, f0, (double)(q / multiplier), (double)(gain / multiplier));
			ESP_LOGI(DSP_TAG,"PhaseAdj_Gain: %.3f", (gain / multiplier) );	
    }
		break;
	case ESP_ERR_NVS_NOT_FOUND:
		if (debug) {
			ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
		}
		break;
	default:
		if (debug) {
			ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
		}
	}

	free(nvs_name);
}

// Writes MEME filter settings to NVS
void write_dsp_meme_filter(char *voice, int num, double f0, double q,
                           double gain, double boost) {
  // NVS Filter variables
  char *nvs_name = malloc(128);
  char *nvs_prefix = malloc(36);
  char *tmpstr = malloc(32);

  // calculate parameter address from filter number
  int multiplier = 1e3; // multiplier for decimal values to be written to NVS

  if ((num > 0) && (num <= DSP_MEME_FILTERS)) {
    nvs_handle_t my_handle;
    esp_err_t err = 0;
    err = nvs_open("storage", NVS_READWRITE, &my_handle);
    strcpy(nvs_prefix, voice);  // Mode names: HiFi, Flat, OldScl, Cube
    sprintf(tmpstr, "%d", num); // create string from the filter num
    strcat(nvs_prefix, tmpstr); // e.g. "TweakEQ1"

    for (int i = 0; i < 4; i++) {
      // Write filter parameters to NVS

      if (i == 0) {
        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_f0"); // frequency
        err = nvs_set_i32(my_handle, nvs_name, f0);

        if (err != ESP_OK) {
          if (debug) {
            ESP_LOGE(NVS_TAG, "Write failed!");
          }
        } else {
          if (debug) {
            ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int)f0);
          }
        }
      } else if (i == 1) {
        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_q"); // Q
        err = nvs_set_i32(my_handle, nvs_name, (q * multiplier));

        if (err != ESP_OK) {
          if (debug) {
            ESP_LOGE(NVS_TAG, "Write failed!");
          }
        } else {
          if (debug) {
            ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name,
                     (int)(q * multiplier));
          }
        }
      } else if (i == 2) {
        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_gain"); // gain
        err = nvs_set_i32(my_handle, nvs_name, (gain * multiplier));

        if (err != ESP_OK) {
          if (debug) {
            ESP_LOGE(NVS_TAG, "Write failed!");
          }
        } else {
          if (debug) {
            ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name,
                     (int)(gain * multiplier));
          }
        }
      } else if (i == 3) {
        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_boost"); // boost
        err = nvs_set_i32(my_handle, nvs_name, (boost * multiplier));

        if (err != ESP_OK) {
          if (debug) {
            ESP_LOGE(NVS_TAG, "Write failed!");
          }
        } else {
          if (debug) {
            ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name,
                     (int)(boost * multiplier));
          }
        }
      }
    }

    err = nvs_commit(my_handle);
    if (err != ESP_OK) {
      if (debug) {
        ESP_LOGE(NVS_TAG, "Commit Failed!");
      }
    } else {
      if (debug) {
        ESP_LOGI(NVS_TAG, "Commit complete.");
      }
    }
    nvs_close(my_handle);

  } else {
    // tcp_transmit(sock, "Filter number not allowed.");
    ESP_LOGI(DSP_TAG, "Filter number not allowed.");
  }

  free(nvs_name);
  free(nvs_prefix);
  free(tmpstr);
  return;
}

void dsp_mute(led_mode_t mode) {
  gpio_set_level(GPIO_OUTPUT_MUTE, 0); // Pull the amplifier MUTE line LOW (active low)
  vTaskDelay(10 / portTICK_RATE_MS);
  //led_ctl(mode);							 // use LED ctl to put it in MUTE mode
  i2c_dsp_param_write(1, MOD_BST_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_LOW); // Mute the BST output in the DSP
  i2c_dsp_param_write(1, MOD_LFE_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_LOW); // Mute the LFE output in the DSP
}

void dsp_unmute() {
  gpio_set_level(GPIO_OUTPUT_MUTE, 1); // Pull the MUTE line HIGH
  led_ctl(LED_MODE_GREEN);
	if (bst_en > 0) {
		i2c_dsp_param_write(1, MOD_BST_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_HIGH); // un-Mute the HF output in the DSP
	}
	if (lfe_en > 0) {
	  i2c_dsp_param_write(1, MOD_LFE_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_HIGH); // un-Mute the WFR output in the DSP
	}																																					
}

void dsp_load_prog(char *buff, int size) {
  int b = size;       // byte index counter for eeprom_write_buffer
  int i = 0;          // local index counter for temp_buffer
  int page_size = 32; // static for page size. add 2 for WFR address bytes
  int memaddr = 0;    // starting memory address
  char temp_buffer[34] = {}; // temporary buffer to grab 34 bytes at out a time

  dsp_mute(LED_MODE_PARTY);
	led_ctl(LED_MODE_PARTY);
  gpio_set_level(GPIO_OUTPUT_RST, 0);
  while (b > 0) {
    if (debug) {
      ESP_LOGW(I2C_TAG, "Bytes in buffer: %d", b);
			if (dsp_status > 0) { print_log_buffer(); }
    }
    for (i = 0; i < (page_size + 2); i++) {
      if (i < 1) {
        temp_buffer[0] = (char)(memaddr >> 8);     // first 8 bits
        temp_buffer[1] = (char)(memaddr & 0x00FF); // last 8 bits
      } else if (i >= 2) {
        temp_buffer[i] = buff[(size - b)];
        b--;
      }
    }

    // temp buffer is full, so let's write this page to the EEPROM
    if (debug) {
      ESP_LOGW(I2C_TAG, "Write into address: %d %d", temp_buffer[0], temp_buffer[1]);
			if (dsp_status > 0) { print_log_buffer(); }
    }
    memaddr = memaddr + 32;
    i2c_eeprom_write(1, temp_buffer, (page_size + 2));
    vTaskDelay(200 / portTICK_RATE_MS);
  }

  if ((i > 0) && (i < (page_size + 2))) {
    // no more bytes left in the program, so zero pad the last page
    if (debug) {
      ESP_LOGW(I2C_TAG, "Zero padding write");
			if (dsp_status > 0) { print_log_buffer(); }
    }
    while (i < (page_size + 2)) {
      temp_buffer[i] = 0;
      i++;
    }

    i2c_eeprom_write(1, temp_buffer, (page_size + 2));
  }

  // ---- Update the program version in NVS ---- //
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  int32_t prog_ver = DSP_PROG_VER;

  strcpy(nvs_name, "ProgVer");
  err = nvs_set_i32(my_handle, nvs_name, (int32_t)prog_ver);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
			if (dsp_status > 0) { print_log_buffer(); }
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, prog_ver);
			if (dsp_status > 0) { print_log_buffer(); }
    }
  }

  strcpy(nvs_name, "Firmware");
  err = nvs_set_i32(my_handle, nvs_name, (int32_t)prog_ver);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, prog_ver);
    }
  }

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Commit complete.");
    }
  }
  nvs_close(my_handle);
  if (dsp_status > 0) { print_log_buffer(); }
  vTaskDelay(1000 / portTICK_RATE_MS);
  gpio_set_level(GPIO_OUTPUT_RST, 1);
  vTaskDelay(2000 / portTICK_RATE_MS);
  //dsp_unmute();
	//led_ctl(LED_MODE_GREEN);
  free(nvs_name);
  return;
}

void print_dsp_filters(int select) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  char *nvs_prefix = malloc(36);
  char *tmpstr = malloc(36);
  double multiplier = 1e3;

  int32_t f0 = 1000;
  int32_t q = 1000;
  int32_t gain = 0;
  int32_t boost = 0;

  // ---- Load EQ Parameters ---- //
  if ((select > -1) && (select < 14)) {
    for (int i = 1; i <= DSP_MEME_FILTERS; i++) {
      // Load TweakEQ parameters if available
      switch (select) {
      case 0:
        strcpy(nvs_prefix, "HiFi");
        break;
      }

      sprintf(tmpstr, "%d", i);
      strcat(nvs_prefix, tmpstr); // Should be something like "TweakEQ1" here

      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_f0"); // start with the frequency
      err = nvs_get_i32(my_handle, nvs_name, &f0);
      switch (err) {
      case ESP_OK:
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
        break;
      default:
        if (debug) {
          ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
      }

      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_q"); // start with the frequency
      err = nvs_get_i32(my_handle, nvs_name, &q);
      switch (err) {
      case ESP_OK:
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
        break;
      default:
        if (debug) {
          ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
      }

      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_gain"); // start with the frequency
      err = nvs_get_i32(my_handle, nvs_name, &gain);
      switch (err) {
      case ESP_OK:
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
        break;
      default:
        if (debug) {
          ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
      }

      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_boost"); // start with the frequency
      err = nvs_get_i32(my_handle, nvs_name, &boost);
      switch (err) {
      case ESP_OK:
        if (debug) {
          ESP_LOGI(
              UART_TAG,
              "%s:   \t  %d Hz \t Q: %.3f \t Gain: %0.3f dB\t Boost: %.3f dB",
              nvs_prefix, f0, (double)(q / multiplier),
              (double)(gain / multiplier), (double)(boost / multiplier));
        }
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
        break;
      default:
        if (debug) {
          ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
      }
    }
  } else {
    ESP_LOGE(UART_TAG, "Invalid EQ selection.");
  }

  free(nvs_name);
  free(nvs_prefix);
  free(tmpstr);
  return;
}

void print_dsp_limiter(int select) {
  // NVS Filter variables
  char *nvs_name = malloc(128);
  char *nvs_prefix = malloc(36);
  char *tmpstr = malloc(32);

  // calculate parameter address from filter number
  int multiplier = 1e3; // multiplier for decimal values to be written to NVS

  // Limiter parameter values
  int32_t addr = 0;
  int32_t thresh = 0;
  int32_t rmstc = 0;
  int32_t decay = 0;

  // Write filter parameters to NVS
  strcpy(nvs_prefix, "Limiter"); // "Limiter"
  sprintf(tmpstr, "%d", select); // create string from the filter num
  strcat(nvs_prefix, tmpstr);    // e.g. "Limiter1"

  nvs_handle_t my_handle;
  esp_err_t err = 0;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);

  for (int i = 0; i < 4; i++) {
    if (i == 0) {
      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_addr"); // starting address
      err = nvs_get_i32(my_handle, nvs_name, &addr);

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (int)addr);
        }
      }
    } else if (i == 1) {
      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_thresh"); // RMS TC
      err = nvs_get_i32(my_handle, nvs_name, &thresh);

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "%s = %f", nvs_name,
                   (double)((double)thresh / (double)multiplier));
        }
      }
    } else if (i == 2) {
      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_rmstc"); // rmstc
      err = nvs_get_i32(my_handle, nvs_name, &rmstc);

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (uint32_t)(rmstc));
        }
      }
    } else if (i == 3) {
      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_decay"); // decay
      err = nvs_get_i32(my_handle, nvs_name, &decay);

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (int)(decay / multiplier));
        }
      }
    }
  }

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    // ESP_LOGI(NVS_TAG, "Commit complete.");
  }
  nvs_close(my_handle);

  free(nvs_name);
  free(nvs_prefix);
  free(tmpstr);
  return;
}

float get_dsp_gain_level(int ch) {
  float multiplier = 1e3;
	float ret = 0;

	if (ch == 0) {
		ret = (float) nvs_read_int("GainBST", NVS_TYPE_I32) / multiplier;
	} else if (ch == 1) {
		ret = (float) nvs_read_int("GainLFE", NVS_TYPE_I32) / multiplier;
	} else if (ch == 2) {
		ret = (float) nvs_read_int("GainI2S", NVS_TYPE_I32) / multiplier;
	} else {
		ret = -100;
	}

	return ret;
}

void print_dsp_gain(void) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  double multiplier = 1e3;
  int32_t gain = 0;

  // Read
  if (err != ESP_OK) {
    ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
  } else {
    // ---- Load GAIN Parameters ---- //
    strcpy(nvs_name, "GainLFE");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGW(NVS_TAG, "%s (Ch0):\t\t %.3f dB", nvs_name,
                 (double)(gain / multiplier));
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "GainBST");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGW(NVS_TAG, "%s (Ch1):\t\t %.3f dB", nvs_name,
                 (double)(gain / multiplier));
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "GainI2S");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGW(NVS_TAG, "%s (Ch2):\t\t %.3f dB", nvs_name,
                 (double)(gain / multiplier));
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "GainLVL");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGW(NVS_TAG, "%s (Ch3):\t\t %.3f dB", nvs_name,
                 (double)(gain / multiplier));
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }
  }

  free(nvs_name);
  return;
}

void print_dsp_delay(void) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  int32_t value = 0;

  // Read
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
    }
  } else {
    // ---- Load DELAY Parameters ---- //
    strcpy(nvs_name, "LFE0Delay");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "LFE Delay (Ch 0):\t %d", value);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "LFE1Delay");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "LFE Delay (Ch 1):\t %d", value);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }
  }

  nvs_close(my_handle);
  free(nvs_name);
  return;
}

int32_t get_dsp_info(int param) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  int32_t value = 0;

  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
    }
  } else {
    if (param < 6) {
      switch (param) {
      case 0:
        strcpy(nvs_name, "SerialNumber");
        break;
      case 1:
        strcpy(nvs_name, "Model");
        break;
      case 2:
        strcpy(nvs_name, "Speaker");
        break;
      case 3:
        strcpy(nvs_name, "PartNumber");
        break;
      case 4:
        strcpy(nvs_name, "ChannelCount");
        break;
      case 5:
        strcpy(nvs_name, "Firmware");
        break;
      }

      err = nvs_get_i32(my_handle, nvs_name, &value);
      switch (err) {
      case ESP_OK:
        // ESP_LOGW(NVS_TAG, "%s (0):\t %d", nvs_name, value);
        // value;
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        // if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        value = -1;
        break;
      default:
        // if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!",
        // esp_err_to_name(err)); }
        value = -1;
        break;
      }

    } else {
      value = -1;
    }
  }

  free(nvs_name);
  return value;
}

void print_dsp_info(void) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  int32_t value = 0;

  // Read
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
    }
  } else {
    // ---- Load INFO Parameters ---- //
    strcpy(nvs_name, "SerialNumber");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (0):\t %06d", nvs_name, value);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Model");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s    (1):\t %d", nvs_name, value);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Speaker");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (2):\t %d", nvs_name, value);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "PartNumber");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (3):\t %d", nvs_name, value);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "ChannelCount");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (4):\t %d", nvs_name, value);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Calibration");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (5):\t %d", nvs_name, value);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Region");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (6):\t %d", nvs_name, value);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      set_dsp_info("Region", 0);
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Firmware");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s:\t\t %d", nvs_name, value);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }
  }

  free(nvs_name);
  return;
}

void clear_dsp_filters(void) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  char *nvs_prefix = malloc(36);
  char *tmpstr = malloc(36);

  int32_t f0 = 1000;
  int32_t q = 1000; // Q = 1 * 1000 for NVS storage.
  int32_t gain = 0;
  int32_t boost = 0;

  // Read
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
    }
  } else {
    // ---- Clear EQ Parameters ---- //
    for (int i = 1; i <= DSP_MEME_FILTERS; i++) {
      // Load TweakEQ parameters if available
      strcpy(nvs_prefix, "Flat");
      sprintf(tmpstr, "%d", i);
      strcat(nvs_prefix, tmpstr); // Should be something like "TweakEQ1" here

      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_f0"); // start with the frequency

      if (i == 1) {
        f0 = 10;
      } else if (i == 10) {
        if (AUDIO_SAMPLE_RATE == 96000) {
          f0 = 40000;
        } else {
          f0 = 23000;
        }
      } else {
        f0 = 1;
      }

      err = nvs_set_i32(my_handle, nvs_name, f0);

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      }

      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_q"); // start with the frequency
      err = nvs_set_i32(my_handle, nvs_name, q);

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      }

      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_gain"); // start with the frequency
      err = nvs_set_i32(my_handle, nvs_name, gain);

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      }

      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_boost"); // start with the frequency
      err = nvs_set_i32(my_handle, nvs_name, boost);

      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      }
    }

    if (debug) {
      ESP_LOGW(UART_TAG, "EQ Parameters cleared.");
    }
  }

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Commit complete");
    }
  }

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  free(nvs_prefix);
  free(tmpstr);
  return;
}

void init_test_mode() {
  // esp_log_level_set("*", ESP_LOG_INFO);
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  int32_t mode = 0;

  strcpy(nvs_name, "LockStatus");
  err = nvs_get_i32(my_handle, nvs_name, &lock);
  // ESP_LOGI(NVS_TAG, "Debug mode: %d", mode);
  if (err == ESP_OK) {
    // debug = (int) mode;
    ESP_LOGI(dev_name, "Lock status: %d", lock);
  }

  strcpy(nvs_name, "test_mode");
  err = nvs_get_i32(my_handle, nvs_name, &mode);
  // ESP_LOGI(NVS_TAG, "Debug mode: %d", mode);
  if (err == ESP_OK) {
    test_mode = (int)mode;
    // ESP_LOGI(NVS_TAG, "Debug now set: %d", debug);
  }

  /*
    if (test_mode == 1) {
      esp_log_level_set("*", ESP_LOG_INFO);
    } else {
      esp_log_level_set("*", ESP_LOG_NONE);
    }
  */

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  return;
}

void set_testmode(int32_t mode) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);

  strcpy(nvs_name, "test_mode");
  err = nvs_set_i32(my_handle, nvs_name, (int32_t)mode);
  test_mode = mode;

  /*
    if (mode > 0) {
      esp_log_level_set("*", ESP_LOG_INFO);
    } else {
      esp_log_level_set("*", ESP_LOG_NONE);
    }
  */

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug && !lock) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug && !lock) {
      ESP_LOGI(DSP_TAG, "DSP output enabled.");
    }
  }

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  return;
}

void init_debug() {
  esp_log_level_set("*", ESP_LOG_INFO);
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  int32_t mode = 0;

  strcpy(nvs_name, "LockStatus");
  err = nvs_get_i32(my_handle, nvs_name, &lock);
  // ESP_LOGI(NVS_TAG, "Debug mode: %d", mode);
  if (err == ESP_OK) {
    // debug = (int) mode;
    ESP_LOGI(dev_name, "Lock status: %d", lock);
  }

  strcpy(nvs_name, "debug_mode");
  err = nvs_get_i32(my_handle, nvs_name, &mode);
  // ESP_LOGI(NVS_TAG, "Debug mode: %d", mode);
  if (err == ESP_OK) {
    debug = (int)mode;
    // ESP_LOGI(NVS_TAG, "Debug now set: %d", debug);
  }

  if (debug == 1) {
    esp_log_level_set("*", ESP_LOG_INFO);
  } else {
    esp_log_level_set("*", ESP_LOG_NONE);
  }

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  return;
}

void set_debug(int32_t mode) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);

  strcpy(nvs_name, "debug_mode");
  err = nvs_set_i32(my_handle, nvs_name, (int32_t)mode);
  debug = mode;

  if (mode == 1) {
    esp_log_level_set("*", ESP_LOG_INFO);
  } else {
    esp_log_level_set("*", ESP_LOG_NONE);
  }

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug && !lock) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug && !lock) {
      ESP_LOGI(DSP_TAG, "DSP output enabled.");
    }
  }

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  return;
}

int set_level_sw_type(int pos) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);

  strcpy(nvs_name, "LevelSw");
  if (debug) {
    ESP_LOGI(DSP_TAG, "%s = %d", nvs_name, pos);
  }
  err = nvs_set_i32(my_handle, nvs_name, pos); // 16 pos FP03 for Default
  switch (err) {
  case ESP_OK:
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, pos);
    }
    break;
  default:
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error (%s) writing!", esp_err_to_name(err));
    }
  }

  nvs_close(my_handle);
  free(nvs_name);
  return pos;
}

int get_level_sw_type() {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  int pos = 0;

  strcpy(nvs_name, "LevelSw");
  err = nvs_get_i32(my_handle, nvs_name, &pos);
  switch (err) {
  case ESP_OK:
    // ESP_LOGW(NVS_TAG, "%s:\t %d", nvs_name, pos);
    break;
  case ESP_ERR_NVS_NOT_FOUND:
    // if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
    err = nvs_set_i32(my_handle, nvs_name, pos); // 16 pos FP03 for Default
    if (err != ESP_OK) {
      if (debug) {
        ESP_LOGE(NVS_TAG, "Write failed!");
      }
    } else {
      // if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 0);
      // }
    }
    break;
  default:
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
    }
  }

  free(nvs_name);
  return pos;
}

void dsp_level_select(double level) {
  double vol = 0; 
	if (dim_enable == 1) {
		current_level = xvol + sw_current_level + sw_gain_adj - 20 + level;
	} else {
		current_level = xvol + sw_current_level + sw_gain_adj + level;
	}
	vol = pow(10, (((double)(current_level) / 20)));
  i2c_dsp_param_write(1, MOD_LFE_LVL_GAIN1940ALGNS2_ADDR, fixtoint(vol));
  if (debug) {
     ESP_LOGI(DSP_TAG, "Level set to: %f dB", level);
	}
  return;
}

void dsp_dim_enable(char en) {
	// Force en value to 0 or 1
	if (en > 1) { en = 1; }
	if (en < 1) { en = 0; }

	if (en == 1) {
		dim_enable = 1;	// set flag to 1
		dsp_level_select(current_level - 20);
	} else {
		dim_enable = 0;
		dsp_level_select(current_level);
	}
}

void dsp_level_init() {
	int fltr_sel = 0;
  int gp0 = 0;
  int gp1 = 0;
  int gp2 = 0;
  int gp3 = 0;
  // int voice0 = 0;
  // int voice1 = 1;
  // int mode = 3;
  int pos = 0;
  int level = 0;
  // int invert = 0;
  double db = 0;

  pos = get_level_sw_type();
  gp0 = gpio_get_level(GPIO_GP3);
  gp1 = gpio_get_level(GPIO_GP2) << 1;
  gp2 = gpio_get_level(GPIO_GP1) << 2;
  gp3 = gpio_get_level(GPIO_GP0) << 3;

  if (pos == 1) {
    level = gp3 + gp2 + gp1 + gp0;
  } else {
    level = (gp2 + gp1 + gp0) * 2 + 1;
  }

  if (debug) {
    ESP_LOGI(GPIO_TAG, "GPIO: %d %d %d %d", gp3, gp2, gp1, gp0);
  }
	switch (level) {
	case 0:
		db = -0.5; //-2.5;
		break;
	case 1:
		db = -1.0; // -3;
		break;
	case 2:
		db = -1.5; //-4;
		break;
	case 3:
		db = -2.0; //-5;
		break;
	case 4:
		db = -2.5; //-6;
		break;
	case 5:
		db = -3.0; //-7;
		break;
	case 6:
		db = -4; //-8;
		break;
	case 7:
		db = -5; //-9;
		break;
	case 8:
		db = -6; //-10;
		break;
	case 9:
		db = -7; //3;
		break;
	case 10:
		db = -8; //1.5;
		break;
	case 11:
		db = -9; //0;
		break;
	case 12:
		db = -10; //-0.5;
		break;
	case 13:
		db = 3; //-1;
		break;
	case 14:
		db = 1.5; //-1.5;
		break;
	case 15:
		db = 0; //-2;
		break;
	}

  if (debug) {
    ESP_LOGI(GPIO_TAG, "Level Select: %0.1f dB", db);
		sw_current_level = db;
  }

	/* ------------------- TCAL6408 REGISTER MAP  -------------------
	 * |   7   |   6   |   5   |   4   |   3   |   2  |   1  |   0  | *
	 * --------------------------------------------------------------
	 * |   L   |   L   |   L   |   L   |  FLTR |  GAIN | CH1 |  CH0 |
	----------------------------------------------------------------- */
	int val = i2c_tcal_read(1, I2C_TCAL6408_INPUT); // read the value of the input ports
	if (debug) { ESP_LOGI(GPIO_TAG, "Exp Input Reg: %d", val); }
	lfe_en = (LFE_EN_MASK & val);
	if (debug) { ESP_LOGI(GPIO_TAG, "LFE Enable: %d", lfe_en); }
	if (lfe_en == 0) {
		i2c_dsp_param_write(1, MOD_LFE_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_LOW); // Mute the LFE output in the DSP
	} else {																																									 
		i2c_dsp_param_write(1, MOD_LFE_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_HIGH); // Un-Mute the LFE output in the DSP
	} 

	bst_en = (BST_EN_MASK & val) >> 1;
	if (debug) { ESP_LOGI(GPIO_TAG, "BST Enable: %d", bst_en); }
	if (bst_en == 0) {
		i2c_dsp_param_write(1, MOD_BST_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_LOW); // Mute the BST output in the DSP
	} else {																																									 
		i2c_dsp_param_write(1, MOD_BST_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_HIGH); // Un-Mute the BST output in the DSP
	}

	sublvl = (GAIN_SEL_MASK & val) >> 2;
	if (debug) { ESP_LOGI(GPIO_TAG, "SUB Level Select: %d", sublvl); }
	if (sublvl == 0) {
		sw_gain_adj = 0;
		if (debug) { ESP_LOGI(GPIO_TAG, "SUB Gain: %f dB", (double) xvol + sw_current_level + sw_gain_adj); }
	} else if (sublvl == 1) {
		sw_gain_adj = 10;
		if (debug) { ESP_LOGI(GPIO_TAG, "SUB Gain: %f dB", (double) xvol + sw_current_level + sw_gain_adj); }
	} else {
		if (debug) { ESP_LOGE(GPIO_TAG, "Hmm... Something is real fuct. Oops!"); }
	}

	fltr_sel = (FLTR_SEL_MASK & val) >> 3;
	if (debug) { ESP_LOGI(GPIO_TAG, "Filter Select: %d", fltr_sel); }
	if (fltr_sel == 0) {
		if (debug) { ESP_LOGI(GPIO_TAG, "BST Freq: %d", 60); }
		write_dsp_bst_filter((double) 60);
		if (debug) { ESP_LOGI(GPIO_TAG, "LFE Freq: %d", 80); }
		write_dsp_lfe_filter(2, (double) 80);
	} else {
		if (debug) { ESP_LOGI(GPIO_TAG, "BST Freq: %d", 80); }
		write_dsp_bst_filter((double) 80);
		if (debug) { ESP_LOGI(GPIO_TAG, "LFE Freq: %d", 120); }
		write_dsp_lfe_filter(2, (double) 120);
	}
  
	load_dsp_phase_adj();
  //dsp_level_select((double)xvol + sw_current_level + sw_gain_adj);
	dsp_level_select(0); 
	//current_level = sw_current_level;
}

void dsp_invert_channel(int ch, int invert) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  char *tmpstr = malloc(36);

  // ----- Load/set invert ----- //
  if (ch == 1) {
    strcpy(nvs_name, "Invert1");
  } else if (ch == 2) {
    strcpy(nvs_name, "Invert2");
  } 

  if (invert == 1) {
    invert = DSP_INVERT_VALUE;
  } else if (invert == -1) {
    invert = -DSP_INVERT_VALUE;
  }

  switch (err) {
  case ESP_OK:
    if (ch == 1) {
      i2c_dsp_param_write(1, MOD_LFE0_INV_EQ1940INVERT1GAIN_ADDR, invert); // Set the channel to invert by default
      inv1 = invert;
    } else if (ch == 2) {
      i2c_dsp_param_write(1, MOD_LFE1_INV_EQ1940INVERT3GAIN_ADDR, invert); // Set the channel to invert by default
      inv2 = invert;
    } 

    if (debug) { ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, invert); }

    err = nvs_set_i32(my_handle, nvs_name, (int32_t)invert);
    if (err != ESP_OK) {
      if (debug) {
        ESP_LOGE(NVS_TAG, "Write failed!");
      }
    } else {
      if (debug) {
        ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, invert);
      }
    }
    break;

  case ESP_ERR_NVS_NOT_FOUND:
    if (debug) {
      ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
    }
    err = nvs_set_i32(my_handle, nvs_name, (int32_t)invert);
    if (err != ESP_OK) {
      if (debug) {
        ESP_LOGE(NVS_TAG, "Write failed!");
      }
    } else {
      if (ch == 1) {
				i2c_dsp_param_write(1, MOD_LFE0_INV_EQ1940INVERT1GAIN_ADDR, invert); // Set the channel to invert by default
        inv1 = invert;
      } else if (ch == 2) {
				i2c_dsp_param_write(1, MOD_LFE1_INV_EQ1940INVERT3GAIN_ADDR, invert); // Set the channel to invert by default
        inv2 = invert;
      } 

      if (debug) {
        ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, invert);
      }
    }
    break;

  default:
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
    }
  }

  free(nvs_name);
  free(tmpstr);
  return;
}

/* =========================================== */
/* ============= NVS FUNCTIONS =============== */
/* =========================================== */
void nvs_load_parameters(esp_err_t err) {
  nvs_handle_t my_handle;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  char *nvs_mode = malloc(36);
  char *nvs_prefix = malloc(36);
  char *tmpstr = malloc(36);
  double multiplier = 1e3;

	// Phase path
	int8_t path = 0;

  // EQ / Filter parameters values
  int32_t f0 = 0;
  int32_t q = 0;
  int32_t gain = 0;
  int32_t boost = 0;
  /// int32_t type = 0;

  // Limiter parameter values
  int32_t addr = 0;
  int32_t thresh = 0;
  int32_t rmstc = 0;
  int32_t decay = 0;

  int ver = 0;
  int sn = 0;
  int model = 0;
  int speaker = 0;
  int pn = 0;
  int channels = 0;
  int region = 0;
  int calibration = 0;
  int lfe0_delay = 1; // min delay is 1 sample
  int lfe1_delay = 1;
  int invert = 1;

  // Read
  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
    }
  } else {
    // ---- Check Version and Upload if necessary ---- //
    strcpy(nvs_name, "ProgVer");
    err = nvs_get_i32(my_handle, nvs_name, &ver);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, ver);
      }

      if (ver != DSP_PROG_VER) {
        ESP_LOGE(NVS_TAG, "Updating DSP Program version...");
        int prog_size = sizeof(dspProg);
        dsp_load_prog(dspProg, prog_size);
				led_ctl(LED_MODE_OFF);
				led_ctl(LED_MODE_STARTUP);
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        ESP_LOGE(NVS_TAG, "Programming DSP...");
      }

      int prog_size = sizeof(dspProg);
      dsp_load_prog(dspProg, prog_size);
			led_ctl(LED_MODE_OFF);
			led_ctl(LED_MODE_STARTUP);
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Firmware");
    err = nvs_get_i32(my_handle, nvs_name, &ver);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, ver);
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      ver = DSP_PROG_VER;
      err = nvs_set_i32(my_handle, nvs_name, (int32_t)ver);
      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, ver);
        }
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "SerialNumber");
    err = nvs_get_i32(my_handle, nvs_name, &sn);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (0):\t %d", nvs_name, sn);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      err = nvs_set_i32(my_handle, nvs_name, 9999999);
      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 9999999);
        }
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Model");
    err = nvs_get_i32(my_handle, nvs_name, &model);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s    (1):\t %d", nvs_name, model);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      err = nvs_set_i32(my_handle, nvs_name, 1035001); // LFE12 for Default
      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 1035001);
        }
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Speaker");
    err = nvs_get_i32(my_handle, nvs_name, &speaker);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (2):\t %d", nvs_name, speaker);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      err = nvs_set_i32(my_handle, nvs_name, 0); // Always 0 for LFE
      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 0);
        }
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "PartNumber");
    err = nvs_get_i32(my_handle, nvs_name, &pn);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (3):\t %d", nvs_name, pn);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      err =
          nvs_set_i32(my_handle, nvs_name, 5053201); // Cossatot P/N for Default
      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 5053201);
        }
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "ChannelCount");
    err = nvs_get_i32(my_handle, nvs_name, &channels);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (4):\t %d", nvs_name, channels);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      err = nvs_set_i32(my_handle, nvs_name, 1); // 1 channels for Cossatot
      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 3);
        }
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Calibration");
    err = nvs_get_i32(my_handle, nvs_name, &calibration);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (5):\t %d", nvs_name, calibration);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      err = nvs_set_i32(my_handle, nvs_name, 20260622);
      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 20260622);
        }
      }
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Region");
    err = nvs_get_i32(my_handle, nvs_name, &region);
    switch (err) {
    case ESP_OK:
      ESP_LOGW(NVS_TAG, "%s (6):\t %d", nvs_name, region);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      err = nvs_set_i32(my_handle, nvs_name, 0);
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    // ----- Load/set invert channel ----- //
    strcpy(nvs_name, "Invert1");
    err = nvs_get_i32(my_handle, nvs_name, &invert);
    switch (err) {
    case ESP_OK:
      dsp_invert_channel(1, invert);
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, invert);
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      dsp_invert_channel(1, invert);
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "Invert2");
    err = nvs_get_i32(my_handle, nvs_name, &invert);
    switch (err) {
    case ESP_OK:
      dsp_invert_channel(2, invert);
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, invert);
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      dsp_invert_channel(2, invert);
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    // ---- Load Delay Parameters ---- //
    strcpy(nvs_name, "LFE0Delay");
    err = nvs_get_i32(my_handle, nvs_name, &lfe0_delay);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, lfe0_delay);
      }
      set_dsp_ch_delay(0, lfe0_delay, voice_sel);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      set_dsp_ch_delay(0, 1, voice_sel); // default of 1 sample of delay
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "LFE1Delay");
    err = nvs_get_i32(my_handle, nvs_name, &lfe1_delay);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, lfe1_delay);
      }
      set_dsp_ch_delay(1, lfe1_delay, voice_sel);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      set_dsp_ch_delay(1, 1, voice_sel); // default of 1 sample of delay
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    // ---- Load GAIN Parameters ---- //
    strcpy(nvs_name, "GainBST");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
      }
      set_dsp_gain_level((int) 1, (double)(gain / multiplier));
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      set_dsp_gain_level((int) 1, (double)(-6.0));
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "GainLFE");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
      }
      set_dsp_gain_level((int) 0, (double)(gain / multiplier));
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      set_dsp_gain_level((int) 0, (double)(0.0));
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "GainI2S");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
      }
      set_dsp_gain_level((int) 2, (double)(gain / multiplier));
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      set_dsp_gain_level((int) 2, (double) (0.0));
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "GainLVL");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
      }
      set_dsp_gain_level(3, (double)(gain / multiplier));
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      set_dsp_gain_level((int) 3, (double) (0.0));
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

		// ---- Start Bluetooth if enabled ---- //
    strcpy(nvs_name, "bt_status");
    err = nvs_get_i8(my_handle, nvs_name, &bt_status);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, bt_status);
      }
      if (bt_status > 0) {
        bt_start(bt_cfg);
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      nvs_write_int8("bt_status", 0);
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

		// ---- Load Phase Adj Parameters ---- //
		strcpy(nvs_name, "PhaseAdj_path");
		err = nvs_get_i8(my_handle, nvs_name, &path);
		switch (err) {
		case ESP_OK:
			break;
		case ESP_ERR_NVS_NOT_FOUND:
			if (debug) {
				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
			}
			nvs_write_int8(nvs_name, path);	// default to 0
			break;
		default:
			if (debug) {
				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
			}
		}

		strcpy(nvs_name, "PhaseAdj_f0");
		err = nvs_get_i32(my_handle, nvs_name, &f0);
		switch (err) {
		case ESP_OK:
			break;
		case ESP_ERR_NVS_NOT_FOUND:
			if (debug) {
				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
			}
			f0 = 1000;
			nvs_write(nvs_name, (int32_t) f0);
			break;
		default:
			if (debug) {
				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
			}
		}

		strcpy(nvs_name, "PhaseAdj_q"); 
		err = nvs_get_i32(my_handle, nvs_name, &q);
		switch (err) {
		case ESP_OK:
			break;
		case ESP_ERR_NVS_NOT_FOUND:
			if (debug) {
				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
			}
			q = 707;
			nvs_write(nvs_name, (int32_t) q);
			break;
		default:
			if (debug) {
				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
			}
		}

		strcpy(nvs_name, "PhaseAdj_gain"); 
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
		case ESP_OK:
			if (debug) {
				ESP_LOGI(
					DSP_TAG,
					"PhaseAdj: Path: %d \t  f0: %d Hz\t Q: %.3f\t Gain: %0.3f dB",
					path, f0, (double)(q / multiplier), (double)(gain / multiplier));
			}
			break;
		case ESP_ERR_NVS_NOT_FOUND:
			if (debug) {
				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
			}
			gain = 0;
			nvs_write(nvs_name, (int32_t) gain);
			break;
		default:
			if (debug) {
				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
			}
		}

		write_dsp_phase_adj((int) path, (double) f0, (double) (q / multiplier), (double) gain);

    // ---- Check MEME EQ Parameters ---- //
    for (int c = 1; c <= DSP_MEME_VOICES; c++) {
      for (int i = 1; i <= DSP_MEME_FILTERS; i++) {
        // Load TweakEQ parameters if available
        switch (c) {
        case 1:
          strcpy(nvs_mode, "HiFi");
          strcpy(nvs_prefix, "HiFi");
          break;
					/*
        case 2:
          strcpy(nvs_mode, "Flat");
          strcpy(nvs_prefix, "Flat");
          break;
        case 3:
          strcpy(nvs_mode, "OldScl");
          strcpy(nvs_prefix, "OldScl");
          break;
        case 4:
          strcpy(nvs_mode, "Cube");
          strcpy(nvs_prefix, "Cube");
          break;
        default:
          sprintf(
              nvs_mode, "EQ%dN",
              (c - 1)); // Extensible custom EQ settings above MEME settings 0-3
          strcpy(nvs_prefix, nvs_mode);
          break;
					*/
        }

        sprintf(tmpstr, "%d", i);
        strcat(nvs_prefix, tmpstr); // Should be something like "TweakEQ1" here

        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_f0"); // start with the frequency
        err = nvs_get_i32(my_handle, nvs_name, &f0);
        switch (err) {
        case ESP_OK:
          if (debug) {
            ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, f0);
          }
          break;
        case ESP_ERR_NVS_NOT_FOUND:
          if (debug) {
            ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
          }
          break;
        default:
          if (debug) {
            ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
        }

        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_q"); // start with the frequency
        err = nvs_get_i32(my_handle, nvs_name, &q);
        switch (err) {
        case ESP_OK:
          if (debug) {
            ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, q);
          }
          break;
        case ESP_ERR_NVS_NOT_FOUND:
          if (debug) {
            ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
          }
          break;
        default:
          if (debug) {
            ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
        }

        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_gain"); // start with the frequency
        err = nvs_get_i32(my_handle, nvs_name, &gain);
        switch (err) {
        case ESP_OK:
          if (debug) {
            ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
          }
          break;
        case ESP_ERR_NVS_NOT_FOUND:
          if (debug) {
            ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
          }
          break;
        default:
          if (debug) {
            ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
        }

        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_boost"); // start with the frequency
        err = nvs_get_i32(my_handle, nvs_name, &boost);
        switch (err) {
        case ESP_OK:
          if (debug) {
            ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, boost);
          }
          // set_dsp_filter(i, (double) f0, (double) (q / multiplier), (double)
          // (gain / multiplier), (double) (boost / multiplier));
          // // write the filter parameters to the DSP.
          break;
        case ESP_ERR_NVS_NOT_FOUND:
          if (debug) {
            ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
          }
          if ((i == 1) || (i == 10)) {
            // Set default for HPF/LFP filters #1 and #10
            switch (i) {
            case 1: // this is the Butterworth HPF for low frequencies
              write_dsp_meme_filter(nvs_mode, i, (double)(20), (double)(1),
                                    (double)(0), (double)(0));
              break;
            case 10: // this is the Butterworth LPF for High frequencies
              if (AUDIO_SAMPLE_RATE == 96000) {
                write_dsp_meme_filter(nvs_mode, i, (double)(40000), (double)(1),
                                      (double)(0), (double)(0));
              } else {
                write_dsp_meme_filter(nvs_mode, i, (double)(22000), (double)(1),
                                      (double)(0), (double)(0));
              }
              break;
            }
          } else {
            write_dsp_meme_filter(nvs_mode, i, (double)(1000), (double)(1),
                                  (double)(0), (double)(0));
          }

          break;
        default:
          if (debug) {
            ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
        }
      }
    }

    // ---- Load Channel Filters ---- //
    strcpy(nvs_name, "BSTFilter_f0");
		int bst_filter_f0 = 80;
    err = nvs_get_i32(my_handle, nvs_name, &bst_filter_f0);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, bst_filter_f0);
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
			//write_dsp_bst_filter((double) bst_filter_f0);
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    // ---- Load Limiter Parameters ---- //
    strcpy(nvs_name, "LimiterDelay");
    err = nvs_get_i32(my_handle, nvs_name, &limiter_led_delay);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, limiter_led_delay);
      }
      //set_limiter_led_delay(limiter_led_delay);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      set_limiter_led_delay(50); // default of 50 ms of delay
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, "LimiterMode");
    err = nvs_get_i32(my_handle, nvs_name, &limiter_led_mode);
    switch (err) {
    case ESP_OK:
      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, limiter_led_mode);
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      set_limiter_led_mode(5); // default LED mode 6 (LED_MODE_LIMITER)
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    for (int num = 1; num <= DSP_LIMITERS; num++) {
      // Write filter parameters to NVS
      strcpy(nvs_prefix, "Limiter"); // "Limiter"
      sprintf(tmpstr, "%d", num);    // create string from the filter num
      strcat(nvs_prefix, tmpstr);    // e.g. "Limiter1"

      for (int i = 0; i < 4; i++) {
        if (i == 0) {
          strcpy(nvs_name, nvs_prefix);
          strcat(nvs_name, "_addr"); // starting address
          err = nvs_get_i32(my_handle, nvs_name, &addr);

          if (err != ESP_OK) {
            if (debug) {
              ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
            }
          } else {
            if (debug) {
              ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (int)addr);
            }
          }
        } else if (i == 1) {
          strcpy(nvs_name, nvs_prefix);
          strcat(nvs_name, "_thresh"); // RMS TC
          err = nvs_get_i32(my_handle, nvs_name, &thresh);

          if (err != ESP_OK) {
            if (debug) {
              ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
            }
          } else {
            if (debug) {
              ESP_LOGI(NVS_TAG, "%s = %f", nvs_name,
                       (double)(thresh / multiplier));
            }
          }
        } else if (i == 2) {
          strcpy(nvs_name, nvs_prefix);
          strcat(nvs_name, "_rmstc"); // rmstc
          err = nvs_get_i32(my_handle, nvs_name, &rmstc);

          if (err != ESP_OK) {
            if (debug) {
              ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
            }
          } else {
            if (debug) {
              ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (uint32_t)rmstc);
            }
          }
        } else if (i == 3) {
          strcpy(nvs_name, nvs_prefix);
          strcat(nvs_name, "_decay"); // decay
          err = nvs_get_i32(my_handle, nvs_name, &decay);

          if (err != ESP_OK) {
            if (debug) {
              ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
            }
            if (num == 1) {
              set_dsp_limiter(num, (int)MOD_LFE_LIMITER_ALG0_THRESHOLD_ADDR,
                              (double)(-20), (10), (int)(5));
            } 
          } else {
            if (debug) {
              ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (int)(decay / multiplier));
            }
            if (num == 1) {
              addr = (int)MOD_LFE_LIMITER_ALG0_THRESHOLD_ADDR;
            } 
            set_dsp_limiter(num, (int)addr,
                            (double)((double)thresh / (double)multiplier),
                            (uint32_t)(rmstc), (int)(decay / multiplier));
          }
        }
      }
    }

		// ---- Start WiFi if enabled ---- //
		int8_t wifi_en = 0; // WiFi status flag
    strcpy(nvs_name, "wifi_en");
    err = nvs_get_i8(my_handle, nvs_name, &wifi_en);
    switch (err) {
			case ESP_OK:
      if (debug) { ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, wifi_en); }
      break;
    
			case ESP_ERR_NVS_NOT_FOUND:
      if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
      nvs_write_int8("wifi_en", 0);
      break;
    
			default:
      if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
    }

		size_t str_size = 0;
		char *wifi_ssid = malloc(str_size);
		char *wifi_passwd = malloc(str_size);
    if (wifi_en > 0) {
			strcpy(nvs_name, "wifi_ssid");
			err = nvs_get_str(my_handle, nvs_name, NULL, &str_size);
			if (err == ESP_OK && str_size > 0) {
				free(wifi_ssid);
				wifi_ssid = malloc(str_size);
				err = nvs_get_str(my_handle, nvs_name, wifi_ssid, &str_size);
				switch (err) {
					case ESP_OK:
						if (debug) { ESP_LOGI(NVS_TAG, "%s: %s", nvs_name, wifi_ssid); }
					break;
	
					case ESP_ERR_NVS_NOT_FOUND:
						if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
						wifi_status = 0;
					break;
		  
					default:
						if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
				}
			}

			strcpy(nvs_name, "wifi_passwd");
			err = nvs_get_str(my_handle, nvs_name, NULL, &str_size);
			if (err == ESP_OK && str_size > 0) {
				free(wifi_passwd);
				wifi_passwd = malloc(str_size);
				err = nvs_get_str(my_handle, nvs_name, wifi_passwd, &str_size);
				switch (err) {
					case ESP_OK:
						if (debug) { ESP_LOGI(NVS_TAG, "%s: %s", nvs_name, wifi_passwd); }
						
						if (wifi_status == 0 && bt_status == 0) {
							wifi_start(wifi_ssid, wifi_passwd);
							//net_ctl_t wifi_request;
							//wifi_request.mode = NET_MODE_WIFI;
							//wifi_request.enable = true;
							//wifi_request.ssid = wifi_ssid;
							//wifi_request.password = wifi_passwd;
							//xQueueSend(net_ctl_queue, &wifi_request, portMAX_DELAY);
						} else if (bt_status == 1) {
							if (debug) { ESP_LOGE(WIFI_TAG, "Bluetooth interface is currently enabled."); }
						} else {
							if (debug) { ESP_LOGE(WIFI_TAG, "WiFi already connected... "); }
						}

						free(wifi_ssid);
						free(wifi_passwd);
					break;

					case ESP_ERR_NVS_NOT_FOUND:
						if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
						wifi_status = 0;
					break;

					default:
						if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
						wifi_status = 0;
				}
			}
		}
	}

  free(nvs_name);
  free(nvs_mode);
  free(nvs_prefix);
  free(tmpstr);
  return;
}

void dsp_voice_select(int select) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);
  char *nvs_prefix = malloc(36);
  char *tmpstr = malloc(36);
  char *voice = malloc(36);
  double multiplier = 1e3; // multiplier for decimal values to be written to NVS

  int offset = MOD_MEMEEQ_ALG0_STAGE0_B0_ADDR; // memory address offset
  int addr = 0;
  double gain = 0; // this will be the linear gain paramter in dB

  // Parametric EQ Filter coefficients
  int coeff[5] = {0, 0, 0, 0, 0}; // {b0, b1, b2, a1, a2}

  int32_t f0;    // Filter corner frequency
  int32_t q;     // Reminder: Q = 1 * 1000 for NVS storage.
  int32_t boost; // Level boost at corner frequency
  /*
  int32_t dst_lvl;                                    // Distortion level (dB)
  int32_t dst_f0;                                     // Distortion 2nd Order
  LPF corner frequency (Hz) int32_t dst_mute; // Distortion mute (1 = Mute, 0 =
  Unmute)
  */

  if ((select < 0) || (select > DSP_MEME_VOICES)) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Invalid voice selection.");
    }
  } else {
		// Valid mode, so set the global variable
		voice_sel = select;
	}

  // Select voice and load distortion characteristics
  switch (select) {
  case 0:
    strcpy(voice, "HiFi");
    // i2c_dsp_param_write(1, MOD_SPOC_MUTE_MUTENOSLEWALG6MUTE_ADDR, DSP_HIGH);
    // // UnMute the SPOC output in the DSP
    break;
  }

  // ---- Load EQ Filter Parameters ---- //
  if (debug) {
    ESP_LOGI(DSP_TAG, "Loading MEME Mode: %s", voice);
  }
  for (int i = 1; i <= DSP_MEME_FILTERS; i++) {

    // Load Voice parameters from NVS
    strcpy(nvs_prefix, voice);
    sprintf(tmpstr, "%d", i);
    strcat(nvs_prefix, tmpstr); // Should be something like "TweakEQ1" here

    strcpy(nvs_name, nvs_prefix);
    strcat(nvs_name, "_f0"); // start with the frequency
    err = nvs_get_i32(my_handle, nvs_name, &f0);
    switch (err) {
    case ESP_OK:
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      if (i == 1) {
        f0 = 10; // Filter 1 is HPF
      } else if (i == 10) {
        if (AUDIO_SAMPLE_RATE == 96000) { // Filter 10 is LPF
          f0 = 40000;
        } else {
          f0 = 23000;
        }
      } else {
        f0 = 1000; // Filters 2 -9 are Peak EQ
      }

      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, nvs_prefix);
    strcat(nvs_name, "_q"); // next get Q value
    err = nvs_get_i32(my_handle, nvs_name, &q);
    switch (err) {
    case ESP_OK:
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      q = 1000;
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    strcpy(nvs_name, nvs_prefix);
    strcat(nvs_name, "_boost"); // now grab the boost value
    err = nvs_get_i32(my_handle, nvs_name, &boost);
    switch (err) {
    case ESP_OK:
      if (debug) {
        // Load the filter values into an array.
        // ESP_LOGW(UART_TAG, "%s: \t %d Hz   \t Q: %.3f \t Gain: %0.3f dB\t
        // Boost: %.3f dB", nvs_prefix, f0, (double) (q / multiplier), (double)
        // 0, (double) (boost / multiplier));
      }
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) {
        ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
      }
      boost = 0;
      break;
    default:
      if (debug) {
        ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
      }
    }

    // Let's calculate the coefficients and load them into in the SafeWrite
    // registers
    addr = ((i * 5) - 5) + offset;

    // Write MEME filter information to DSP
    if (i == 1) { // 2nd Order Butterworth Highpass filter
      butter12_hpf(coeff, f0, gain);
    } else if ((i > 1) && (i < DSP_MEME_FILTERS)) { // PeakEQ filters
      peak_eq(coeff, f0, (q / multiplier), 0, (boost / multiplier));
    } else if (i == DSP_MEME_FILTERS) { // 2nd Order Butterworth Lowpass filter
      butter12_lpf(coeff, f0, gain);
    }

    i2c_dsp_filter_write(1, addr, coeff, 5);
  }

  nvs_close(my_handle);
  free(nvs_name);
  free(nvs_prefix);
  free(tmpstr);
  free(voice);
  return;
}

esp_err_t nvs_read_int(const char *name, int type) {
    esp_err_t err;
    nvs_handle_t nvs;

    // Open the NVS namespace (replace "your_namespace" with your actual namespace)
    err = nvs_open("storage", NVS_READONLY, &nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS namespace: %s", esp_err_to_name(err));
        return err;
    }

    int32_t value_i32;
    uint32_t value_u32;
    int16_t value_i16;
    uint16_t value_u16;
    int8_t value_i8;
    uint8_t value_u8;

    if (type == NVS_TYPE_I32) {
        err = nvs_get_i32(nvs, name, &value_i32);
        if (err == ESP_OK) {
            //printf("Read I32: %d\n", value_i32);
            nvs_close(nvs);
            return value_i32;
        }
    } else if (type == NVS_TYPE_U32) {
        err = nvs_get_u32(nvs, name, &value_u32);
        if (err == ESP_OK) {
            //printf("Read U32: %u\n", value_u32);
            nvs_close(nvs);
            return value_u32;
        }
    } else if (type == NVS_TYPE_I16) {
        err = nvs_get_i16(nvs, name, &value_i16);
        if (err == ESP_OK) {
            //printf("Read I16: %d\n", value_i16);
            nvs_close(nvs);
            return value_i16;
        }
    } else if (type == NVS_TYPE_U16) {
        err = nvs_get_u16(nvs, name, &value_u16);
        if (err == ESP_OK) {
            //printf("Read U16: %u\n", value_u16);
            nvs_close(nvs);
            return value_u16;
        }
    } else if (type == NVS_TYPE_I8) {
        err = nvs_get_i8(nvs, name, &value_i8);
        if (err == ESP_OK) {
            //printf("Read I8: %d\n", value_i8);
            nvs_close(nvs);
            return value_i8;
        }
    } else if (type == NVS_TYPE_U8) {
        err = nvs_get_u8(nvs, name, &value_u8);
        if (err == ESP_OK) {
            //printf("Read U8: %u\n", value_u8);
            nvs_close(nvs);
            return value_u8;
        }
    } else {
        ESP_LOGE(TAG, "Invalid data type specified");
        nvs_close(nvs);
        return ESP_ERR_NVS_TYPE_MISMATCH;
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read NVS value: %s", esp_err_to_name(err));
        nvs_close(nvs);
        return err;
    } else {
        return err;
		}
}

void nvs_write(char *name, int32_t value) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);

  strcpy(nvs_name, name);
  err = nvs_set_i32(my_handle, nvs_name, value);
  err = nvs_commit(my_handle);

  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Parameter %s written to NVS", nvs_name);
    }
  }

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  return;
}

void nvs_write_int16(char *name, int16_t value) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);

  strcpy(nvs_name, name);
  err = nvs_set_i16(my_handle, nvs_name, value);
  err = nvs_commit(my_handle);

  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "'%s' value: %d written to NVS", name, value);
    }
  }

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  return;
}

void nvs_write_int8(char *name, int8_t value) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);

  strcpy(nvs_name, name);
  err = nvs_set_i8(my_handle, nvs_name, value);
  err = nvs_commit(my_handle);

  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "%s written to NVS", name);
    }
  }

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  return;
}

void nvs_write_str(char *name, const char *value) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);

  strcpy(nvs_name, name);
  err = nvs_set_str(my_handle, nvs_name, value);
  err = nvs_commit(my_handle);

  if (err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Commit Failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "%s written to NVS", name);
    }
  }

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  return;
}

/* =========================================== */
/* ============= GPIO FUNCTIONS ============== */
/* =========================================== */
static esp_err_t gpio_write(char *buff, int buff_size) {
  esp_err_t ret = 0;
  gpio_set_level(buff[0], buff[1]);
  if (debug) {
    ESP_LOGI(GPIO_TAG, "GPIO pin %d set to: %d", buff[0], buff[1]);
  }

  // sprintf(txt_buffer, "GPIO pin %d set to: %d", buff[0], buff[1]);
  txt_flag = 1;
  return ret;
}

static esp_err_t gpio_read(char *buff, int buff_size) {
  esp_err_t ret = 0;
  ret = gpio_get_level(buff[0]);
  if (debug) {
    ESP_LOGI(GPIO_TAG, "GPIO pin %d is to: %d", buff[0], ret);
  }

  // sprintf(txt_buffer, "GPIO pin %d set to: %d", buff[0], ret);
  txt_flag = 1;
  return ret;
}

static void IRAM_ATTR gpio_isr_handler(void *arg) {
  uint32_t gpio_num = (uint32_t)arg;
  xQueueSendFromISR(gpio_evt_queue, &gpio_num, NULL);
  // ESP_LOGI(GPIO_TAG, "Interrupt triggered on pin %d...", gpio_num);
}

static void gpio_task(void *arg) {
  uint32_t io_num;
  int gp0 = 0;
  int gp1 = 0;
  int gp2 = 0;
  int gp3 = 0;
  int pos = 0;
	int fltr_sel = 0;
  int level = 0;
  int temp = 0;
  int flag = 0;
	//int mn = get_dsp_info(1);
  double db = 0;

  for (;;) {
    if (xQueueReceive(gpio_evt_queue, &io_num, portMAX_DELAY)) {
      // GPIO Interrupt code goes here...
      if (io_num == GPIO_PROT) {
        led_ctl(LED_MODE_RED);
        gpio_set_level(GPIO_OUTPUT_MUTE, 0); // MUTE the output
      } else if (io_num == GPIO_VMON) {
        if (debug) {
          ESP_LOGI(GPIO_TAG, "V_MONITOR: %d", gpio_get_level(GPIO_VMON));
        }
        if (gpio_get_level(GPIO_VMON) == 0) {
          gpio_set_level(GPIO_OUTPUT_MUTE, 0);
        }
        vTaskDelay(10 / portTICK_RATE_MS); // delay 10 ms
      } else if ((io_num == GPIO_LIMITER) && (mute_status == 0)) {
        // ESP_LOGI(GPIO_TAG, "Limiter triggered pin %d...", io_num);
        limiter_status = gpio_get_level(GPIO_LIMITER);
        if (limiter_status >= 1) {
					// Change to Limiter's LED mode...
          if (mute_status != 1) { led_ctl(limiter_led_mode); }
        } else {
					// Change back to green if not muted... 
          // if (mute_status != 1) { led_ctl(LED_MODE_GREEN); }
        }
      } else if ((io_num == 2) || (io_num == 4)) {
				// see which I/O board this is coming from
				//if (debug && dsp_status == 1) { ESP_LOGI(GPIO_TAG, "Interrupt triggered on pin %d...", io_num); }
				vTaskDelay(10 / portTICK_RATE_MS); // delay 5 ms

				/* ------------------- TCAL6408 REGISTER MAP  -------------------
				 * |   7   |   6   |   5   |   4   |   3   |   2  |   1  |   0  | *
				 * --------------------------------------------------------------
				 * |   L   |   L   |   L   |   L   |  FLTR |  GAIN | CH1 |  CH0 |
				----------------------------------------------------------------- */

				int val = i2c_tcal_read(1, I2C_TCAL6408_INPUT); // read the value of the input ports
				// if (debug) { ESP_LOGI(GPIO_TAG, "Exp Input Reg: %d", val); }
				if (((LFE_EN_MASK & val) != lfe_en) && (dsp_status == 1)) {
					lfe_en = (LFE_EN_MASK & val);
					if (debug) { ESP_LOGI(GPIO_TAG, "LFE Enable: %d", lfe_en); }
					if (lfe_en == 0) {
						i2c_dsp_param_write(1, MOD_LFE_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_LOW); // Mute the LFE output in the DSP
					} else {																																									 
						i2c_dsp_param_write(1, MOD_LFE_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_HIGH); // Un-Mute the LFE output in the DSP
					} 
				} 

				if (((BST_EN_MASK & val) >> 1 != bst_en) && (dsp_status == 1)) {
					bst_en = (BST_EN_MASK & val) >> 1;
					if (debug) { ESP_LOGI(GPIO_TAG, "BST Enable: %d", bst_en); }
					if (bst_en == 0) {
						i2c_dsp_param_write(1, MOD_BST_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_LOW); // Mute the BST output in the DSP
					} else {																																									 
						i2c_dsp_param_write(1, MOD_BST_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_HIGH); // Un-Mute the BST output in the DSP
					}
				} 

				if (((GAIN_SEL_MASK & val) >> 2 != sublvl) && (dsp_status == 1)) {
					sublvl = (GAIN_SEL_MASK & val) >> 2;
					if (debug) { ESP_LOGI(GPIO_TAG, "SUB Level Select: %d", sublvl); }
					if (sublvl == 0) {
						if (debug) { ESP_LOGI(GPIO_TAG, "SUB Gain: %f dB", (double) 0); }
						sw_gain_adj = 0;
					} else if (sublvl == 1) {
						if (debug) { ESP_LOGI(GPIO_TAG, "SUB Gain: %f dB", (double) 10); }
						sw_gain_adj = 10;
					} else {
						if (debug) { ESP_LOGE(GPIO_TAG, "Hmm... Something is real fuct. Oops!"); }
					}

					if (dsp_status == 1) {
						dsp_level_select(0); // always 0 since sw_gain_adj is included in dsp_level_select
						//current_level = xvol + sw_current_level + sw_gain_adj;
						if (debug) { ESP_LOGI(GPIO_TAG, "XVOL: %f dB SW: %f dB LVL: %f dB", (double) xvol, (double) sw_current_level, (double) sw_gain_adj); }
					}
				}

				if (((FLTR_SEL_MASK & val) >> 3 != fltr_sel) && (dsp_status == 1)) {
					fltr_sel = (FLTR_SEL_MASK & val) >> 3;
				  if (debug) { ESP_LOGI(GPIO_TAG, "Filter Select: %d", fltr_sel); }
					if (fltr_sel == 0) {
						if (debug) { ESP_LOGI(GPIO_TAG, "BST Freq: %d", 60); }
						write_dsp_bst_filter((double) 60);
						if (debug) { ESP_LOGI(GPIO_TAG, "LFE Freq: %d", 80); }
						write_dsp_lfe_filter(2, (double) 80);
					} else {
						if (debug) { ESP_LOGI(GPIO_TAG, "BST Freq: %d", 80); }
						write_dsp_bst_filter((double) 80);
						if (debug) { ESP_LOGI(GPIO_TAG, "LFE Freq: %d", 120); }
						write_dsp_lfe_filter(2, (double) 120);
					}

				} 

      } else if ((io_num == GPIO_GP0) || (io_num == GPIO_GP1) ||
                 (io_num == GPIO_GP2) || (io_num == GPIO_GP3)) {
        //} else if (io_num == GPIO_GP3) {
        /*
        gp0 = gpio_get_level(GPIO_GP3);
        gp1 = gpio_get_level(GPIO_GP2) << 1;
        gp2 = gpio_get_level(GPIO_GP1) << 2;
        gp3 = gpio_get_level(GPIO_GP0) << 3;
        level = gp3 + gp2 + gp1 + gp0;
        ESP_LOGI(GPIO_TAG, "GPIO: %d %d %d %d", gp3, gp2, gp1, gp0);
        ESP_LOGI(GPIO_TAG, "Level Select: %d", level);
        */
        // ESP_LOGI(GPIO_TAG, "Triggered on: %d", io_num);
        flag = 1;
      } 
    }

    // Allow some time for the other level bits to be set then read the register
    if (flag == 1) {
      vTaskDelay(20 / portTICK_RATE_MS); // delay 10 ms
      pos = get_level_sw_type();

      // pos = 0;
      gp0 = gpio_get_level(GPIO_GP3);
      gp1 = gpio_get_level(GPIO_GP2) << 1;
      gp2 = gpio_get_level(GPIO_GP1) << 2;
      gp3 = gpio_get_level(GPIO_GP0) << 3;

      // ESP_LOGI(GPIO_TAG, "POS: %d", pos);
      if (pos == 1) {
        temp = gp3 + gp2 + gp1 + gp0;
      } else {
        temp = (gp2 + gp1 + gp0) * 2 + 1;
      }

      // if(debug) { ESP_LOGI(GPIO_TAG, "Temp: %d \tLevel: %d", temp, level); }
      if (temp != level) {
        level = temp;
        if (debug) {
          ESP_LOGI(GPIO_TAG, "GPIO: %d %d %d %d", gp3, gp2, gp1, gp0);
        }
        switch (level) {
        case 0:
          db = -0.5; //-2.5;
          break;
        case 1:
          db = -1.0; // -3;
          break;
        case 2:
          db = -1.5; //-4;
          break;
        case 3:
          db = -2.0; //-5;
          break;
        case 4:
          db = -2.5; //-6;
          break;
        case 5:
          db = -3.0; //-7;
          break;
        case 6:
          db = -4; //-8;
          break;
        case 7:
          db = -5; //-9;
          break;
        case 8:
          db = -6; //-10;
          break;
        case 9:
          db = -7; //3;
          break;
        case 10:
          db = -8; //1.5;
          break;
        case 11:
          db = -9; //0;
          break;
        case 12:
          db = -10; //-0.5;
          break;
        case 13:
          db = 3; //-1;
          break;
        case 14:
          db = 1.5; //-1.5;
          break;
        case 15:
          db = 0; //-2;
          break;
        }
				sw_current_level = db;
        if (dsp_status == 1) {
          dsp_level_select(0);		// xvol, sw_current_level and sw_gain_adj all included 
					// current_level = xvol + sw_current_level + sw_gain_adj;
        }
        if (debug) {
          ESP_LOGI(GPIO_TAG, "Level Select: %0.1f dB", db);
        }
      }
      flag = 0;
    }
		if (debug) { print_log_buffer(); }
  }
}

static void gpio_config_init(int mn) {
  gpio_config_t io_conf = {0};
  io_conf.intr_type = GPIO_PIN_INTR_DISABLE;
  io_conf.mode = GPIO_MODE_OUTPUT;
	io_conf.pin_bit_mask = GPIO_OUTPUT_PIN_LFE;
  io_conf.pull_down_en = 0;
  io_conf.pull_up_en = 1;
  gpio_config(&io_conf);
  gpio_set_level(GPIO_OUTPUT_MUTE, 0);     // MUTE the output
  vTaskDelay(100 / portTICK_RATE_MS);
  gpio_set_level(GPIO_OUTPUT_RST, 1); // lift the #RST pin

	io_conf = (gpio_config_t) {0};
  io_conf.intr_type = GPIO_PIN_INTR_ANYEDGE;
	io_conf.pin_bit_mask = GPIO_INPUT_PIN_LFE;
  io_conf.mode = GPIO_MODE_INPUT;
  io_conf.pull_down_en = 0;
  io_conf.pull_up_en = 1;
  gpio_config(&io_conf);

  // change GPIO interrupt type for one pin
  gpio_set_intr_type(GPIO_VMON, GPIO_INTR_ANYEDGE);
  gpio_set_intr_type(GPIO_LIMITER, GPIO_INTR_ANYEDGE);
	gpio_set_intr_type(GPIO_VOICE0, GPIO_INTR_ANYEDGE);
	gpio_set_intr_type(GPIO_VOICE1, GPIO_INTR_ANYEDGE);
  gpio_set_intr_type(GPIO_GP0, GPIO_INTR_ANYEDGE);
  gpio_set_intr_type(GPIO_GP1, GPIO_INTR_ANYEDGE);
  gpio_set_intr_type(GPIO_GP2, GPIO_INTR_ANYEDGE);
  gpio_set_intr_type(GPIO_GP3, GPIO_INTR_ANYEDGE);

  // create a queue to handle gpio event from isr
  gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t));
  xTaskCreate(gpio_task, "gpio_task", 4096, NULL, 10, NULL);

  // install gpio isr service
  gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT);
  gpio_isr_handler_add(GPIO_VMON, gpio_isr_handler, (void *)GPIO_VMON);
  gpio_isr_handler_add(GPIO_VOICE0, gpio_isr_handler, (void *)GPIO_VOICE0);
  gpio_isr_handler_add(GPIO_VOICE1, gpio_isr_handler, (void *)GPIO_VOICE1);
  gpio_isr_handler_add(GPIO_LIMITER, gpio_isr_handler, (void *)GPIO_LIMITER);
  gpio_isr_handler_add(GPIO_GP0, gpio_isr_handler, (void *)GPIO_GP0);
  gpio_isr_handler_add(GPIO_GP1, gpio_isr_handler, (void *)GPIO_GP1);
  gpio_isr_handler_add(GPIO_GP2, gpio_isr_handler, (void *)GPIO_GP2);
  gpio_isr_handler_add(GPIO_GP3, gpio_isr_handler, (void *)GPIO_GP3);
  return;
}

/* =========================================== */
/* =========== BLUETOOTH FUNCTIONS =========== */
/* =========================================== */
static char *bda2str(uint8_t *bda, char *str, size_t size) {
  if (bda == NULL || str == NULL || size < 18) {
    return NULL;
  }

  uint8_t *p = bda;
  sprintf(str, "%02x:%02x:%02x:%02x:%02x:%02x", p[0], p[1], p[2], p[3], p[4],
          p[5]);
  return str;
}

static void esp_spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
  char bda_str[18] = {0};
  char data[128] = {0};
  char tx_data[LOG_BUFFER_SIZE] = {0};

  switch (event) {
  case ESP_SPP_INIT_EVT:
    if (param->init.status == ESP_SPP_SUCCESS) {
      if (debug) {
        ESP_LOGI(SPP_TAG, "ESP_SPP_INIT_EVT: %s", dev_name);
      }
      esp_spp_start_srv(sec_mask, role_slave, 0, dev_name);
    } else {
      if (debug) {
        ESP_LOGE(SPP_TAG, "ESP_SPP_INIT_EVT status:%d", param->init.status);
      }
    }
    break;
  case ESP_SPP_DISCOVERY_COMP_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_SPP_DISCOVERY_COMP_EVT");
    }
    break;
  case ESP_SPP_OPEN_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_SPP_OPEN_EVT");
    }
    break;
  case ESP_SPP_CLOSE_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG,
               "ESP_SPP_CLOSE_EVT status:%d handle:%d close_by_remote:%d",
               param->close.status, param->close.handle, param->close.async);
    }
    break;
  case ESP_SPP_START_EVT:
    if (param->start.status == ESP_SPP_SUCCESS) {
      if (debug) {
        ESP_LOGI(SPP_TAG, "ESP_SPP_START_EVT handle:%d sec_id:%d scn:%d",
                 param->start.handle, param->start.sec_id, param->start.scn);
      }
      esp_bt_dev_set_device_name(dev_name);
      esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
    } else {
      if (debug) {
        ESP_LOGE(SPP_TAG, "ESP_SPP_START_EVT status:%d", param->start.status);
      }
    }
    break;
  case ESP_SPP_CL_INIT_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_SPP_CL_INIT_EVT");
    }
    break;
  case ESP_SPP_DATA_IND_EVT:
    // ESP_LOGI(SPP_TAG, "ESP_SPP_DATA_IND_EVT len:%d handle:%d",
    // param->data_ind.len, param->data_ind.handle);
    memset(data, 0, sizeof(data));
    if (param->data_ind.len < 128) {
      // Step 1) prep the incoming data for string format...
      for (int i = 0; i < (param->data_ind.len + 1); i++) {
        // ESP_LOGI(SPP_TAG, "HEX: %x", param->data_ind.data[i]);
        if (i < param->data_ind.len) {
          data[i] =
              (char)param->data_ind
                  .data[i]; // grab the ASCII character from the incoming data
        } else {
          data[i] = '\0';
        }
      }

      // carriage return

      // int end = sizeof((char*) param->data_ind.data) - 1;
      for (int i = 0; i < sizeof(data); i++) {
        if (data[i] == '\r') {
          spp_buffer[spp_index] = data[i];
          spp_buffer[spp_index++] = '\0'; // Null-terminate the buffer
          if (debug) {
            ESP_LOGI(SPP_TAG, "%s", spp_buffer);
          }
          char *tx_buffer = cli(spp_buffer);
          // strcpy(tx_data, tx_buffer);
          if (tx_data != NULL) {
            if (debug) {
              esp_spp_write(param->data_ind.handle, 3,
                            (uint8_t *)"\n\r\0"); // Carriage return
              esp_spp_write(
                  param->data_ind.handle, strlen(tx_buffer),
                  (uint8_t *)tx_buffer); // Data to be transmitted to client
              esp_spp_write(param->data_ind.handle, 7,
                            (uint8_t *)"\n\r>> \0"); // Prompt
            }
          } else {
            if (debug) {
              esp_spp_write(param->data_ind.handle, 7, (uint8_t *)"\n\r>> \0");
            } // Prompt
          }
          // free(tx_buffer);
          // ESP_LOGI(SPP_TAG, "IND: %d", spp_index);
          // ESP_LOGI(SPP_TAG, "STR: %s", spp_buffer);
          // printf("Received: %s\n", spp_buffer); // Print captured data
          //  Clear buffer for the next set of data
          memset(spp_buffer, 0, sizeof(spp_buffer));
          spp_index = 0;
        } else if (data[i] != '\0') {
          // ESP_LOGI(SPP_TAG, "IND: %d", spp_index);
          //  Local echo
          if (debug) {
            esp_spp_write(param->data_ind.handle, strlen(data),
                          (uint8_t *)data);
            ESP_LOGI(SPP_TAG, "%s", data);
          }
          spp_buffer[spp_index] = data[i];
          spp_index++;
        }
      }
    }

    break;
  case ESP_SPP_CONG_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_SPP_CONG_EVT");
    }
    break;
  case ESP_SPP_WRITE_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_SPP_WRITE_EVT");
    }
    break;
  case ESP_SPP_SRV_OPEN_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG,
               "ESP_SPP_SRV_OPEN_EVT status:%d handle:%d, rem_bda:[%s]",
               param->srv_open.status, param->srv_open.handle,
               bda2str(param->srv_open.rem_bda, bda_str, sizeof(bda_str)));
      gettimeofday(&time_old, NULL);
    }
    break;
  case ESP_SPP_SRV_STOP_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_SPP_SRV_STOP_EVT");
    }
    break;
  case ESP_SPP_UNINIT_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_SPP_UNINIT_EVT");
    }
    break;
  default:
    break;
  }
}

void esp_bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param) {
  char bda_str[18] = {0};

  switch (event) {
  case ESP_BT_GAP_AUTH_CMPL_EVT: {
    if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
      if (debug) {
        ESP_LOGI(SPP_TAG, "authentication success: %s bda:[%s]",
                 param->auth_cmpl.device_name,
                 bda2str(param->auth_cmpl.bda, bda_str, sizeof(bda_str)));
      }
    } else {
      if (debug) {
        ESP_LOGE(SPP_TAG, "authentication failed, status:%d",
                 param->auth_cmpl.stat);
      }
    }
    break;
  }
  case ESP_BT_GAP_PIN_REQ_EVT: {
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_BT_GAP_PIN_REQ_EVT min_16_digit:%d",
               param->pin_req.min_16_digit);
    }
    if (param->pin_req.min_16_digit) {
      if (debug) {
        ESP_LOGI(SPP_TAG, "Input pin code: 0000 0000 0000 0000");
      }
      esp_bt_pin_code_t pin_code = {0};
      esp_bt_gap_pin_reply(param->pin_req.bda, true, 16, pin_code);
    } else {
      if (debug) {
        ESP_LOGI(SPP_TAG, "Input pin code: 1234");
      }
      esp_bt_pin_code_t pin_code;
      pin_code[0] = '1';
      pin_code[1] = '2';
      pin_code[2] = '3';
      pin_code[3] = '4';
      esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin_code);
    }
    break;
  }

#if (CONFIG_BT_SSP_ENABLED == true)
  case ESP_BT_GAP_CFM_REQ_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG,
               "ESP_BT_GAP_CFM_REQ_EVT Please compare the numeric value: %d",
               param->cfm_req.num_val);
    }
    esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
    break;
  case ESP_BT_GAP_KEY_NOTIF_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_BT_GAP_KEY_NOTIF_EVT passkey:%d",
               param->key_notif.passkey);
    }
    break;
  case ESP_BT_GAP_KEY_REQ_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_BT_GAP_KEY_REQ_EVT Please enter passkey!");
    }
    break;
#endif

  case ESP_BT_GAP_MODE_CHG_EVT:
    if (debug) {
      ESP_LOGI(SPP_TAG, "ESP_BT_GAP_MODE_CHG_EVT mode:%d bda:[%s]",
               param->mode_chg.mode,
               bda2str(param->mode_chg.bda, bda_str, sizeof(bda_str)));
    }
    break;

  default: {
    if (debug) {
      ESP_LOGI(SPP_TAG, "event: %d", event);
    }
    break;
  }
  }
  return;
}

void bt_start(esp_bt_controller_config_t bt_cfg) {
  esp_err_t err;
  char bda_str[18] = {0};

  if (debug) {
    ESP_LOGI(TAG, "Initializing Bluetooth...");
  }

  // Check if the Bluetooth controller is already enabled
  if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED) {
    ESP_LOGI(DSP_TAG, "Bluetooth controller already enabled");
    return;
  }

  if ((err = esp_bt_controller_init(&bt_cfg)) != ESP_OK) {
    if (debug) {
      ESP_LOGE(BT_TAG, "%s initialize controller failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    return;
  }

  // if ((err = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT)) != ESP_OK) {
  if ((err = esp_bt_controller_enable(ESP_BT_MODE_BTDM)) != ESP_OK) {
    if (debug) {
      ESP_LOGE(BT_TAG, "%s enable controller failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    return;
  }

  if ((err = esp_bluedroid_init()) != ESP_OK) {
    if (debug) {
      ESP_LOGE(BT_TAG, "%s initialize bluedroid failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    return;
  }

  if ((err = esp_bluedroid_enable()) != ESP_OK) {
    if (debug) {
      ESP_LOGE(BT_TAG, "%s enable bluedroid failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    return;
  }

  if ((err = esp_bt_gap_register_callback(esp_bt_gap_cb)) != ESP_OK) {
    ESP_LOGE(SPP_TAG, "%s gap register failed: %s\n", __func__,
             esp_err_to_name(err));
    return;
  }

  if ((err = esp_spp_register_callback(esp_spp_cb)) != ESP_OK) {
    ESP_LOGE(SPP_TAG, "%s spp register failed: %s\n", __func__,
             esp_err_to_name(err));
    return;
  }

  if ((err = esp_spp_init(esp_spp_mode)) != ESP_OK) {
    ESP_LOGE(SPP_TAG, "%s spp init failed: %s\n", __func__,
             esp_err_to_name(err));
    return;
  }

#if (CONFIG_BT_SSP_ENABLED == true)
  /* Set default parameters for Secure Simple Pairing */
  esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
  esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
  esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));
#endif

  /*
   * Set default parameters for Legacy Pairing
   * Use variable pin, input pin code when pairing
   */
  esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_VARIABLE;
  esp_bt_pin_code_t pin_code;
  esp_bt_gap_set_pin(pin_type, 0, pin_code);

  ESP_LOGI(
      SPP_TAG, "Own address:[%s]",
      bda2str((uint8_t *)esp_bt_dev_get_address(), bda_str, sizeof(bda_str)));
}

void bt_stop() {
  esp_err_t err;

  if ((err = esp_spp_deinit()) != ESP_OK) {
    ESP_LOGE(SPP_TAG, "SPP deinit failed: %s\n", esp_err_to_name(err));
  }

  if ((err = esp_bluedroid_disable()) != ESP_OK) {
    ESP_LOGE(BT_TAG, "Bluedroid disable failed: %s\n", esp_err_to_name(err));
  }

  if ((err = esp_bluedroid_deinit()) != ESP_OK) {
    ESP_LOGE(BT_TAG, "Bluedroid deinit failed: %s\n", esp_err_to_name(err));
  }

  if ((err = esp_bt_controller_disable()) != ESP_OK) {
    ESP_LOGE(BT_TAG, "BT controller disable failed: %s\n",
             esp_err_to_name(err));
  }

  if ((err = esp_bt_controller_deinit()) != ESP_OK) {
    ESP_LOGE(BT_TAG, "BT controller deinit failed: %s\n",
             esp_err_to_name(err));
  }

  ESP_LOGI(BT_TAG, "Bluetooth stopped");
}

// This callback is called when the controller is ready for sending HCI packets.
static void notify_host_send_available_callback(void) {
  vhci_ready = true;
  ESP_LOGI(BT_TAG, "VHCI host available for sending");
}

// This callback is invoked when the host receives data from the controller.
// For our test, we simply log the received packet length.
static void notify_host_recv_callback(uint8_t *data, uint16_t len) {
  ESP_LOGI(BT_TAG, "VHCI host received %d bytes", len);
}

// Task waits for VHCI readiness and then sends the LE Tx Test command.
static void ble_tx_test_task(void *pvParameter) {
  // Wait until the controller is ready to send HCI commands.
  ESP_LOGI(BT_TAG, "Checking VHCI host availability...");
  
  while (!esp_vhci_host_check_send_available()) {
    vTaskDelay(pdMS_TO_TICKS(100));
  }
  
  ESP_LOGI(BT_TAG, "VHCI is available, starting LE Transmitter Test: Ch %d", ble_tx_channel);

  /* Construct the HCI command packet for LE Transmitter Test:
     Format:
       [0x01]                : HCI Command Packet type
       [0x1E, 0x20]          : Opcode for LE Transmitter Test (little-endian for
     0x201E) [0x03]                : Parameter length (3 bytes) [TX_Channel, :
     TX_Channel (0–39; here 0 corresponds to 2402 MHz) Test_Data_Length,     :
     Test_Data_Length (max is 0x25 for 37 bytes) Packet_Payload]       :
     Packet_Payload (0 for PRBS9 pseudo-random data)
  */
  uint8_t hci_cmd[] = {0x01, 0x1E, 0x20, 0x03, ble_tx_channel, 0x25, 0x00};

  // Note: esp_vhci_host_send_packet() returns void in v4.4.8.
  esp_vhci_host_send_packet(hci_cmd, sizeof(hci_cmd));
  ESP_LOGI(BT_TAG, "LE Transmitter Test command sent");

  // Remain in test mode indefinitely (or until a test end command is sent).
  while (1) {
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

static void ble_rx_test_task(void *pvParameter) {
	char uart_output[128] = {0};
  ESP_LOGI(BT_TAG, "Checking VHCI host availability for LE Receiver Test...");
  sprintf(uart_output, "Checking VHCI host availability for LE Receiver Test...\n\r");
	uart_write_bytes(EX_UART_NUM, (const char *)uart_output, sizeof(uart_output));

  // Wait until the VHCI host is ready to send HCI commands.
  while (!esp_vhci_host_check_send_available()) {
		vTaskDelay(pdMS_TO_TICKS(100));
  }

  // Choose the desired BLE channel for the receiver test.
  // Valid channels are 0 through 39. If you wish to test on one of the
  // advertisement channels, remember that advertisement channels are 37, 38, or 39.

  ESP_LOGI(BT_TAG, "VHCI is available. Sending LE Receiver Test command on channel %d", ble_rx_channel);
	sprintf(uart_output, "VHCI is available. Sending LE Receiver Test command on channel %d\n\r", ble_rx_channel);
	uart_write_bytes(EX_UART_NUM, (const char *)uart_output, sizeof(uart_output));

    /* Construct the HCI command packet for LE Receiver Test:
       Format:
         [0x01]                : HCI Command Packet type
         [0x1D, 0x20]          : Opcode for LE Receiver Test (LE Receiver Test; little-endian for 0x201D)
         [0x01]                : Parameter Length (1 byte)
         [ble_rx_channel]          : Receiver Channel (0–39)
    */
    uint8_t hci_cmd[] = { 0x01, 0x1D, 0x20, 0x01, ble_rx_channel };

    // Send the HCI command packet.
  esp_vhci_host_send_packet(hci_cmd, sizeof(hci_cmd));
  ESP_LOGI(BT_TAG, "LE Receiver Test command sent. Device is now in continuous RX mode on channel %d.", ble_rx_channel);
  sprintf(uart_output, "LE Receiver Test command sent. Device is now in continuous RX mode on channel %d.\n\r", ble_rx_channel);
	uart_write_bytes(EX_UART_NUM, (const char *)uart_output, sizeof(uart_output));

  // At this point, the BLE controller is in receiver test mode.
  // Note: The standard behavior is to count received packets. Data "decoding" isn't provided
  // via the public API—results are typically returned after issuing the LE Test End command.
  // If you require detailed decoding, you would need to process HCI events in your VHCI callback.

  // Remain in test mode indefinitely.
  while (1) {
      vTaskDelay(pdMS_TO_TICKS(100));
  }
}

/* ================================================== */
/* ============= WIFI/ESPNOW FUNCTIONS ============== */
/* ================================================== */
static EventGroupHandle_t s_wifi_event_group = NULL;
static int s_retry_num = 0;

static void event_handler(void *arg, esp_event_base_t event_base,
                          int32_t event_id, void *event_data) {
  if (debug) {
    ESP_LOGI(WIFI_TAG, "Event handler called...");
  }
  if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
    if (debug) {
      ESP_LOGI(WIFI_TAG, "Calling esp_wifi_connect()...");
    }
    esp_wifi_connect();
  } else if (event_base == WIFI_EVENT &&
             event_id == WIFI_EVENT_STA_DISCONNECTED) {
    if (s_retry_num < 11) {
      if (debug) {
        ESP_LOGI(WIFI_TAG, "Calling esp_wifi_connect()...");
      }
      esp_wifi_connect();
      s_retry_num++;
      if (debug) {
        ESP_LOGI(WIFI_TAG, "retry to connect to the AP");
      }
    } else {
      if (debug) {
        ESP_LOGI(WIFI_TAG, "Setting event group bits...");
      }
      xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
    }
    if (debug) {
      ESP_LOGI(WIFI_TAG, "connect to the AP fail");
    }
  } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
    if (debug) {
      ESP_LOGI(WIFI_TAG, "IP event triggered... ");
    }
    ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
    if (debug) {
      ESP_LOGI(WIFI_TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
    }
    s_retry_num = 0;
    xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
  } else {
    if (s_retry_num > 10) {
      if (debug) {
        ESP_LOGI(WIFI_TAG, "Max retry reached!");
      }
      xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
    } else {
      if (debug) {
        ESP_LOGI(WIFI_TAG, "Completed with no eval.");
      }
    }
  }
}

void wifi_start(const char *ssid, const char *password) {
  esp_err_t err;

  if (debug) {
    ESP_LOGI(WIFI_TAG, "Heap before WiFi start: %d", esp_get_free_heap_size());
    ESP_LOGI(WIFI_TAG, "Starting WiFi interface...");
  }
  // Check and delete existing event group
  if (s_wifi_event_group != NULL) {
    vEventGroupDelete(s_wifi_event_group);
  }
  s_wifi_event_group = xEventGroupCreate();

  // Initialize the WiFi stack
  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  if ((err = esp_wifi_init(&cfg)) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s WiFi initialization failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    return;
  }

  // Register event handlers
  if (debug) {
    ESP_LOGI(WIFI_TAG, "Registering event handlers...");
  }
  esp_event_handler_instance_t instance_any_id = NULL;
  esp_event_handler_instance_t instance_got_ip = NULL;
  if ((err = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                 &event_handler, NULL,
                                                 &instance_any_id)) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s event handler registration failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    return;
  }

  if ((err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                 &event_handler, NULL,
                                                 &instance_got_ip)) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s event handler registration failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    return;
  }

  // Set WiFi configuration
  wifi_config_t wifi_config = {
      .sta =
          {
              .ssid = "",
              .password = "",
              .threshold.authmode = WIFI_AUTH_WPA2_PSK,
              .pmf_cfg = {.capable = true, .required = false},
          },
  };

  strncpy((char *)wifi_config.sta.ssid, ssid, sizeof(wifi_config.sta.ssid) - 1);
  strncpy((char *)wifi_config.sta.password, password,
          sizeof(wifi_config.sta.password) - 1);

  if (debug) { ESP_LOGI(WIFI_TAG, "Setting WiFi mode..."); }
  if ((err = esp_wifi_set_mode(WIFI_MODE_STA)) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s set WIFI mode failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    return;
  }

  if (debug) { ESP_LOGI(WIFI_TAG, "Running WiFi configuration..."); }
  if ((err = esp_wifi_set_config(WIFI_IF_STA, &wifi_config)) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s set WIFI config failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    return;
  }

  if (debug) {
    ESP_LOGI(WIFI_TAG, "Connecting to AP...");
  }
  if ((err = esp_wifi_start()) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s set WIFI start failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    return;
  }
  if ((err = esp_wifi_set_ps(WIFI_PS_NONE)) != ESP_OK) {
		if (debug) {
      ESP_LOGE(WIFI_TAG, "%s WIFI power saving disable failed: %s\n", __func__,
               esp_err_to_name(err));
		}
  }

  // Wait for connection
  ESP_LOGI(WIFI_TAG, "Waiting for connection...");
  EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                         WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                         pdFALSE, pdFALSE, portMAX_DELAY);
  ESP_LOGI(WIFI_TAG, "Event group bits: 0x%x", bits);

  if (bits & WIFI_CONNECTED_BIT) {
    wifi_status = 1;	// WiFi Connected!!! Shit yeah!
    nvs_write_int8("wifi_en", 1);
		nvs_write_str("wifi_ssid", ssid);
		nvs_write_str("wifi_passwd", password);
	
		// Start UDP beacon
		beacon_start();
		// Let's start up the ol' TCP server if in debug mode (for now just starting it)
    // if (debug) { 
		xTaskCreate(tcp_cli_task, "tcp_cli", 16384, (void*)AF_INET, 5, NULL);
		// }

    if (debug) {
      ESP_LOGI(WIFI_TAG, "Connected to AP SSID: %s", ssid);
      ESP_LOGI(WIFI_TAG, "Starting mDNS service...");
    }

    if (mdns_init() != ESP_OK) {
      if (debug) {
        ESP_LOGE(WIFI_TAG, "mDNS startup failed. ");
      }
    }
    if (mdns_hostname_set(dev_name) != ESP_OK) {
      if (debug) {
        ESP_LOGE(WIFI_TAG, "Setting mDNS hostname failed. ");
      }
    }
    if (mdns_instance_name_set("RTP Receiver") != ESP_OK) {
      if (debug) {
        ESP_LOGE(WIFI_TAG, "Setting mDNS instance name failed. ");
      }
    }

  } else if (bits & WIFI_FAIL_BIT) {
    ESP_LOGI(WIFI_TAG, "Failed to connect to SSID: %s", ssid);
  } else {
    ESP_LOGE(WIFI_TAG, "UNEXPECTED EVENT");
  }

  // Unregister event handlers
  if ((err = esp_event_handler_instance_unregister(
           IP_EVENT, IP_EVENT_STA_GOT_IP, instance_got_ip)) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s event handler deregistration failed: %s\n",
               __func__, esp_err_to_name(err));
    }
    return;
  }

  if ((err = esp_event_handler_instance_unregister(
           WIFI_EVENT, ESP_EVENT_ANY_ID, instance_any_id)) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s event handler deregistration failed: %s\n",
               __func__, esp_err_to_name(err));
    }
    return;
  }

  if (esp_wifi_set_ps(WIFI_PS_NONE) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "Power save mode disable failed.");
    }
  }

  vEventGroupDelete(s_wifi_event_group);
  s_wifi_event_group = NULL;
  if (debug) {
    ESP_LOGI(WIFI_TAG, "Heap after WiFi start: %d\n", esp_get_free_heap_size());
  }
}

void wifi_stop() {
  esp_err_t err;

	beacon_stop();
  // Disconnect WiFi from AP
  if ((err = esp_wifi_disconnect()) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s disconnect from WIFI AP failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    // return;
  }

  // Stop WiFi
  if ((err = esp_wifi_stop()) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s disable WIFI mode failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    // return;
  }

  // Deinitialize WiFi
  if ((err = esp_wifi_deinit()) != ESP_OK) {
    if (debug) {
      ESP_LOGE(WIFI_TAG, "%s WIFI deinit failed: %s\n", __func__,
               esp_err_to_name(err));
    }
    // return;
  }

  // Reset the retry counter
  s_retry_num = 0;
  wifi_status = 0;
  nvs_write_int8("wifi_en", 0);
  ESP_LOGI(WIFI_TAG, "WiFi stopped.");
}

// ---- WIFI TESTING FUNCTIONS ---- ///
static inline uint8_t prbs9_bit(void) {
    // XOR bit9 and bit5
    uint16_t bit  = ((lfsr9 >> (9-1)) ^ (lfsr9 >> (5-1))) & 0x1;
    lfsr9 = (lfsr9 << 1) | bit;
    return bit;
}

// generate next byte from 8 PRBS9 bits (MSB first)
static uint8_t prbs9_byte(void) {
    uint8_t b = 0;
    for (int i = 0; i < 8; i++) {
        b = (b << 1) | prbs9_bit();
    }
    return b;
}

// This task constructs a valid 802.11 frame and continuously transmits it.
static void wifi_tx_task(void *pvParameter) {
	char *protocol = "g";
    // Build header and frame
	const uint8_t header[HEADER_LEN] = {
        0x08,0x02, 0x00,0x00,
        0xff,0xff,0xff,0xff,0xff,0xff,
        0x12,0x34,0x56,0x78,0x9a,0xbc,
        0x12,0x34,0x56,0x78,0x9a,0xbc,
        0x00,0x00
    };
    uint8_t frame[FRAME_LEN];
    memcpy(frame, header, HEADER_LEN);

	// Set WiFi protocol 
	ESP_LOGI(WIFI_TAG, "Setting TX protocol...\r");
	if (wifi_tx_protocol == 0) {
		protocol = "b";
		ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B));
	} else if (wifi_tx_protocol == 1) {
		protocol = "g";
		ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G));
	} else {
		protocol = "n";
		ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
	}

	// Set WiFi bandwidth
	if (wifi_tx_bw == 1) {
		ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40));
	} else {
		ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));
	}
	
	// Set PHY data rate
	ESP_LOGI(WIFI_TAG, "Setting PHY data rate...\r");
    ESP_ERROR_CHECK(esp_wifi_config_80211_tx_rate(WIFI_IF_STA, phy_rate_table[wifi_tx_phy_rate]));  // <— 54 Mbps OFDM :contentReference[oaicite:0]{index=0}	
    ESP_LOGI(WIFI_TAG, "Starting PRBS‑9 802.11%s TX on Ch %d at %d dBm…\r", protocol, (int)wifi_tx_channel, (int)wifi_tx_power);
    ESP_ERROR_CHECK(esp_wifi_set_channel(wifi_tx_channel, WIFI_SECOND_CHAN_NONE)); // Set WiFi channel                                    // secondary channel.
	ESP_ERROR_CHECK(esp_wifi_set_max_tx_power((char)(wifi_tx_power * 4)));  // ← here 
    while (true) {
        // refill payload with PRBS9 bytes
        for (int i = 0; i < PAYLOAD_LEN; i++) {
            frame[HEADER_LEN + i] = prbs9_byte();
        }

        esp_err_t err = esp_wifi_80211_tx(WIFI_IF_STA, frame, FRAME_LEN, false);
        if (err != ESP_OK) {
			if (err == ESP_ERR_NO_MEM) {
				taskYIELD();    // give Wi‑Fi driver a turn
				continue;       // retry immediately
			} else {
				ESP_LOGE(WIFI_TAG, "tx failed: %d\r", err);
			}
        }
        vTaskDelay(pdMS_TO_TICKS(1));
		get_log_buffer();
    }
}

/*
static void wifi_tx_task(void *pvParameter) {
  ESP_LOGI(TAG, "Setting up data frame header...");
  // Create a 24-byte 802.11 data frame header
  uint8_t header[24] = {
      0x08, 0x02, // Frame Control: Data frame (Type: Data, Subtype: Data)
      0x00, 0x00, // Duration
      0xff, 0xff, 0xff, 0xff, 0xff, 0xff, // Destination MAC: broadcast
      0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc, // Source MAC: dummy address
      0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc, // BSSID: dummy address
      0x00, 0x00                          // Sequence control
  };

  // Prepare a 32-byte pseudo-random payload
  uint8_t payload[32];
  for (int i = 0; i < 32; i++) {
    payload[i] = (uint8_t)(i * 3 + 1);
  }

  // Combine header and payload into one frame buffer
  uint8_t frame[24 + 32];
  memcpy(frame, header, sizeof(header));
  memcpy(frame + sizeof(header), payload, sizeof(payload));

  ESP_LOGI(WIFI_TAG, "Starting 802.11 transmit on WiFi channel #1...");
  while (1) {
    esp_err_t err = esp_wifi_80211_tx(WIFI_IF_STA, frame, sizeof(frame), false);
    if (err != ESP_OK) {
      ESP_LOGE(WIFI_TAG, "Failed to transmit packet: %d", err);
    }
    // Adjust delay as needed; here we use 10 ms between transmissions.
    //vTaskDelay(pdMS_TO_TICKS(10));
  }
}
*/

static void promiscuous_rx_cb(void *buf, wifi_promiscuous_pkt_type_t type) {
    // Cast the received buffer to the Wi‑Fi promiscuous packet type.
    wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t *)buf;

    // Create an item to send to the processing task.
    raw_pkt_item_t item;
    item.len = pkt->rx_ctrl.sig_len; // Use the transmitted packet length information.

    // Allocate memory to hold the packet payload.
    item.buf = malloc(item.len);
    if (item.buf == NULL) {
        ESP_EARLY_LOGE(TAG, "Failed to allocate memory for packet copy");
        return;
    }

    // Copy the packet payload.
    memcpy(item.buf, pkt->payload, item.len);
    item.rx_ctrl = pkt->rx_ctrl;

    // Post the item to the queue from ISR context.
    BaseType_t yield_required = pdFALSE;
    xQueueSendFromISR(raw_pkt_queue, &item, &yield_required);
    if (yield_required == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static void raw_pkt_processing_task(void *pvParameters) {
    raw_pkt_item_t item;
	char uart_output[128] = {0};
    char hexbuf[128];  // Buffer for printing a portion of the data.

    while (1) {
        // Wait indefinitely for a raw packet.
        if (xQueueReceive(raw_pkt_queue, &item, portMAX_DELAY)) {
            ESP_LOGI(TAG, "Received packet, len=%d, rssi=%d", item.len, item.rx_ctrl.rssi);
			sprintf(uart_output, "\n\rReceived packet, len=%d, rssi=%d", item.len, item.rx_ctrl.rssi);
			uart_write_bytes(EX_UART_NUM, (const char *)uart_output, sizeof(uart_output));

            // For debugging, print up to the first few bytes in hex.
            int print_len = (item.len < 32) ? item.len : 32;
            int pos = 0;
            for (int i = 0; i < print_len; i++) {
                pos += snprintf(hexbuf + pos, sizeof(hexbuf) - pos, "%02x ", item.buf[i]);
            }
            ESP_LOGI(TAG, "Packet data (first %d bytes): %s", print_len, hexbuf);

            // Clean up the allocated packet buffer.
            free(item.buf);
        }
    }
}

static void init_promiscuous_mode(void) {
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(promiscuous_rx_cb));
    ESP_LOGI(TAG, "Promiscuous mode enabled; raw frames will be received.");
}


/* ================================================== */
/* ================ RTP FUNCTIONS =================== */
/* ================================================== */
void rtp_stream_task(void *param) {
  // Retrieve the multicast IP and port from the passed-in parameter
  char *multicast_ip = ((char **)param)[0];
  uint16_t port = atoi(((char **)param)[1]);
  char uart_output[128] = {0};

  ESP_LOGI(RTP_TAG, "Starting RTP stream from %s on port %d", multicast_ip,
           port);
  sprintf(uart_output, "\n\rRTP: Starting RTP stream from %s on port %d\n\r",
          multicast_ip, port);
  uart_write_bytes(EX_UART_NUM, (const char *)uart_output, sizeof(uart_output));

  // Create a UDP socket
  int rtp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (rtp_sock < 0) {
    ESP_LOGE(RTP_TAG, "Failed to create socket.");
    strcpy(uart_output, "RTP: Failed to create socket.\n\r");
    uart_write_bytes(EX_UART_NUM, (const char *)uart_output,
                     sizeof(uart_output));
    vTaskDelete(NULL);
    return;
  }

  // Set up the multicast address and port
  struct sockaddr_in dest_addr;
  dest_addr.sin_addr.s_addr = inet_addr(multicast_ip);
  dest_addr.sin_family = AF_INET;
  dest_addr.sin_port = htons(port);

  // Bind the socket to the multicast group and port
  int err = bind(rtp_sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
  if (err < 0) {
    ESP_LOGE(RTP_TAG, "Socket bind failed.");
    strcpy(uart_output, "RTP: Socket bind failed.\n\r");
    uart_write_bytes(EX_UART_NUM, (const char *)uart_output,
                     sizeof(uart_output));
    close(rtp_sock);
    vTaskDelete(NULL);
    return;
  }

  // Join the multicast group
  struct ip_mreq multicast_request;
  multicast_request.imr_multiaddr.s_addr = inet_addr(multicast_ip);
  multicast_request.imr_interface.s_addr = INADDR_ANY;

  err = setsockopt(rtp_sock, IPPROTO_IP, IP_ADD_MEMBERSHIP, &multicast_request,
                   sizeof(multicast_request));
  if (err < 0) {
    ESP_LOGE(RTP_TAG, "Failed to join multicast group.");
    strcpy(uart_output, "RTP: Failed to join multicast group.\n\r");
    uart_write_bytes(EX_UART_NUM, (const char *)uart_output,
                     sizeof(uart_output));
    close(rtp_sock);
    vTaskDelete(NULL);
    return;
  }

  // Set socket receive timeout to prevent indefinite blocking
  struct timeval timeout;
  timeout.tv_sec = 2; // 2-second timeout
  timeout.tv_usec = 0;
  setsockopt(rtp_sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

  char rx_buffer[128]; // Adjust buffer size to fit your expected packet size

  // Loop to receive RTP packets
  while (1) {
    strcpy(uart_output, "RTP: Listening for data...\n\r");
    uart_write_bytes(EX_UART_NUM, (const char *)uart_output,
                     strlen(uart_output));

    int len = recv(rtp_sock, rx_buffer, sizeof(rx_buffer) - 1, 0);
    if (len < 0) {
      sprintf(uart_output, "RTP: Receive failed. Errno: %d\n\r", errno);
      uart_write_bytes(EX_UART_NUM, uart_output, strlen(uart_output));
      // vTaskDelay(50 / portTICK_RATE_MS);  // Delay for 50ms before trying
      // again
    } else {
      sprintf(uart_output, "RTP: Received %d bytes of RTP data.\n\r", len);
      uart_write_bytes(EX_UART_NUM, uart_output, strlen(uart_output));
    }
    vTaskDelay(50 / portTICK_RATE_MS); // delay 10 ms
  }
  // Loop to receive RTP packets
  /*
  while (1) {
    uart_output[128] = 0;
    ESP_LOGE(RTP_TAG, "Socket created. Listing for data...");
    strcpy(uart_output, "RTP: Socket created. Listening for data...\n\r");
    uart_write_bytes(EX_UART_NUM, (const char*) uart_output,
  sizeof(uart_output)); int len = recv(rtp_sock, rx_buffer, sizeof(rx_buffer) -
  1, 0); sprintf(uart_output, "RTP: Received %d bytes of RTP data.", len);
    uart_write_bytes(EX_UART_NUM, (const char*) uart_output,
  sizeof(uart_output)); vTaskDelay(50 / portTICK_RATE_MS);
  // delay 10 ms

    if (len < 0) {
        ESP_LOGE(RTP_TAG, "Receive failed.");
        sprintf(uart_output, "RTP: Receive failed.\n\r");
        uart_write_bytes(EX_UART_NUM, (const char*) uart_output,
  sizeof(uart_output)); break; } else { strcpy(uart_output, "RTP: Some data was
  recieved.\n\r"); uart_write_bytes(EX_UART_NUM, (const char*) uart_output,
  sizeof(uart_output));
    }

    ESP_LOGI(RTP_TAG, "Received %d bytes of RTP data.", len);
    sprintf(uart_output, "RTP: Received %d bytes of RTP data.", len);
    uart_write_bytes(EX_UART_NUM, (const char*) uart_output,
  sizeof(uart_output));
    // Process RTP data here (e.g., store or forward the PCM data)
  }
 */

  // Clean up
  close(rtp_sock);
  vTaskDelete(NULL); // End the task when the stream is complete or stopped
}

// CLI handler for RTP START
void cli_rtp_start(char *multicast_ip, char *port) {
  // Pass multicast IP and port as parameters to the task
  char *params[2];
  params[0] = multicast_ip;
  params[1] = port;

  if (rtp_task_handle == NULL) {
    xTaskCreate(rtp_stream_task, "RTP Stream Task", 8192, params, 5,
                &rtp_task_handle);
    ESP_LOGI(RTP_TAG, "RTP stream task started.");
  } else {
    ESP_LOGI(RTP_TAG, "RTP stream task already running.");
  }
}

// CLI handler for RTP STOP
void cli_rtp_stop() {
  if (rtp_task_handle != NULL) {
    vTaskDelete(rtp_task_handle);
    rtp_task_handle = NULL;
    ESP_LOGI(RTP_TAG, "RTP stream task stopped.");
  } else {
    ESP_LOGI(RTP_TAG, "No RTP stream task running.");
  }
}

/* =========================================== */
/* =========== NET_CTL FUNCTIONS ============= */
/* =========================================== */
void net_ctl_task(void *arg) {
	net_ctl_t request;

	while(1) {
		if (xQueueReceive(net_ctl_queue, &request, portMAX_DELAY) == pdTRUE) {
			switch (request.mode) {
				case NET_MODE_WIFI:
					if (request.enable) {
						if (wifi_status == 0 && bt_status == 0) {
			        wifi_start(request.ssid, request.password);
						} else if (bt_status == 1) {
							ESP_LOGE(WIFI_TAG, "Bluetooth interface is currently enabled.");
			      } else {
						  ESP_LOGE(WIFI_TAG, "WiFi already connected... ");
			      }
					} else {
						//if (wifi_status == 1) {
					  wifi_stop();
						//} else {
						//  ESP_LOGW(WIFI_TAG, "WiFi not connected... ");
						//}
					}
				break;

				case NET_MODE_BT:
					if (request.enable) {
						if (bt_status == 0 && wifi_status == 0) {
							bt_start(bt_cfg);
							bt_status = 1;
							nvs_write_int8("bt_status", (int8_t)1);
						} else {
							if (bt_status == 1) {
								if (debug) { ESP_LOGE(DSP_TAG, "Bluetooth control port already enabled."); }
							} else if (wifi_status == 1) {
								if (debug) { ESP_LOGE(DSP_TAG, "WiFi interface is currently enabled."); }
							}
						}
					} else {
						if (bt_status == 1) {
							bt_stop();
							bt_status = 0;
							nvs_write_int8("bt_status", (int8_t)0);
						} else {
							if (debug) { ESP_LOGE(DSP_TAG, "Bluetooth control port already disabled."); }
						}
					}
				break;
			}
		}
	}
}

/* =========================================== */
/* ============= LEDC FUNCTIONS ============== */
/* =========================================== */
static void ledc_init(void) {
  esp_err_t led_err;
  // Prepare and then apply the LEDC PWM timer configuration
  ledc_timer_config_t ledc_timer = {
      .speed_mode = LEDC_MODE,
      .timer_num = LEDC_TIMER,
      .duty_resolution = LEDC_DUTY_RES,
      .freq_hz = LEDC_FREQUENCY, // Set output frequency at 5 kHz
      .clk_cfg = LEDC_AUTO_CLK};
  led_err = ledc_timer_config(&ledc_timer);
  if (led_err != ESP_OK) {
    if (debug) {
      ESP_LOGE(GPIO_TAG, "LEDC Timer not initialized.");
    }
  }

  // Prepare and then apply the LEDC PWM channel configuration
  ledc_channel_config_t ledc_red = {.speed_mode = LEDC_MODE,
                                    .channel = LEDC_CHANNEL_1,
                                    .timer_sel = LEDC_TIMER,
                                    .intr_type = LEDC_INTR_DISABLE,
                                    .gpio_num = GPIO_OUTPUT_LED1,
                                    .duty = brightness, // Set duty to 0%
                                    .hpoint = 0};

  // Prepare and then apply the LEDC PWM channel configuration
  ledc_channel_config_t ledc_green = {.speed_mode = LEDC_MODE,
                                      .channel = LEDC_CHANNEL_0,
                                      .timer_sel = LEDC_TIMER,
                                      .intr_type = LEDC_INTR_DISABLE,
                                      .gpio_num = GPIO_OUTPUT_LED0,
                                      .duty = 256, // Set duty to 0%
                                      .hpoint = 0};

  led_err = ledc_channel_config(&ledc_red);
  if (led_err != ESP_OK) {
    if (debug) {
      ESP_LOGE(GPIO_TAG, "LED1 channel not initialized.");
    }
  }

  led_err = ledc_channel_config(&ledc_green);
  if (led_err != ESP_OK) {
    if (debug) {
      ESP_LOGE(GPIO_TAG, "LED0 channel not initialized.");
    }
  }
}

// Implement RED LED Fade (statup)
static void led_startup_task(void *pvParameters) {
  int duty = 255;
  uint8_t dir = 0; // 0 for down, 1 for up
  uint8_t inc = 2; // increment

  ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, 256);
  ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);

  while (1) {
    // Ramp RED LED up and down

    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, duty);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);
    vTaskDelay(pdMS_TO_TICKS(10));

    // update the dir flag depending on current duty
    if (duty < 5) {
      dir = 1;
    } else if (duty > 250) {
      dir = 0;
    }
    // increment/decrement the duty... gross
    if (dir == 1) {
      duty += inc;
    } else if (dir == 0) {
      duty -= inc;
    }

    if (ulTaskNotifyTake(pdTRUE, 0)) {
      goto TASK_CLEANUP;
    }

    // Check for notification to stop the task
    if (ulTaskNotifyTake(pdTRUE, 0)) {
      break;
    }
  }

TASK_CLEANUP:
  // Set LED to GREEN when cleaning up
  ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, (256 - brightness));
  ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, 0);
  ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
  ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);

  vTaskDelete(NULL);
}

// Implement GREEN LED Fade (mute)
static void led_mute_task(void *pvParameters) {
  int duty = (256 - brightness);
  int n = 0; // 0 for down, 1 for up

	// Turn off RED
  ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, 0);
  ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);

  while (1) {
    // Ramp GREEN LED up and down

    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);

		duty = 128*(sin(2*pi*0.25*n/LEDC_FREQUENCY)) + 128;
		if (n > 400) {
			n = 0;
		} else {
			n++;
		}

		/*
    // update the dir flag depending on current duty
    if (duty < (256 - brightness)) {
      dir = 1;
    } else if (duty > 254) {
      dir = 0;
    }
    // increment/decrement the duty... gross
    if (dir == 1) {
      duty += inc;
    } else if (dir == 0) {
      duty -= inc;
    }
		*/

    if (ulTaskNotifyTake(pdTRUE, 0)) {
      goto TASK_CLEANUP;
    }

    // Check for notification to stop the task
    if (ulTaskNotifyTake(pdTRUE, 0)) {
      break;
    }
    		
		vTaskDelay(pdMS_TO_TICKS(10));
  }

TASK_CLEANUP:
  // Set LED to GREEN when cleaning up
  ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, (256 - brightness));
  ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, 0);
  ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
  ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);

  vTaskDelete(NULL);
}

// Implement LED Random color "Party Mode"
static void led_party_task(void *pvParameters) {
  uint32_t duty = 0;
  while (1) {
    duty = esp_random() % 256;
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, duty);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);

    duty = esp_random() % 256;
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
    vTaskDelay(pdMS_TO_TICKS(esp_random() % 100));

    if (ulTaskNotifyTake(pdTRUE, 0)) {
      goto TASK_CLEANUP;
    }

    // Check for notification to stop the task
    if (ulTaskNotifyTake(pdTRUE, 0)) {
      break;
    }
  }

TASK_CLEANUP:
  // Set LED to GREEN when cleaning up
  ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, (256 - brightness));
  ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, 0);
  ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
  ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);

  vTaskDelete(NULL);
}

// Implement limiter fade
static void led_limiter_task(void *pvParameters) {
  int red_duty = 0;											// RED starts off
  int green_duty = 256 - brightness;		// GREEN starts on (minus brightness value)
  uint8_t inc = 255 / limiter_led_delay; // increment

  while (1) {
		ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, green_duty);
		ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
		ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, red_duty);
		ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);

    // Ramp RED LED up and and the GREEN LED down
		if (limiter_status >= 1) {
			if (red_duty <= 255) {
				red_duty += inc;
			} else {
				red_duty = 256;
			}

			if (green_duty <= (255 - inc)) {
				green_duty += inc;
			} else {
				green_duty = 256;
			}

    // Ramp GREEN LED up and and the RED LED down
		} else { 
			if (red_duty > inc) {
				red_duty -= inc;
			} else {
				red_duty = 0;
			}

			if (green_duty > (256 - brightness)) {
				green_duty -= inc;
			} else {
				led_ctl(LED_MODE_GREEN);
			}
		}

		vTaskDelay(10 / portTICK_RATE_MS); // delay 1 ms

    if (ulTaskNotifyTake(pdTRUE, 0)) {
      goto TASK_CLEANUP;
    }

    // Check for notification to stop the task
    if (ulTaskNotifyTake(pdTRUE, 0)) {
      break;
    }
  }


TASK_CLEANUP:
  // Set LED to GREEN when cleaning up
  ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, (256 - brightness));
  ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, 0);
  ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
  ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);

  vTaskDelete(NULL);
}

static void led_ctl(led_mode_t mode) {
  int pwm = 0; // PWM value
  ESP_LOGI(DSP_TAG, "led_ctl(): %d", mode);

  switch (mode) {
  case LED_MODE_GREEN:
    if (ledStartupTaskHandle != NULL) {
      xTaskNotifyGive(ledStartupTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    if (ledLimiterTaskHandle != NULL) {
      xTaskNotifyGive(ledLimiterTaskHandle);
      ledLimiterTaskHandle = NULL;
    }

    if (ledPartyTaskHandle != NULL) {
      xTaskNotifyGive(ledPartyTaskHandle);
      ledPartyTaskHandle = NULL;
    }

    if (ledMuteTaskHandle != NULL) {
      xTaskNotifyGive(ledMuteTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    pwm = 256 - brightness;                        // GREEN is inverted
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, pwm); // turn GREEN on
		ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, 0);   // turn RED off
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);
    break;

  case LED_MODE_RED:
    if (ledStartupTaskHandle != NULL) {
      xTaskNotifyGive(ledStartupTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    if (ledLimiterTaskHandle != NULL) {
      xTaskNotifyGive(ledLimiterTaskHandle);
      ledLimiterTaskHandle = NULL;
    }

    if (ledPartyTaskHandle != NULL) {
      xTaskNotifyGive(ledPartyTaskHandle);
      ledPartyTaskHandle = NULL;
    }

    if (ledMuteTaskHandle != NULL) {
      xTaskNotifyGive(ledMuteTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    pwm = brightness;                              // RED is not inverted
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, 256); // turn GREEN off
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, pwm); // turn RED on
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);
    break;

  case LED_MODE_OFF:
    if (ledStartupTaskHandle != NULL) {
      xTaskNotifyGive(ledStartupTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    if (ledPartyTaskHandle != NULL) {
      xTaskNotifyGive(ledPartyTaskHandle);
      ledPartyTaskHandle = NULL;
    }

    if (ledLimiterTaskHandle != NULL) {
      xTaskNotifyGive(ledLimiterTaskHandle);
      ledLimiterTaskHandle = NULL;
    }

    if (ledMuteTaskHandle != NULL) {
      xTaskNotifyGive(ledMuteTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, 255); // turn GREEN off
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, 0);   // turn RED off
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);
    break;

  case LED_MODE_STARTUP:
    if (ledStartupTaskHandle != NULL) {
      xTaskNotifyGive(ledStartupTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    if (ledPartyTaskHandle != NULL) {
      xTaskNotifyGive(ledPartyTaskHandle);
      ledPartyTaskHandle = NULL;
    }

    if (ledLimiterTaskHandle != NULL) {
      xTaskNotifyGive(ledLimiterTaskHandle);
      ledLimiterTaskHandle = NULL;
    }

    if (ledMuteTaskHandle != NULL) {
      xTaskNotifyGive(ledMuteTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    // Start fade color task if not already running
    if (ledStartupTaskHandle == NULL) {
      if (xTaskCreate(led_startup_task, "LED Startup Task", 2048, NULL, 5,
                      &ledStartupTaskHandle) != pdPASS) {
        ledStartupTaskHandle = NULL;
      }
    }
    break;

  case LED_MODE_PARTY:
    if (ledStartupTaskHandle != NULL) {
      xTaskNotifyGive(ledStartupTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    if (ledPartyTaskHandle != NULL) {
      xTaskNotifyGive(ledPartyTaskHandle);
      ledPartyTaskHandle = NULL;
    }

    if (ledLimiterTaskHandle != NULL) {
      xTaskNotifyGive(ledLimiterTaskHandle);
      ledLimiterTaskHandle = NULL;
    }

    if (ledMuteTaskHandle != NULL) {
      xTaskNotifyGive(ledMuteTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    // Start fade color task if not already running
    if (ledPartyTaskHandle == NULL) {
      if (xTaskCreate(led_party_task, "LED Party Task", 2048, NULL, 5,
                      &ledPartyTaskHandle) != pdPASS) {
        ledPartyTaskHandle = NULL;
      }
    }
    break;

  case LED_MODE_LIMITER:
    if (ledStartupTaskHandle != NULL) {
      xTaskNotifyGive(ledStartupTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    if (ledPartyTaskHandle != NULL) {
      xTaskNotifyGive(ledPartyTaskHandle);
      ledPartyTaskHandle = NULL;
    }

    if (ledMuteTaskHandle != NULL) {
      xTaskNotifyGive(ledMuteTaskHandle);
      ledStartupTaskHandle = NULL;
    }
		/*---
		if (ledLimiterTaskHandle != NULL) {
      xTaskNotifyGive(ledLimiterTaskHandle);
      ledLimiterTaskHandle = NULL;
    }
		--- */

    // Start fade color task if not already running
    if (ledLimiterTaskHandle == NULL) {
      if (xTaskCreate(led_limiter_task, "LED Limiter Task", 2048, NULL, 5,
                      &ledPartyTaskHandle) != pdPASS) {
        ledPartyTaskHandle = NULL;
      }
    }
    break;

  case LED_MODE_MUTE:
    if (ledStartupTaskHandle != NULL) {
      xTaskNotifyGive(ledStartupTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    if (ledPartyTaskHandle != NULL) {
      xTaskNotifyGive(ledPartyTaskHandle);
      ledPartyTaskHandle = NULL;
    }

    if (ledLimiterTaskHandle != NULL) {
      xTaskNotifyGive(ledLimiterTaskHandle);
      ledLimiterTaskHandle = NULL;
    }

    if (ledMuteTaskHandle != NULL) {
      xTaskNotifyGive(ledMuteTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    // Start fade color task if not already running
    if (ledStartupTaskHandle == NULL) {
      if (xTaskCreate(led_mute_task, "LED Mute Task", 2048, NULL, 5,
                      &ledMuteTaskHandle) != pdPASS) {
        ledStartupTaskHandle = NULL;
      }
    }
    break;

  case LED_MODE_DIM:
    if (ledStartupTaskHandle != NULL) {
      xTaskNotifyGive(ledStartupTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    if (ledLimiterTaskHandle != NULL) {
      xTaskNotifyGive(ledLimiterTaskHandle);
      ledLimiterTaskHandle = NULL;
    }

    if (ledPartyTaskHandle != NULL) {
      xTaskNotifyGive(ledPartyTaskHandle);
      ledPartyTaskHandle = NULL;
    }

    if (ledMuteTaskHandle != NULL) {
      xTaskNotifyGive(ledMuteTaskHandle);
      ledStartupTaskHandle = NULL;
    }

    pwm = 256 - brightness;																// GREEN is inverted
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_0, 250);				// set GREEN to fixed "dim" state
		ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_1, 0);					// turn RED off
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_1);
    break;

  }
}

/* =========================================== */
/* ============ ASCII FUNCTIONS ============== */
/* =========================================== */

void barefoot_logo(void) {
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)" _________________________________________________________"
                    "_________________________________________\n\r",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)" -----------      -----     -----------  ----------  "
                    "----------   --------    ---------  |--------|\n\r",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)" -  -::::- -    --- __ --   - -::::c --- - -c:::::c -  "
                    "-c:::::c -  -   -  -  -  -   -  -    |  |   \n\r",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)" -  -::::- --  ---      --  - -:   .::-- - -c:::::c -  -  "
                    "      -  -___-  -  -  -___-  -    |  |   \n\r",
      101);
  uart_write_bytes(EX_UART_NUM,
                   (const char *)" __ Cossatot "
                                 "DSP __________________________________________"
                                 "__________________________________________\n\r",
                   101);
  uart_write_bytes(EX_UART_NUM, (const char *)"\n\r", 4);
  uart_write_bytes(EX_UART_NUM, (const char *)"\n\r", 4);
}

void footprint_ascii(void) {
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM"
                    "MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM"
                    "MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMWWNNNXXKK00OOOk"
                    "kxxddoolllccoxk0KXNWMMMMMMMMMMMMMMMMMMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMMMMMMMWWWNNXXXKK00OOOkkxxddoollcc:::;;,,,,,,,,,,,,,,,"
                    ",,,,,,,,,,,,',,,,;;;:lodkO0KXNWMMMMMMMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMNdc:;;;,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,"
                    ",,,,,,,,,,,,'',,,,,,,,,,,,;;;;:cldkNMMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMx,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,','''',,,,,,,,,,"
                    ",,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,cMMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,,,cddxxxxkkkOOOO00k:,,,,,,,,,,,''.............'',,,"
                    ",,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,'oKKKKKKOdddOKKKKKKd,,,,,,,,''....................'"
                    ",,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(EX_UART_NUM,
                   (const char *)"MMMMMd,'dKKKKo.     "
                                 ".oKKKKx,,,,,,''........................',,,,,"
                                 ",,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
                   101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,'dKKK;   ....  cKKKx,,,,,'.........      "
                    ".............',,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char
           *)"MMMMMd,'dKKd  ...'... .OKKx,,,,'.......  "
             ".'codxxdoc,..........',,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char
           *)"MMMMMd,'dKKl  ..cl'... xKKx,,,'......  "
             ".ckOOOOkkkkkOkc.........',,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(EX_UART_NUM,
                   (const char *)"MMMMMd,'dKKk. ....... .0KKd,,'...... "
                                 ".,kOOOkkxddoodxkOk;........,,,,,,'',,,,,,,,,,"
                                 ",,,,,,,,,,,:MMMMM\r\n",
                   101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,'dKKKd.  ...  'OKKKd,,........,O0OOkxd:..   "
                    ".:xkO;.......',,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,'dKKKKOl,...;dKKKKKd,'........O00OOkd'.       "
                    ".dOk........,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,'dKKKKKKKK0KKKKKKKKd,'.......;KK00Okc.         "
                    ",kO;.......,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,'dKKKKOc'...,cOKKKKd,'.......:KKK0Okc.         "
                    ",O0:.......,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,'dKK0l..     ..cKKKd,'........KKKK0Ok.         "
                    "oOO'.......,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,'dKKl..      ...cKKd,,........lKKKK0Ok:.     "
                    ",dO0l.......',,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char
           *)"MMMMMd,'dK0'..      ....OKd,,'........lKKKKK0OOxoodkO00l... "
             "....,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char
           *)"MMMMMd,'dK0'......   ...OKd,,,'........,xKKKKK0000000x;... "
             "....',,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,'dKKl.....   ...,KKd,,,,'.........'lxOKKK0Oxl'...  "
                    "....',,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,'dKKKc.........'OKKd,,,,,'.....................  "
                    ".....',,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,,dKKKKk:.....'l0KKKd,,,,,,'.................  "
                    ".......,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMo,,dKOOOOOOxxxO0KKKKKd,,,,,,,,'......................"
                    "',,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMo,,,dxdxxxxdxOxkOOKK0c,,,,,,,,,,,'...............'',,"
                    ",,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMd,,,,,,,,,,,,,,,,,;;,,,,,,,,,,,,,,,,,''''''''',,,,,,,"
                    ",,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMXc'''''''''''''''''''''''''''',,,,,,,,,,,,,,,,,,,,,,,"
                    ",,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,;c0MMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMMMWNNXXKK00OOkxxddoollcc::;;,,'''''''''''''''''''''''"
                    "''''''''',,''''''''',,,;cldxk0KXWMMMMMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMWWNNXXKK00OOkkxxdoollc"
                    "c::;;,,''...,:loxkOKXNWMMMMMMMMMMMMMMMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM"
                    "MMMMMMMMMWWWMMMMMMMMMMMMMMMMMMMMMMMMMMMMM\r\n",
      101);
  uart_write_bytes(
      EX_UART_NUM,
      (const char *)"MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM"
                    "MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM\r\n",
      101);
  uart_write_bytes(EX_UART_NUM, (const char *)"\n", 1);
}

/* =========================================== */
/* ============= CLI FUNCTIONS =============== */
/* =========================================== */
char *cli(char *rx_buffer) {
  char *text = malloc(128);
  char *cmd = "";
  char *str = "";
  char *ptr;
  char reg[36] = {0};
  char key[36] = {0};
  char voice[36] = {0};
  double param[36] = {0};
  char cmd_buffer[BUF_SIZE] = {0};
  char arg[10][64] = {0};
	int sn = 0;
  // if (debug && !lock) { ESP_LOGW(DSP_TAG, "rx_buffer: %s", rx_buffer); }

  strncpy(cmd_buffer, rx_buffer, sizeof(cmd_buffer) - 1);
  char *token = strtok(rx_buffer, " ");
  int gp = 0;

  set_custom_log_handler();
  reset_log_buffer();
  // carriage return
  if (!lock) {
    uart_write_bytes(EX_UART_NUM, (const char *)"\n\r", 4);
  }

  int i = 0;
  while (token != NULL) {
    if (i == 0) {
      cmd = token;
      token = strtok(NULL, " ");
      // ESP_LOGI(TCP_TAG, "CMD: %s", cmd);
    } else {
      str = token;
      // ESP_LOGI(TCP_TAG, "STR: %s", str);
      reg[i - 1] = (char)atoi(str); // this one is for unsigned char values
      param[i - 1] = (double)strtod(
          str, &ptr); // this one is for signed integer and float parameters
      strncpy(arg[i - 1], str, 63); // string formatted arguments
      token = strtok(NULL, " ");
      // ESP_LOGI(TCP_TAG, "REG[%d]: %d", i, reg[i - 1]);
    }
    i++;
  }

  // === WR: DSP Parameter WRITE command === //
  if (strcmp(cmd, "WR") == 0) {
    // write a single DSP parameter
    if (!lock) {
      /*
        uint16_t addr = (reg[0] << 8) | reg[1];
        uint32_t val = (reg[2] << 24) | (reg[3] << 16) | (reg[4] << 8) | reg[5];
      */

      uint16_t addr = (uint16_t)param[0];
      uint32_t val = (uint32_t)param[1];
      i2c_dsp_param_write(1, addr, val);
      // sprintf(text, "DSP Parameter %d %d %d %d written to address %d %d.",
      // reg[2], reg[3], reg[4], reg[5], reg[0], reg[1]); if (debug) {
      // ESP_LOGW(UART_TAG, "%s", text); }
    }

  // === RD: DSP Parameter READ command === //
  } else if (strcmp(cmd, "RD") == 0) {
    // i2c_dsp_param_read(1, reg, sizeof(reg));
    if (!lock) {
      if (debug && !lock) {
        sprintf(text, "DSP Read not available in SELF-BOOT mode.");
      }
      if (tcp_status > 0) {
        tcp_transmit(sock, text);
      }
      if (debug) {
        ESP_LOGW(UART_TAG, "%s", text);
      }
    }

  // === EEPROM: EEPROM WRITE command === //
  } else if (strcmp(cmd, "EEPROM") == 0) {
    if (!lock) {
      i2c_eeprom_write(1, reg, sizeof(reg));
    }

  // === TCAL608: READ INPUT PORT command === //
  } else if (strcmp(cmd, "EXPR") == 0) {
    if (!lock) {
      int val = i2c_tcal_read(1, (uint8_t) param[0]);
      if (debug) {
        sprintf(text, "%d -> %d",(uint8_t) param[0], val);
        ESP_LOGI(I2C_TAG, "%s", text);
        return get_log_buffer();
      }
    }

  } else if (strcmp(cmd, "EXPW") == 0) {
    if (!lock) {
      int val = i2c_tcal_write(1, (uint8_t) param[0], (uint8_t) param[1]);
      if (debug) {
				if (val == ESP_OK) {
	        sprintf(text, "%d <- %d", (uint8_t) param[0], (uint8_t) param[1]);
		      ESP_LOGI(I2C_TAG, "%s", text);
				} else {
	        sprintf(text, "Error writing to: %d", (uint8_t) param[0]);
		      ESP_LOGE(I2C_TAG, "%s", text);
				}
			  return get_log_buffer();
      }
    }

  // === GPW: GPIO WRITE command === //
  } else if (strcmp(cmd, "GPW") == 0) {
    if (!lock) {
      gpio_write(reg, sizeof(reg));
      sprintf(text, "GPIO Pin %d set to %d.", reg[0], reg[1]);
      if (tcp_status > 0) {
        tcp_transmit(sock, text);
      }
      if (debug) {
        ESP_LOGW(UART_TAG, "%s", text);
      }
    }

  // === GPR: GPIO READ command === //
  } else if (strcmp(cmd, "GPR") == 0) {
    if (!lock) {
      gp = gpio_read(reg, sizeof(reg));
      if (debug) {
        sprintf(text, "GPIO Pin %d is set to %d.", reg[0], gp);
        ESP_LOGW(UART_TAG, "%s", text);
        return get_log_buffer();
      }
    }

  // === SAMPLERATE: Print the current sample rate === //
  } else if (strcmp(cmd, "SAMPLERATE") == 0) {
    if (debug) {
      sprintf(text, "DSP Audio Sample Rate: %d kHz",
              (int)(AUDIO_SAMPLE_RATE / 1000));
      ESP_LOGW(UART_TAG, "%s", text);
      return get_log_buffer();
    }

  // === OPTIME: Print the current operation time since calibration === //
  } else if (strcmp(cmd, "OPTIME") == 0) {
    if (debug) {
      print_optime(optime);
      return get_log_buffer();
    }

  // === CLROPTIME: Reset the current operation time to 0 === //
  } else if (strcmp(cmd, "CLROPTIME") == 0) {
    if (debug && !lock) {
      reset_optime(optime);
      return get_log_buffer();
    }

  // === MUTE: Amplifier MUTE command === //
  } else if (strcmp(cmd, "MUTE") == 0) {
    if (reg[0] == 1) { // MUTE
      gpio_set_level(GPIO_OUTPUT_MUTE, 0); // Pull the amplifier MUTE line LOW
      vTaskDelay(50 / portTICK_RATE_MS);
      led_ctl(LED_MODE_MUTE);
      i2c_dsp_param_write(1, MOD_BST_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_LOW); // Mute the BST output in the DSP
      i2c_dsp_param_write(1, MOD_LFE_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_LOW); // Mute the LFE output in the DSP
      if (debug) {
        sprintf(text, "Audio output muted.");
        ESP_LOGW(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    } else if (reg[0] == 0) { // UNMUTE
      gpio_set_level(GPIO_OUTPUT_MUTE, 1); // Pull the MUTE line HIGH
      vTaskDelay(50 / portTICK_RATE_MS);
      led_ctl(LED_MODE_GREEN);
      i2c_dsp_param_write(1, MOD_BST_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_HIGH); // un-Mute the HF output in the DSP
      i2c_dsp_param_write(1, MOD_LFE_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_HIGH); // un-Mute the HF output in the DSP
      if (debug) {
        sprintf(text, "Audio output un-muted.");
        ESP_LOGI(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    } else if (reg[0] == 2) { // LFE Mute only
      i2c_dsp_param_write(1, MOD_LFE_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_LOW); // Mute the HF output in the DSP
      if (debug) {
        sprintf(text, "LFE Audio output muted.");
        ESP_LOGI(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    } else if (reg[0] == 3) { // BST Mute only
      i2c_dsp_param_write(1, MOD_BST_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_LOW); // Mute the WFR output in the DSP
      if (debug) {
        sprintf(text, "BST Audio output muted.");
        ESP_LOGI(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    } else if (reg[0] == 4) { // Deprecated
      if (debug) {
        sprintf(text, "Err: Invalid option.");
        ESP_LOGE(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    } else if (reg[0] == 5) { // Deprecated
      if (debug) {
        sprintf(text, "Err: Invalid option.");
        ESP_LOGE(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    } else if (reg[0] == 6) { // Deprecated
      if (debug) {
        sprintf(text, "Err: Invalid option.");
        ESP_LOGE(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    }

  // === DVOL: Adjust amount of attenuation of digital input channel === //
  } else if (strcmp(cmd, "DVOL") == 0) {
    if (!lock) {
      set_dsp_gain_level((int) 2, (double) param[0]);
      if (debug) {
        sprintf(text, "Setting digital input channel level to %f dB.", param[0]);
        ESP_LOGW(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    }

  // === XVOL: Adjust amount of attenuation for XLR input in dB === //
  } else if (strcmp(cmd, "XVOL") == 0) {
    if (!lock) {
      set_dsp_gain_level((int) 3, (double) param[0]);
      if (debug) {
        sprintf(text, "Setting output gain level to %f dB.", param[0]);
        ESP_LOGW(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    }

  // === GAIN: Adjust amount of gain for a specified parameter address in dB === //
  } else if (strcmp(cmd, "GAIN") == 0) {
    if (!lock) {
      set_dsp_gain_level((int)param[0], (double)param[1]);
      if (debug) {
        sprintf(text, "Setting gain level to %f dB for channel %d.",
                (double)param[1], (int)param[0]);
        ESP_LOGW(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    }

  // === PHASE: Adjust H(t) output and allpass filter === //
  } else if (strcmp(cmd, "PHASE") == 0) {
    if (!lock) {
      write_dsp_phase_adj((int)param[0], (double)param[1], (double)param[2], (double)param[3]);
      if (debug) {
        sprintf(text, "Setting H(t) to %d at %f Hz.",
                (int)param[0], (double)param[1]);
        ESP_LOGW(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    }

  // === PRINTPHASE: Adjust H(t) output and allpass filter === //
  } else if (strcmp(cmd, "PRINTPHASE") == 0) {
    if (!lock) {
      if (debug) {
				print_dsp_phase_adj();
        return get_log_buffer();
      }
    }

  // === DELAY: Adjust amount of delay in the TWT (1) and MID (2) channel in samples === //
  } else if (strcmp(cmd, "DELAY") == 0) {
    if (!lock) {
      if ((param[0] == 1) || (param[0] == 2)) {
        set_dsp_ch_delay((int) param[0]-1, (int) param[1], (int) param[2]);
        if (debug) {
          sprintf(text, "Setting CH%d delay to %d samples.", (int) param[0], (int) param[1]);
        }
      } else {
        if (debug) {
          sprintf(text, "Invalid delay channel.");
        }
      }

      if (debug) {
        ESP_LOGW(DSP_TAG, "%s", text);
        return get_log_buffer();
      }
    }

  // === INFO: Set one of the info parameters === //
  } else if (strcmp(cmd, "INFO") == 0) {
    if (!lock) {
      if (param[0] == 0) {
        set_dsp_info("SerialNumber", param[1]);
      } else if (param[0] == 1) {
        set_dsp_info("Model", param[1]);
				sn = get_dsp_info(0);							// Get the Serial Number for ID
				set_dev_name(dev_name, param[1], sn);
      } else if (param[0] == 2) {
        set_dsp_info("Speaker", param[1]);
      } else if (param[0] == 3) {
        set_dsp_info("PartNumber", param[1]);
      } else if (param[0] == 4) {
        set_dsp_info("ChannelCount", param[1]);
      } else if (param[0] == 5) {
        set_dsp_info("Calibration", param[1]);
      } else if (param[0] == 6) {
        set_dsp_info("Region", param[1]);
      }
      return get_log_buffer();
    }

  // === LEVEL: Adjust attenuation level === //
  // e.g. LEVEL [GAIN]
  } else if (strcmp(cmd, "LEVEL") == 0) {
    dsp_level_select((double)param[0]);
		current_level = (double) param[0];
    if (debug) {
       //ESP_LOGI(DSP_TAG, "Current Level: %f", (double)current_level);
      sprintf(text, "Level Select: %0.1f dB", (double)param[0]);
      ESP_LOGW(DSP_TAG, "%s", text);
      return get_log_buffer();
    }

  // === DIM: Adjust attenuation level === //
  // e.g. DIM [BOOL]
  } else if (strcmp(cmd, "DIM") == 0) {
    if (param[0] >= 1) { 
			dim_enable = 1;
			dsp_level_select(0);	// -20dB offset handled by dsp_level_select()
			led_ctl(LED_MODE_DIM);
		} else {
			dim_enable = 0;
			dsp_level_select(0);	
			led_ctl(LED_MODE_GREEN);
		}

    if (debug) {
      if (param[0] >= 1) { 
				sprintf(text, "DIM is ON.");
			} else {
				sprintf(text, "DIM is OFF.");
			}
      ESP_LOGW(DSP_TAG, "%s", text);
      return get_log_buffer();
    }

  // === EQ: Adjust Filter parameters for a specified parameter address in dB
  // === // e.g. EQ [NUM] [FREQ] [Q] [GAIN] [BOOST]
  } else if (strcmp(cmd, "EQ") == 0) {
    // if (debug && !lock) {
    if (((int)param[0] > 3) && ((int)param[0] < DSP_MEME_VOICES)) {
      sprintf(voice, "EQ%dN", (int)param[0]);
      write_dsp_meme_filter(voice, (int)param[1], (double)param[2],
                            (double)param[3], (double)param[4],
                            (double)param[5]);
      sprintf(text, "Setting %s for filter %d at %f Hz.", voice, (int)param[1],
              (double)param[2]);
      // sprintf(text, "Deprecated with 96 kHz sample rate.");
    } else {
      sprintf(text, "Invalid voice designation.");
    }

    if (debug) {
      ESP_LOGW(UART_TAG, "%s", text);
      return get_log_buffer();
    }

  // ==== MEME: HIFI Adjust filter ==== //
  } else if (strcmp(cmd, "HIFI") == 0) {
    if (debug && !lock) {
      write_dsp_meme_filter("HiFi", (int)param[0], (double)param[1],
                            (double)param[2], (double)param[3],
                            (double)param[4]);
      sprintf(text, "Setting EQ for filter %d at %f Hz.", (int)param[0],
              (double)param[1]);
      ESP_LOGW(UART_TAG, "%s", text);
			dsp_voice_select(0);
      return get_log_buffer();
    }

  // === XOVR: Adjust crossover parameters === /
  } else if (strcmp(cmd, "XOVR") == 0) {
    ESP_LOGE(UART_TAG, "Err: Deprecated command.");
		/*
    if (debug && !lock) {
      // Check for param[3] in case it wasn't passed and set default to LR24
      // depending on num value
      if (param[3] == 0) {
        switch ((int)param[0]) {
        case 1:
          param[3] = 5;
          break;
        case 2:
          param[3] = 6;
          break;
        case 3:
          param[3] = 5;
          break;
        case 4:
          param[3] = 6;
          break;
        }
      }

      set_dsp_xovr((int)param[0], (double)param[1], (double)param[2],
                   (int)param[3], (int)param[4]);
      sprintf(text, "Setting crossover filter %d at %f Hz of type %d.", (int)param[0],
              (double)param[1], (int)param[3]);
      ESP_LOGW(UART_TAG, "%s", text);
      return get_log_buffer();
    }
		*/

  // === INVERT: invert crossver channel 1 (WFR) //
  } else if (strcmp(cmd, "INVERT") == 0) {
    if (!lock) {
      if (param[0] > 0 && param[0] < 4) {
        if (param[1] == 1) {
          dsp_invert_channel(param[0], param[1]); // Set the channel to non-invert
        } else if (param[1] == -1) {
          dsp_invert_channel(param[0], param[1]); // Set the channel to invert
        } else {
          // invalid parameter, so let's just print it
          if (param[0] == 1) {
            sprintf(text, "INVERT1 %d", inv1);
          } else if (param[0] == 2) {
            sprintf(text, "INVERT2 %d", inv2);
          }
          ESP_LOGW(DSP_TAG, "%s", text);
        }
      } else {
        sprintf(text, "Invalid parameter.");
        ESP_LOGW(DSP_TAG, "%s", text);
      }

      if (debug) {
        return get_log_buffer();
      }
    }

  // ==== LFE: Filter adjust ==== //
  } else if (strcmp(cmd, "LFE") == 0) {
    if (debug && !lock) {
			write_dsp_lfe_filter((int)param[0], (double)param[1]);
      sprintf(text, "Setting %d LFE filter(s) at %f Hz.", (int)param[0], (double)param[1]);
      ESP_LOGW(UART_TAG, "%s", text);
      return get_log_buffer();
    }

  // ==== MEME: FLAT Adjust filter ==== //
  } else if (strcmp(cmd, "BST") == 0) {
    if (debug && !lock) {
      write_dsp_bst_filter((double)param[0]);
      sprintf(text, "Setting BST filter at %f Hz.", (double)param[0]);
      ESP_LOGW(UART_TAG, "%s", text);
      return get_log_buffer();
    }

  // === SW: sets the level select positions //
  } else if (strcmp(cmd, "SW") == 0) {
    if (debug && !lock) {
      set_level_sw_type(reg[0]);
    }

  // ==== MEME: SpOC parameter storage ==== //
  } else if (strcmp(cmd, "SPOC") == 0) {
    ESP_LOGE(UART_TAG, "Err: Deprecated command.");
		/*
    if (debug && !lock) {
      if ((int)param[0] == 1) {
        sprintf(text, "Voice: HIFI distortion parameters stored.");
        write_dsp_meme_spoc(0, (double)param[1], (double)param[2],
                            (int)param[3], (int)param[4]);
      } else if ((int)param[0] == 2) {
        sprintf(text, "Voice: FLAT distortion parameters stored.");
        write_dsp_meme_spoc(3, (double)param[1], (double)param[2],
                            (int)param[3], (int)param[4]);
      } else if ((int)param[0] == 3) {
        sprintf(text, "Voice: OLDSCL distortion parameters stored.");
        write_dsp_meme_spoc(1, (double)param[1], (double)param[2],
                            (int)param[3], (int)param[4]);
      } else if ((int)param[0] == 4) {
        sprintf(text, "Voice: CUBE distortion parameters stored.");
        write_dsp_meme_spoc(2, (double)param[1], (double)param[2],
                            (int)param[3], (int)param[4]);
      } else {
        sprintf(text, "Invalid MEME voicing specified.");
      }

      ESP_LOGW(DSP_TAG, "%s", text);
      return get_log_buffer();
    }
		*/

  // === CLREQ: Clear all EQ parameters === //
  } else if (strcmp(cmd, "CLREQ") == 0) {
    if (!lock) {
      clear_dsp_filters();
    }
    if (debug) {
      ESP_LOGW(UART_TAG, "Clearing all EQ parameters.");
    }

  // === PRINTEQ: Print out all EQ parameters === //
  } else if (strcmp(cmd, "PRINTEQ") == 0) {
    if (debug && !lock) {
      print_dsp_filters(reg[0]);
    }

  // === PRINTGAIN: Print out all gain parameters //
  } else if (strcmp(cmd, "PRINTGAIN") == 0) {
    if (debug && !lock) {
      print_dsp_gain();
    }

  // === PRINTINFO: Print out all stored info parameters //
  } else if (strcmp(cmd, "PRINTINFO") == 0) {
    if (debug && !lock) {
      print_dsp_info();
    }
    return get_log_buffer();

  // === PRINTINFO: Print out all stored info parameters //
  } else if (strcmp(cmd, "PRINTDELAY") == 0) {
    if (debug && !lock) {
      print_dsp_delay();
    }

  // === PRINTXOVR: Print out all stored crossover parameters //
  } else if (strcmp(cmd, "PRINTXOVR") == 0) {
    ESP_LOGE(UART_TAG, "Err: Deprecated command.");
		/* ---
    if ((reg[0] > 0) && (reg[0] < 5)) {
      if (debug && !lock) {
        print_dsp_xovr(reg[0], reg[1]);
      }
    } else {
      if (debug && !lock) {
        ESP_LOGW(UART_TAG, "Invalid crossover designation.");
      }
    }
		*/

  // === PRINTSPOC: Print out all stored DST parameters for specified voicing //
  } else if (strcmp(cmd, "PRINTSPOC") == 0) {
    ESP_LOGE(UART_TAG, "Err: Deprecated command.");
		/*
    if ((reg[0] > 0) && (reg[0] < 5)) {
      if (debug && !lock) {
        if ((int)param[0] == 1) {
          print_dsp_meme_spoc(0);
        } else if ((int)param[0] == 2) {
          print_dsp_meme_spoc(3);
        } else if ((int)param[0] == 3) {
          print_dsp_meme_spoc(1);
        } else if ((int)param[0] == 4) {
          print_dsp_meme_spoc(2);
        } else {
          ESP_LOGW(DSP_TAG, "Invalid MEME voicing specified.");
        }
      }
    } else {
      if (debug && !lock) {
        ESP_LOGW(UART_TAG, "Invalid MEME voicing specified.");
      }
    }
		*/

  // === PRINTSW: print the level select positions //
  } else if (strcmp(cmd, "PRINTSW") == 0) {
    int pos = get_level_sw_type();
    if (debug) {
      ESP_LOGI(DSP_TAG, "Level Sw: %d", (int)pos);
    }

  // === VOICE: set the voice select //
  } else if (strcmp(cmd, "VOICE") == 0) {
    //dsp_voice_select(0);
		ESP_LOGE(UART_TAG, "Err: Deprecated command.");
		/*
		if (reg[0] > 7) {		// No voice modes above 7
			reg[0] = 7;
		}
		*/

  // === LMT: Set limiter parameters === //
  // e.g. LMT [NUM] [THRESH] [RMSTC] [DECAY]
  } else if (strcmp(cmd, "LMT") == 0) {
    if (!lock) {
      if (reg[0] == 1) {
        // OUTPUT Limiter
        set_dsp_limiter((int)reg[0], (int)MOD_LFE_LIMITER_ALG0_THRESHOLD_ADDR,
                        (double)param[1], (double)reg[2], (int)reg[3]);
      } else {
        if (debug) {
          ESP_LOGW(UART_TAG, "Invalid limiter designation.");
        }
      }
      if (debug) {
        ESP_LOGW(UART_TAG, "Limiter parameters updated.");
      }
    }

  // === PRINTLMT: Print limiter parameters === //
  } else if (strcmp(cmd, "PRINTLMT") == 0) {
    if ((reg[0] > 0) && (reg[0] < 4)) {
      if (!lock) {
        print_dsp_limiter(reg[0]);
      }
    } else {
      if (debug) {
        ESP_LOGW(UART_TAG, "Invalid limiter designation.");
      }
    }

  // === LMTDELAY: Set or print limiter LED delay === //
  } else if (strcmp(cmd, "LMTDELAY") == 0) {
		if (param[0] > 0) {
			if (!lock) { set_limiter_led_delay(param[0]); } 
		} else {
			ESP_LOGI(DSP_TAG, "Limiter LED delay: %d ms", limiter_led_delay);
		}
	
  // === LMTMODE: Set or print limiter LED delay === //
  } else if (strcmp(cmd, "LMTMODE") == 0) {
		if (param[0] > 0) {
			if (!lock) { set_limiter_led_mode(param[0]); } 
		} else {
			ESP_LOGI(DSP_TAG, "Limiter LED mode: %d ", limiter_led_mode);
		}
	
  // === LDPROG: Load DSP program into EEPROM //
  } else if (strcmp(cmd, "LDPROG") == 0) {
    if (debug) {
      ESP_LOGW(UART_TAG, "Reloading DSP programming...");
	    uart_write_bytes(EX_UART_NUM, get_log_buffer(), strlen(get_log_buffer())); 
    }
    if (!lock) {
      int prog_size = sizeof(dspProg);
      dsp_load_prog(dspProg, prog_size);
			led_ctl(LED_MODE_OFF);
			led_ctl(LED_MODE_STARTUP);
			// restart(4000);
      if (debug) {
        ESP_LOGI(UART_TAG, "DSP programming complete.");
				uart_write_bytes(EX_UART_NUM, get_log_buffer(), strlen(get_log_buffer())); 
      }
    }

  // === DEBUG: Enable/Disable the debug output //
  } else if (strcmp(cmd, "DEBUG") == 0) {
    if (!lock) {
      set_debug((int32_t)reg[0]);
    }

  // === STATUS: Report unlock (0) or locked (1) status //
  } else if (strcmp(cmd, "STATUS") == 0) {

    if (!lock) {
      if (debug) {
        ESP_LOGW(dev_name, "Lock Status: 0");
      } else {
        esp_log_level_set("*", ESP_LOG_INFO);
        ESP_LOGI(dev_name, "Lock Status: 0");
        esp_log_level_set("*", ESP_LOG_NONE);
      }

    } else {
      if (debug) {
        ESP_LOGW(dev_name, "Lock Status: 1");
      } else {
        esp_log_level_set("*", ESP_LOG_INFO);
        ESP_LOGI(dev_name, "Lock Status: 1");
        esp_log_level_set("*", ESP_LOG_NONE);
      }
    }

  // === LOCK: Enable/Disable DSP programming  //
  } else if (sscanf(cmd_buffer, "LOCK %s", key) == 1) {
    set_lock(key);

  // === KEY: Set the key for OTP encryption  //
  } else if (sscanf(cmd_buffer, "KEY %s", key) == 1) {
    // if (debug) { ESP_LOGW(UART_TAG, "Key entered: %s", key); }
    if (debug) {
      if (!lock) {
        set_key(key);
      } else {
        ESP_LOGW(DSP_TAG, "DSP programming is disabled.");
      }
    }

  // === WIFI: Enables and connects unit as a WiFi station  //
  } else if (strcmp(cmd, "WIFI") == 0) {
		net_ctl_t wifi_request;
    if (debug) { ESP_LOGI(WIFI_TAG, "%s %s %s", arg[0], arg[1], arg[2]); }
    if (strcmp(arg[0], "ON") == 0) {
			wifi_request.mode = NET_MODE_WIFI;
			wifi_request.enable = true;
			wifi_request.ssid = arg[1];
			wifi_request.password = arg[2];
			xQueueSend(net_ctl_queue, &wifi_request, portMAX_DELAY);
    } else if (strcmp(arg[0], "OFF") == 0) {
			wifi_request.mode = NET_MODE_WIFI;
			wifi_request.enable = false;
			xQueueSend(net_ctl_queue, &wifi_request, portMAX_DELAY);
    }

    vTaskDelay(500 / portTICK_RATE_MS); // delay
    return get_log_buffer();

  // === MQUERY: Does mDNS query if WiFi status is 1  //
  } else if (strcmp(cmd, "MQUERY") == 0) {
    if (wifi_status == 1) {
      // Set up query for RTP service
      mdns_result_t *results = NULL;
      esp_err_t err = mdns_query_ptr("_rtp", "_udp", 3000, 20, &results);
      if (err) {
        if (debug) {
          ESP_LOGW(MDNS_TAG, "Query Failed: %s", esp_err_to_name(err));
        }
      }

      if (!results) {
        if (debug) {
          ESP_LOGW(MDNS_TAG, "No services found.");
        }
      } else {
        mdns_result_t *r = results;
        while (r) {
          char multicast_ip[32];
          char port[8];

          // Loop through the TXT records to find multicast IP and port
          mdns_txt_item_t *txt = r->txt;
          for (int i = 0; i < r->txt_count; i++) {
            if (strcmp(txt[i].key, "multicast_ip") == 0) {
              // ESP_LOGI(MDNS_TAG, "Multicast IP: %s", txt[i].value);
              strcpy(multicast_ip, txt[i].value);
            } else if (strcmp(txt[i].key, "port") == 0) {
              // ESP_LOGI(MDNS_TAG, "Port: %s", txt[i].value);
              strcpy(port, txt[i].value);
            }
          }
          if (debug) {
            ESP_LOGI(
                MDNS_TAG, "%s at %s to rtp://%s:%s", r->instance_name,
                ip4addr_ntoa((const ip4_addr_t *)&r->addr->addr.u_addr.ip4),
                multicast_ip, port);
          }
          r = r->next;
        }
        mdns_query_results_free(results);
      }
    } else {
      if (debug) {
        ESP_LOGW(MDNS_TAG, "WiFi interface not connected.");
      }
    }

  // === RTP: starts RTP stream with IP and port  //
  } else if (strcmp(cmd, "RTP") == 0) {
    if (wifi_status == 1) {
      if (debug) {
        ESP_LOGI(RTP_TAG, "%s %s %s", arg[0], arg[1], arg[2]);
      }
      if (strcmp(arg[0], "ON") == 0) {
        if (debug) {
          ESP_LOGI(RTP_TAG, "Starting RTP streaming task... ");
        }
        cli_rtp_start(arg[1], arg[2]);
      } else if (strcmp(arg[0], "OFF") == 0) {
        if (debug) {
          ESP_LOGI(RTP_TAG, "Stoping RTP streaming task... ");
        }
        cli_rtp_stop();
      }
    }

  // === BT: Enables and disables Bluetooth communication  //
  } else if (strcmp(cmd, "BT") == 0) {
		net_ctl_t bt_request;
    if (strcmp(arg[0], "ON") == 0) {
			if (debug) { ESP_LOGI(DSP_TAG, "Enabling Bluetooth control port...");}
			bt_request.mode = NET_MODE_BT;
			bt_request.enable = true;
			xQueueSend(net_ctl_queue, &bt_request, portMAX_DELAY);
    } else if (strcmp(arg[0], "OFF") == 0) {
			if (debug) { ESP_LOGI(DSP_TAG, "Disabling Bluetooth control port..."); }
			bt_request.mode = NET_MODE_BT;
			bt_request.enable = false;
			xQueueSend(net_ctl_queue, &bt_request, portMAX_DELAY);
    }
    return get_log_buffer();

  // === PWM: sets the duty cycle of the PWM control for LEDs  //
  } else if (strcmp(cmd, "PWM") == 0) {
    if (debug) {
      ESP_LOGW(UART_TAG, "Updating LED brightness: %d", (int)param[0]);
    }
    nvs_write_int16("brightness", (int16_t)param[0]);
    brightness = (int)param[0]; // set the brightness value
    led_ctl(LED_MODE_GREEN);    // update the brightness on the LED

  // === LED: Changes the LED mode and behavior.  //
  } else if (strcmp(cmd, "LED") == 0) {
    if (debug) {
      ESP_LOGW(UART_TAG, "Updating LED mode: %d", (int)param[0]);
    }
    if (param[0] == 0) {
      led_ctl(LED_MODE_GREEN);
    } else if (param[0] == 1) {
      led_ctl(LED_MODE_RED);
    } else if (param[0] == 2) {
      led_ctl(LED_MODE_OFF);
    } else if (param[0] == 3) {
      led_ctl(LED_MODE_STARTUP);
    } else if (param[0] == 4) {
      led_ctl(LED_MODE_PARTY);
    } else if (param[0] == 5) {
      led_ctl(LED_MODE_LIMITER);
    } else if (param[0] == 6) {
      led_ctl(LED_MODE_MUTE);
    } else if (param[0] == 7) {
      led_ctl(LED_MODE_DIM);
    } else {
      led_ctl(LED_MODE_OFF);
    }

  // === BOOT: Prints current boot partition  //
  } else if (strcmp(cmd, "BOOT") == 0) {
    running = esp_ota_get_running_partition();
    if (debug) {
      ESP_LOGI(UART_TAG,
               "Running partition type %d subtype %d (offset 0x%08x).",
               running->type, running->subtype, running->address);
    }

  // === RESTART: restarts the ESP32 and DSP system  //
  } else if (strcmp(cmd, "RESTART") == 0) {
    ESP_LOGW(DSP_TAG, "Restarting system...");
    restart(4000);

  // === TESTMODE: Wireless Tx/Rx testing mode  //
  } else if (strcmp(cmd, "TESTMODE") == 0) {
    if (!lock) {
      set_testmode((int32_t)reg[0]);
      ESP_LOGI(DSP_TAG, "Restarting system...");
			restart(4000);
    }

  // === BTTX: BT Transmit testing in TEST mode  //
  } else if (strcmp(cmd, "BTTX") == 0) {
    if (test_mode && !lock) {
	  ble_tx_channel = param[0];
      ESP_LOGI(TAG, "Starting BLE TX test...");
      xTaskCreate(ble_tx_test_task, "ble_tx_test_task", 8192, NULL, 5, NULL);
    }

  // === BTRX: BT Receive testing in TEST mode  //
  } else if (strcmp(cmd, "BTRX") == 0) {
    if (test_mode && !lock) {
	  ble_rx_channel = (uint8_t)param[0];
      ESP_LOGI(TAG, "Starting BLE RX test...");
      xTaskCreate(ble_rx_test_task, "ble_rx_test_task", 8192, NULL, 5, NULL);
    }

  // === WIFITX: WIFI Transmit testing in TEST mode  //
  } else if (strcmp(cmd, "WIFITX") == 0) {
		// Arguments: WIFITX [CHANNEL] [TX_PWR] [MOD] [PHY_RATE] [BW]
    if (test_mode && !lock) {
      ESP_LOGI(TAG, "Starting WIFI TX test...");
			wifi_tx_channel = param[0];
			wifi_tx_power = param[1];
			wifi_tx_protocol = param[2];
			wifi_tx_phy_rate = (int)param[3];
			wifi_tx_bw = param[4];
      vTaskDelay(400 / portTICK_RATE_MS);
      xTaskCreate(wifi_tx_task, "wifi_tx_task", 16304, NULL, 5, NULL);
    }

  // === WIFIRX: WIFI Receive testing in TEST mode  //
  } else if (strcmp(cmd, "WIFIRX") == 0) {
    if (test_mode && !lock) {
	  wifi_rx_channel = param[0];
      ESP_LOGI(TAG, "Starting WIFI RX test...");
	  ESP_ERROR_CHECK( esp_wifi_set_channel((int)wifi_rx_channel, WIFI_SECOND_CHAN_NONE) );

      vTaskDelay(400 / portTICK_RATE_MS);
	  // Create a queue for raw packet items.
	  raw_pkt_queue = xQueueCreate(RAW_PKT_QUEUE_SIZE, sizeof(raw_pkt_item_t));
      if (raw_pkt_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create raw packet queue");
      }

      // Create the processing task to handle raw packets.
      xTaskCreate(raw_pkt_processing_task, "raw_pkt_proc_task", 4096, NULL, 5, NULL);
      // Initialize promiscuous mode to begin receiving raw 802.11 frames.
      init_promiscuous_mode();
    }

  // === OTASTART: Start OTA firmware update  //
  } else if (strcmp(cmd, "OTASTART") == 0) {
    start_time = xTaskGetTickCount(); // get start time
    if (debug) {
      ESP_LOGI(UART_TAG, "Start time: %d", start_time);
    }
    update_partition = esp_ota_get_next_update_partition(NULL);
    if (debug) {
      ESP_LOGI(UART_TAG, "Update partition set with subtype %d at offset 0x%x.",
               update_partition->subtype, update_partition->address);
    }
    assert(update_partition != NULL);

    // Detect the start of binary upload
    if (!binary_upload_started) {
      ota_incoming_bytes = param[0]; // store expected bytes and checksum
      ota_incoming_checksum = param[1];
      configured = esp_ota_get_boot_partition(); // get partition info before
                                                 // starting OTA
      running = esp_ota_get_running_partition();
      if (configured != running) {
        if (debug) {
          ESP_LOGW(UART_TAG,
                   "Configured OTA boot partition at offset 0x%08x, but "
                   "running from offset 0x%08x",
                   configured->address, running->address);
          ESP_LOGW(UART_TAG, "(This can happen if either the OTA boot data or "
                             "preferred boot image become corrupted somehow.)");
        }
      }

      if (debug) {
        ESP_LOGI(UART_TAG,
                 "Running partition type %d subtype %d (offset 0x%08x).",
                 running->type, running->subtype, running->address);
      }
      ota_err = esp_ota_begin(update_partition, OTA_SIZE_UNKNOWN, &ota_handle);
      if ((ota_err != ESP_OK) || (param[0] == 0) || (param[1] == 0)) {
        if (debug) {
          ESP_LOGE(UART_TAG, "Failed to begun update: %d", ota_err);
        }
        binary_upload_started = false;
      } else {
        if (debug) {
          ESP_LOGI(UART_TAG, "OTA update started. Expected %d bytes (CRC %d)",
                   (int)param[0], (int)param[1]);
        }
        binary_upload_started = true;
        uart_state = STATE_BINARY;
        calculated_checksum = 0; // Reset checksum
        image_header_was_checked =
            true; // setting for now. need to flesh out if needed.
      }
    }

  // === OTAEND: Finalize OTA firmware update  //
  } else if (strcmp(cmd, "OTAEND") == 0) {
    if (debug) {
      ESP_LOGI(UART_TAG,
               "Finalizing OTA data. %d bytes recieved of %d expected.",
               binary_file_length, ota_incoming_bytes);
    }
    ota_running_checksum = ota_running_checksum ^ 0xFFFFFFFF;
    if (debug) {
      ESP_LOGI(UART_TAG, "Checksum: %d vs %d", ota_incoming_checksum,
               ota_running_checksum);
    }
    if (binary_file_length < ota_incoming_bytes) {
      if (debug) {
        ESP_LOGE(UART_TAG, "Data stream interrupted. OTA aborted...");
      }
      esp_ota_abort(ota_handle);
			restart(4000);
    } else {
      ota_err = esp_ota_end(ota_handle);
      if (ota_err == ESP_OK) {
        if (debug) {
          ESP_LOGI(UART_TAG,
                   "App image is valid. Setting next boot partition...");
        }
        ota_err = esp_ota_set_boot_partition(update_partition);
        if (ota_err == ESP_OK) {
          if (debug) {
            ESP_LOGI(UART_TAG, "OTA transfer complete. Restarting DSP...");
          }
					restart(4000);
        } else {
          if (debug) {
            ESP_LOGE(UART_TAG, "Error: Could not set boot partition.");
          }
        }
      } else {
        if (debug) {
          ESP_LOGE(UART_TAG, "Error: App image not valid.");
        }
      }
    }

  } else if (strcmp(cmd, "OTA") == 0) {
    ota_args_t *args = calloc(1, sizeof(*args));
    if (debug) { ESP_LOGI(WIFI_TAG, "OTA %s %s", arg[0], arg[1]); }
    snprintf(args->url, sizeof(args->url),
             "http://%s/%d/%s/app.bin", arg[0], get_dsp_info(3), arg[1]);
    if (debug) { ESP_LOGI(WIFI_TAG, "Downloading from %s", args->url); }

		if (xTaskCreate(ota_task, "ota_task", 8192, args, 5, NULL) != pdPASS) {
        free(args);
        return get_log_buffer();
    }
	}

  free(text);
  return get_log_buffer();
}

/* =========================================== */
/* ========= TCP/UDP FUNCTIONS =============== */
/* =========================================== */
void tcp_text(char *buf) {
  strcpy(txt_buffer, buf);
  txt_flag = 1;
}

static void tcp_transmit(const int sock, char *buf) {
  char tx_buffer[128] = "temp array";
  strcpy(tx_buffer, buf);
  if (debug) {
    ESP_LOGI(TCP_TAG, "Buffer content: %s", tx_buffer);
  }
  int len = sizeof(tx_buffer);
  int to_write = len;
  if (debug) {
    ESP_LOGI(TCP_TAG, "Buffer Length: %d", len);
  }
  tx_buffer[len] = 0; // null terminate the buffer

  do {

    len = send(sock, tx_buffer + (len - to_write), to_write, 0);
    if (len < 0) {
      if (debug) {
        ESP_LOGE(TCP_TAG, "Error occurred during sending: errno %d", errno);
      }
    }
    to_write -= len;

  } while (len > 0);
}

static void tcp_cli(const int sock) {
    char rx_buffer[128];
    char cmd_buffer[178];

    int n = snprintf(cmd_buffer, sizeof(cmd_buffer), "Barefoot Cossatot DSP v1.%d SN: %s\r\n", get_dsp_info(5), dev_name);
    if (n > 0) (void)send(sock, cmd_buffer, (size_t)n, 0);

    while (1) {
        int len = recv(sock, rx_buffer, sizeof(rx_buffer), 0);
        if (len <= 0) {
            if (len < 0) {
                ESP_LOGE(TCP_TAG, "Error occurred during RX: errno %d", errno);
            } else {
                ESP_LOGW(TCP_TAG, "Connection closed");
            }
            break;
        }

        rx_buffer[len] = '\0';  // safe C-string for debug / %s usage

        // Build reply and send ONLY the formatted length.
        // out = snprintf(cmd_buffer, sizeof(cmd_buffer), "%s", rx_buffer);
        snprintf(cmd_buffer, sizeof(cmd_buffer), "%s", rx_buffer);
				char *eol = strpbrk(cmd_buffer, "\r\n");
				if (eol) *eol = '\0';
				char *tx_buffer = cli(cmd_buffer);
				int out = (int) strlen(tx_buffer);

        int to_write = out;
        int sent = 0;
        while (to_write > 0) {
            int written = send(sock, tx_buffer + sent, to_write, 0);
            if (written < 0) {
                ESP_LOGE(TCP_TAG, "Error occurred during sending: errno %d", errno);
                break;
            }
            sent += written;
            to_write -= written;
        }
				char prompt[3] = ">> ";
				send(sock, prompt, sizeof(prompt), 0);
    }
}

static void tcp_cli_task(void *pvParameters) {
	int listen_sock = -1;
  char addr_str[128];
  int keepAlive = 1;
  int keepIdle = 10;
  int keepInterval = 10;
  int keepCount = 2000;

	struct sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_port = htons(TCP_CLI_PORT);
	addr.sin_addr.s_addr = htonl(INADDR_ANY);

	listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
	if (listen_sock < 0) {
		ESP_LOGE(TCP_TAG, "socket() failed: errno=%d", errno);
		vTaskDelete(NULL);
	}

	int yes = 1;
	setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

	if (bind(listen_sock, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
		ESP_LOGE(TCP_TAG, "bind() failed: errno=%d", errno);
		close(listen_sock);
		vTaskDelete(NULL);
	}

	if (listen(listen_sock, 1) != 0) {
		ESP_LOGE(TCP_TAG, "listen() failed: errno=%d", errno);
		close(listen_sock);
		vTaskDelete(NULL);
	}

	ESP_LOGI(TCP_TAG, "TCP Interface enabled of port %d", TCP_CLI_PORT);
	ESP_LOGI(TCP_TAG, "Listening...");

	while(1) {
		struct sockaddr_storage source_addr; // Large enough for both IPv4 or IPv6
		socklen_t addr_len = sizeof(source_addr);
		int sock = accept(listen_sock, (struct sockaddr *)&source_addr, &addr_len);
		if (sock < 0) {
			ESP_LOGE(TAG, "Unable to accept connection: errno %d", errno);
			break;
		}  

    // Set tcp keepalive option
    setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &keepAlive, sizeof(int));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE, &keepIdle, sizeof(int));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL, &keepInterval, sizeof(int));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT, &keepCount, sizeof(int));
    // Convert ip address to string
    if (source_addr.ss_family == PF_INET) {
			inet_ntoa_r(((struct sockaddr_in *)&source_addr)->sin_addr, addr_str, sizeof(addr_str) - 1);
    }

    tcp_cli(sock);

    shutdown(sock, 0);
    close(sock);
	}

	close(listen_sock);
	vTaskDelete(NULL);
}

static void udp_beacon_task(void *arg) {
    // Destination: broadcast. (Works on LAN)
    struct sockaddr_in dst = {0};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(BEACON_PORT);
    dst.sin_addr.s_addr = inet_addr("255.255.255.255");

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(UDP_TAG, "socket() failed: errno=%d", errno);
        vTaskDelete(NULL);
        return;
    }

    int yes = 1;
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));

		// int id = get_dsp_info(0);
    int fw = get_dsp_info(5);
		int pn = get_dsp_info(3);

    char msg[128];
    int n = 0;
    // Optional: keep it on-link only (for multicast you’d use IP_MULTICAST_TTL)
    // int ttl = 1; setsockopt(sock, IPPROTO_IP, IP_TTL, &ttl, sizeof(ttl));

    while (s_beacon_run) {
        // Build beacon payload
        // get_dsp_info(0) assumed returns your unique unit ID / model number etc.
				n = snprintf(msg, sizeof(msg),
					"IDENT v=1 id=%s pn=%d optime=%d fw=1.%d",
					dev_name, pn, optime, fw);

        if (n > 0) {
            int err = sendto(sock, msg, n, 0, (struct sockaddr *)&dst, sizeof(dst));
            if (err < 0) {
                //ESP_LOGW(TAG, "sendto() failed: errno=%d", errno);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(BEACON_PERIOD_MS));
    }

    shutdown(sock, 0);
    close(sock);
    vTaskDelete(NULL);
}

static void beacon_start(void) {
    if (s_beacon_task) return; // already running
    s_beacon_run = true;
    xTaskCreatePinnedToCore(udp_beacon_task, "udp_beacon", 4096, NULL, 4, &s_beacon_task, 0);
}

static void beacon_stop(void) {
    if (!s_beacon_task) return;
    s_beacon_run = false;
    // task will self-delete; we just clear the handle once it’s gone.
    // If you want strict cleanup: use a task notification or an event group.
    s_beacon_task = NULL;
}

/* =========================================== */
/* ============= I2S FUNCTIONS ============== */
/* =========================================== */
void i2s_init() {
  // esp_err_t err;
  if (debug) {
    ESP_LOGI(TAG, "Initializing I2S and MCLK...");
  }
  // ---------- Initialize I2S routines --------------- //
  i2s_config_t i2s_config = {
      .mode = I2S_MODE_MASTER | I2S_MODE_TX, // Only TX
      .sample_rate = 96000,
      .bits_per_sample = 32,
      .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT, // 2-channels
      .communication_format = I2S_COMM_FORMAT_STAND_I2S,
      .dma_buf_count = 8,
      .dma_buf_len = 64,
      .intr_alloc_flags = 0,      // Default interrupt priority
      .tx_desc_auto_clear = true, // Auto clear tx descriptor on underflow
      .use_apll = true,
      //.fixed_mclk = DSP_MCLK_FREQ,
      .fixed_mclk = 12288000,
  };

  i2s_driver_install(0, &i2s_config, 0, NULL);
  i2s_pin_config_t pin_config = {
      .bck_io_num = 26,   //.bck_io_num = CONFIG_EXAMPLE_I2S_BCK_PIN,
      .ws_io_num = 22,    //.ws_io_num = CONFIG_EXAMPLE_I2S_LRCK_PIN,
      .data_out_num = 25, //.data_out_num = CONFIG_EXAMPLE_I2S_DATA_PIN,
      .data_in_num = 14   // Not used
  };
  i2s_set_pin(0, &pin_config);        // MCLK pin set
  vTaskDelay(250 / portTICK_RATE_MS); // delay 10 ms
}

/* =========================================== */
/* ============= UART FUNCTIONS ============== */
/* =========================================== */
static void uart_event_task(void *pvParameters) {
  char uart_buffer[128] = {0};
  //char tx_data[LOG_BUFFER_SIZE] = {0};
  uint8_t ota_write_data[RD_BUF_SIZE + 1] = {0};
  uart_event_t event;
  size_t buffered_size;
  //uint8_t *dtmp = (uint8_t *)malloc(RD_BUF_SIZE);
  uint8_t dtmp[RD_BUF_SIZE] = {0};
  // char* ptr;
  // int i = 0;
  // int len = 0;
  int b = 0; // binary upload index counter
  int data_read = 0;
  //const char *reset_sequence = "\033[0m";
  //uart_write_bytes(EX_UART_NUM, "\r     \r", 8);
  //uart_write_bytes(UART_NUM_0, reset_sequence, strlen(reset_sequence));

  for (;;) {
    // Waiting for UART event.
    if (xQueueReceive(uart0_queue, (void *)&event,
                      (portTickType)portMAX_DELAY)) {
      //bzero(dtmp, RD_BUF_SIZE);
      // ESP_LOGI(UART_TAG, "uart[%d] event:", EX_UART_NUM);
      switch (event.type) {
      // Event of UART receving data
      /*We'd better handler data event fast, there would be much more data
      events than other types of events. If we take too much time on data event,
      the queue might be full.*/
      case UART_DATA:
        switch (uart_state) {
        case STATE_ASCII:
          uart_read_bytes(EX_UART_NUM, dtmp, event.size, portMAX_DELAY);
          uart_write_bytes(EX_UART_NUM, (const char *)dtmp, event.size);
          // ptr = strstr((const char*) dtmp,"\r");

          for (int j = 0; j < event.size; j++) {
            if (dtmp[j] == '\b' || dtmp[j] == 0x08) {
              // Handle backspace
              if (strlen(uart_buffer) > 0) {
                uart_buffer[strlen(uart_buffer) - 1] = '\0';
                // Optionally send a backspace character to the UART to handle
                // the console
                uart_write_bytes(EX_UART_NUM, " \b", 2);
              }
            } else if (dtmp[j] == '\r') {
              // Handle carriage return
              uart_write_bytes(EX_UART_NUM, "\n\r\0", 3); // print a new line on the local console
              char *tx_buffer = cli(uart_buffer); // Call the command line interface function
																									// with the input buffer
              // strcpy(tx_data, tx_buffer);
              uart_write_bytes(
                  EX_UART_NUM, tx_buffer,
                  strlen(tx_buffer)); // print a new line on the local console
              if (debug && (test_mode == 0)) {
                uart_write_bytes(EX_UART_NUM, "\n\r>> \0", 7);
              } // print a new line on the local console
              if (debug && (test_mode == 1)) {
                uart_write_bytes(EX_UART_NUM, "\n\rBT_TEST>> \0", 16);
              } // print a new line on the local console
              if (debug && (test_mode == 2)) {
                uart_write_bytes(EX_UART_NUM, "\n\rWIFI_TEST>> \0", 16);
              }                        // print a new line on the local console
              strcpy(uart_buffer, ""); // Clear the buffer
            } else {
              // Normal character input
              strncat(uart_buffer, (char *)&dtmp[j], 1);
            }
          }
          break;

        case STATE_BINARY:
          data_read = uart_read_bytes(EX_UART_NUM, ota_write_data, event.size,
                                      (portTickType)portMAX_DELAY);
          if (data_read > 0 && binary_upload_started == true) {
            // ESP_LOGI(UART_TAG, "Byte Read: \t%d bytes", event.size);
            if (b != (ota_incoming_bytes - 1)) {
              ota_err = esp_ota_write_with_offset(
                  ota_handle, (const void *)ota_write_data, event.size, b);
              if (ota_err == ESP_OK) {
                b = b + event.size;
                // ESP_LOGI(UART_TAG, "Written: \t%d bytes", b);
              } else {
                if (debug) {
                  ESP_LOGE(UART_TAG, "Error writing to OTA partition.");
                }
              }
            }

            if ((event.size == 4) &&
                (memcmp(ota_write_data, ota_end_cmd, 4) == 0)) {
              binary_file_length = b;
              b = 0; // reset binary index counter
              uart_state = STATE_ASCII;
              if (debug) {
                ESP_LOGI(UART_TAG, "Returning to ASCII mode.");
              }
            }
          }
          break;
        }
        break;

      // Event of HW FIFO overflow detected
      case UART_FIFO_OVF:
        if (debug) {
          ESP_LOGI(UART_TAG, "hw fifo overflow");
        }
        // If fifo overflow happened, you should consider adding flow control
        // for your application. The ISR has already reset the rx FIFO, As an
        // example, we directly flush the rx buffer here in order to read more
        // data.
        uart_flush_input(EX_UART_NUM);
        xQueueReset(uart0_queue);
        break;
      // Event of UART ring buffer full
      case UART_BUFFER_FULL:
        if (debug) {
          ESP_LOGI(UART_TAG, "ring buffer full");
        }
        // If buffer full happened, you should consider encreasing your buffer
        // size As an example, we directly flush the rx buffer here in order to
        // read more data.
        uart_flush_input(EX_UART_NUM);
        xQueueReset(uart0_queue);
        break;
      // Event of UART RX break detected
      case UART_BREAK:
        if (debug) {
          ESP_LOGI(UART_TAG, "uart rx break");
        }
        break;
      // Event of UART parity check error
      case UART_PARITY_ERR:
        if (debug) {
          ESP_LOGI(UART_TAG, "uart parity error");
        }
        break;
      // Event of UART frame error
      case UART_FRAME_ERR:
        if (debug) {
          ESP_LOGI(UART_TAG, "uart frame error");
        }
        break;
      // UART_PATTERN_DET
      case UART_PATTERN_DET:
        uart_get_buffered_data_len(EX_UART_NUM, &buffered_size);
        int pos = uart_pattern_pop_pos(EX_UART_NUM);
        if (debug) {
          ESP_LOGI(UART_TAG,
                   "[UART PATTERN DETECTED] pos: %d, buffered size: %d", pos,
                   buffered_size);
        }
        if (pos == -1) {
          // There used to be a UART_PATTERN_DET event, but the pattern position
          // queue is full so that it can not record the position. We should set
          // a larger queue size. As an example, we directly flush the rx buffer
          // here.
          uart_flush_input(EX_UART_NUM);
        } else {
          uart_read_bytes(EX_UART_NUM, dtmp, pos, 100 / portTICK_PERIOD_MS);
          uint8_t pat[PATTERN_CHR_NUM + 1];
          memset(pat, 0, sizeof(pat));
          uart_read_bytes(EX_UART_NUM, pat, PATTERN_CHR_NUM,
                          100 / portTICK_PERIOD_MS);
          // ESP_LOGI(UART_TAG, "read data: %s", dtmp);
          if (debug) {
            ESP_LOGI(UART_TAG, "read pat : %s", pat);
          }
        }
        break;
      // Others
      default:
        if (debug) {
          ESP_LOGI(UART_TAG, "uart event type: %d", event.type);
        }
        break;
      }
    }
  }
  //free(dtmp);
  //dtmp = NULL;
  vTaskDelete(NULL);
}

void clear_uart_input_buffer(uart_port_t uart_num) {
    uint8_t tmp_buf[256];
    int len;
    do {
        len = uart_read_bytes(uart_num, tmp_buf, sizeof(tmp_buf), 20 / portTICK_PERIOD_MS);
    } while (len > 0);
}

static void uart_init() {
  uart_config_t uart_config = {
      .baud_rate = 115200,
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .source_clk = UART_SCLK_APB,
  };

  //uart_driver_install(EX_UART_NUM, BUF_SIZE * 2, BUF_SIZE * 2, 20, &uart0_queue,
  uart_driver_install(EX_UART_NUM, BUF_SIZE, BUF_SIZE, 20, &uart0_queue, 0);
  uart_param_config(EX_UART_NUM, &uart_config);
  uart_set_pin(EX_UART_NUM, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
               UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  uart_enable_pattern_det_baud_intr(EX_UART_NUM, '+', PATTERN_CHR_NUM, 9, 0, 0);
  uart_pattern_queue_reset(EX_UART_NUM, 20);
  clear_uart_input_buffer(EX_UART_NUM);
  uart_flush_input(EX_UART_NUM);
  const char *reset_sequence = "\033[0m";
  uart_write_bytes(EX_UART_NUM, "\r     \r", 8);
  uart_write_bytes(UART_NUM_0, reset_sequence, strlen(reset_sequence));
  xTaskCreate(uart_event_task, "uart_event_task", 8192, NULL, 1, NULL);
}

void set_dev_name(char *dev_name, int mn, int sn) {
	if (mn == 1035001) {
		sprintf(dev_name, "LFE12-%06d", sn);
	/*} else if (mn == 1035301) {
		sprintf(dev_name, "MM26X%d", sn);
	} else if (mn == 1035401) {
		sprintf(dev_name, "MM27X%d", sn);
		*/
	} else {
		sprintf(dev_name, "LFE12-%06d", sn);		// LFE12 is default
	}
}

/* =========================================== */
/* ============== MAIN PROGRAM =============== */
/* =========================================== */
void app_main(void) {
	esp_log_level_set("*", ESP_LOG_NONE);
  dump_ota_partitions();
	ota_mark_valid_if_pending();
  printf("%c%c%c%c", 0x1B, 0x5B, 0x32, 0x4A);

  // Initialize NVS routines 
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    if((err = nvs_flash_erase()) == ESP_OK) {
	    err = nvs_flash_init();
		}
  }

	// Get serial and model number to set the device name
  int sn = get_dsp_info(0);							// Get the Serial Number for ID
  int mn = get_dsp_info(1);							// Get the model number for MEME I/O config
  set_dev_name(dev_name, mn, sn);

  init_debug();
  init_test_mode();
  load_optime();
  xTaskCreate(optime_task, "optime_task", 2048, NULL, 5, NULL);

  // Initialize GPIO Pins 
  if (debug) { ESP_LOGI(TAG, "// ---------- Initialize GPIO Pins ----------------- //"); }
  gpio_config_init(mn); // GPIO Initialization routine

  // Initialize LEDC Pins
  nvs_handle_t my_handle;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);
  if (err != ESP_OK) {
    ESP_LOGE(NVS_TAG, "Error: %s", esp_err_to_name(err));
  }
  err = nvs_get_i16(my_handle, "brightness", &brightness);
  switch (err) {
  case ESP_OK:
    if (debug) {
      ESP_LOGI(NVS_TAG, "Brightness: %d", brightness);
    }
    break;
  case ESP_ERR_NVS_NOT_FOUND:
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error: '%s' not initialized", "Brightness");
      nvs_write_int16("brightness", 250);
      brightness = 250;
    }
    break;
  default:
    if (debug) {
      ESP_LOGE(NVS_TAG, "Error: %s", esp_err_to_name(err));
    }
  }
  ledc_init();
  led_ctl(LED_MODE_STARTUP);

  // Initialize UART routines
  uart_init();
  if (debug) { ESP_LOGI(TAG, "// ---------- Initialize UART routines --------------- //"); }

  // Initialize MCLK on GPIO0 
  if (debug) { ESP_LOGI(TAG, "// ---------- Initialize MCLK on GPIO0 -------------- //"); }
  REG_WRITE(PIN_CTRL, 0b111111110000);
  PIN_FUNC_SELECT(PERIPHS_IO_MUX_GPIO0_U, FUNC_GPIO0_CLK_OUT1);
  gpio_set_level(GPIO_OUTPUT_MUTE, 0);
  i2s_init();

  gpio_set_level(GPIO_OUTPUT_RST, 0); // Let's reset the DSP
  vTaskDelay(100 / portTICK_RATE_MS); // delay 200 ms
  gpio_set_level(GPIO_OUTPUT_RST, 1); // Let's reset the DSP
  vTaskDelay(800 / portTICK_RATE_MS); // delay 200 ms
  //led_ctl(LED_MODE_STARTUP);

  // --------------- BT TEST MODE STARTUP --------------- //
  if (test_mode == 1) {
    // Initialize BT routines.
    esp_err_t ret;
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret != ESP_OK) {
      ESP_LOGE(TAG, "BT controller init failed: %s", esp_err_to_name(ret));
      return;
    }
    ret = esp_bt_controller_enable(ESP_BT_MODE_BTDM);
    if (ret != ESP_OK) {
      ESP_LOGE(TAG, "BT controller enable failed: %s", esp_err_to_name(ret));
      return;
    }

    // Initialize and enable the Bluedroid stack.
    ret = esp_bluedroid_init();
    if (ret != ESP_OK) {
      ESP_LOGE(TAG, "Bluedroid init failed: %s", esp_err_to_name(ret));
      return;
    }
    ret = esp_bluedroid_enable();
    if (ret != ESP_OK) {
      ESP_LOGE(TAG, "Bluedroid enable failed: %s", esp_err_to_name(ret));
      return;
    }

    // Register the VHCI host callback using the fields available in ESP-IDF
    esp_vhci_host_callback_t vhci_host_cb = {
        .notify_host_send_available = notify_host_send_available_callback,
        .notify_host_recv = notify_host_recv_callback};
    esp_vhci_host_register_callback(&vhci_host_cb);

    // Initialize UART routines. 
    if (debug) { ESP_LOGI(TAG, "// ---------- Initialize UART routines --------------- //"); }
		vTaskDelay(100 / portTICK_RATE_MS); // delay 200 ms
    uart_init();

    // -------------- WIFI TEST MODE STARTUP -------------- //
  } else if (test_mode == 2) {
    // Initialize WiFi routines.
    ESP_ERROR_CHECK(esp_netif_init());										// Initialize the network interface
		vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(esp_event_loop_create_default());			// Initialize the TCP/IP stack
		vTaskDelay(pdMS_TO_TICKS(100));												// stack and event loop.
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();	// Initialize WiFi with default config
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
		vTaskDelay(pdMS_TO_TICKS(100));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));		// Set WiFi mode to station
		vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(esp_wifi_start());										// Start WiFi.
		vTaskDelay(pdMS_TO_TICKS(100));

    // Initialize UART routines
    if (debug) { ESP_LOGI(TAG, "// ---------- Initialize UART routines --------------- //"); }
    uart_init();

    // -------------- NORMAL MODE STARTUP ----------------- //
  } else {
    // Initialize BT routines 
    if (debug) { ESP_LOGI(TAG, "// ---------- Initialize BT routines --------------- //"); }
    err = esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
    if (err != ESP_OK) {
      ESP_LOGE(DSP_TAG, "BLE Memory release failed: %s", esp_err_to_name(err));
      err = esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
      if (err != ESP_OK) {
        ESP_LOGE(DSP_TAG, "CLASSIC BT Memory release failed: %s",
        esp_err_to_name(err));
      }
    }
    if (debug) { ESP_LOGI(DSP_TAG, "BT Device name: %s", dev_name); }

    // Initialize WiFi routines 
    if (debug) {ESP_LOGI(TAG, "// ---------- Initialize WIFI routines --------------- //"); }
    if ((err = esp_netif_init()) != ESP_OK) {
      if (debug) {
        ESP_LOGE(WIFI_TAG, "%s initialize controller failed: %s\n", __func__,
                 esp_err_to_name(err));
      }
    } else {
      if (debug) { ESP_LOGI(WIFI_TAG, "Network interface initialized."); }
    }

    if ((err = esp_event_loop_create_default()) != ESP_OK) {
      if (debug) {
        ESP_LOGE(WIFI_TAG, "%s create default event loop failed: %s\n",
                 __func__, esp_err_to_name(err));
      }
    } else {
      if (debug) {
        ESP_LOGI(WIFI_TAG, "WiFi event loop created.");
      }
    }

    // Initialize the network interface
    if (s_netif == NULL) {
      if (debug) {
        ESP_LOGI(WIFI_TAG, "Initializing WiFi station network interface.");
      }
      s_netif = esp_netif_create_default_wifi_sta();
      if (debug) { ESP_LOGI(WIFI_TAG, "Setting hostname: %s", dev_name); }
      err = esp_netif_set_hostname(s_netif, dev_name);
      if (err != ESP_OK) {
        if (debug) {
          ESP_LOGE(WIFI_TAG, "Could not set hostname.");
        }
      }
    }

		// Start the net_ctl_task()
		net_ctl_queue = xQueueCreate(10, sizeof(net_ctl_t));
		xTaskCreatePinnedToCore(
				net_ctl_task, 
				"net_ctl_task", 
				4096, 
				NULL,
				2,
				NULL,
				1);

    // Initialize I2C routines 
    if (debug) { ESP_LOGI(TAG, "// ---------- Initialize I2C routines --------------- //"); }
		vTaskDelay(1000 / portTICK_RATE_MS); // delay 200 ms
    if ((err = i2c_master_init()) != ESP_OK) {
			ESP_LOGW(I2C_TAG, "I2C diver not initialized...");
		}
    vTaskDelay(500 / portTICK_RATE_MS); // delay
		dsp_mute(LED_MODE_STARTUP);
    // Load DSP settings/parameters from NVS
    if (debug) { ESP_LOGI( TAG, "// ---------- Load DSP settings/parameters from NVS ---------- //"); }
    nvs_load_parameters(err);
		dsp_voice_select(0);
    dsp_level_init(); // Grabs value from level select and writes to DSP

    // Enable Audio Output on DSP
    if (debug) { ESP_LOGI(TAG, "// ---------- Enable Audio Output on DSP ----------- //"); }
		if ((mn == 1035001) || (mn == 1035301) || (mn = 1035401)) {
			i2c_tcal_write(1, 69, 0);					// unmask the interrupt pins on the TCAL6408
		}

    vTaskDelay(3000 / portTICK_RATE_MS); // delay
    dsp_unmute();
		gpio_set_level(GPIO_OUTPUT_MUTE, 1); // un-MUTE the amplifier output
    dsp_status = 1;    // load sequqnce finished
    mute_status = 0;

    if (debug) { ESP_LOGI(TAG, "// ---------- Initialization complete -------------- //"); }
    //set_key("AUY17SXERTHI5L7JPSRX3QS1");
    // footprint_ascii(); 
		barefoot_logo();
  }
}
