/*--------------------------------------------------------------------------
Program: 05-0517-02 Buffalo DSP Firmware (Footprint 03 @ 96 kHz)
Version: v1.0.24020801
Purpose: ESP32 Firmware for use with ADAU1701 DSP.

Author: Abram Morphew
Date: 2024.02.08
----------------------------------------------------------------------------*/

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_bt.h"
#include "bt_app_core.h"
#include "bt_app_av.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_spp_api.h"
#include "esp_gap_bt_api.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_crc.h"
#include "esp_flash_partitions.h"
#include "esp_partition.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_now.h"
#include "espnow.h"
#include "esp_crc.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include <lwip/netdb.h>
#include "esp_event.h"
#include "driver/i2s.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "mbedtls/aes.h"
#include "time.h"
#include "sys/time.h"
#include "dsp_rev2a.h"
#include "sigma/buffalo-rev2a_IC_1_PARAM.h"

static const char* I2C_TAG = "I2C";
static const char* GPIO_TAG = "GPIO";
static const char* DSP_TAG = "DSP";
static const char* TCP_TAG = "TCP";
// static const char* WIFI_TAG = "WIFI";
static const char* NVS_TAG = "NVS";
static const char* UART_TAG = "UART";
static const char* SPP_TAG = "SPP";
static const char* TAG = "MAIN";

// I2C Parameters
#define I2C_MASTER_SCL_IO 19               		 /*!< gpio number for I2C master clock */
#define I2C_MASTER_SDA_IO 18               		 /*!< gpio number for I2C master data  */
#define I2C_MASTER_NUM 1				   					   /*!< I2C port number for master dev */
#define I2C_MASTER_FREQ_HZ 400000          		 /*!< I2C master clock frequency */
#define I2C_MASTER_TX_BUF_DISABLE 0            /*!< I2C master doesn't need buffer */
#define I2C_MASTER_RX_BUF_DISABLE 0            /*!< I2C master doesn't need buffer */

// ADAU1701 Parameters
#define I2C_ADAU1701_WRITE 	0x68
#define I2C_ADAU1701_READ 	0x69
#define I2C_EEPROM_WRITE    0xA0
#define ACK_CHECK_EN        0x1                /*!< I2C master will check ack from slave*/
#define ACK_CHECK_DIS       0x0                /*!< I2C master will not check ack from slave */
#define ACK_VAL             0x0                /*!< I2C ack value */
#define NACK_VAL            0x1                /*!< I2C nack value */
#define DSP_CCR             0x081C			  	   // ADAU1701 Core Control Register value
#define DSP_SLD             0x0810				     // ADAU1701 Safeload Data Register
#define DSP_SLA 			      0x0815				     // ADAU1701 Safeload Address Register
#define DSP_PROG_VER		    240020801			     // DSP Program compilation date + revision
#define AUDIO_SAMPLE_RATE 	96000				       // Audio sample rate in Hz
#define MAX_VOLUME 			    8388608				     // Max signed 28-bit value (+1 in 5.23 format)
#define DSP_INVERT_VALUE    8388608				     // Max signed 28-bit value (+1 in 5.23 format)
#define DSP_EQ_FILTERS      0					         // Number of filters in the TweakEQ (deprecated with 96 kHz)
#define DSP_MEME_VOICES     8
#define DSP_MEME_FILTERS    10					       // Number of filters in the TweakEQ
#define DSP_LIMITERS        3					         // Number of limiters in the program
#define DSP_XOVR_FILTERS    4 					       // Number of filters in the TweakEQ
#define DSP_LOW             0                  // Logic LOW for ADAU1701
#define DSP_HIGH            8388608            // Logic HIGH for ADAU1701

// WIFI SoftAP parameters
#define EXAMPLE_ESP_WIFI_SSID      "BAREFOOT"
#define EXAMPLE_ESP_WIFI_PASS      "ZuluGolfXray"
#define EXAMPLE_ESP_MAXIMUM_RETRY  99999999999
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

// ESPNOW Parameters
/*
#define ESPNOW_MAXDELAY 512
static xQueueHandle s_espnow_queue;
static uint8_t s_broadcast_mac[ESP_NOW_ETH_ALEN] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
static uint16_t s_espnow_seq[ESPNOW_DATA_MAX] = { 0, 0 };
static void espnow_deinit(espnow_send_param_t *send_param);
*/

// SPP Paramters
static const esp_spp_mode_t esp_spp_mode = ESP_SPP_MODE_CB;
static const esp_spp_sec_t sec_mask = ESP_SPP_SEC_AUTHENTICATE;
static const esp_spp_role_t role_slave = ESP_SPP_ROLE_SLAVE;
static struct timeval time_old; //time_new,
// static long data_num = 0;

// TCP Client parameters
#define HOST_IP_ADDR "192.168.4.1"
#define PORT 8098

// GPIO Pin pins
#define GPIO_VOICE0				2
#define GPIO_VOICE1				4
#define GPIO_VMON				  5
#define GPIO_TWT_FAULT    13
#define GPIO_TWT_CLIP			14
#define GPIO_LIMITER			15
#define GPIO_PROT				  17
#define GPIO_GP0				  32
#define GPIO_GP1				  33
#define GPIO_GP2				  34
#define GPIO_GP3				  35
#define GPIO_INPUT_PIN_SEL      (1ULL<<GPIO_VOICE0 | 1ULL<<GPIO_VOICE1 | 1ULL<<GPIO_TWT_FAULT | 1ULL<<GPIO_TWT_CLIP | 1ULL<<GPIO_LIMITER |1ULL<<GPIO_PROT | 1ULL<<GPIO_GP0 | 1ULL<<GPIO_GP1 | 1ULL<<GPIO_GP2 | 1ULL<<GPIO_GP3)
#define GPIO_OUTPUT_MUTE				27
#define GPIO_OUTPUT_RST					21      // DSP Reset Pin
#define GPIO_OUTPUT_LED0				23
#define GPIO_OUTPUT_BTIO		 		16
#define GPIO_OUTPUT_MUTE_TWT    12
#define GPIO_OUTPUT_PIN_SEL		  (1ULL<<GPIO_OUTPUT_MUTE | 1ULL<<GPIO_OUTPUT_RST | 1ULL<<GPIO_OUTPUT_LED0 | 1ULL<<GPIO_OUTPUT_BTIO | 1ULL<<GPIO_OUTPUT_MUTE_TWT)
#define ESP_INTR_FLAG_DEFAULT   0
static xQueueHandle gpio_evt_queue = NULL;

// Define UART parameters
#define EX_UART_NUM UART_NUM_0
#define PATTERN_CHR_NUM    (3)         /*!< Set the number of consecutive and identical characters received by receiver which defines a UART pattern*/
#define BUF_SIZE (1024)
#define RD_BUF_SIZE (BUF_SIZE)
#define SPP_BUF_SIZE 128
static QueueHandle_t uart0_queue;

// OTA Variables
#define OTA_PAGE_SIZE 64
uint8_t ack[4] = {0x1a,0x01,0x79,0x5d};
uint8_t ota_end_cmd[4] = {0x4F,0x54,0x41,0x45};
esp_err_t ota_err;
esp_ota_handle_t ota_handle = 0 ;
const esp_partition_t *update_partition = NULL;
const esp_partition_t *configured; // = esp_ota_get_boot_partition();
const esp_partition_t *running; // = esp_ota_get_running_partition();
int binary_file_length = 0;
static bool binary_upload_started = false;
uint32_t calculated_checksum = 0;
bool image_header_was_checked = false;
esp_app_desc_t new_app_info;
uint32_t ota_incoming_checksum = 0;                 // the checksum passed from the uploader
uint32_t ota_running_checksum = 0xFFFFFFFF;         // the running checksum as each page is uploaded
int ota_incoming_bytes = 0;                         // bytes to be uploaded

// UART State
typedef enum {
  STATE_ASCII,
  STATE_BINARY
} uart_state_t;

static uart_state_t uart_state = STATE_ASCII;

// Global DSP System Variables
//char rx_buffer[RD_BUF_SIZE] = "";     // RX buffer for SPP
char dev_name[60]; //= "Footprint03 (XXXXXXXXXXXX)";   // SPP parameter
char spp_buffer[SPP_BUF_SIZE] = {0};
int spp_index = 0;
uint8_t tx_flag = 0;
int sock = 0;
int tcp_status = 0;
int voice_sel = 0;
int mute_status = 1;                  // initialize in a mute state
int dsp_status = 0;                   // DSP ready status flag. 0 => not ready, 1 => ready
int debug = 0;                        // debug enable flag (0 <= disabled, 1 <= enabled)
int lock = 0;                         // lock enable flag (0 <= disabled, 1 <= enabled)
double pi = 3.14159265359;            // Pi!
int inv1 = DSP_INVERT_VALUE;          // invert WFR channel value
int inv2 = DSP_INVERT_VALUE;          // invert TWT channel value
int inv3 = DSP_INVERT_VALUE;          // invert SpOC channel value
double xvol = 0;                      // current XLR level parameter
double spoc_current_level = -40;      // current SPOC level parameter
int spoc_current_mute = 1;            // current SPOC mute status (1 => Muted, 0 => Unmuted)
TickType_t start_time = 0;
int xovr_f0[5] = {0};                // array of crossover frequencies for the channel gains

/* event for handler "bt_av_hdl_stack_up */
enum {
    BT_APP_EVT_STACK_UP = 0,
};

/* handler for bluetooth stack enabled events */
// static void bt_av_hdl_stack_evt(uint16_t event, void *p_param);
static void tcp_transmit(const int sock, char *buf);
char txt_buffer[128];
char txt_flag = 0;

/* =========================================== */
/* ======== ENCRYPTION FUNCTIONS ============= */
/* =========================================== */
void encrypt_one_time_pad(int32_t input, char* key, int32_t* encrypted) {
    int key_len = strlen(key);                                    // Length of key string
    int32_t key_int = 0;                                          // integer value after conversion
    for(int i = 0; i < key_len; i++) {
        key_int = abs((1 + key_int) * (int32_t) key[i]);
    }
    *encrypted = input ^ key_int;
}

void set_key(char* key) {
    int32_t otp = 0;                                                // encrypted output using s/n and key_int
    int32_t sn = 0;                                                 // the serial number
    nvs_handle_t my_handle;
  	esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  	char *nvs_name = malloc(128);

    // retrieve SN
    strcpy(nvs_name, "SerialNumber");
		err = nvs_get_i32(my_handle, nvs_name, &sn);
		switch (err) {
			case ESP_OK:
				encrypt_one_time_pad(sn, key, &otp);                                    // get the one time pad
        if (otp > 0) { err = nvs_set_i32(my_handle, "OneTimePad", otp); }       // write the OTP to NVS
        switch (err) {
    			case ESP_OK:
              if (debug) { ESP_LOGI(NVS_TAG, "OTP written to NVS."); }
              break;
    			default :
            if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
        }
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    nvs_close(my_handle);
    free(nvs_name);
    return;
}

void set_lock(char* key) {
  //esp_log_level_set("*", ESP_LOG_INFO);
  nvs_handle_t my_handle;
	esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
	char *nvs_name = malloc(128);
  int32_t stored_otp = 0;
  int32_t sn = 0;
  int32_t otp = 0;

  // get the otp (one time pad)
  strcpy(nvs_name, "OneTimePad");
  err = nvs_get_i32(my_handle, nvs_name, &stored_otp);
  //ESP_LOGI(NVS_TAG, "Stored OTP: %d", stored_otp);
  if (err == ESP_OK) {
    // get the otp (one time pad)
    strcpy(nvs_name, "SerialNumber");
    err = nvs_get_i32(my_handle, nvs_name, &sn);
    //ESP_LOGI(NVS_TAG, "Stored OTP: %d", stored_otp);
    if (err == ESP_OK) {
      //ESP_LOGI(NVS_TAG, "SerialNumber: %d", sn);
      encrypt_one_time_pad(sn, key, &otp);
      if (otp == stored_otp) {
        lock = !lock;
        if (debug) { ESP_LOGI(DSP_TAG, "Lock status: %d", lock); }
        err = nvs_set_i32(my_handle, "LockStatus", lock);
        if (err == ESP_OK) {
          if (debug) { ESP_LOGI(NVS_TAG, "Lock status saved."); }
        }
      } else {
        if (debug) { ESP_LOGW(DSP_TAG, "Invalid key."); }
      }
    }
  } else {
    if (debug) {ESP_LOGW(DSP_TAG, "Lock not configured.");}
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
    return i2c_driver_install(i2c_master_port, conf.mode, I2C_MASTER_RX_BUF_DISABLE, I2C_MASTER_TX_BUF_DISABLE, 0);
}

static esp_err_t i2c_dsp_param_write(i2c_port_t i2c_num, uint16_t subaddr, int value) {
	uint8_t subaddr_h = (uint8_t) (subaddr >> 8);			// first 8 bits
	uint8_t subaddr_l = (uint8_t) (subaddr & 0x00FF);		// last 8 bits
	//ESP_LOGI(I2C_TAG, "Input value: %d", value);

	uint8_t data[4];
	data[0] = (uint8_t) (value >> 24);
	data[1] = (uint8_t) ((value & 0x00FF0000) >> 16);
	data[2] = (uint8_t) ((value & 0x0000FF00) >> 8);
	data[3] = (uint8_t)  (value & 0x000000FF);
	/* ---- spit out the bytes to the log
	for (int i=0; i<sizeof(data);i++) {
		ESP_LOGI(I2C_TAG, "Data read: %d...", data[i]);
	}
	*/
  i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  // 1). Load data into DSP_SLD register
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);			// ADAU1701 register address (Read bit enabled)
  i2c_master_write_byte(cmd, (uint8_t) (DSP_SLD >> 8), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, (uint8_t) (DSP_SLD & 0x00FF), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN);							// null value
  for (int i=0; i<sizeof(data);i++) {
  	i2c_master_write_byte(cmd, data[i], ACK_CHECK_EN);
  }
  i2c_master_stop(cmd);
  esp_err_t ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
  i2c_cmd_link_delete(cmd);

  // 2). Load data into DSP_SLA register
  cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);			// ADAU1701 register address (Read bit enabled)
  i2c_master_write_byte(cmd, (uint8_t) (DSP_SLA >> 8), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, (uint8_t) (DSP_SLA & 0x00FF), ACK_CHECK_EN);
  i2c_master_write_byte(cmd, subaddr_h, ACK_CHECK_EN);					// sub address high
  i2c_master_write_byte(cmd, subaddr_l, ACK_CHECK_EN);					// sub address low
  i2c_master_stop(cmd);
  ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
  i2c_cmd_link_delete(cmd);

  // 3). Update DSP_CCR register to load data
  cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
	i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);			// ADAU1701 register address (Read bit enabled)
	i2c_master_write_byte(cmd, (uint8_t) (DSP_CCR >> 8), ACK_CHECK_EN);
	i2c_master_write_byte(cmd, (uint8_t) (DSP_CCR & 0x00FF), ACK_CHECK_EN);
	i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN);							// sub address high
  if (AUDIO_SAMPLE_RATE == 96000) {
    i2c_master_write_byte(cmd, 0x3D, ACK_CHECK_EN);							// sub address low (3C for 48kHz, 3D for 96kHz)
  } else {
    i2c_master_write_byte(cmd, 0x3C, ACK_CHECK_EN);							// sub address low (3C for 48kHz, 3D for 96kHz)
  }

	i2c_master_stop(cmd);
	ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
	i2c_cmd_link_delete(cmd);

	if (ret == ESP_OK) {
    if (debug) {
		    // ESP_LOGI(DSP_TAG, "Addr: %d Value: %d", subaddr, value);
    }
          /* --- Display each byte for debug -------
	    		ESP_LOGI(I2C_TAG, "Data[3]: 0x%02x...", data[3]);
	    		ESP_LOGI(I2C_TAG, "Data[2]: 0x%02x...", data[2]);
	    		ESP_LOGI(I2C_TAG, "Data[1]: 0x%02x...", data[1]);
	    		ESP_LOGI(I2C_TAG, "Data[0]: 0x%02x...", data[0]);
          ----------------------------------------- */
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

	for(int i = 0; i < size; i++) {
		subaddr_h = (uint8_t) ((subaddr + i) >> 8);			// first 8 bits
		subaddr_l = (uint8_t) ((subaddr + i) & 0x00FF);		// last 8 bits
		//ESP_LOGI(I2C_TAG, "Input value: %d", value);

		data[0] = (uint8_t) (value[i] >> 24);
		data[1] = (uint8_t) ((value[i] & 0x00FF0000) >> 16);
		data[2] = (uint8_t) ((value[i] & 0x0000FF00) >> 8);
		data[3] = (uint8_t)  (value[i] & 0x000000FF);
		/* ---- spit out the bytes to the log
		for (int i=0; i<sizeof(data);i++) {
			ESP_LOGI(I2C_TAG, "Data read: %d...", data[i]);
		}
		*/

		// 1). Load data into DSP_SLD register
		cmd = i2c_cmd_link_create();
		i2c_master_start(cmd);
		i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);			// ADAU1701 register address (Read bit enabled)
		i2c_master_write_byte(cmd, (uint8_t) ((DSP_SLD + i) >> 8), ACK_CHECK_EN);
		i2c_master_write_byte(cmd, (uint8_t) ((DSP_SLD + i) & 0x00FF), ACK_CHECK_EN);
		i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN);							// null value
		for (int i=0; i < sizeof(data); i++) {
			i2c_master_write_byte(cmd, data[i], ACK_CHECK_EN);
		}
		i2c_master_stop(cmd);
		ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
		i2c_cmd_link_delete(cmd);

		// 2). Load data into DSP_SLA register
		cmd = i2c_cmd_link_create();
		i2c_master_start(cmd);
		i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);			// ADAU1701 register address (Read bit enabled)
		i2c_master_write_byte(cmd, (uint8_t) ((DSP_SLA + i) >> 8), ACK_CHECK_EN);
		i2c_master_write_byte(cmd, (uint8_t) ((DSP_SLA + i) & 0x00FF), ACK_CHECK_EN);
		i2c_master_write_byte(cmd, subaddr_h, ACK_CHECK_EN);					// WFR address high
		i2c_master_write_byte(cmd, subaddr_l, ACK_CHECK_EN);					// WFR address low
		i2c_master_stop(cmd);
		ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
		i2c_cmd_link_delete(cmd);

	}

  // 3). Update DSP_CCR register to load data
  cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
	i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);			// ADAU1701 register address (Read bit enabled)
	i2c_master_write_byte(cmd, (uint8_t) (DSP_CCR >> 8), ACK_CHECK_EN);
	i2c_master_write_byte(cmd, (uint8_t) (DSP_CCR & 0x00FF), ACK_CHECK_EN);
	i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN);							// WFR address high
  if (AUDIO_SAMPLE_RATE == 96000) {
    i2c_master_write_byte(cmd, 0x3D, ACK_CHECK_EN);							// sub address low (3C for 48kHz, 3D for 96kHz)
  } else {
    i2c_master_write_byte(cmd, 0x3C, ACK_CHECK_EN);							// sub address low (3C for 48kHz, 3D for 96kHz)
  }
	i2c_master_stop(cmd);
	ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
	i2c_cmd_link_delete(cmd);

	if (ret == ESP_OK) {
		//ESP_LOGI(DSP_TAG, "Addr: %d Value: %d", subaddr, value);
    if(debug) {
        //ESP_LOGI(DSP_TAG, "Wrote 20 bytes at starting Addr: %d", subaddr);
    }

	} else {
    if (debug) {
      ESP_LOGE(DSP_TAG, "WR ERR Addr: %d Value: %d", subaddr, value[0]);
    }
	}
    return ret;
}

static esp_err_t i2c_dsp_xovr_write(i2c_port_t i2c_num, uint16_t subaddr, int *value, int size) {
	esp_err_t ret;
	i2c_cmd_handle_t cmd;
	uint8_t subaddr_h = 0;
	uint8_t subaddr_l = 0;
	uint8_t data[4];
	int temp[size];

	for(int i = 0; i < size; i++) {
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

	for(int i = 0; i < size; i++) {
		subaddr_h = (uint8_t) ((subaddr + i) >> 8);			// first 8 bits
		subaddr_l = (uint8_t) ((subaddr + i) & 0x00FF);		// last 8 bits
		//ESP_LOGI(I2C_TAG, "Coeff %d: %d", i, temp[i]);

		data[0] = (uint8_t) (temp[i] >> 24);
		data[1] = (uint8_t) ((temp[i] & 0x00FF0000) >> 16);
		data[2] = (uint8_t) ((temp[i] & 0x0000FF00) >> 8);
		data[3] = (uint8_t)  (temp[i] & 0x000000FF);
		/* ---- spit out the bytes to the log
		for (int i=0; i<sizeof(data);i++) {
			ESP_LOGI(I2C_TAG, "Data read: %d...", data[i]);
		}
		*/

		// 1). Load data into DSP_SLD register
		cmd = i2c_cmd_link_create();
		i2c_master_start(cmd);
		i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);			// ADAU1701 register address (Read bit enabled)
		i2c_master_write_byte(cmd, (uint8_t) ((DSP_SLD + i) >> 8), ACK_CHECK_EN);
		i2c_master_write_byte(cmd, (uint8_t) ((DSP_SLD + i) & 0x00FF), ACK_CHECK_EN);
		i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN);							// null value
		for (int i=0; i < sizeof(data); i++) {
			i2c_master_write_byte(cmd, data[i], ACK_CHECK_EN);
		}
		i2c_master_stop(cmd);
		ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
		i2c_cmd_link_delete(cmd);

		// 2). Load data into DSP_SLA register
		cmd = i2c_cmd_link_create();
		i2c_master_start(cmd);
		i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);			// ADAU1701 register address (Read bit enabled)
		i2c_master_write_byte(cmd, (uint8_t) ((DSP_SLA + i) >> 8), ACK_CHECK_EN);
		i2c_master_write_byte(cmd, (uint8_t) ((DSP_SLA + i) & 0x00FF), ACK_CHECK_EN);
		i2c_master_write_byte(cmd, subaddr_h, ACK_CHECK_EN);					// WFR address high
		i2c_master_write_byte(cmd, subaddr_l, ACK_CHECK_EN);					// WFR address low
		i2c_master_stop(cmd);
		ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
		i2c_cmd_link_delete(cmd);

	}

  // 3). Update DSP_CCR register to load data
  cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
	i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);			// ADAU1701 register address (Read bit enabled)
	i2c_master_write_byte(cmd, (uint8_t) (DSP_CCR >> 8), ACK_CHECK_EN);
	i2c_master_write_byte(cmd, (uint8_t) (DSP_CCR & 0x00FF), ACK_CHECK_EN);
	i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN);							  // sub address high
  if (AUDIO_SAMPLE_RATE == 96000) {
    i2c_master_write_byte(cmd, 0x3D, ACK_CHECK_EN);							// sub address low (3C for 48kHz, 3D for 96kHz)
  } else {
    i2c_master_write_byte(cmd, 0x3C, ACK_CHECK_EN);							// sub address low (3C for 48kHz, 3D for 96kHz)
  }
	i2c_master_stop(cmd);
	ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
	i2c_cmd_link_delete(cmd);

	if (ret == ESP_OK) {
		//ESP_LOGI(DSP_TAG, "Addr: %d Value: %d", subaddr, value);
    if(debug) {
        //ESP_LOGI(DSP_TAG, "Wrote 20 bytes at starting Addr: %d", subaddr);
    }
	    		/*
	    		ESP_LOGI(I2C_TAG, "Data[3]: 0x%02x...", data[3]);
	    		ESP_LOGI(I2C_TAG, "Data[2]: 0x%02x...", data[2]);
	    		ESP_LOGI(I2C_TAG, "Data[1]: 0x%02x...", data[1]);
	    		ESP_LOGI(I2C_TAG, "Data[0]: 0x%02x...", data[0]);
	    		*/
	} else {
    if (debug) {
      ESP_LOGE(DSP_TAG, "WR ERR Addr: %d Value: %d", subaddr, value[0]);
    }
	}
    return ret;
}

static esp_err_t i2c_eeprom_write(i2c_port_t i2c_num, char *buff, int buff_size) {
	// buff: pointer to array containing the program data
	int b = 0;	// byte count per page
	i2c_cmd_handle_t cmd;
	esp_err_t ret = 0;

	for (int i=0; i<buff_size;i++) {
		if (b == 0) {
			//ESP_LOGI(I2C_TAG, "EEPROM: Setting up new page of %d bytes.", (buff_size - 2));
			uint8_t subaddr_h = (uint8_t) buff[0];		// first 8 bits
			uint8_t subaddr_l = (uint8_t) buff[1];		// last 8 bits

			// 1) First time through the buffer, so lets write start a write to the EEPROM
			cmd = i2c_cmd_link_create();
			i2c_master_start(cmd);
			i2c_master_write_byte(cmd, I2C_EEPROM_WRITE, ACK_CHECK_EN);	// ADAU1701 register address (Read bit enabled)
			i2c_master_write_byte(cmd, (uint8_t) subaddr_h, ACK_CHECK_EN);
			i2c_master_write_byte(cmd, (uint8_t) subaddr_l, ACK_CHECK_EN);
			b++;
		} else if (b == 1) {
			b++; 	// just increment and move on since this byte is already accounted for where b == 0
		} else if ((b > 1) && (b < 33)) {
			// 2) Write the WFRsequent byte for this page
			//ESP_LOGI(I2C_TAG, "EEPROM - Adding byte (0x%02x)", buff[i]);
			i2c_master_write_byte(cmd, (uint8_t) buff[i], ACK_CHECK_EN);
			b++;
		} else if (b == 33) {
			i2c_master_write_byte(cmd, (uint8_t) buff[i], ACK_CHECK_EN); // 34th byte
			//ESP_LOGI(I2C_TAG, "EEPROM: Finishing page...");
			// 3) 32 bytes have been transmitted, so let's start another page
			i2c_master_stop(cmd);
			ret = i2c_master_cmd_begin(i2c_num, cmd, 10 / portTICK_RATE_MS);
			i2c_cmd_link_delete(cmd);
			b = 0;	//reset the byte counter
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

/*
static esp_err_t i2c_dsp_param_read(i2c_port_t i2c_num, uint8_t subaddr, uint8_t* data_rd, size_t size)
{
    if (size == 0) {
        return ESP_OK;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);	// ADAU1701 register address (Read bit enabled)
    i2c_master_write_byte(cmd, 0x00, ACK_CHECK_EN);
    i2c_master_write_byte(cmd, subaddr, ACK_CHECK_EN);
    i2c_master_write_byte(cmd, I2C_ADAU1701_READ, ACK_CHECK_EN);
    if (size > 1) {
        i2c_master_read(cmd, data_rd, size - 1, ACK_VAL);
    }
    i2c_master_read_byte(cmd, data_rd + size - 1, NACK_VAL);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(i2c_num, cmd, 1000 / portTICK_RATE_MS);
    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t i2c_dsp_param_read(i2c_port_t i2c_num, char *buff, int buff_size)
{
	uint8_t subaddr_h = (uint8_t) buff[0];			// first 8 bits
	uint8_t subaddr_l = (uint8_t) buff[1];		// last 8 bits
	uint8_t data[4] = {};										// read bytes into data
	ESP_LOGI(I2C_TAG, "subaddr_h: 0x%02x", subaddr_h);
	ESP_LOGI(I2C_TAG, "subaddr_l: 0x%02x", subaddr_l);


    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, I2C_ADAU1701_WRITE, ACK_CHECK_EN);	// ADAU1701 register address (Read bit enabled)
    i2c_master_write_byte(cmd, subaddr_h, ACK_CHECK_EN);					// WFR address high
    i2c_master_write_byte(cmd, subaddr_l, ACK_CHECK_EN);					// WFR address low
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(i2c_num, cmd, 100 / portTICK_RATE_MS);
    i2c_cmd_link_delete(cmd);

    if (ret == ESP_OK) {
    	cmd = i2c_cmd_link_create();
    	i2c_master_start(cmd);
    	i2c_master_write_byte(cmd, I2C_ADAU1701_READ, ACK_CHECK_EN);	// ADAU1701 register address (Read bit enabled)
    	i2c_master_read_byte(cmd, &data[3], ACK_VAL);
    	i2c_master_read_byte(cmd, &data[2], ACK_VAL);
    	i2c_master_read_byte(cmd, &data[1], ACK_VAL);
    	i2c_master_read_byte(cmd, &data[0], NACK_VAL);
    	i2c_master_stop(cmd);
    	ret = i2c_master_cmd_begin(i2c_num, cmd, 100 / portTICK_RATE_MS);
    	i2c_cmd_link_delete(cmd);

    	if (ret == ESP_OK) {
    	} else {
    		ESP_LOGI(I2C_TAG, "No data read from DSP... ");
    	}
    } else {
    	ESP_LOGE(I2C_TAG, "Error writing command to DSP...");
    }

    return ret;
}
*/

/* =========================================== */
/* ========= FILTER COEFF FUNCTIONS ========== */
/* =========================================== */
int fixtoint(double input) {
	// convert AD 5.23 fixed value to 28-bit signed integer value
	int convert = 0;
	convert = (input * pow(2,23));
	return convert;
}

void butter12_hpf(int *coeff, double f0, double gain) {
  double w =  (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double alpha = sn * sqrt(2) / 2;                             // 1/sqrt(2) is Q of 0.7071106781187
  double a0 = 1 + alpha;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double) (1 + cs) * (Ag / (2* a0)));               // B0
  coeff[1] = fixtoint((double) -(1 + cs) * Ag / a0);                     // B1
  coeff[2] = fixtoint((double) (1 + cs) * (Ag / (2* a0)));               // B2
  coeff[3] = fixtoint((double) (2 / a0) * cs);                           // A1
  coeff[4] = fixtoint((double) -(1 - alpha) / a0);                       // A2
}

void butter12_lpf(int *coeff, double f0, double gain) {
  double w =  (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double alpha = sn * sqrt(2) / 2;                             // 1/sqrt(2) is Q of 0.7071106781187
  double a0 = 1 + alpha;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double) (1 - cs) * (Ag / (2* a0)));               // B0
  coeff[1] = fixtoint((double) (1 - cs) * Ag / a0);                      // B1
  coeff[2] = fixtoint((double) (1 - cs) * (Ag / (2* a0)));               // B2
  coeff[3] = fixtoint((double) (2 / a0) * cs);                           // A1
  coeff[4] = fixtoint((double) -(1 - alpha) / a0);                       // A2
}

void linkwitz12_hpf(int *coeff, double f0, double gain) {
  // Linkwitz-Riley – 12 dB/oct = 2 cascaded 1st order butterworths (2 biquads)
  double w =  (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double a0 = sn + cs + 1;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double) Ag * (1 + cs) / a0);                       // B0
  coeff[1] = fixtoint((double) -Ag * (1 + cs) / a0);                      // B1
  coeff[2] = fixtoint((double) -(sn - cs - 1) / a0);                      // A1
  coeff[3] = fixtoint((double) Ag * (1 + cs) / a0);                       // B0
  coeff[4] = fixtoint((double) -Ag * (1 + cs) / a0);                      // B1
  coeff[5] = fixtoint((double) -(sn - cs - 1) / a0);                      // A1
}

void linkwitz12_lpf(int *coeff, double f0, double gain) {
  // Linkwitz-Riley – 12 dB/oct = 2 cascaded 1st order butterworths (2 biquads)
  double w =  (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double a0 = sn + cs + 1;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double) Ag * sn / a0);                             // B0
  coeff[1] = fixtoint((double) Ag * sn / a0);                             // B1
  coeff[2] = fixtoint((double) (sn - cs - 1) / a0);                       // A1
  coeff[3] = fixtoint((double) Ag * sn / a0);                             // B0
  coeff[4] = fixtoint((double) Ag * sn / a0);                             // B1
  coeff[5] = fixtoint((double) (sn - cs - 1) / a0);                       // A1
}

void linkwitz24_hpf(int *coeff, double f0, double gain) {
  // Linkwitz-Riley – 24 dB/oct = 2 cascaded 2nd order butterworths (2 biquads)
  double w =  (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double alpha = sn * sqrt(2) / 2;                             // 1/sqrt(2) is Q of 0.7071106781187
  double a0 = 1 + alpha;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double) (1 + cs) * Ag / (2* a0));                 // B0
  coeff[1] = fixtoint((double) -(1 + cs) * Ag / a0);                     // B1
  coeff[2] = fixtoint((double) (2 * cs) / a0);                           // A1
  coeff[3] = fixtoint((double) (1 + cs) * (Ag / (2* a0)));               // B2
  coeff[4] = fixtoint((double) -(1 - alpha) / a0);                       // A2

}

void linkwitz24_lpf(int *coeff, double f0, double gain) {
  // Linkwitz-Riley – 24 dB/oct = 2 cascaded 2nd order butterworths (2 biquads)
  double w =  (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double alpha = sn * sqrt(2) / 2;                             // 1/sqrt(2) is Q of 0.7071106781187
  double a0 = 1 + alpha;
  double Ag = pow(10, (gain / 20));

  coeff[0] = fixtoint((double) (1 - cs) * (Ag / (2* a0)));               // B0
  coeff[1] = fixtoint((double) (1 - cs) * Ag / a0);                      // B1
  coeff[2] = fixtoint((double) (2 / a0) * cs);                           // A1
  coeff[3] = fixtoint((double) (1 - cs) * (Ag / (2* a0)));               // B2
  coeff[4] = fixtoint((double) -(1 - alpha) / a0);                       // A2
}

void peak_eq(int *coeff, double f0, double q, double gain, double boost) {
  // intermediate value calculation
  double Ax = pow(10,(boost/40));
  double w =  (2 * pi * f0) / AUDIO_SAMPLE_RATE;
  double sn = sin(w);
  double cs = cos(w);
  double alpha = sn / (2 * q);
  double a0 = 1 + (alpha / Ax);
  double Ag = pow(10, (gain / 20)) / a0;

  // ---- Calculate the coefficients (parametric EQ) ---- //
  if (Ax != 1) {
    coeff[0] = fixtoint((double) (1 + (alpha * Ax)) * Ag);				// b0
    coeff[1] = fixtoint((double) -(2 * cs) * Ag);						      // b1
    coeff[2] = fixtoint((double) (1 - (alpha * Ax)) * Ag);				// b2
    coeff[3] = fixtoint((double) (2 * cs)/ a0);							      // a1
    coeff[4] = fixtoint((double) -(1 - (alpha / Ax)) / a0);				// a2
  } else {
    coeff[0] = fixtoint((double) 1);
    coeff[1] = fixtoint((double) 0);
    coeff[2] = fixtoint((double) 0);
    coeff[3] = fixtoint((double) 0);
    coeff[4] = fixtoint((double) 0);
  }
}

/* =========================================== */
/* ============= DSP FUNCTIONS =============== */
/* =========================================== */
void set_dsp_info(char* param, int32_t value) {
	char *nvs_name = malloc(128);
	nvs_handle_t my_handle;
	esp_err_t err = 0;
	err = nvs_open("storage", NVS_READWRITE, &my_handle);

	strcpy(nvs_name, param);
	err = nvs_set_i32(my_handle, nvs_name, value);
	if(err != ESP_OK) {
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

void set_dsp_xlr_level(double db) {
	double ratio = pow(10, (((double) db) / 20));
	int volume = floor(ratio * MAX_VOLUME);
	char *nvs_name = malloc(128);
	int multiplier = 1e3;
	nvs_handle_t my_handle;
	esp_err_t err = 0;
	err = nvs_open("storage", NVS_READWRITE, &my_handle);

	strcpy(nvs_name, "GainXLR");
	err = nvs_set_i32(my_handle, nvs_name, (int) (db * multiplier));
	if(err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
	} else {
		if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (db * multiplier)); }
    xvol = db;  // Set the global var for XLR volume
	}

	if (debug) { ESP_LOGI(DSP_TAG, "Updating XLR gain level (%f dB) on DSP.", db); }
	i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLONE_ADDR, volume);

	err = nvs_commit(my_handle);
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
	} else {
		if (debug) { ESP_LOGI(NVS_TAG, "Commit complete."); }
	}

	nvs_close(my_handle);
	free(nvs_name);
  return;
}

/* ----- DEPRECATED -----------
void set_dsp_btr_level(double db) {
	double ratio = pow(10, (((double) db) / 20));
	int volume = floor(ratio * MAX_VOLUME);
	char *nvs_name = malloc(128);
	int multiplier = 1e3;
	nvs_handle_t my_handle;
	esp_err_t err = 0;
	err = nvs_open("storage", NVS_READWRITE, &my_handle);

	strcpy(nvs_name, "GainBTR");
	err = nvs_set_i32(my_handle, nvs_name, (int) (db * multiplier));
	if(err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
	} else {
		if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (db * multiplier)); }
	}

	if (debug) { ESP_LOGI(BT_RC_TG_TAG, "Updating BTR gain level (%f dB) on DSP.", db); }
	i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLTWO_ADDR, volume);	// I2S Channel Volume

	err = nvs_commit(my_handle);
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
	} else {
		if (debug) { ESP_LOGI(NVS_TAG, "Commit complete."); }
	}

	nvs_close(my_handle);
	free(nvs_name);
  return;
}
----------------------------------- */

void set_dsp_twt_delay(int samples) {
	char *nvs_name = malloc(128);
	nvs_handle_t my_handle;
	esp_err_t err = 0;
	err = nvs_open("storage", NVS_READWRITE, &my_handle);

	strcpy(nvs_name, "TWTDelay");
	err = nvs_set_i32(my_handle, nvs_name, samples);
	if(err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
	} else {
		if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, samples); }
	}

	if (debug) { ESP_LOGI(DSP_TAG, "Updating TWT delay by %d samples.", samples); }
	i2c_dsp_param_write(1, MOD_TWT_DELAY_DELAYAMT_ADDR, samples);

	err = nvs_commit(my_handle);
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
	} else {
		if (debug) { ESP_LOGI(NVS_TAG, "Commit complete."); }
	}
	nvs_close(my_handle);
	free(nvs_name);
  return;
}

void set_dsp_mid_delay(int samples) {
	char *nvs_name = malloc(128);
	nvs_handle_t my_handle;
	esp_err_t err = 0;
	err = nvs_open("storage", NVS_READWRITE, &my_handle);

	strcpy(nvs_name, "MIDDelay");
	err = nvs_set_i32(my_handle, nvs_name, samples);
	if(err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
	} else {
		if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, samples); }
	}

	if (debug) { ESP_LOGI(DSP_TAG, "Updating MID delay by %d samples.", samples); }
	i2c_dsp_param_write(1, MOD_MID_DELAY_DELAYAMT_ADDR, samples);

	err = nvs_commit(my_handle);
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
	} else {
		if (debug) { ESP_LOGI(NVS_TAG, "Commit complete."); }
	}
	nvs_close(my_handle);
	free(nvs_name);
  return;
}

void set_dsp_xovr(int num, double f0, double gain) {
  // Sets the frequency value for the crossover filters.
  // NOTE: For this version of the DSP, the filter configuration is as follows:
  //
  //      DSP_XOVER_FLTR1   =>  Butterworth 12dB/oct LPF (5 coefficients)
  //      DSP_XOVER_FLTR2   =>  Linkwitz-Riley 12dB/oct HPF (6 coefficients)
  //
  // Future versions should allow only LR filters for the crossover, but this
  // works for now, so we'll leave it be for Caddo. The filter types are as follows:
  //      1 => Butterworth 12dB/oct LPF
  //      2 => Butterworth 12dB/oct HPF
  //      3 => Linkwitz-Riley 12dB/oct LPF
  //      4 => Linkwitz-Riley 12dB/oct HPF
  //      5 => Linkwitz-Riley 24dB/oct LPF
  //      6 => Linkwitz-Riley 24dB/oct HPF
  //
  // Crossover filters will be ordered by their filter order (aka slope). Only
  // type, frequency, and gain will be stored in NVS.

  // NVS Filter variables
	char *nvs_name = malloc(128);
	char *nvs_prefix = malloc(36);
	char *tmpstr = malloc(32);

  int multiplier = 1e3;					// multiplier for decimal values to be written to NVS
  int addr = 0;
  int type = 0;
	int coeff[6] = {0, 0, 0, 0, 0, 0};		// we run 6 coefficients in the event we use an LR filter

	// calculate parameter address from xover filter number
  switch(num) {
    case 1:
      addr = MOD_CROSSOVER1_ALG0_LOW_FILT1_PARAMB0_ADDR;  // LR-24 LPF for WFR
      type = 5;
      break;
    case 2:
      addr = MOD_CROSSOVER1_ALG0_MIDLOW_FILT1_PARAMB0_ADDR;  // LR-24 HPF for MID
      type = 6;
      break;
    case 3:
      addr = MOD_CROSSOVER1_ALG0_MIDHIGH_FILT1_PARAMB0_ADDR;  // LR-24 LPF for MID
      type = 5;
      break;
    case 4:
      addr = MOD_CROSSOVER1_ALG0_HIGH_FILT1_PARAMB0_ADDR; // LR-24 HPF for TWT
      type = 6;
      break;
  }

	if ((num > 0) && (num <= DSP_XOVR_FILTERS)) {
		// Write filter parameters to NVS
		strcpy(nvs_prefix, "Xovr");			  // "Xovr"
		sprintf(tmpstr, "%d", num);				// create string from the filter num
		strcat(nvs_prefix, tmpstr);				// e.g. "Xovr1"

		nvs_handle_t my_handle;
		esp_err_t err = 0;
		err = nvs_open("storage", NVS_READWRITE, &my_handle);

		for(int i = 0; i < 3; i++) {
			if (i == 0) {
				strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_type");			// type
				err = nvs_set_i32(my_handle, nvs_name, type);

				if(err != ESP_OK) {
          if (debug) {
            ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          if (debug) {
  		      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) type);
          }
				}
			} else if (i == 1) {
        strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_f0");			// frequency
				err = nvs_set_i32(my_handle, nvs_name, f0);

				if(err != ESP_OK) {
          if (debug) {
            ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          xovr_f0[num] = f0;    // update the array of frequencies
          if (debug) {
  		      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) f0);
          }
				}
			} else if (i == 2) {
				strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_gain");			// gain
				err = nvs_set_i32(my_handle, nvs_name, (gain * multiplier));

				if(err != ESP_OK) {
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          if (debug) {
  					ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (gain * multiplier));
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
		//tcp_transmit(sock, "Filter number not allowed.");
		if (debug) { ESP_LOGI(DSP_TAG, "Filter number not allowed."); }
	}

  // Get coefficients by filter type
  switch(type) {
    case 1:       // Butterworth 12dB/oct LPF
      butter12_lpf(coeff, f0, gain);
      i2c_dsp_xovr_write(1, addr, coeff, 5);
      break;
    case 2:       // Butterworth 12dB/oct HPF
      butter12_hpf(coeff, f0, gain);
      i2c_dsp_xovr_write(1, addr, coeff, 5);
      break;
    case 3:       // Linkwitz-Riley 12dB/oct LPF
      linkwitz12_lpf(coeff, f0, gain);
      i2c_dsp_filter_write(1, addr, coeff, 6);
      break;
    case 4:       // Linkwitz-Riley 12dB/oct HPF
      linkwitz12_hpf(coeff, f0, gain);
      i2c_dsp_filter_write(1, addr, coeff, 6);
      break;
    case 5:       // Linkwitz-Riley 24dB/oct LPF
      // In the SigmaDSP architecture, 4th order LR24 filters are handled as
      // two 2nd order Butterworth filters added together. In order to handle
      // the gain parameter, gain is only applied to one filter and the second
      // filter has a gain of 0 dB.

      // 1) load filter with gain applied to first bank of addresses
      linkwitz24_lpf(coeff, f0, gain);
      for (int i = 0; i < 5; i++) {
          if (debug) { ESP_LOGI(DSP_TAG, "ADDR 0x%04x: 0x%08x", (addr + i), coeff[i]); }
      }
      i2c_dsp_filter_write(1, addr, coeff, 5);

      // 2) load filter with gain of 0
      linkwitz24_lpf(coeff, f0, 0);
      for (int i = 0; i < 5; i++) {
          if (debug) { ESP_LOGI(DSP_TAG, "ADDR 0x%04x: 0x%08x", (addr + i), coeff[i]); }
      }
      i2c_dsp_filter_write(1, (addr + 5), coeff, 5);
      break;
    case 6:       // Linkwitz-Riley 24dB/oct HPF
      // In the SigmaDSP architecture, 4th order LR24 filters are handled as
      // two 2nd order Butterworth filters added together. In order to handle
      // the gain parameter, gain is only applied to one filter and the second
      // filter has a gain of 0 dB.

      // 1) load filter with gain applied to first bank of addresses
      linkwitz24_hpf(coeff, f0, gain);
      for (int i = 0; i < 5; i++) {
          if(debug) { ESP_LOGI(DSP_TAG, "ADDR 0x%04x: 0x%08x", (addr + i), coeff[i]); }
      }
      i2c_dsp_filter_write(1, addr, coeff, 5);

      // 2) load filter with gain of 0
      linkwitz24_lpf(coeff, f0, 0);
      for (int i = 0; i < 5; i++) {
          if(debug) { ESP_LOGI(DSP_TAG, "ADDR 0x%04x: 0x%08x", (addr + i), coeff[i]); }
      }
      i2c_dsp_filter_write(1, (addr + 5), coeff, 5);
      break;
  }

	free(nvs_name);
	free(nvs_prefix);
	free(tmpstr);
  return;
}

void set_dsp_gain_level(int ch, double db) {
	double ratio = pow(10, (((double) db) / 20));
	int gain = floor(ratio * MAX_VOLUME);
	char *nvs_name = malloc(128);
	int multiplier = 1e3;
	nvs_handle_t my_handle;
	esp_err_t err = 0;
	err = nvs_open("storage", NVS_READWRITE, &my_handle);

	if(ch == 0) {
		// Write gain level to NVS
		strcpy(nvs_name, "GainTWT");
		err = nvs_set_i32(my_handle, nvs_name, (int) (db * multiplier));
		if(err != ESP_OK) {
      if (debug) {
        ESP_LOGE(NVS_TAG, "Write failed!");
      }
		} else {
      if (debug) {
        ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (db * multiplier));
      }
		}

		if (debug) { ESP_LOGI(DSP_TAG, "Updating gain level (%f dB) for TWT channel.", db); }
		// i2c_dsp_param_write(1, MOD_TWT_LVL_GAIN1940ALGNS1_ADDR, gain);
    set_dsp_xovr(4, xovr_f0[4], db);

  } else if (ch == 1) {
    strcpy(nvs_name, "GainMID");
    err = nvs_set_i32(my_handle, nvs_name, (int) (db * multiplier));
    if(err != ESP_OK) {
      if (debug) {
        ESP_LOGE(NVS_TAG, "Write failed!");
      }
    } else {
      if (debug) {
        ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (db * multiplier));
      }
    }

    if (debug) { ESP_LOGI(DSP_TAG, "Updating gain level (%f dB) for MID channel.", db); }
    // i2c_dsp_param_write(1, MOD_MID_LVL_GAIN1940ALGNS2_ADDR, gain);
    set_dsp_xovr(3, xovr_f0[3], db);
    set_dsp_xovr(2, xovr_f0[2], db);

  } else if (ch == 2) {
		strcpy(nvs_name, "GainWFR");
		err = nvs_set_i32(my_handle, nvs_name, (int) (db * multiplier));
		if(err != ESP_OK) {
      if (debug) {
        ESP_LOGE(NVS_TAG, "Write failed!");
      }
		} else {
      if (debug) {
        ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (db * multiplier));
      }
		}

		if (debug) { ESP_LOGI(DSP_TAG, "Updating gain level (%f dB) for WFR channel.", db); }
		// i2c_dsp_param_write(1, MOD_WFR_LVL_GAIN1940ALGNS3_ADDR, gain);
    set_dsp_xovr(1, xovr_f0[1], db);

  } else if (ch == 3) {
		strcpy(nvs_name, "GainSPOC");
		err = nvs_set_i32(my_handle, nvs_name, (int) (db * multiplier));
		if(err != ESP_OK) {
      if (debug) {
        ESP_LOGE(NVS_TAG, "Write failed!");
      }
		} else {
      if (debug) {
        ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (db * multiplier));
      }
		}

		if (debug) { ESP_LOGI(DSP_TAG, "Updating gain level (%f dB) at address %d (SPOC) on DSP.", db, MOD_INPUT_MIXER_ALG0_STAGE0_VOLTWO_ADDR); }
		i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLTWO_ADDR, gain);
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

/* ---- deprecated with 96 kHz
void set_dsp_filter(int num, double f0, double q, double gain, double boost) {
	// NVS Filter variables
	char *nvs_name = malloc(128);
	char *nvs_prefix = malloc(36);
	char *tmpstr = malloc(32);

	// calculate parameter address from filter number
	int offset = MOD_TWEAKEQ_ALG0_STAGE0_B0_ADDR;
	int addr = ((num * 5) - 5) + offset;
	int multiplier = 1e3;					// multiplier for decimal values to be written to NVS

	// Parametric EQ Filter coefficients
	int coeff[5] = {0, 0, 0, 0, 0};		// {b0, b1, b2, a1, a2}

	if ((num > 0) && (num <= DSP_EQ_FILTERS)) {
		// Write filter parameters to NVS
		strcpy(nvs_prefix, "TweakEQ");			// "TweakEQ"
		sprintf(tmpstr, "%d", num);				// create string from the filter num
		strcat(nvs_prefix, tmpstr);				// e.g. "TweakEQ1"

		nvs_handle_t my_handle;
		esp_err_t err = 0;
		err = nvs_open("storage", NVS_READWRITE, &my_handle);

		for(int i = 0; i < 4; i++) {
			if (i == 0) {
				strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_f0");			// frequency
				err = nvs_set_i32(my_handle, nvs_name, f0);

				if(err != ESP_OK) {
          if (debug) {
            ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          if (debug) {
  		      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) f0);
          }
				}
			} else if (i == 1) {
				strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_q");			// Q
				err = nvs_set_i32(my_handle, nvs_name, (q * multiplier));

				if(err != ESP_OK) {
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          if (debug) {
  					ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (q * multiplier));
          }
				}
			} else if (i == 2) {
				strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_gain");			// gain
				err = nvs_set_i32(my_handle, nvs_name, (gain * multiplier));

				if(err != ESP_OK) {
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          if (debug) {
  					ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (gain * multiplier));
          }
				}
			} else if (i == 3) {
				strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_boost");			// boost
				err = nvs_set_i32(my_handle, nvs_name, (boost * multiplier));

				if(err != ESP_OK) {
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          if (debug) {
  					ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (boost * multiplier));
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
    peak_eq(coeff, f0, q, gain, boost);
		i2c_dsp_filter_write(1, addr, coeff, 5);

	} else {
		//tcp_transmit(sock, "Filter number not allowed.");
		ESP_LOGI(DSP_TAG, "Filter number not allowed.");
	}

	free(nvs_name);
	free(nvs_prefix);
	free(tmpstr);
  return;
}
------ */

void set_dsp_limiter(int num, int addr, double thresh, uint32_t rmstc, int decay) {
	// NVS Filter variables
	char *nvs_name = malloc(128);
	char *nvs_prefix = malloc(36);
	char *tmpstr = malloc(32);

	// calculate parameter address from filter number
	int multiplier = 1e3;					// multiplier for decimal values to be written to NVS

	// Limiter parameter values
	int param[4] = {0, 0, 0, 0};				// {thresh, rmstc, decay, dcomp}

	// Write filter parameters to NVS
	strcpy(nvs_prefix, "Limiter");			// "Limiter"
	sprintf(tmpstr, "%d", num);				// create string from the filter num
	strcat(nvs_prefix, tmpstr);				// e.g. "Limiter1"

	nvs_handle_t my_handle;
	esp_err_t err = 0;
	err = nvs_open("storage", NVS_READWRITE, &my_handle);

	for(int i = 0; i < 4; i++) {
		if (i == 0) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_addr");			// starting address
			err = nvs_set_i32(my_handle, nvs_name, addr);

			if(err != ESP_OK) {
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Write failed!");
        }
			} else {
        if (debug) {
  				ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) addr);
        }
			}
		} else if (i == 1) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_thresh");			// treshold
			err = nvs_set_i32(my_handle, nvs_name, (thresh * multiplier));

			if(err != ESP_OK) {
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Write failed!");
        }
			} else {
        if (debug) {
  				ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (thresh * multiplier));
        }
			}
		} else if (i == 2) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_rmstc");			// rmstc
			err = nvs_set_i32(my_handle, nvs_name, (uint32_t) rmstc); // whole int no multiplier needed

			if(err != ESP_OK) {
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Write failed!");
        }
			} else {
        if (debug) {
  				ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (uint32_t) rmstc);
        }
			}
		} else if (i == 3) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_decay");			// decay
			err = nvs_set_i32(my_handle, nvs_name, (decay * multiplier));

			if(err != ESP_OK) {
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Write failed!");
        }
			} else {
        if (debug) {
  				ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (decay * multiplier));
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
	param[0] = fixtoint((double) pow(10,thresh/(20)));											                                // threshold
	param[1] = fixtoint((double) fabs(1.0 - pow(10,((int) rmstc * 1e3) / (10 * AUDIO_SAMPLE_RATE))));				// RMS TC
	param[2] = fixtoint((double) pow(2,(-1 * decay)));											                                // decay
	param[3] = fixtoint((double) (1.0 - pow(2, -1.0 * (23 - decay))));		  				         	              // decay complement

  if (debug) {
    ESP_LOGI(NVS_TAG, "Threshold: \t %d", (int) param[0]);
    ESP_LOGI(NVS_TAG, "RMSTC: \t\t %d ", (int) param[1]);
    ESP_LOGI(NVS_TAG, "Decay: \t\t %d", (int) param[2]);
    ESP_LOGI(NVS_TAG, "Decay Comp: \t %d ", (int) param[3]);
  }

	i2c_dsp_filter_write(1, addr, param, 4);

	free(nvs_name);
	free(nvs_prefix);
	free(tmpstr);
  return;
}

// Writes MEME distortion settings to NVS (deprecated w/ 96 kHz)
/* -----------------------------
void write_dsp_meme_dst(int num, double f0, double lvl, int mute) {
  // NVS Filter variables
	char *nvs_name = malloc(128);
	char *nvs_prefix = malloc(36);
	char *tmpstr = malloc(32);
	char *voice = malloc(36);

	int multiplier = 1e3;					// multiplier for decimal values to be written to NVS

  nvs_handle_t my_handle;
  esp_err_t err = 0;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);

  // 1) Determine which voice setting this is intended for.
  switch(num) {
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
	}

  // 2) Now let's write the values to NVS
  strcpy(nvs_name, voice);
  strcat(nvs_name, "_dst_f0");			// frequency
  err = nvs_set_i32(my_handle, nvs_name, f0);

  if(err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) f0);
    }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_dst_lvl");			// level
  err = nvs_set_i32(my_handle, nvs_name, (int) (lvl * multiplier));

  if(err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (lvl * multiplier));
    }
  }

  if (mute > 1) {                   // ** NOTE: let's make sure mute value is boolean
    mute = 1;                       // if some value greater than 1, set it to 1.
  } else if (mute < 0) {            // if some value less than 0, set it to 0
    mute = 0;
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_dst_mute");			// mute
  err = nvs_set_i32(my_handle, nvs_name, mute);

  if(err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) mute);
    }
  }

  // 3) Parameters stored in NVS, so let's free up our allocated memory
  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
  } else {
    //ESP_LOGI(NVS_TAG, "Commit complete.");
  }
  nvs_close(my_handle);

  free(nvs_name);
  free(nvs_prefix);
  free(tmpstr);
  free(voice);
}
-------------- */

// Writes MEME SpOC settings to NVS
void write_dsp_meme_spoc(int num, double f0, double lvl, int mute, int invert) {
  // NVS Filter variables
	char *nvs_name = malloc(128);
	char *nvs_prefix = malloc(36);
	char *tmpstr = malloc(32);
	char *voice = malloc(36);

	int multiplier = 1e3;					// multiplier for decimal values to be written to NVS

  nvs_handle_t my_handle;
  esp_err_t err = 0;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);

  // 1) Determine which voice setting this is intended for.
  switch(num) {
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
      sprintf(voice, "EQ%dN", num);   // Extensible custom EQ settings above MEME settings 0-3
      break;
	}

  // 2) Now let's write the values to NVS
  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_f0");			// frequency
  err = nvs_set_i32(my_handle, nvs_name, f0);

  if(err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) f0);
    }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_lvl");			// level
  err = nvs_set_i32(my_handle, nvs_name, (int) (lvl * multiplier));

  if(err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (lvl * multiplier));
    }
  }

  if (mute > 1) {                   // ** NOTE: let's make sure mute value is boolean
    mute = 1;                       // if some value greater than 1, set it to 1.
  } else if (mute < 0) {            // if some value less than 0, set it to 0
    mute = 0;
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_mte");			// mute (NOTE: NVS names are 15 characters maximum)
  err = nvs_set_i32(my_handle, nvs_name, mute);

  if(err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) mute);
    }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_inv");			// invert setting for SpOC channel
  err = nvs_set_i32(my_handle, nvs_name, invert);

  if(err != ESP_OK) {
    if (debug) {
      ESP_LOGE(NVS_TAG, "Write failed!");
    }
  } else {
    if (debug) {
      ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) invert);
    }
  }

  // 3) Parameters stored in NVS, so let's free up our allocated memory
  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
  } else {
    //ESP_LOGI(NVS_TAG, "Commit complete.");
  }
  nvs_close(my_handle);

  free(nvs_name);
  free(nvs_prefix);
  free(tmpstr);
  free(voice);
  return;
}

// Writes MEME filter settings to NVS
void write_dsp_meme_filter(char* voice, int num, double f0, double q, double gain, double boost) {
	// NVS Filter variables
	char *nvs_name = malloc(128);
	char *nvs_prefix = malloc(36);
	char *tmpstr = malloc(32);

	// calculate parameter address from filter number
	int multiplier = 1e3;					// multiplier for decimal values to be written to NVS

	if ((num > 0) && (num <= DSP_MEME_FILTERS)) {
		nvs_handle_t my_handle;
		esp_err_t err = 0;
		err = nvs_open("storage", NVS_READWRITE, &my_handle);
		strcpy(nvs_prefix, voice);				// Mode names: HiFi, Flat, OldScl, Cube
		sprintf(tmpstr, "%d", num);				// create string from the filter num
		strcat(nvs_prefix, tmpstr);				// e.g. "TweakEQ1"

		for(int i = 0; i < 4; i++) {
			// Write filter parameters to NVS

			if (i == 0) {
				strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_f0");			// frequency
				err = nvs_set_i32(my_handle, nvs_name, f0);

				if(err != ESP_OK) {
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          if (debug) {
  					ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) f0);
          }
				}
			} else if (i == 1) {
				strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_q");			// Q
				err = nvs_set_i32(my_handle, nvs_name, (q * multiplier));

				if(err != ESP_OK) {
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          if (debug) {
  					ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (q * multiplier));
          }
				}
			} else if (i == 2) {
				strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_gain");			// gain
				err = nvs_set_i32(my_handle, nvs_name, (gain * multiplier));

				if(err != ESP_OK) {
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          if (debug) {
  					ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (gain * multiplier));
          }
				}
			} else if (i == 3) {
				strcpy(nvs_name, nvs_prefix);
				strcat(nvs_name, "_boost");			// boost
				err = nvs_set_i32(my_handle, nvs_name, (boost * multiplier));

				if(err != ESP_OK) {
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Write failed!");
          }
				} else {
          if (debug) {
  					ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, (int) (boost * multiplier));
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
		//tcp_transmit(sock, "Filter number not allowed.");
		ESP_LOGI(DSP_TAG, "Filter number not allowed.");
	}

	free(nvs_name);
	free(nvs_prefix);
	free(tmpstr);
    return;
}

void dsp_mute() {
	//i2c_dsp_param_write(1, DSP_LED_GPIO, 0);		// Turn the LED Red
	gpio_set_level(GPIO_OUTPUT_MUTE, 0);			          // Pull the amplifier MUTE line LOW (active low)
	vTaskDelay(10 / portTICK_RATE_MS);
	//gpio_set_level(GPIO_OUTPUT_BTIO, 1);			        // Pull the amplifier MUTE line HIGH
	gpio_set_level(GPIO_OUTPUT_LED0, 1);			          // Turn the LED red
	i2c_dsp_param_write(1, MOD_TWT_MUTE_MUTENOSLEWALG3MUTE_ADDR, DSP_LOW);			// Mute the HF output in the DSP
  i2c_dsp_param_write(1, MOD_MID_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_LOW);			// Mute the HF output in the DSP
	i2c_dsp_param_write(1, MOD_WFR_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_LOW);		  // Mute the WFR output in the DSP
	//i2c_dsp_param_write(1, MOD_BTR_MUTE_MUTENOSLEWALG4MUTE_ADDR, 0);		        // Mute the BT right channel out in the DSP
}

void dsp_unmute() {
	//i2c_dsp_param_write(1, 0, 8388608);				        // Turn the LED Blue
	gpio_set_level(GPIO_OUTPUT_MUTE, 1);			          // Pull the MUTE line LOW
	//gpio_set_level(GPIO_OUTPUT_BTIO, 0);			        // Pull the MUTE line LOW
	gpio_set_level(GPIO_OUTPUT_LED0, 0);			          // LED back to blue
	i2c_dsp_param_write(1, MOD_TWT_MUTE_MUTENOSLEWALG3MUTE_ADDR, DSP_HIGH);	    // un-Mute the HF output in the DSP
  i2c_dsp_param_write(1, MOD_MID_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_HIGH);	    // un-Mute the HF output in the DSP
	i2c_dsp_param_write(1, MOD_WFR_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_HIGH);	    // un-Mute the WFR output in the DSP
	//i2c_dsp_param_write(1, MOD_BTR_MUTE_MUTENOSLEWALG4MUTE_ADDR, 8388608);	    // un-Mute the BT right channel out in the DSP
}

void dsp_load_prog(char* buff, int size) {
	int b = size;								// byte index counter for eeprom_write_buffer
	int i = 0;									// local index counter for temp_buffer
	int page_size = 32;							// static for page size. add 2 for WFR address bytes
	int memaddr = 0;							// starting memory address
	char temp_buffer[34] = {};					// temporary buffer to grab 34 bytes at out a time

	dsp_mute();
	gpio_set_level(GPIO_OUTPUT_RST, 0);
	while (b > 0) {
    if (debug) {
      ESP_LOGW(I2C_TAG, "Bytes in buffer: %d", b);
    }
		for(i = 0; i < (page_size + 2); i++) {
			if(i < 1) {
				temp_buffer[0] = (char) (memaddr >> 8);			// first 8 bits
				temp_buffer[1] = (char) (memaddr & 0x00FF);		// last 8 bits
			} else if (i >= 2) {
				temp_buffer[i] = buff[(size - b)];
				b--;
			}
		}

		// temp buffer is full, so let's write this page to the EEPROM
    if (debug) {
  		ESP_LOGW(I2C_TAG, "Write into address: %d %d", temp_buffer[0], temp_buffer[1]);
    }
		memaddr = memaddr + 32;
		i2c_eeprom_write(1, temp_buffer, (page_size + 2));
		vTaskDelay(100 / portTICK_RATE_MS);
	}

	if ((i > 0) && (i < (page_size + 2))) {
		// no more bytes left in the program, so zero pad the last page
    if (debug) {
  		ESP_LOGW(I2C_TAG, "Zero padding write");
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
	err = nvs_set_i32(my_handle, nvs_name, (int32_t) prog_ver);
	if(err != ESP_OK) {
    if (debug) {
  		ESP_LOGE(NVS_TAG, "Write failed!");
    }
	} else {
    if (debug) {
  		ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, prog_ver);
    }
	}

  strcpy(nvs_name, "Firmware");
	err = nvs_set_i32(my_handle, nvs_name, (int32_t) prog_ver);
	if(err != ESP_OK) {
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
	vTaskDelay(1000 / portTICK_RATE_MS);
	gpio_set_level(GPIO_OUTPUT_RST, 1);
	vTaskDelay(2000 / portTICK_RATE_MS);
	dsp_unmute();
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
    /* -------------- deprecated with 96 kHz
    if (select == 0) {
      for (int i = 1; i <= DSP_EQ_FILTERS; i++) {
        strcpy(nvs_prefix, "TweakEQ");
        sprintf(tmpstr, "%d", i);
        strcat(nvs_prefix, tmpstr);		// Should be something like "TweakEQ1" here

        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_f0");		// start with the frequency
        err = nvs_get_i32(my_handle, nvs_name, &f0);
        switch (err) {
          case ESP_OK:
            break;
          case ESP_ERR_NVS_NOT_FOUND:
            if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
            break;
          default :
            if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
        }

        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_q");		// start with the frequency
        err = nvs_get_i32(my_handle, nvs_name, &q);
        switch (err) {
          case ESP_OK:
            break;
          case ESP_ERR_NVS_NOT_FOUND:
            if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
            break;
          default :
            if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
        }

        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_gain");		// start with the frequency
        err = nvs_get_i32(my_handle, nvs_name, &gain);
        switch (err) {
          case ESP_OK:
            break;
          case ESP_ERR_NVS_NOT_FOUND:
            if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
            break;
          default :
            if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
        }

        strcpy(nvs_name, nvs_prefix);
        strcat(nvs_name, "_boost");		// start with the frequency
        err = nvs_get_i32(my_handle, nvs_name, &boost);
        switch (err) {
          case ESP_OK:
            if (debug) { ESP_LOGW(UART_TAG, "%s:   \t  %d Hz \t Q: %.3f \t Gain: %0.3f dB\t Boost: %.3f dB", nvs_prefix, f0, (double) (q / multiplier), (double) (gain / multiplier), (double) (boost / multiplier)); }
            break;
          case ESP_ERR_NVS_NOT_FOUND:
            if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
            break;
          default :
            if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
        }
      }
    } else {
    ------------------- */
		for (int i = 1; i <= DSP_MEME_FILTERS; i++) {
			// Load TweakEQ parameters if available
			switch(select) {
				case 0:
					strcpy(nvs_prefix, "HiFi");
					break;
				case 3:
					strcpy(nvs_prefix, "Flat");
					break;
				case 1:
					strcpy(nvs_prefix, "OldScl");
					break;
				case 2:
					strcpy(nvs_prefix, "Cube");
					break;
        default:
          sprintf(nvs_prefix, "EQ%dN", (int) select);
			}

			sprintf(tmpstr, "%d", i);
			strcat(nvs_prefix, tmpstr);		// Should be something like "TweakEQ1" here

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_f0");		// start with the frequency
			err = nvs_get_i32(my_handle, nvs_name, &f0);
			switch (err) {
				case ESP_OK:
					break;
				case ESP_ERR_NVS_NOT_FOUND:
					if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
					break;
				default :
					if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
			}

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_q");		// start with the frequency
			err = nvs_get_i32(my_handle, nvs_name, &q);
			switch (err) {
				case ESP_OK:
					break;
				case ESP_ERR_NVS_NOT_FOUND:
					if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
					break;
				default :
					if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
			}

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_gain");		// start with the frequency
			err = nvs_get_i32(my_handle, nvs_name, &gain);
			switch (err) {
				case ESP_OK:
					break;
				case ESP_ERR_NVS_NOT_FOUND:
					if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
					break;
				default :
					if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
			}

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_boost");		// start with the frequency
			err = nvs_get_i32(my_handle, nvs_name, &boost);
			switch (err) {
				case ESP_OK:
					if (debug) { ESP_LOGW(UART_TAG, "%s:   \t  %d Hz \t Q: %.3f \t Gain: %0.3f dB\t Boost: %.3f dB", nvs_prefix, f0, (double) (q / multiplier), (double) (gain / multiplier), (double) (boost / multiplier)); }
					break;
				case ESP_ERR_NVS_NOT_FOUND:
					if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
					break;
				default :
					if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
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

void print_dsp_xovr(int num) {
	char *nvs_name = malloc(128);
	char *nvs_prefix = malloc(36);
	char *tmpstr = malloc(32);

	// calculate parameter address from filter number
	int multiplier = 1e3;					// multiplier for decimal values to be written to NVS

	// Limiter parameter values
	int32_t type = 0;
	int32_t f0 = 0;
	int32_t gain = 0;

	// Write filter parameters to NVS
	strcpy(nvs_prefix, "Xovr");			   // "Xovr"
	sprintf(tmpstr, "%d", num);				 // create string from the filter num
	strcat(nvs_prefix, tmpstr);				 // e.g. "Xovr1"

	nvs_handle_t my_handle;
	esp_err_t err = 0;
	err = nvs_open("storage", NVS_READWRITE, &my_handle);

	for(int i = 0; i < 3; i++) {
		if (i == 0) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_type");			// starting address
			err = nvs_get_i32(my_handle, nvs_name, &type);

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
			} else {
				if (debug) { ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (int) type); }
			}
		} else if (i == 1) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_f0");
			err = nvs_get_i32(my_handle, nvs_name, &f0);

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
			} else {
				if (debug) { ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (int) f0); }
			}
		} else if (i == 2) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_gain");
			err = nvs_get_i32(my_handle, nvs_name, &gain);

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
			} else {
				if (debug) { ESP_LOGI(NVS_TAG, "%s = %f", nvs_name, (double) (gain / multiplier)); }
			}
		}
	}

	err = nvs_commit(my_handle);
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
	} else {
		//ESP_LOGI(NVS_TAG, "Commit complete.");
	}
	nvs_close(my_handle);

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
	int multiplier = 1e3;					// multiplier for decimal values to be written to NVS

	// Limiter parameter values
	int32_t addr = 0;
	int32_t thresh = 0;
	int32_t rmstc = 0;
	int32_t decay = 0;

	// Write filter parameters to NVS
	strcpy(nvs_prefix, "Limiter");			// "Limiter"
	sprintf(tmpstr, "%d", select);				// create string from the filter num
	strcat(nvs_prefix, tmpstr);				// e.g. "Limiter1"

	nvs_handle_t my_handle;
	esp_err_t err = 0;
	err = nvs_open("storage", NVS_READWRITE, &my_handle);

	for(int i = 0; i < 4; i++) {
		if (i == 0) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_addr");			// starting address
			err = nvs_get_i32(my_handle, nvs_name, &addr);

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
			} else {
				if (debug) { ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (int) addr); }
			}
		} else if (i == 1) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_thresh");			// RMS TC
			err = nvs_get_i32(my_handle, nvs_name, &thresh);

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
			} else {
				if (debug) { ESP_LOGI(NVS_TAG, "%s = %f", nvs_name, (double) ((double) thresh / (double) multiplier)); }
			}
		} else if (i == 2) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_rmstc");			// rmstc
			err = nvs_get_i32(my_handle, nvs_name, &rmstc);

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
			} else {
				if (debug) { ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (uint32_t) (rmstc)); }
			}
		} else if (i == 3) {
			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_decay");			// decay
			err = nvs_get_i32(my_handle, nvs_name, &decay);

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
			} else {
				if (debug) { ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (int) (decay / multiplier)); }
			}
		}
	}

	err = nvs_commit(my_handle);
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
	} else {
		//ESP_LOGI(NVS_TAG, "Commit complete.");
	}
	nvs_close(my_handle);

	free(nvs_name);
	free(nvs_prefix);
	free(tmpstr);
	return;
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
		strcpy(nvs_name, "GainXLR");
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
			case ESP_OK:
				if (debug) { ESP_LOGW(NVS_TAG, "%s:\t\t %.3f dB", nvs_name, (double) (gain / multiplier)); }
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

		strcpy(nvs_name, "GainBTR");
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
			case ESP_OK:
				if (debug) { ESP_LOGW(NVS_TAG, "%s:\t\t %.3f dB", nvs_name, (double) (gain / multiplier)); }
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

		strcpy(nvs_name, "GainTWT");
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
			case ESP_OK:
				if (debug) { ESP_LOGW(NVS_TAG, "%s (Ch0): \t %.3f dB", nvs_name, (double) (gain / multiplier)); }
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    strcpy(nvs_name, "GainMID");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
      case ESP_OK:
        if (debug) { ESP_LOGW(NVS_TAG, "%s (Ch1): \t %.3f dB", nvs_name, (double) (gain / multiplier)); }
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        break;
      default :
        if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
    }

		strcpy(nvs_name, "GainWFR");
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
			case ESP_OK:
				if (debug) { ESP_LOGW(NVS_TAG, "%s (Ch2):\t %.3f dB", nvs_name, (double) (gain / multiplier)); }
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}


    strcpy(nvs_name, "GainSPOC");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
      case ESP_OK:
        if (debug) { ESP_LOGW(NVS_TAG, "%s (Ch3):\t %.3f dB", nvs_name, (double) (gain / multiplier)); }
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        break;
      default :
        if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
    }
  }

	free(nvs_name);
	return;
}

/* -------------  deprecated w/ 96 kHz
void print_dsp_meme_dst(int num) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
	char *nvs_name = malloc(128);
	char *nvs_prefix = malloc(36);
	char *tmpstr = malloc(32);
  char *voice = malloc(36);

	int multiplier = 1e3;					// multiplier for decimal values to be written to NVS

	// MEME distortion parameter values
	int32_t lvl = 0;
	int32_t f0 = 0;
	int32_t mute = 0;

  // 1) Determine which voice setting this is intended for.
  switch(num) {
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
	}

  // 2) Now let's write the values to NVS
  strcpy(nvs_name, voice);
  strcat(nvs_name, "_dst_f0");			// frequency
  err = nvs_get_i32(my_handle, nvs_name, &f0);

  if(err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
  } else {
    if (debug) { ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, (int) f0); }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_dst_lvl");			// level
  err = nvs_get_i32(my_handle, nvs_name, &lvl);

  if(err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
  } else {
    if (debug) { ESP_LOGI(NVS_TAG, "%s: %f", nvs_name, (double) (lvl / multiplier)); }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_dst_mute");			// mute
  err = nvs_get_i32(my_handle, nvs_name, &mute);

  if(err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
  } else {
    if (debug) { ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, (int) mute); }
  }

  // 3) Parameters stored in NVS, so let's free up our allocated memory
  err = nvs_commit(my_handle);
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
	} else {
		//ESP_LOGI(NVS_TAG, "Commit complete.");
	}
	nvs_close(my_handle);

  free(nvs_name);
  free(nvs_prefix);
  free(tmpstr);
  free(voice);
  return;
}
--------------------- */

void print_dsp_meme_spoc(int num) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
	char *nvs_name = malloc(128);
	char *nvs_prefix = malloc(36);
	char *tmpstr = malloc(32);
  char *voice = malloc(36);

	int multiplier = 1e3;					// multiplier for decimal values to be written to NVS

	// MEME distortion parameter values
	int32_t spoc_lvl = 0;
	int32_t spoc_f0 = 0;
	int32_t spoc_mute = 0;
  int32_t spoc_inv = -1;

  // 1) Determine which voice setting this is intended for.
  switch(num) {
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
	}

  // 2) Now let's write the values to NVS
  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_f0");			// frequency
  err = nvs_get_i32(my_handle, nvs_name, &spoc_f0);

  if(err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
  } else {
    if (debug) { ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, (int) spoc_f0); }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_lvl");			// level
  err = nvs_get_i32(my_handle, nvs_name, &spoc_lvl);

  if(err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
  } else {
    if (debug) { ESP_LOGI(NVS_TAG, "%s: %f", nvs_name, (double) (spoc_lvl / multiplier)); }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_mte");			// mute
  err = nvs_get_i32(my_handle, nvs_name, &spoc_mute);

  if(err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
  } else {
    if (debug) { ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, (int) spoc_mute); }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_inv");			// mute
  err = nvs_get_i32(my_handle, nvs_name, &spoc_inv);

  if(err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
  } else {
    if (debug) { ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, (int) spoc_inv); }
  }

  // 3) Parameters stored in NVS, so let's free up our allocated memory
  err = nvs_commit(my_handle);
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
	} else {
		//ESP_LOGI(NVS_TAG, "Commit complete.");
	}
	nvs_close(my_handle);

  free(nvs_name);
  free(nvs_prefix);
  free(tmpstr);
  free(voice);
  return;
}

int32_t get_dsp_info(int param) {
	nvs_handle_t my_handle;
	esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
	char *nvs_name = malloc(128);
	int32_t value = 0;

  if (err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err)); }
  } else {
    if (param < 6) {
      switch(param) {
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
        default :
          // if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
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

void print_dsp_delay(void) {
	nvs_handle_t my_handle;
	esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
	char *nvs_name = malloc(128);
	int32_t value = 0;

	// Read
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err)); }
	} else {
		// ---- Load DELAY Parameters ---- //
		strcpy(nvs_name, "TWTDelay");
		err = nvs_get_i32(my_handle, nvs_name, &value);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "TWT Delay:\t %d", value);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    // ---- Load MID_DELAY Parameters ---- //
		strcpy(nvs_name, "MIDDelay");
		err = nvs_get_i32(my_handle, nvs_name, &value);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "MID Delay:\t %d", value);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}
  }

  nvs_close(my_handle);
  free(nvs_name);
  return;
}

void print_dsp_info(void) {
	nvs_handle_t my_handle;
	esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
	char *nvs_name = malloc(128);
	int32_t value = 0;

	// Read
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err)); }
	} else {
		// ---- Load INFO Parameters ---- //
		strcpy(nvs_name, "SerialNumber");
		err = nvs_get_i32(my_handle, nvs_name, &value);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s (0):\t %d", nvs_name, value);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    strcpy(nvs_name, "Model");
		err = nvs_get_i32(my_handle, nvs_name, &value);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s    (1):\t %d", nvs_name, value);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    strcpy(nvs_name, "Speaker");
		err = nvs_get_i32(my_handle, nvs_name, &value);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s (2):\t %d", nvs_name, value);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

		strcpy(nvs_name, "PartNumber");
		err = nvs_get_i32(my_handle, nvs_name, &value);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s (3):\t %d", nvs_name, value);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

		strcpy(nvs_name, "ChannelCount");
		err = nvs_get_i32(my_handle, nvs_name, &value);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s (4):\t %d", nvs_name, value);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    strcpy(nvs_name, "Calibration");
		err = nvs_get_i32(my_handle, nvs_name, &value);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s (5):\t %d", nvs_name, value);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    strcpy(nvs_name, "Region");
		err = nvs_get_i32(my_handle, nvs_name, &value);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s (6):\t %d", nvs_name, value);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        set_dsp_info("Region", 0);
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    strcpy(nvs_name, "Firmware");
    err = nvs_get_i32(my_handle, nvs_name, &value);
    switch (err) {
      case ESP_OK:
        ESP_LOGW(NVS_TAG, "%s:\t\t %d", nvs_name, value);
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        break;
      default :
        if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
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
	int32_t q = 1000;		// Q = 1 * 1000 for NVS storage.
	int32_t gain = 0;
	int32_t boost = 0;

	// Read
	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err)); }
	} else {
		// ---- Clear EQ Parameters ---- //
		for (int i = 1; i <= DSP_MEME_FILTERS; i++) {
			// Load TweakEQ parameters if available
			strcpy(nvs_prefix, "Flat");
			sprintf(tmpstr, "%d", i);
			strcat(nvs_prefix, tmpstr);		// Should be something like "TweakEQ1" here

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_f0");		// start with the frequency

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

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
			}

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_q");		// start with the frequency
			err = nvs_set_i32(my_handle, nvs_name, q);

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
			}

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_gain");		// start with the frequency
			err = nvs_set_i32(my_handle, nvs_name, gain);

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
			}

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_boost");		// start with the frequency
			err = nvs_set_i32(my_handle, nvs_name, boost);

			if(err != ESP_OK) {
				if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
			}
		}

		if (debug) { ESP_LOGW(UART_TAG, "EQ Parameters cleared."); }
	}

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
  	if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
  } else {
  	if (debug) { ESP_LOGI(NVS_TAG, "Commit complete"); }
  }

  // Close
  nvs_close(my_handle);
	free(nvs_name);
	free(nvs_prefix);
	free(tmpstr);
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
  //ESP_LOGI(NVS_TAG, "Debug mode: %d", mode);
  if (err == ESP_OK) {
    //debug = (int) mode;
    ESP_LOGI(NVS_TAG, "Lock status: %d", lock);
  }

  strcpy(nvs_name, "debug_mode");
  err = nvs_get_i32(my_handle, nvs_name, &mode);
  //ESP_LOGI(NVS_TAG, "Debug mode: %d", mode);
  if (err == ESP_OK) {
    debug = (int) mode;
    //ESP_LOGI(NVS_TAG, "Debug now set: %d", debug);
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
  err = nvs_set_i32(my_handle, nvs_name, (int32_t) mode);
  debug = mode;

  if (mode == 1) {
      esp_log_level_set("*", ESP_LOG_INFO);
  } else {
    esp_log_level_set("*", ESP_LOG_NONE);
  }

  err = nvs_commit(my_handle);
  if (err != ESP_OK) {
  	if (debug && !lock) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
  } else {
  	if (debug && !lock) { ESP_LOGI(DSP_TAG, "DSP output enabled."); }
  }

  // Close
  nvs_close(my_handle);
  free(nvs_name);
  return;
}

void dsp_voice_select(int select) {
	nvs_handle_t my_handle;
	esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
	char *nvs_name = malloc(128);
	char *nvs_prefix = malloc(36);
	char *tmpstr = malloc(36);
	char *voice = malloc(36);
  // double dst_ratio = 0;
  double spoc_ratio = 0;
	double multiplier = 1e3;				                    // multiplier for decimal values to be written to NVS

	int offset = MOD_MEMEEQ_ALG0_STAGE0_B0_ADDR;				// memory address offset
	int addr = 0;
  int invert = 0;
  double gain = 0;                                    // this will be the linear gain paramter in dB

	// Parametric EQ Filter coefficients
	int coeff[5] = {0, 0, 0, 0, 0};		// {b0, b1, b2, a1, a2}

	int32_t f0;                                         // Filter corner frequency
	int32_t q;				                                  // Reminder: Q = 1 * 1000 for NVS storage.
	int32_t boost;                                      // Level boost at corner frequency
  /*
  int32_t dst_lvl;                                    // Distortion level (dB)
  int32_t dst_f0;                                     // Distortion 2nd Order LPF corner frequency (Hz)
  int32_t dst_mute;                                   // Distortion mute (1 = Mute, 0 = Unmute)
  */
  int32_t spoc_f0 = 3600;                             // SpOC 2nd Order HPF cornder frequency (Hz)
  int32_t spoc_lvl = -40;                             // SpOC level (dB)
  int32_t spoc_mute = 1;                              // SpOC Mute (1 = Mute, 0 = Unmute)
  int32_t spoc_inv = -1;                              // SpOC channel invert

  if ((select < 0) || (select > DSP_MEME_VOICES)) {
    if (debug) { ESP_LOGE(NVS_TAG, "Invalid voice selection."); }
  }

  // Select voice and load distortion characteristics
	switch(select) {
		case 0:
			strcpy(voice, "HiFi");
      //i2c_dsp_param_write(1, MOD_SPOC_MUTE_MUTENOSLEWALG6MUTE_ADDR, DSP_HIGH);		// UnMute the SPOC output in the DSP
			break;
		case 1:
      strcpy(voice, "OldScl");
      //i2c_dsp_param_write(1, MOD_SPOC_MUTE_MUTENOSLEWALG6MUTE_ADDR, DSP_LOW);		// Mute the SPOC output in the DSP
			break;
		case 2:
      strcpy(voice, "Cube");
      //i2c_dsp_param_write(1, MOD_SPOC_MUTE_MUTENOSLEWALG6MUTE_ADDR, DSP_LOW);		// Mute the SPOC output in the DSP
			break;
		case 3:
			strcpy(voice, "Flat");
      //i2c_dsp_param_write(1, MOD_SPOC_MUTE_MUTENOSLEWALG6MUTE_ADDR, DSP_HIGH);		// UnMute the SPOC output in the DSP
			break;
    default:
      sprintf(voice, "EQ%dN", select);   // Extensible custom EQ settings above MEME settings 0-3
      break;
	}

  // ---- Load SpOC MEME Parameters ---- //
  strcpy(nvs_name, voice);
	strcat(nvs_name, "_SpOC_f0");		// start with the frequency
	err = nvs_get_i32(my_handle, nvs_name, &spoc_f0);
	switch (err) {
		case ESP_OK:
			break;
		case ESP_ERR_NVS_NOT_FOUND:
			if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
			spoc_f0 = 3600;
			break;
		default :
			if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
	}

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_lvl");		// next grab the lvl
  err = nvs_get_i32(my_handle, nvs_name, &spoc_lvl);
  switch (err) {
    case ESP_OK:
      spoc_ratio = pow(10, (((double) (spoc_lvl / multiplier)) / 20));
      spoc_current_level = (spoc_lvl / multiplier);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
      spoc_lvl = -40;
      spoc_current_level = spoc_lvl;
      break;
    default :
      if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_mte");		// grab the Mute (NOTE: NVS names are 15 chars max)
  err = nvs_get_i32(my_handle, nvs_name, &spoc_mute);
  switch (err) {
    case ESP_OK:
      spoc_current_mute = spoc_mute;
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
      spoc_mute = 1;
      spoc_current_mute = spoc_mute;
      break;
    default :
      if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_SpOC_inv");		// grab the Mute
  err = nvs_get_i32(my_handle, nvs_name, &spoc_inv);
  switch (err) {
    case ESP_OK:
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
      spoc_inv = -1;
      write_dsp_meme_spoc(select, (double) spoc_f0, (double) spoc_lvl, (int) spoc_mute, (int) spoc_inv);
      break;
    default :
      if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
  }

  // ---- Load EQ Distortion Parameters (deprecated w/ 96 kHz)---- //
  /*
  strcpy(nvs_name, voice);
	strcat(nvs_name, "_dst_f0");		// start with the frequency
	err = nvs_get_i32(my_handle, nvs_name, &dst_f0);
	switch (err) {
		case ESP_OK:
			break;
		case ESP_ERR_NVS_NOT_FOUND:
			if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
			dst_f0 = 1000;
			break;
		default :
			if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
	}

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_dst_lvl");		// next grab the lvl
  err = nvs_get_i32(my_handle, nvs_name, &dst_lvl);
  dst_ratio = pow(10, (((double) (dst_lvl / multiplier)) / 20));
  switch (err) {
    case ESP_OK:
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
      dst_lvl = -40;
      break;
    default :
      if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
  }

  strcpy(nvs_name, voice);
  strcat(nvs_name, "_dst_mute");		// grab the Mute
  err = nvs_get_i32(my_handle, nvs_name, &dst_mute);
  switch (err) {
    case ESP_OK:
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
      dst_mute = 1;
      write_dsp_meme_dst(select, (double) dst_f0, (double) dst_lvl, (int) dst_mute);
      break;
    default :
      if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
  }
  */

	// ---- Load EQ Filter Parameters ---- //
  if (debug) { ESP_LOGI(DSP_TAG, "Loading MEME Mode: %s", voice); }
	for (int i = 1; i <= DSP_MEME_FILTERS; i++) {

		// Load Voice parameters from NVS
		strcpy(nvs_prefix, voice);
		sprintf(tmpstr, "%d", i);
		strcat(nvs_prefix, tmpstr);		// Should be something like "TweakEQ1" here

		strcpy(nvs_name, nvs_prefix);
		strcat(nvs_name, "_f0");		// start with the frequency
		err = nvs_get_i32(my_handle, nvs_name, &f0);
		switch (err) {
			case ESP_OK:
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        if (i == 1) {
          f0 = 10;                                  // Filter 1 is HPF
        } else if (i == 10) {
          if (AUDIO_SAMPLE_RATE == 96000) {         // Filter 10 is LPF
            f0 = 40000;
          } else {
            f0 = 23000;
          }
        } else {
          f0 = 1000;                                // Filters 2 -9 are Peak EQ
        }

				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

		strcpy(nvs_name, nvs_prefix);
		strcat(nvs_name, "_q");		// next get Q value
		err = nvs_get_i32(my_handle, nvs_name, &q);
		switch (err) {
			case ESP_OK:
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				q = 1000;
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

		/* --- for MEME filters, let's assume gain = 0 to save some time ---- //
		strcpy(nvs_name, nvs_prefix);
		strcat(nvs_name, "_gain");		// start with the frequency
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
			case ESP_OK:
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
				break;
			default :
				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
		}
		----------------------------------------------------------------------*/

		strcpy(nvs_name, nvs_prefix);
		strcat(nvs_name, "_boost");		// now grab the boost value
		err = nvs_get_i32(my_handle, nvs_name, &boost);
		switch (err) {
			case ESP_OK:
        if (debug) {
          // Load the filter values into an array.
          //ESP_LOGW(UART_TAG, "%s: \t %d Hz   \t Q: %.3f \t Gain: %0.3f dB\t Boost: %.3f dB", nvs_prefix, f0, (double) (q / multiplier), (double) 0, (double) (boost / multiplier));
        }
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				boost = 0;
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

		// Let's calculate the coefficients and load them into in the SafeWrite registers
		addr = ((i * 5) - 5) + offset;

		// Write MEME filter information to DSP
    if (i == 1) {                                             // 2nd Order Butterworth Highpass filter
      butter12_hpf(coeff, f0, gain);
    } else if ((i > 1) && (i < DSP_MEME_FILTERS)) {             // PeakEQ filters
      peak_eq(coeff, f0, (q / multiplier), 0, (boost / multiplier));
    } else if (i == DSP_MEME_FILTERS) {                         // 2nd Order Butterworth Lowpass filter
      butter12_lpf(coeff, f0, gain);
    }

		i2c_dsp_filter_write(1, addr, coeff, 5);
	}

  // Write MEME distortion information to DSP
  /* ------------------------
  if (dst_mute < 1) {
    // Distortion path is unmuted, so lets load the filter params, set the level, and unmute
    butter12_lpf(coeff, dst_f0, gain);                                                                  // calculate the coefficients for DST filter
    i2c_dsp_filter_write(1, MOD_DST_FILTER_ALG0_STAGE0_B0_ADDR, coeff, 5);                              // load DST filter coefficients to DSP
    i2c_dsp_param_write(1, MOD_MEME_MIXER_ALG0_STAGE0_VOLTWO_ADDR, fixtoint(dst_ratio));                // load the DST gain level
    i2c_dsp_param_write(1, MOD_DST_MUTE_MUTENOSLEWALG5MUTE_ADDR, DSP_HIGH);		                          // un-Mute the DST output in the DSP (8388608)
  } else {
    // Dist channel is muted, so who cares about the other parameters. Just mute to save clk cycles
    i2c_dsp_param_write(1, MOD_DST_MUTE_MUTENOSLEWALG5MUTE_ADDR, DSP_LOW);
  }
  ------------------------- */

  // Write SpOC MEME information to DSP
  if (spoc_mute < 1) {
    // SpOC path is unmuted, so lets load the filter params, set the level, and unmute
    if (spoc_inv >= 1) {
      invert = DSP_INVERT_VALUE;
    } else if (spoc_inv <= 0) {
      invert = -DSP_INVERT_VALUE;
    }

    // butter12_hpf(coeff, spoc_f0, gain);                                                               // DEPRICATED: calculate the coefficients for the SpOC filter
    // i2c_dsp_filter_write(1, MOD_SPOC_FILTER_ALG0_STAGE0_B0_ADDR, coeff, 5);                           // DEPRICATED: load SpOC filter coefficients to DSP
    i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLTWO_ADDR, fixtoint(spoc_ratio));               // load the SpOC gain level
    i2c_dsp_param_write(1, MOD_SPOC_INV_EQ1940INVERT1GAIN_ADDR, (int) invert);				                   // Set the channel to invert by default
    i2c_dsp_param_write(1, MOD_SPOC_MUTE_MUTENOSLEWALG6MUTE_ADDR, DSP_HIGH);		                         // un-Mute the SpOC output in the DSP (8388608)
  } else {
    // SpOC channel is muted, so who cares about the other parameters. Just mute to save clk cycles
    i2c_dsp_param_write(1, MOD_SPOC_MUTE_MUTENOSLEWALG6MUTE_ADDR, DSP_LOW);
  }

  nvs_close(my_handle);
	free(nvs_name);
	free(nvs_prefix);
	free(tmpstr);
	return;
}

int set_level_sw_type(int pos) {
  nvs_handle_t my_handle;
	esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
	char *nvs_name = malloc(128);

  strcpy(nvs_name, "LevelSw");
  if (debug) { ESP_LOGI(DSP_TAG, "%s = %d", nvs_name, pos); }
  err = nvs_set_i32(my_handle, nvs_name, pos);          // 16 pos FP03 for Default
  switch (err) {
    case ESP_OK:
      if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, pos); }
      break;
    default :
      if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) writing!", esp_err_to_name(err)); }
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
      err = nvs_set_i32(my_handle, nvs_name, pos);          // 16 pos FP03 for Default
      if(err != ESP_OK) {
        if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
      } else {
        // if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 0); }
      }
      break;
    default :
      if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
  }

  free(nvs_name);
  return pos;
}

void dsp_level_select(double level) {
	double vol = pow(10, (((double) (xvol + level) / 20)));
  double spoc_lvl = -40;

  if (spoc_current_mute < 1) {
    spoc_lvl = pow(10, (((double) (spoc_current_level + level) / 20)));
    if (debug) { ESP_LOGI(DSP_TAG, "spoc_current_level: %f", spoc_current_level); }
    if (debug) { ESP_LOGI(DSP_TAG, "spoc_lvl: %f", spoc_lvl); }
    i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLTWO_ADDR, fixtoint(spoc_lvl));
  }

  i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLONE_ADDR, fixtoint(vol));
  return;

  /* ------------
	nvs_handle_t my_handle;
	esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
	char *nvs_name = malloc(128);
	double multiplier = 1e3;				// multiplier for decimal values to be written to NVS
  int32_t gain = 0;
	double vol = 0;

	if (err != ESP_OK) {
		if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err)); }
	} else {
		// ---- Load GAIN Parameters ---- //
		strcpy(nvs_name, "GainXLR");
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
			case ESP_OK:
				//ESP_LOGW(NVS_TAG, "%s:\t %.3f dB", nvs_name, (double) (gain / multiplier));
				vol = (double) (gain / multiplier) + level;
				if (debug) { ESP_LOGW(NVS_TAG, "Updated:\t %.3f dB", (double) vol); }
				ratio = pow(10, (((double) vol) / 20));
				//ESP_LOGW(NVS_TAG, "Value:\t %d ", (int) fixtoint((double) ratio));
				i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLONE_ADDR, fixtoint(ratio));
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}
	}

  free(nvs_name);
  ---------- */

}

void dsp_level_init() {
  int gp0 = 0;
  int gp1 = 0;
  int gp2 = 0;
  int gp3 = 0;
  int voice0 = 0;
  int voice1 = 1;
  int mode = 3;
  int pos = 0;
  int level = 0;
  //int invert = 0;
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

	if (debug) { ESP_LOGI(GPIO_TAG, "GPIO: %d %d %d %d", gp3, gp2, gp1, gp0); }
	switch(level) {
		case 0:
			db = -2.5;
			break;
		case 1:
			db = -3;
			break;
		case 2:
			db = -4;
			break;
		case 3:
			db = -5;
			break;
		case 4:
			db = -6;
			break;
		case 5:
			db = -7;
			break;
		case 6:
			db = -8;
			break;
		case 7:
			db = -9;
			break;
		case 8:
			db = -10;
			break;
		case 9:
			db = 3;
			break;
		case 10:
			db = 1.5;
			break;
		case 11:
			db = 0;
			break;
		case 12:
			db = -0.5;
			break;
		case 13:
			db = -1;
			break;
		case 14:
			db = -1.5;
			break;
		case 15:
			db = -2;
			break;
	}

	dsp_level_select((double) db);
	if (debug) { ESP_LOGI(GPIO_TAG, "Level Select: %0.1f dB", db); }

  // Get MEME settings from GPIO pins
  voice0 = gpio_get_level(GPIO_VOICE0);
  voice1 = gpio_get_level(GPIO_VOICE1) << 1;
  mode = voice0 + voice1;
  if (debug) { ESP_LOGI(GPIO_TAG, "Voice Select: %d", mode); }
  dsp_voice_select(mode);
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
  } else if (ch == 3) {
    strcpy(nvs_name, "InvSPOC");
  }

  if (invert == 1) {
    invert = DSP_INVERT_VALUE;
  } else if (invert == -1) {
    invert = -DSP_INVERT_VALUE;
  }

  switch (err) {
    case ESP_OK:
      if (ch == 1) {
        i2c_dsp_param_write(1, MOD_CROSSOVER1_ALG0_CROSSOVERFILTER3WAYALGDP1LOWINVERT_ADDR, invert);				// Set the channel to invert by default
        inv1 = invert;
      } else if (ch == 2) {
        i2c_dsp_param_write(1, MOD_CROSSOVER1_ALG0_CROSSOVERFILTER3WAYALGDP1HIGHINVERT_ADDR, invert);				// Set the channel to invert by default
        inv2 = invert;
      } else if (ch == 3) {
        i2c_dsp_param_write(1, MOD_SPOC_INV_EQ1940INVERT1GAIN_ADDR, invert);				// Set the channel to invert by default
        inv3 = invert;
      }

      if (debug) {
        ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, invert);
      }

      err = nvs_set_i32(my_handle, nvs_name, (int32_t) invert);
      if(err != ESP_OK) {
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
      err = nvs_set_i32(my_handle, nvs_name, (int32_t) invert);
      if(err != ESP_OK) {
        if (debug) {
          ESP_LOGE(NVS_TAG, "Write failed!");
        }
      } else {
        if (ch == 1) {
          i2c_dsp_param_write(1, MOD_CROSSOVER1_ALG0_CROSSOVERFILTER3WAYALGDP1LOWINVERT_ADDR, invert);				// Set the channel to invert by default
          inv1 = invert;
        } else if (ch == 2) {
          i2c_dsp_param_write(1, MOD_CROSSOVER1_ALG0_CROSSOVERFILTER3WAYALGDP1HIGHINVERT_ADDR, invert);				// Set the channel to invert by default
          inv2 = invert;
        }  else if (ch == 3) {
          i2c_dsp_param_write(1, MOD_SPOC_INV_EQ1940INVERT1GAIN_ADDR, invert);				// Set the channel to invert by default
          inv3 = invert;
        }

        if (debug) {
          ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, invert);
        }
      }
      break;

    default :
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

	// EQ parameters values
	int32_t f0 = 0;
	int32_t q = 0;
	int32_t gain = 0;
	int32_t boost = 0;
  int32_t type = 0;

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
  int calibration = 0;
  int twt_delay = 1;
  int mid_delay = 1;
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
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Updating DSP Program version...");
          }
					int prog_size = sizeof(dspProg);
					dsp_load_prog(dspProg, prog_size);
				}
				break;
			case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
  				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
  				ESP_LOGE(NVS_TAG, "Programming DSP...");
        }

				int prog_size = sizeof(dspProg);
				dsp_load_prog(dspProg, prog_size);
				break;
			default :
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
		}

    // ---- Load Crossover Parameters ---- //
		for (int i = 1; i <= DSP_XOVR_FILTERS; i++) {
      // Load TweakEQ parameters if available
      strcpy(nvs_prefix, "Xovr");
      sprintf(tmpstr, "%d", i);
      strcat(nvs_prefix, tmpstr);		// Should be something like "TweakEQ1" here

      strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_type");		// start with the frequency
			err = nvs_get_i32(my_handle, nvs_name, &type);
			switch (err) {
				case ESP_OK:
          if (debug) {
  					ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, type);
          }
					break;
				case ESP_ERR_NVS_NOT_FOUND:
          if (debug) {
  					ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
          }
					break;
				default :
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
			  }

      strcpy(nvs_name, nvs_prefix);
      strcat(nvs_name, "_f0");		// start with the frequency
      err = nvs_get_i32(my_handle, nvs_name, &f0);
      switch (err) {
        case ESP_OK:
          xovr_f0[i] = f0;
          if (debug) { ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, f0);}
          break;
        case ESP_ERR_NVS_NOT_FOUND:
          if (debug) {
            ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
          }
          break;
        default :
          if (debug) {
            ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
      }

      strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_gain");		// start with the frequency
			err = nvs_get_i32(my_handle, nvs_name, &gain);
			switch (err) {
				case ESP_OK:
          if (debug) { ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain); }
          set_dsp_xovr(i, f0, (gain / multiplier));
					break;
				case ESP_ERR_NVS_NOT_FOUND:
          if (debug) {
  					ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
          }

          // set type if uninitilized
          if (i == 1) {
            set_dsp_xovr(i, 600, 0);   // WFR: Linkwitz-Riley 24dB/oct LPF
          } else if (i == 2) {
            set_dsp_xovr(i, 600, 0);   // MID1: Linkwitz-Riley 24dB/oct HPF
          } else if (i == 3) {
            set_dsp_xovr(i, 3600, 0);   // MID2: Linkwitz-Riley 24dB/oct LPF
          } else if (i == 4) {
            set_dsp_xovr(i, 3600, 0);   // TWT: Linkwitz-Riley 24dB/oct HPF
          }

					break;
				default :
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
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
        err = nvs_set_i32(my_handle, nvs_name, (int32_t) ver);
        if(err != ESP_OK) {
          if (debug) {
            ESP_LOGE(NVS_TAG, "Write failed!");
          }
        } else {
          if (debug) {
            ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, ver);
          }
        }
				break;
			default :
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
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        err = nvs_set_i32(my_handle, nvs_name, 9999999);
        if(err != ESP_OK) {
          if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
        } else {
          if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 9999999); }
        }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    strcpy(nvs_name, "Model");
		err = nvs_get_i32(my_handle, nvs_name, &model);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s    (1):\t %d", nvs_name, model);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        err = nvs_set_i32(my_handle, nvs_name, 1026201);  // FP03 for Default
        if(err != ESP_OK) {
          if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
        } else {
          if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 1026201); }
        }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    strcpy(nvs_name, "Speaker");
		err = nvs_get_i32(my_handle, nvs_name, &speaker);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s (2):\t %d", nvs_name, speaker);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        err = nvs_set_i32(my_handle, nvs_name, 0);      // Default Left speaker
        if(err != ESP_OK) {
          if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
        } else {
          if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 0); }
        }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

		strcpy(nvs_name, "PartNumber");
		err = nvs_get_i32(my_handle, nvs_name, &pn);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s (3):\t %d", nvs_name, pn);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        err = nvs_set_i32(my_handle, nvs_name, 5051701);  // Buffalo P/N for Default
        if(err != ESP_OK) {
          if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
        } else {
          if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 5051701); }
        }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

		strcpy(nvs_name, "ChannelCount");
		err = nvs_get_i32(my_handle, nvs_name, &channels);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s (4):\t %d", nvs_name, channels);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        err = nvs_set_i32(my_handle, nvs_name, 3);  // 3 channels for Buffalo
        if(err != ESP_OK) {
          if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
        } else {
          if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 3); }
        }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
		}

    strcpy(nvs_name, "Calibration");
		err = nvs_get_i32(my_handle, nvs_name, &calibration);
		switch (err) {
			case ESP_OK:
				ESP_LOGW(NVS_TAG, "%s (5):\t %d", nvs_name, calibration);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
				if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
        err = nvs_set_i32(my_handle, nvs_name, 20230825);  // FP03 for Default
        if(err != ESP_OK) {
          if (debug) { ESP_LOGE(NVS_TAG, "Write failed!"); }
        } else {
          if (debug) { ESP_LOGI(NVS_TAG, "Write complete: %s = %d", nvs_name, 20230825); }
        }
				break;
			default :
				if (debug) { ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err)); }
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

    strcpy(nvs_name, "InvSPOC");
    err = nvs_get_i32(my_handle, nvs_name, &invert);
    switch (err) {
      case ESP_OK:
        dsp_invert_channel(3, invert);
        if (debug) {
          ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, invert);
        }
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
        dsp_invert_channel(3, invert);
        break;
      default:
        if (debug) {
          ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
    }

    // ---- Load TWT Delay Parameter ---- //
		strcpy(nvs_name, "TWTDelay");
		err = nvs_get_i32(my_handle, nvs_name, &twt_delay);
		switch (err) {
			case ESP_OK:
        if (debug) {
  				ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, twt_delay);
        }
				set_dsp_twt_delay(twt_delay);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
  				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
				set_dsp_twt_delay(19);   // default of 80 samples of delay
				break;
			default :
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
		}

    // ---- Load MID Delay Parameter ---- //
		strcpy(nvs_name, "MIDDelay");
		err = nvs_get_i32(my_handle, nvs_name, &mid_delay);
		switch (err) {
			case ESP_OK:
        if (debug) {
  				ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, mid_delay);
        }
				set_dsp_mid_delay(mid_delay);
				break;
			case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
  				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
				set_dsp_mid_delay(19);   // default of 80 samples of delay
				break;
			default :
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
		}

		// ---- Load GAIN Parameters ---- //
		strcpy(nvs_name, "GainXLR");
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
			case ESP_OK:
        if (debug) {
  				ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
        }
				set_dsp_xlr_level((double) (gain / multiplier));
				break;
			case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
  				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
				set_dsp_xlr_level((double) (-4.8));
				break;
			default :
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
		}

		strcpy(nvs_name, "GainBTR");
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
			case ESP_OK:
        if (debug) {
  				ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
        }
				//set_dsp_btr_level((double) (gain / multiplier));
				break;
			case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
  				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
				//set_dsp_btr_level((double) (-7.0));
				break;
			default :
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
		}

		strcpy(nvs_name, "GainTWT");
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
			case ESP_OK:
        if (debug) {
  				ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
        }
				set_dsp_gain_level(0, (double) (gain / multiplier));
				break;
			case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
  				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
				set_dsp_gain_level(0, (double) (0.0));
				break;
			default :
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
		}

    strcpy(nvs_name, "GainMID");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
      case ESP_OK:
        if (debug) {
          ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
        }
        set_dsp_gain_level(1, (double) (gain / multiplier));
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
        set_dsp_gain_level(1, (double) (-3.8));
        break;
      default :
        if (debug) {
          ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
    }

		strcpy(nvs_name, "GainWFR");
		err = nvs_get_i32(my_handle, nvs_name, &gain);
		switch (err) {
			case ESP_OK:
        if (debug) {
  				ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
        }
				set_dsp_gain_level(2, (double) (gain / multiplier));
				break;
			case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
  				ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
				set_dsp_gain_level(2, (double) (-3.8));
				break;
			default :
        if (debug) {
  				ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
		}

    strcpy(nvs_name, "GainSPOC");
    err = nvs_get_i32(my_handle, nvs_name, &gain);
    switch (err) {
      case ESP_OK:
        if (debug) {
          ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, gain);
        }
        set_dsp_gain_level(3, (double) (gain / multiplier));
        break;
      case ESP_ERR_NVS_NOT_FOUND:
        if (debug) {
          ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
        }
        set_dsp_gain_level(3, (double) (-30));
        break;
      default :
        if (debug) {
          ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
        }
    }

		// ---- Load EQ Parameters ---- //
    /* ------------ deprecated with 96 kHz
		for (int i = 1; i <= DSP_EQ_FILTERS; i++) {
			// Load TweakEQ parameters if available
			strcpy(nvs_prefix, "TweakEQ");
			sprintf(tmpstr, "%d", i);
			strcat(nvs_prefix, tmpstr);		// Should be something like "TweakEQ1" here

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_f0");		// start with the frequency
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
				default :
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
			}

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_q");		// start with the frequency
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
				default :
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
			}

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_gain");		// start with the frequency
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
				default :
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
			}

			strcpy(nvs_name, nvs_prefix);
			strcat(nvs_name, "_boost");		// start with the frequency
			err = nvs_get_i32(my_handle, nvs_name, &boost);
			switch (err) {
				case ESP_OK:
          if (debug) {
  					ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, boost);
          }
					set_dsp_filter(i, (double) f0, (double) (q / multiplier), (double) (gain / multiplier), (double) (boost / multiplier));				// write the filter parameters to the DSP.
					break;
				case ESP_ERR_NVS_NOT_FOUND:
          if (debug) {
  					ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
          }
					set_dsp_filter(i, (double) (1000), (double) (1), (double) (0), (double) (0));
					break;
				default :
          if (debug) {
  					ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
          }
			}
		} ------------------- */

    // ---- Check MEME EQ Parameters ---- //
    for (int c = 1; c <= DSP_MEME_VOICES; c++) {
    	for (int i = 1; i <= DSP_MEME_FILTERS; i++) {
    			// Load TweakEQ parameters if available
          switch (c) {
            case 1:
              strcpy(nvs_mode, "HiFi");
              strcpy(nvs_prefix, "HiFi");
              break;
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
              sprintf(nvs_mode, "EQ%dN", (c - 1));   // Extensible custom EQ settings above MEME settings 0-3
              strcpy(nvs_prefix, nvs_mode);
              break;
          }

    			sprintf(tmpstr, "%d", i);
    			strcat(nvs_prefix, tmpstr);		// Should be something like "TweakEQ1" here

    			strcpy(nvs_name, nvs_prefix);
    			strcat(nvs_name, "_f0");		// start with the frequency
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
    				default :
              if (debug) {
      					ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
              }
    			}

    			strcpy(nvs_name, nvs_prefix);
    			strcat(nvs_name, "_q");		// start with the frequency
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
    				default :
              if (debug) {
      					ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
              }
    			}

    			strcpy(nvs_name, nvs_prefix);
    			strcat(nvs_name, "_gain");		// start with the frequency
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
    				default :
              if (debug) {
      					ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
              }
    			}

    			strcpy(nvs_name, nvs_prefix);
    			strcat(nvs_name, "_boost");		// start with the frequency
    			err = nvs_get_i32(my_handle, nvs_name, &boost);
    			switch (err) {
    				case ESP_OK:
              if (debug) {
      					ESP_LOGI(NVS_TAG, "%s: %d", nvs_name, boost);
              }
    					//set_dsp_filter(i, (double) f0, (double) (q / multiplier), (double) (gain / multiplier), (double) (boost / multiplier));				// write the filter parameters to the DSP.
    					break;
    				case ESP_ERR_NVS_NOT_FOUND:
              if (debug) {
      					ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
              }
              if ((i == 1) || (i == 10)) {
                // Set default for HPF/LFP filters #1 and #10
                switch(i) {
                  case 1: // this is the Butterworth HPF for low frequencies
                    write_dsp_meme_filter(nvs_mode, i, (double) (20), (double) (1), (double) (0), (double) (0));
                    break;
                  case 10: // this is the Butterworth LPF for High frequencies
                    if (AUDIO_SAMPLE_RATE == 96000) {
                      write_dsp_meme_filter(nvs_mode, i, (double) (40000), (double) (1), (double) (0), (double) (0));
                    } else {
                      write_dsp_meme_filter(nvs_mode, i, (double) (22000), (double) (1), (double) (0), (double) (0));
                    }
                    break;
                }
              } else {
                write_dsp_meme_filter(nvs_mode, i, (double) (1000), (double) (1), (double) (0), (double) (0));
              }

    					break;
    				default :
              if (debug) {
      					ESP_LOGE(NVS_TAG, "Error (%s) reading!", esp_err_to_name(err));
              }
          }
    	 }
    }

		// ---- Load Limiter Parameters ---- //
		for (int num = 1; num <= DSP_LIMITERS; num++) {
			// Write filter parameters to NVS
			strcpy(nvs_prefix, "Limiter");			// "Limiter"
			sprintf(tmpstr, "%d", num);				// create string from the filter num
			strcat(nvs_prefix, tmpstr);				// e.g. "Limiter1"

			for(int i = 0; i < 4; i++) {
				if (i == 0) {
					strcpy(nvs_name, nvs_prefix);
					strcat(nvs_name, "_addr");			// starting address
					err = nvs_get_i32(my_handle, nvs_name, &addr);

					if(err != ESP_OK) {
            if (debug) {
  						ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
            }
					} else {
            if (debug) {
  						ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (int) addr);
            }
					}
				} else if (i == 1) {
					strcpy(nvs_name, nvs_prefix);
					strcat(nvs_name, "_thresh");			// RMS TC
					err = nvs_get_i32(my_handle, nvs_name, &thresh);

					if(err != ESP_OK) {
            if (debug) {
  						ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
            }
					} else {
            if (debug) {
  						ESP_LOGI(NVS_TAG, "%s = %f", nvs_name, (double) (thresh / multiplier));
            }
					}
				} else if (i == 2) {
					strcpy(nvs_name, nvs_prefix);
					strcat(nvs_name, "_rmstc");			// rmstc
					err = nvs_get_i32(my_handle, nvs_name, &rmstc);

					if(err != ESP_OK) {
            if (debug) {
  						ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name);
            }
					} else {
            if (debug) {
  						ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (uint32_t) rmstc);
            }
					}
				} else if (i == 3) {
					strcpy(nvs_name, nvs_prefix);
					strcat(nvs_name, "_decay");			// decay
					err = nvs_get_i32(my_handle, nvs_name, &decay);

					if(err != ESP_OK) {
						if (debug) { ESP_LOGE(NVS_TAG, "%s: not initialized", nvs_name); }
						if (num == 1) {
							set_dsp_limiter(num, (int) MOD_TWT_LIMITER_ALG0_THRESHOLD_ADDR, (double) (-20), (10), (int) (5));
						} else if (num == 2) {
							set_dsp_limiter(num, (int) MOD_MID_LIMITER_ALG0_THRESHOLD_ADDR, (double) (-20), (10), (int) (5));
            } else if (num == 3) {
              set_dsp_limiter(num, (int) MOD_WFR_LIMITER_ALG0_THRESHOLD_ADDR, (double) (-20), (10), (int) (5));
						}
					} else {
						if (debug) { ESP_LOGI(NVS_TAG, "%s = %d", nvs_name, (int) (decay / multiplier)); }
            if (num == 1) {
              addr = (int) MOD_TWT_LIMITER_ALG0_THRESHOLD_ADDR;
            } else if (num == 2) {
              addr = (int) MOD_MID_LIMITER_ALG0_THRESHOLD_ADDR;
            } else if (num == 3) {
              addr = (int) MOD_WFR_LIMITER_ALG0_THRESHOLD_ADDR;
            }
						set_dsp_limiter(num, (int) addr, (double) ((double) thresh / (double) multiplier), (uint32_t) (rmstc), (int) (decay / multiplier));
					}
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

void nvs_write(char *name, int32_t value) {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  char *nvs_name = malloc(128);

  strcpy(nvs_name, name);
  err = nvs_set_i32(my_handle, nvs_name, value);
  err = nvs_commit(my_handle);

  if (err != ESP_OK) {
    if (debug) { ESP_LOGE(NVS_TAG, "Commit Failed!"); }
  } else {
    if (debug) { ESP_LOGI(NVS_TAG, "OTP written to NVS"); }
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
	if (debug) { ESP_LOGI(GPIO_TAG, "GPIO pin %d set to: %d", buff[0], buff[1]); }

	//sprintf(txt_buffer, "GPIO pin %d set to: %d", buff[0], buff[1]);
	txt_flag = 1;
	return ret;
}

static esp_err_t gpio_read(char *buff, int buff_size) {
	esp_err_t ret = 0;
	ret = gpio_get_level(buff[0]);
	if (debug) { ESP_LOGI(GPIO_TAG, "GPIO pin %d is to: %d", buff[0], ret); }

	//sprintf(txt_buffer, "GPIO pin %d set to: %d", buff[0], ret);
	txt_flag = 1;
	return ret;
}

static void IRAM_ATTR gpio_isr_handler(void* arg) {
    uint32_t gpio_num = (uint32_t) arg;
    xQueueSendFromISR(gpio_evt_queue, &gpio_num, NULL);
    //ESP_LOGI(GPIO_TAG, "Interrupt triggered on pin %d...", gpio_num);

}

static void gpio_task(void* arg) {
    uint32_t io_num;
    int voice0 = 0;
    int voice1 = 1;
    int limiter_status = 0;
    int gp0 = 0;
    int gp1 = 0;
    int gp2 = 0;
    int gp3 = 0;
    int pos = 0;
    int mode = 3;
    int level = 0;
    int temp = 0;
    int flag = 0;
    int twt_status = 0;
    double db = 0;

    for(;;) {
        if(xQueueReceive(gpio_evt_queue, &io_num, portMAX_DELAY)) {
           //GPIO Interrupt code goes here...

        	/* if(io_num == GPIO_VMON) {
            ESP_LOGI(GPIO_TAG, "V_MONITOR triggered...");
        		//gpio_set_level(GPIO_OUTPUT_MUTE, 0);								// power is shutting down
            //gpio_set_level(GPIO_OUTPUT_LED0, 1);
        		//i2c_dsp_param_write(1, MOD_WFR_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_LOW);						// Mute the WFR output in the DSP
				    //i2c_dsp_param_write(1, DSP_HF_MUTE, DSP_LOW);							// Mute the HF output in the DSP
        		//gpio_set_level(GPIO_OUTPUT_RST, 0);								// lift the #RST pin
        		gpio_set_level(GPIO_OUTPUT_BTIO, 1);								// power is shutting down

				//i2c_dsp_param_write(1, MOD_BTR_MUTE_MUTENOSLEWALG4MUTE_ADDR, DSP_LOW);							// Mute the BT right channel out in the DSP
      } else */
          if (io_num == GPIO_PROT) {
        		gpio_set_level(GPIO_OUTPUT_LED0, 1);								// make the LED RED
        		gpio_set_level(GPIO_OUTPUT_MUTE, 0);								// MUTE the output
          } else if ((io_num == GPIO_LIMITER) && (mute_status == 0)) {
            //ESP_LOGI(GPIO_TAG, "Limiter triggered pin %d...", io_num);
            limiter_status = gpio_get_level(GPIO_LIMITER);
            if (limiter_status >= 1) {
              gpio_set_level(GPIO_OUTPUT_LED0, 1);								// make the LED RED
            } else {
              gpio_set_level(GPIO_OUTPUT_LED0, 0);								// make the LED BLUE
            }
        	} else if ((io_num == 2) || (io_num == 4)) {
        		if (debug) { ESP_LOGI(GPIO_TAG, "Interrupt triggered on pin %d...", io_num); }
            vTaskDelay(50 / portTICK_RATE_MS);				 	// delay 10 ms
        		voice0 = gpio_get_level(GPIO_VOICE0);
        		voice1 = gpio_get_level(GPIO_VOICE1) << 1;
        		//voice_sel = (gpio_get_level(io_num) && voice_sel);
        		//ESP_LOGI(GPIO_TAG, "Voice0: %d", voice0);
        		//ESP_LOGI(GPIO_TAG, "Voice1: %d", voice1);
        		if ((voice0 + voice1 != mode) && (dsp_status == 1)) {
        			mode = voice0 + voice1;
            		if (debug) { ESP_LOGI(GPIO_TAG, "Voice Select: %d", mode); }
            		dsp_voice_select(mode);
        		}
        	} else if ((io_num == GPIO_GP0) || (io_num == GPIO_GP1) || (io_num == GPIO_GP2) || (io_num == GPIO_GP3)) {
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
    			  //ESP_LOGI(GPIO_TAG, "Triggered on: %d", io_num);
        		flag = 1;
          } else if ((io_num == GPIO_TWT_CLIP) || (io_num == GPIO_TWT_FAULT)) {
            if (debug) {
              twt_status = gpio_get_level(io_num);
              if (io_num == GPIO_TWT_CLIP) {
                ESP_LOGI(GPIO_TAG, "TWT_CLIP Status: %d", twt_status);
              } else if (io_num == GPIO_TWT_FAULT) {
                ESP_LOGI(GPIO_TAG, "TWT_FAULT Status: %d", twt_status);
              }
            }

            if (io_num == GPIO_TWT_FAULT) {
              if(gpio_get_level(io_num) == 0) {
                //gpio_set_level(GPIO_OUTPUT_LED0, 1);								// make the LED RED
              } else {
                gpio_set_level(GPIO_OUTPUT_LED0, 0);								// make the LED Green
              }
            }

        	}
        }

        // Allow some time for the other level bits to be set then read the register
        if (flag == 1) {
          vTaskDelay(20 / portTICK_RATE_MS);				 	// delay 10 ms
          pos = get_level_sw_type();

          // pos = 0;
          gp0 = gpio_get_level(GPIO_GP3);
          gp1 = gpio_get_level(GPIO_GP2) << 1;
          gp2 = gpio_get_level(GPIO_GP1) << 2;
          gp3 = gpio_get_level(GPIO_GP0) << 3;


    			//ESP_LOGI(GPIO_TAG, "POS: %d", pos);
    			if (pos == 1) {
    				temp = gp3 + gp2 + gp1 + gp0;
    			} else {
    				temp = (gp2 + gp1 + gp0) * 2 + 1;
    			}

          // if(debug) { ESP_LOGI(GPIO_TAG, "Temp: %d \tLevel: %d", temp, level); }
          if (temp != level) {
             level = temp;
    			   if(debug) { ESP_LOGI(GPIO_TAG, "GPIO: %d %d %d %d", gp3, gp2, gp1, gp0); }
    			   switch(level) {
                case 0:
                	db = -2.5;
                	break;
                case 1:
                  db = -3;
                  break;
                case 2:
                	db = -4;
                	break;
                case 3:
                  db = -5;
                  break;
                case 4:
                	db = -6;
                	break;
                case 5:
                  db = -7;
                  break;
                case 6:
                	db = -8;
                	break;
                case 7:
                  db = -9;
                  break;
                case 8:
                	db = -10;
                	break;
                case 9:
                  db = 3;
                  break;
                case 10:
                	db = 1.5;
                	break;
                case 11:
                  db = 0;
                  break;
                case 12:
                	db = -0.5;
                	break;
                case 13:
                  db = -1;
                  break;
                case 14:
                	db = -1.5;
                	break;
                case 15:
                  db = -2;
                  break;
        		 }
    			   if (dsp_status == 1) { dsp_level_select((double) db); }
    			   if (debug) { ESP_LOGI(GPIO_TAG, "Level Select: %0.1f dB", db); }
    		  }
    		  flag = 0;
        }
    }
}

static void gpio_config_init(void) {
  gpio_config_t io_conf;
  io_conf.intr_type = GPIO_PIN_INTR_DISABLE;
  io_conf.mode = GPIO_MODE_OUTPUT;
  io_conf.pin_bit_mask = GPIO_OUTPUT_PIN_SEL;
  io_conf.pull_down_en = 0;
  io_conf.pull_up_en = 1;
  gpio_config(&io_conf);
  gpio_set_level(GPIO_OUTPUT_LED0, 1);							// make the LED RED
  gpio_set_level(GPIO_OUTPUT_MUTE, 0);							// MUTE the output
  gpio_set_level(GPIO_OUTPUT_MUTE_TWT, 0);		  		// MUTE the output
  //gpio_set_level(GPIO_OUTPUT_BTIO, 1);							// MUTE the output
  vTaskDelay(100 / portTICK_RATE_MS);
  gpio_set_level(GPIO_OUTPUT_RST, 1);								// lift the #RST pin

  io_conf.intr_type = GPIO_PIN_INTR_ANYEDGE;
  io_conf.pin_bit_mask = GPIO_INPUT_PIN_SEL;
  io_conf.mode = GPIO_MODE_INPUT;
  //io_conf.pull_up_en = 0;
  gpio_config(&io_conf);

  // Example stuff needed to clean up
  //change GPIO interrupt type for one pin
  //gpio_set_intr_type(GPIO_VMON, GPIO_INTR_NEGEDGE);
  gpio_set_intr_type(GPIO_LIMITER, GPIO_INTR_ANYEDGE);
  gpio_set_intr_type(GPIO_VOICE0, GPIO_INTR_NEGEDGE);
  gpio_set_intr_type(GPIO_VOICE1, GPIO_INTR_NEGEDGE);
  gpio_set_intr_type(GPIO_GP0, GPIO_INTR_ANYEDGE);
  gpio_set_intr_type(GPIO_GP1, GPIO_INTR_ANYEDGE);
  gpio_set_intr_type(GPIO_GP2, GPIO_INTR_ANYEDGE);
  gpio_set_intr_type(GPIO_GP3, GPIO_INTR_ANYEDGE);

  //create a queue to handle gpio event from isr
  gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t));
  xTaskCreate(gpio_task, "gpio_task", 4096, NULL, 10, NULL);

  //install gpio isr service
  gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT);
  gpio_isr_handler_add(GPIO_VMON, gpio_isr_handler, (void*) GPIO_VMON);
  gpio_isr_handler_add(GPIO_VOICE0, gpio_isr_handler, (void*) GPIO_VOICE0);
  gpio_isr_handler_add(GPIO_VOICE1, gpio_isr_handler, (void*) GPIO_VOICE1);
  gpio_isr_handler_add(GPIO_LIMITER, gpio_isr_handler, (void*) GPIO_LIMITER);
  gpio_isr_handler_add(GPIO_GP0, gpio_isr_handler, (void*) GPIO_GP0);
  gpio_isr_handler_add(GPIO_GP1, gpio_isr_handler, (void*) GPIO_GP1);
  gpio_isr_handler_add(GPIO_GP2, gpio_isr_handler, (void*) GPIO_GP2);
  gpio_isr_handler_add(GPIO_GP3, gpio_isr_handler, (void*) GPIO_GP3);
  gpio_isr_handler_add(GPIO_TWT_CLIP, gpio_isr_handler, (void*) GPIO_TWT_CLIP);
  gpio_isr_handler_add(GPIO_TWT_FAULT, gpio_isr_handler, (void*) GPIO_TWT_FAULT);

  //remove isr handler for gpio number.
  //gpio_isr_handler_remove(GPIO_INPUT_IO_0);
  //hook isr handler for specific gpio pin again
  //gpio_isr_handler_add(GPIO_INPUT_IO_0, gpio_isr_handler, (void*) GPIO_INPUT_IO_0);

   return;
}

/* ================================================== */
/* ============= WIFI/ESPNOW FUNCTIONS ============== */
/* ================================================== */

/* WiFi should start before using ESPNOW */
/*------------------
static void wifi_init(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK( esp_wifi_init(&cfg) );
    ESP_ERROR_CHECK( esp_wifi_set_storage(WIFI_STORAGE_RAM) );
    ESP_ERROR_CHECK( esp_wifi_set_mode(ESPNOW_WIFI_MODE) );
    ESP_ERROR_CHECK( esp_wifi_start());

#if CONFIG_ESPNOW_ENABLE_LONG_RANGE
    ESP_ERROR_CHECK( esp_wifi_set_protocol(ESPNOW_WIFI_IF, WIFI_PROTOCOL_11B|WIFI_PROTOCOL_11G|WIFI_PROTOCOL_11N|WIFI_PROTOCOL_LR) );
#endif
}

static void espnow_deinit(espnow_send_param_t *send_param) {
    free(send_param->buffer);
    free(send_param);
    vSemaphoreDelete(s_espnow_queue);
    esp_now_deinit();
}


// Parse received ESPNOW data.
int espnow_data_parse(uint8_t *data, uint16_t data_len, uint8_t *state, uint16_t *seq, int *magic) {
    espnow_data_t *buf = (espnow_data_t *)data;
    uint16_t crc, crc_cal = 0;

    if (data_len < sizeof(espnow_data_t)) {
        ESP_LOGE(TAG, "Receive ESPNOW data too short, len:%d", data_len);
        return -1;
    }

    *state = buf->state;
    *seq = buf->seq_num;
    *magic = buf->magic;
    crc = buf->crc;
    buf->crc = 0;
    crc_cal = esp_crc16_le(UINT16_MAX, (uint8_t const *)buf, data_len);

    if (crc_cal == crc) {
        return buf->type;
    }

    return -1;
}


// Prepare ESPNOW data to be sent.
void espnow_data_prepare(espnow_send_param_t *send_param) {
    espnow_data_t *buf = (espnow_data_t *)send_param->buffer;

    assert(send_param->len >= sizeof(espnow_data_t));

    buf->type = IS_BROADCAST_ADDR(send_param->dest_mac) ? ESPNOW_DATA_BROADCAST : ESPNOW_DATA_UNICAST;
    buf->state = send_param->state;
    buf->seq_num = s_espnow_seq[buf->type]++;
    buf->crc = 0;
    buf->magic = send_param->magic;

    // Fill all remaining bytes after the data with random values
    esp_fill_random(buf->payload, send_param->len - sizeof(espnow_data_t));
    buf->crc = esp_crc16_le(UINT16_MAX, (uint8_t const *)buf, send_param->len);
}

// ESPNOW sending or receiving callback function is called in WiFi task.
// Users should not do lengthy operations from this task. Instead, post
// necessary data to a queue and handle it from a lower priority task.
static void espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status) {
    espnow_event_t evt;
    espnow_event_send_cb_t *send_cb = &evt.info.send_cb;

    if (mac_addr == NULL) {
        ESP_LOGE(WIFI_TAG, "Send cb arg error");
        return;
    }

    evt.id = ESPNOW_SEND_CB;
    memcpy(send_cb->mac_addr, mac_addr, ESP_NOW_ETH_ALEN);
    send_cb->status = status;
    if (xQueueSend(s_espnow_queue, &evt, ESPNOW_MAXDELAY) != pdTRUE) {
        ESP_LOGW(WIFI_TAG, "Send send queue fail");
    }
}

static void espnow_recv_cb(const uint8_t *mac_addr, const uint8_t *data, int len) {
    espnow_event_t evt;
    espnow_event_recv_cb_t *recv_cb = &evt.info.recv_cb;

    if (mac_addr == NULL || data == NULL || len <= 0) {
        ESP_LOGE(WIFI_TAG, "Receive cb arg error");
        return;
    }

    evt.id = ESPNOW_RECV_CB;
    memcpy(recv_cb->mac_addr, mac_addr, ESP_NOW_ETH_ALEN);
    recv_cb->data = malloc(len);
    if (recv_cb->data == NULL) {
        ESP_LOGE(WIFI_TAG, "Malloc receive data fail");
        return;
    }
    memcpy(recv_cb->data, data, len);
    recv_cb->data_len = len;
    if (xQueueSend(s_espnow_queue, &evt, ESPNOW_MAXDELAY) != pdTRUE) {
        ESP_LOGW(WIFI_TAG, "Send receive queue fail");
        free(recv_cb->data);
    }
}

static void espnow_task(void *pvParameter) {
    espnow_event_t evt;
    uint8_t recv_state = 0;
    uint16_t recv_seq = 0;
    int recv_magic = 0;
    bool is_broadcast = false;
    int ret;

    vTaskDelay(50 / portTICK_RATE_MS);
    ESP_LOGI(TAG, "Start sending broadcast data");

    // Start sending broadcast ESPNOW data.
    espnow_send_param_t *send_param = (espnow_send_param_t *)pvParameter;
    if (esp_now_send(send_param->dest_mac, send_param->buffer, send_param->len) != ESP_OK) {
        ESP_LOGE(TAG, "Send error");
        espnow_deinit(send_param);
        vTaskDelete(NULL);
    }

    while (xQueueReceive(s_espnow_queue, &evt, portMAX_DELAY) == pdTRUE) {
        switch (evt.id) {
            case ESPNOW_SEND_CB:
            {
                espnow_event_send_cb_t *send_cb = &evt.info.send_cb;
                is_broadcast = IS_BROADCAST_ADDR(send_cb->mac_addr);

                ESP_LOGD(WIFI_TAG, "Send data to "MACSTR", status1: %d", MAC2STR(send_cb->mac_addr), send_cb->status);

                if (is_broadcast && (send_param->broadcast == false)) {
                    break;
                }

                if (!is_broadcast) {
                    send_param->count--;
                    if (send_param->count == 0) {
                        ESP_LOGI(WIFI_TAG, "Send done");
                        espnow_deinit(send_param);
                        vTaskDelete(NULL);
                    }
                }

                // Delay a while before sending the next data.
                if (send_param->delay > 0) {
                    vTaskDelay(send_param->delay/portTICK_RATE_MS);
                }

                ESP_LOGI(WIFI_TAG, "send data to "MACSTR"", MAC2STR(send_cb->mac_addr));

                memcpy(send_param->dest_mac, send_cb->mac_addr, ESP_NOW_ETH_ALEN);
                espnow_data_prepare(send_param);

                // Send the next data after the previous data is sent.
                if (esp_now_send(send_param->dest_mac, send_param->buffer, send_param->len) != ESP_OK) {
                    ESP_LOGE(WIFI_TAG, "Send error");
                    espnow_deinit(send_param);
                    vTaskDelete(NULL);
                }
                break;
            }
            case ESPNOW_RECV_CB:
            {
                espnow_event_recv_cb_t *recv_cb = &evt.info.recv_cb;

                ret = espnow_data_parse(recv_cb->data, recv_cb->data_len, &recv_state, &recv_seq, &recv_magic);
                free(recv_cb->data);
                if (ret == ESPNOW_DATA_BROADCAST) {
                    ESP_LOGI(WIFI_TAG, "Receive %dth broadcast data from: "MACSTR", len: %d", recv_seq, MAC2STR(recv_cb->mac_addr), recv_cb->data_len);

                    // If MAC address does not exist in peer list, add it to peer list.
                    if (esp_now_is_peer_exist(recv_cb->mac_addr) == false) {
                        esp_now_peer_info_t *peer = malloc(sizeof(esp_now_peer_info_t));
                        if (peer == NULL) {
                            ESP_LOGE(WIFI_TAG, "Malloc peer information fail");
                            espnow_deinit(send_param);
                            vTaskDelete(NULL);
                        }
                        memset(peer, 0, sizeof(esp_now_peer_info_t));
                        peer->channel = CONFIG_ESPNOW_CHANNEL;
                        peer->ifidx = ESPNOW_WIFI_IF;
                        peer->encrypt = true;
                        memcpy(peer->lmk, CONFIG_ESPNOW_LMK, ESP_NOW_KEY_LEN);
                        memcpy(peer->peer_addr, recv_cb->mac_addr, ESP_NOW_ETH_ALEN);
                        ESP_ERROR_CHECK( esp_now_add_peer(peer) );
                        free(peer);
                    }

                    // Indicates that the device has received broadcast ESPNOW data.
                    if (send_param->state == 0) {
                        send_param->state = 1;
                    }

                    // If receive broadcast ESPNOW data which indicates that the other device has received
                    // broadcast ESPNOW data and the local magic number is bigger than that in the received
                    // broadcast ESPNOW data, stop sending broadcast ESPNOW data and start sending unicast
                    // ESPNOW data.

                    if (recv_state == 1) {

                        if (send_param->unicast == false && send_param->magic >= recv_magic) {
                    	    ESP_LOGI(WIFI_TAG, "Start sending unicast data");
                    	    ESP_LOGI(WIFI_TAG, "send data to "MACSTR"", MAC2STR(recv_cb->mac_addr));

                    	    // Start sending unicast ESPNOW data.
                            memcpy(send_param->dest_mac, recv_cb->mac_addr, ESP_NOW_ETH_ALEN);
                            espnow_data_prepare(send_param);
                            if (esp_now_send(send_param->dest_mac, send_param->buffer, send_param->len) != ESP_OK) {
                                ESP_LOGE(WIFI_TAG, "Send error");
                                espnow_deinit(send_param);
                                vTaskDelete(NULL);
                            }
                            else {
                                send_param->broadcast = false;
                                send_param->unicast = true;
                            }
                        }
                    }
                }
                else if (ret == ESPNOW_DATA_UNICAST) {
                    ESP_LOGI(WIFI_TAG, "Receive %dth unicast data from: "MACSTR", len: %d", recv_seq, MAC2STR(recv_cb->mac_addr), recv_cb->data_len);

                    // If receive unicast ESPNOW data, also stop sending broadcast ESPNOW data.
                    send_param->broadcast = false;
                }
                else {
                    ESP_LOGI(WIFI_TAG, "Receive error data from: "MACSTR"", MAC2STR(recv_cb->mac_addr));
                }
                break;
            }
            default:
                ESP_LOGE(WIFI_TAG, "Callback type error: %d", evt.id);
                break;
        }
    }
}

static esp_err_t espnow_init(void) {
    espnow_send_param_t *send_param;
    int spkr = get_dsp_info(2);                            // is this the left or right unit?

    s_espnow_queue = xQueueCreate(ESPNOW_QUEUE_SIZE, sizeof(espnow_event_t));
    if (s_espnow_queue == NULL) {
        ESP_LOGE(WIFI_TAG, "Create mutex fail");
        return ESP_FAIL;
    }

    // Initialize ESPNOW and register sending and receiving callback function.
    ESP_ERROR_CHECK( esp_now_init() );
    // if spkr = 0 { register the send_cb } else { register the recv_cb }
    ESP_ERROR_CHECK( esp_now_register_send_cb(espnow_send_cb) );
    ESP_ERROR_CHECK( esp_now_register_recv_cb(espnow_recv_cb) );

    // Set primary master key.
    ESP_ERROR_CHECK( esp_now_set_pmk((uint8_t *)CONFIG_ESPNOW_PMK) );

    // Add broadcast peer information to peer list.
    esp_now_peer_info_t *peer = malloc(sizeof(esp_now_peer_info_t));
    if (peer == NULL) {
        ESP_LOGE(WIFI_TAG, "Malloc peer information fail");
        vSemaphoreDelete(s_espnow_queue);
        esp_now_deinit();
        return ESP_FAIL;
    }
    memset(peer, 0, sizeof(esp_now_peer_info_t));
    peer->channel = CONFIG_ESPNOW_CHANNEL;
    peer->ifidx = ESPNOW_WIFI_IF;
    peer->encrypt = false;
    memcpy(peer->peer_addr, s_broadcast_mac, ESP_NOW_ETH_ALEN);
    ESP_ERROR_CHECK( esp_now_add_peer(peer) );
    free(peer);

    // Initialize sending parameters.
    send_param = malloc(sizeof(espnow_send_param_t));
    if (send_param == NULL) {
        ESP_LOGE(WIFI_TAG, "Malloc send parameter fail");
        vSemaphoreDelete(s_espnow_queue);
        esp_now_deinit();
        return ESP_FAIL;
    }
    memset(send_param, 0, sizeof(espnow_send_param_t));
    send_param->unicast = false;
    send_param->broadcast = true;
    send_param->state = 0;
    if(spkr == 0) {
      send_param->magic = 100; //tx
    } else {
      send_param->magic = 0;   //rx
    }

    send_param->count = CONFIG_ESPNOW_SEND_COUNT;
    send_param->delay = CONFIG_ESPNOW_SEND_DELAY;
    send_param->len = CONFIG_ESPNOW_SEND_LEN;
    send_param->buffer = malloc(CONFIG_ESPNOW_SEND_LEN);
    if (send_param->buffer == NULL) {
        ESP_LOGE(WIFI_TAG, "Malloc send buffer fail");
        free(send_param);
        vSemaphoreDelete(s_espnow_queue);
        esp_now_deinit();
        return ESP_FAIL;
    }
    memcpy(send_param->dest_mac, s_broadcast_mac, ESP_NOW_ETH_ALEN);
    espnow_data_prepare(send_param);

    xTaskCreate(espnow_task, "espnow_task", 2048, send_param, 4, NULL);
    return ESP_OK;
}
----------------------------------- */

// ------------- OLD WIFI FUNCTIONS -------------- //
/*
static EventGroupHandle_t s_wifi_event_group;
static int s_retry_num = 10;

static void event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < 11) {
            esp_wifi_connect();
            s_retry_num++;
            if (debug) { ESP_LOGI(TAG, "retry to connect to the AP"); }
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
        if (debug) { ESP_LOGI(TAG,"connect to the AP fail"); }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        if (debug) { ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip)); }
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}



void wifi_init_sta(void) {
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());

    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &event_handler,
                                                        NULL,
                                                        &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &event_handler,
                                                        NULL,
                                                        &instance_got_ip));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = EXAMPLE_ESP_WIFI_SSID,
            .password = EXAMPLE_ESP_WIFI_PASS,
            // Setting a password implies station will connect to all security modes including WEP/WPA.
            // However these modes are deprecated and not advisable to be used. Incase your Access point
            // doesn't support WPA2, these mode can be enabled by commenting below line
	          .threshold.authmode = WIFI_AUTH_WPA2_PSK,

            .pmf_cfg = {
                .capable = true,
                .required = false
            },
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA) );
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config) );
    ESP_ERROR_CHECK(esp_wifi_start() );

    if (debug) { ESP_LOGI(WIFI_TAG, "wifi_init_sta finished."); }

    // Waiting until either the connection is established (WIFI_CONNECTED_BIT) or connection failed for the maximum
    // number of re-tries (WIFI_FAIL_BIT). The bits are set by event_handler() (see above)
    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
            WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
            pdFALSE,
            pdFALSE,
            portMAX_DELAY);

    // xEventGroupWaitBits() returns the bits before the call returned, hence we can test which event actually
    // happened.
    if (bits & WIFI_CONNECTED_BIT) {
        if (debug) { ESP_LOGI(WIFI_TAG, "connected to ap SSID:%s", EXAMPLE_ESP_WIFI_SSID); }
    } else if (bits & WIFI_FAIL_BIT) {
        if (debug) { ESP_LOGI(WIFI_TAG, "Failed to connect to SSID:%s", EXAMPLE_ESP_WIFI_SSID); }
    } else {
        if (debug) { ESP_LOGE(WIFI_TAG, "UNEXPECTED EVENT"); }
    }

    // The event will not be processed after unregister
    ESP_ERROR_CHECK(esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, instance_got_ip));
    ESP_ERROR_CHECK(esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, instance_any_id));
    vEventGroupDelete(s_wifi_event_group);
}
*/

void barefoot_logo(void) {
	uart_write_bytes(EX_UART_NUM, (const char*) " __________________________________________________________________________________________________\n\r", 101);
	uart_write_bytes(EX_UART_NUM, (const char*) " -----------      -----     -----------  ----------  ----------   --------    ---------  |--------|\n\r", 101);
	uart_write_bytes(EX_UART_NUM, (const char*) " -  -::::- -    --- __ --   - -::::c --- - -c:::::c -  -c:::::c -  -   -  -  -  -   -  -    |  |   \n\r", 101);
	uart_write_bytes(EX_UART_NUM, (const char*) " -  -::::- --  ---      --  - -:   .::-- - -c:::::c -  -        -  -___-  -  -  -___-  -    |  |   \n\r", 101);
	uart_write_bytes(EX_UART_NUM, (const char*) " __Buffalo DSP_____________________________________________________________________________________\n\r", 101);
	uart_write_bytes(EX_UART_NUM, (const char*) "\n\r", 4);
	uart_write_bytes(EX_UART_NUM, (const char*) "\n\r", 4);
}

void footprint_ascii(void) {
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMWWNNNXXKK00OOOkkxxddoolllccoxk0KXNWMMMMMMMMMMMMMMMMMMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMMMMMMMWWWNNXXXKK00OOOkkxxddoollcc:::;;,,,,,,,,,,,,,,,,,,,,,,,,,,,',,,,;;;:lodkO0KXNWMMMMMMMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMNdc:;;;,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,'',,,,,,,,,,,,;;;;:cldkNMMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMx,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,','''',,,,,,,,,,,,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,cMMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,,,cddxxxxkkkOOOO00k:,,,,,,,,,,,''.............'',,,,,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'oKKKKKKOdddOKKKKKKd,,,,,,,,''....................',,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKKKo.     .oKKKKx,,,,,,''........................',,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKK;   ....  cKKKx,,,,,'.........      .............',,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKd  ...'... .OKKx,,,,'.......  .'codxxdoc,..........',,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKl  ..cl'... xKKx,,,'......  .ckOOOOkkkkkOkc.........',,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKk. ....... .0KKd,,'...... .,kOOOkkxddoodxkOk;........,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKKd.  ...  'OKKKd,,........,O0OOkxd:..   .:xkO;.......',,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKKKOl,...;dKKKKKd,'........O00OOkd'.       .dOk........,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKKKKKKK0KKKKKKKKd,'.......;KK00Okc.         ,kO;.......,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKKKOc'...,cOKKKKd,'.......:KKK0Okc.         ,O0:.......,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKK0l..     ..cKKKd,'........KKKK0Ok.         oOO'.......,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKl..      ...cKKd,,........lKKKK0Ok:.     ,dO0l.......',,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dK0'..      ....OKd,,'........lKKKKK0OOxoodkO00l... ....,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dK0'......   ...OKd,,,'........,xKKKKK0000000x;... ....',,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKl.....   ...,KKd,,,,'.........'lxOKKK0Oxl'...  ....',,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,'dKKKc.........'OKKd,,,,,'.....................  .....',,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,,dKKKKk:.....'l0KKKd,,,,,,'.................  .......,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMo,,dKOOOOOOxxxO0KKKKKd,,,,,,,,'......................',,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMo,,,dxdxxxxdxOxkOOKK0c,,,,,,,,,,,'...............'',,,,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMd,,,,,,,,,,,,,,,,,;;,,,,,,,,,,,,,,,,,''''''''',,,,,,,,,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,,,:MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMXc'''''''''''''''''''''''''''',,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,'',,,,,,,,,,,,,,,,,,,;c0MMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMMMWNNXXKK00OOkxxddoollcc::;;,,'''''''''''''''''''''''''''''''',,''''''''',,,;cldxk0KXWMMMMMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMWWNNXXKK00OOkkxxdoollcc::;;,,''...,:loxkOKXNWMMMMMMMMMMMMMMMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMWWWMMMMMMMMMMMMMMMMMMMMMMMMMMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "MMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMMM\r\n", 101);
  uart_write_bytes(EX_UART_NUM, (const char*) "\n", 1);
}

/* =========================================== */
/* ============= CLI FUNCTIONS =============== */
/* =========================================== */
void cli(char* rx_buffer) {
	char *text = malloc(128);
	char* cmd = "";
	char* str = "";
	char *ptr;
	char reg[36] = {0};
  char key[36] = {0};
  char voice[36] = {0};
	double param[36] = {0};
  char cmd_buffer[BUF_SIZE] = {0};

  // if (debug && !lock) { ESP_LOGW(DSP_TAG, "rx_buffer: %s", rx_buffer); }

  strncpy(cmd_buffer, rx_buffer, sizeof(cmd_buffer)-1);
	char* token = strtok(rx_buffer, " ");
  int gp = 0;

  // carriage return
  if (!lock) {
    uart_write_bytes(EX_UART_NUM, (const char*) "\n\r", 4);
  }

	int i = 0;
	while (token != NULL) {
		if (i == 0) {
			cmd = token;
			token = strtok(NULL, " ");
			//ESP_LOGI(TCP_TAG, "CMD: %s", cmd);
		} else {
			str = token;
			//ESP_LOGI(TCP_TAG, "STR: %s", str);
			reg[i - 1] = (char) atoi(str);			// this one is for unsigned char values
			param[i - 1] = (double) strtod(str, &ptr);			// this one is for signed integer parameters
			token = strtok(NULL, " ");
			//ESP_LOGI(TCP_TAG, "REG[%d]: %d", i, reg[i - 1]);
		}
		i++;
	}

	// === WR: DSP Parameter WRITE command === //
  if (strcmp(cmd,"WR") == 0) {
    // write a single DSP parameter
    if(!lock) {
      /*
    	uint16_t addr = (reg[0] << 8) | reg[1];
    	uint32_t val = (reg[2] << 24) | (reg[3] << 16) | (reg[4] << 8) | reg[5];
      */

      uint16_t addr = (uint16_t) param[0];
      uint32_t val = (uint32_t) param[1];
    	i2c_dsp_param_write(1, addr, val);
    	//sprintf(text, "DSP Parameter %d %d %d %d written to address %d %d.", reg[2], reg[3], reg[4], reg[5], reg[0], reg[1]);
    	//if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
    }

  // === RD: DSP Parameter READ command === //
  } else if (strcmp(cmd,"RD") == 0) {
    //i2c_dsp_param_read(1, reg, sizeof(reg));
    if(!lock) {
    	if (debug && !lock) { sprintf(text, "DSP Read not available in SELF-BOOT mode."); }
    	if (tcp_status > 0) { tcp_transmit(sock, text); }
    	if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
    }

  // === EEPROM: EEPROM WRITE command === //
  } else if (strcmp(cmd,"EEPROM") == 0) {
    if (!lock) { i2c_eeprom_write(1, reg, sizeof(reg)); }

  // === GPW: GPIO WRITE command === //
  } else if (strcmp(cmd,"GPW") == 0) {
    if(!lock) {
    	gpio_write(reg, sizeof(reg));
    	sprintf(text, "GPIO Pin %d set to %d.", reg[0], reg[1]);
    	if (tcp_status > 0) { tcp_transmit(sock, text); }
    	if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
    }

  // === GPR: GPIO READ command === //
  } else if (strcmp(cmd,"GPR") == 0) {
    if(!lock) {
    	gp = gpio_read(reg, sizeof(reg));
    	if (debug) { sprintf(text, "GPIO Pin %d is set to %d.", reg[0], gp); }
    	if (tcp_status > 0) { tcp_transmit(sock, text); }
    	if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
    }

  // === SAMPLERATE: Print the current sample rate === //
  } else if (strcmp(cmd,"SAMPLERATE") == 0) {
    if (!lock) {
      sprintf(text, "DSP Audio Sample Rate: %d kHz", (int) (AUDIO_SAMPLE_RATE / 1000));
  		ESP_LOGW(UART_TAG, "%s", text);
    }

	// === MUTE: Amplifier MUTE command === //
	} else if (strcmp(cmd,"MUTE") == 0) {
    if(!lock) {
    	if (reg[0] == 1) {	// MUTE
    		//i2c_dsp_param_write(1, DSP_LED_GPIO, 0);		// Turn the LED Red
    		gpio_set_level(GPIO_OUTPUT_MUTE, 0);			// Pull the amplifier MUTE line LOW
        //gpio_set_level(GPIO_OUTPUT_MUTE_TWT, 0);
    		vTaskDelay(50 / portTICK_RATE_MS);
    		gpio_set_level(GPIO_OUTPUT_LED0, 1);			// Turn the LED red
    		gpio_set_level(GPIO_OUTPUT_BTIO, 1);			// Pull the amplifier MUTE line HIGH
    		i2c_dsp_param_write(1, MOD_TWT_MUTE_MUTENOSLEWALG3MUTE_ADDR, DSP_LOW);			// Mute the HF output in the DSP
        i2c_dsp_param_write(1, MOD_MID_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_LOW);			// Mute the HF output in the DSP
    		i2c_dsp_param_write(1, MOD_WFR_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_LOW);		// Mute the WFR output in the DSP
    		// i2c_dsp_param_write(1, MOD_BTR_MUTE_MUTENOSLEWALG4MUTE_ADDR, DSP_LOW);		// Mute the BT right channel out in the DSP
    		if (tcp_status > 0) { tcp_transmit(sock, "Audio output muted."); }
    		if (debug) { ESP_LOGW(UART_TAG, "Audio output muted."); }
    	} else if (reg[0] == 0) { // UNMUTE
    		//i2c_dsp_param_write(1, 0, 8388608);				// Turn the LED Blue
    		gpio_set_level(GPIO_OUTPUT_MUTE, 1);			// Pull the MUTE line HIGH
        //gpio_set_level(GPIO_OUTPUT_MUTE_TWT, 1);
        vTaskDelay(50 / portTICK_RATE_MS);
    		gpio_set_level(GPIO_OUTPUT_LED0, 0);			// LED back to blue
    		gpio_set_level(GPIO_OUTPUT_BTIO, 0);			// Pull the MUTE line LOW
    		i2c_dsp_param_write(1, MOD_TWT_MUTE_MUTENOSLEWALG3MUTE_ADDR, DSP_HIGH);	// un-Mute the HF output in the DSP
        i2c_dsp_param_write(1, MOD_MID_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_HIGH);	// un-Mute the HF output in the DSP
    		i2c_dsp_param_write(1, MOD_WFR_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_HIGH);	// un-Mute the WFR output in the DSP
      		// i2c_dsp_param_write(1, MOD_BTR_MUTE_MUTENOSLEWALG4MUTE_ADDR, DSP_HIGH);	// un-Mute the BT right channel out in the DSP
    		if (tcp_status > 0) { tcp_transmit(sock, "Audio output un-muted."); }
    		if (debug) { ESP_LOGW(UART_TAG, "Audio output un-muted."); }
    	} else if (reg[0] == 2) { // TWT Mute only
    		//gpio_set_level(GPIO_OUTPUT_LED0, 1);			// Turn the LED Red
        i2c_dsp_param_write(1, MOD_TWT_MUTE_MUTENOSLEWALG3MUTE_ADDR, DSP_LOW);			// Mute the HF output in the DSP
    		if (tcp_status > 0) { tcp_transmit(sock, "TWT Audio output muted."); }
    		if (debug) { ESP_LOGW(UART_TAG, "TWT Audio output muted."); }
    	} else if (reg[0] == 3) { // MID Mute only
    		//gpio_set_level(GPIO_OUTPUT_LED0, 1);			// Turn the LED Red
    		i2c_dsp_param_write(1, MOD_MID_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_LOW);		// Mute the WFR output in the DSP
    		if (tcp_status > 0) { tcp_transmit(sock, "MID Audio output muted."); }
    		if (debug) { ESP_LOGW(UART_TAG, "MID Audio output muted."); }
    	} else if (reg[0] == 4) { // WFR Mute only
    		//gpio_set_level(GPIO_OUTPUT_LED0, 1);			// Turn the LED Red
    		i2c_dsp_param_write(1, MOD_WFR_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_LOW);		// Mute the WFR output in the DSP
    		if (tcp_status > 0) { tcp_transmit(sock, "WFR Audio output muted."); }
    		if (debug) { ESP_LOGW(UART_TAG, "WFR Audio output muted."); }
      } else if (reg[0] == 5) { // SPOC Mute only
        i2c_dsp_param_write(1, MOD_SPOC_MUTE_MUTENOSLEWALG6MUTE_ADDR, DSP_LOW);		// Mute the SPOC output in the DSP
        if (tcp_status > 0) { tcp_transmit(sock, "SPOC channel output muted."); }
        if (debug) { ESP_LOGW(UART_TAG, "SPOC channel output muted."); }
      } else if (reg[0] == 6) { // SPOC UnMute only
        i2c_dsp_param_write(1, MOD_SPOC_MUTE_MUTENOSLEWALG6MUTE_ADDR, DSP_HIGH);		// UnMute the SPOC output in the DSP
        if (tcp_status > 0) { tcp_transmit(sock, "SPOC channel output unmuted."); }
        if (debug) { ESP_LOGW(UART_TAG, "SPOC channel output unmuted."); }
    	}
    }

	// === BTVOL: Adjust absolute volume of BT playback === //
	} else if (strcmp(cmd,"BTVOL") == 0) {
    if(!lock) {
  		if (reg[1] == 0) {
  			//bt_avrc_tg_cb(reg[0]); 							// update both volume for both channels
  			if (debug) { sprintf(text, "Bluetooth volume ratio set to %d%%.", reg[0]); }
  			if (tcp_status > 0) { tcp_transmit(sock, text); }
  			if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
  		} else if (reg[1] == 1) {
  			//bt_set_dsp_volume(reg[0], 0);					// update left channel volume only
  			if (debug) { sprintf(text, "Bluetooth LEFT channel volume ratio set to %d%%.", reg[0]); }
  			if (tcp_status > 0) { tcp_transmit(sock, text); }
  			if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
  		} else if (reg[1] == 2) {
  			// bt_set_dsp_volume(reg[0], 1);					// update right channel volume only
  			if (debug) { sprintf(text, "Bluetooth RIGHT channel volume ratio set to %d%%.", reg[0]); }
  			if (tcp_status > 0) { tcp_transmit(sock, text); }
  			if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
  		}
    }

	// === BTR: Adjust amount of attenuation of right channel === //
	} else if (strcmp(cmd,"BTR") == 0) {
    if(!lock) {
    	//set_dsp_btr_level(param[0]);
    	if (debug) { sprintf(text, "Setting right channel level to %f dB.", param[0]); }
    	if (tcp_status > 0) { tcp_transmit(sock, text); }
    	if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
    }

	// === XVOL: Adjust amount of attenuation for XLR input in dB === //
	} else if (strcmp(cmd,"XVOL") == 0) {
    if(!lock) {
  		set_dsp_xlr_level(param[0]);
  		if (debug) { sprintf(text, "Setting XLR input level to %f dB.", param[0]); }
  		if (tcp_status > 0) { tcp_transmit(sock, text); }
  		if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
    }

	// === GAIN: Adjust amount of gain for a specified parameter address in dB === //
	} else if (strcmp(cmd,"GAIN") == 0) {
    if(!lock) {
  		set_dsp_gain_level((int) param[0], (double) param[1]);
  		if (debug) { sprintf(text, "Setting gain level to %f dB for address %d.", (double) param[1], (int) param[0]); }
  		if (tcp_status > 0) { tcp_transmit(sock, text); }
  		if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
    }

  // === DELAY: Adjust amount of delay in the WFR channel in samples (FP01/02 designs) === //
  } else if (strcmp(cmd,"DELAY") == 0) {
      if(!lock) {
        if (param[0] == 0) {
          set_dsp_twt_delay((int) param[1]);
          if (debug) { sprintf(text, "Setting TWT delay to %d samples.", (int) param[1]); }
          if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
        } else if (param[0] == 1) {
          set_dsp_mid_delay((int) param[1]);
          if (debug) { sprintf(text, "Setting MID delay to %d samples.", (int) param[1]); }
          if (debug) { ESP_LOGW(UART_TAG, "%s", text); }
        }
      }

  // === INFO: Set one of the info parameters === //
  } else if (strcmp(cmd,"INFO") == 0) {
    if(!lock) {
      if (param[0] == 0) {
        set_dsp_info("SerialNumber", param[1]);
      } else if (param[0] == 1) {
        set_dsp_info("Model", param[1]);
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
    }

    // === LEVEL: Adjust attenuation level === //
    // e.g. LEVEL [GAIN]
  } else if (strcmp(cmd,"LEVEL") == 0) {
    dsp_level_select((double) param[0]);
    if (debug) { ESP_LOGI(GPIO_TAG, "Level Select: %0.1f dB", (double) param[0]); }

	// === EQ: Adjust Filter parameters for a specified parameter address in dB === //
	// e.g. EQ [NUM] [FREQ] [Q] [GAIN] [BOOST]
	} else if (strcmp(cmd,"EQ") == 0) {
		//if (debug && !lock) {
    if (((int) param[0] > 3) && ((int) param[0] < DSP_MEME_VOICES)) {
      sprintf(voice, "EQ%dN", (int) param[0]);
      write_dsp_meme_filter(voice, (int) param[1], (double) param[2], (double) param[3], (double) param[4], (double) param[5]);
      sprintf(text, "Setting %s for filter %d at %f Hz.", voice, (int) param[1], (double) param[2]);
      //sprintf(text, "Deprecated with 96 kHz sample rate.");
    } else {
      sprintf(text, "Invalid voice designation.");
    }

    if (debug) {
      ESP_LOGW(UART_TAG, "%s", text);
    }

  } else if (strcmp(cmd,"XOVR") == 0) {
    if (debug && !lock) {
      set_dsp_xovr((int) param[0], (double) param[1], (double) param[2]);
      sprintf(text, "Setting crossover filter %d at %f Hz.", (int) param[0], (double) param[1]);
	    ESP_LOGW(UART_TAG, "%s", text);
    }

	// === INVERT: invert crossver channel 1 (WFR) //
	} else if (strcmp(cmd,"INVERT") == 0) {
		if (!lock) {
      if (param[0] > 0 && param[0] < 4) {
        if (param[1] == 1) {
          dsp_invert_channel(param[0], param[1]);				// Set the channel to non-invert
        } else if (param[1] == -1) {
          dsp_invert_channel(param[0], param[1]);				// Set the channel to invert
        } else {
          // invalid parameter, so let's just print it
          if (param[0] == 1) { ESP_LOGW(DSP_TAG, "INVERT1 %d", inv1); }
          else if (param[0] == 2) { ESP_LOGW(DSP_TAG, "INVERT2 %d", inv2); }
          else if (param[0] == 3) { ESP_LOGW(DSP_TAG, "INVERT3 %d", inv3); }
        }
      } else {
        ESP_LOGW(DSP_TAG, "Invalid parameter.");
      }
    }

	// ==== MEME: HIFI Adjust filter ==== //
	} else if (strcmp(cmd,"HIFI") == 0) {
    if (debug && !lock) {
      write_dsp_meme_filter("HiFi", (int) param[0], (double) param[1], (double) param[2], (double) param[3], (double) param[4]);
  		sprintf(text, "Setting EQ for filter %d at %f Hz.", (int) param[0], (double) param[1]);
  		ESP_LOGW(UART_TAG, "%s", text);
    }

	// ==== MEME: FLAT Adjust filter ==== //
	} else if (strcmp(cmd,"FLAT") == 0) {
    if (debug && !lock) {
      write_dsp_meme_filter("Flat", (int) param[0], (double) param[1], (double) param[2], (double) param[3], (double) param[4]);
  		sprintf(text, "Setting EQ for filter %d at %f Hz.", (int) param[0], (double) param[1]);
  		ESP_LOGW(UART_TAG, "%s", text);
    }

	// ==== MEME: OLDSCL Adjust filter ==== //
	} else if (strcmp(cmd,"OLDSCL") == 0) {
    if (debug && !lock) {
      write_dsp_meme_filter("OldScl", (int) param[0], (double) param[1], (double) param[2], (double) param[3], (double) param[4]);
  		sprintf(text, "Setting EQ for filter %d at %f Hz.", (int) param[0], (double) param[1]);
  		ESP_LOGW(UART_TAG, "%s", text);
    }

	// ==== MEME: CUBE Adjust filter ==== //
	} else if (strcmp(cmd,"CUBE") == 0) {
    if (debug && !lock) {
      write_dsp_meme_filter("Cube", (int) param[0], (double) param[1], (double) param[2], (double) param[3], (double) param[4]);
  		sprintf(text, "Setting EQ for filter %d at %f Hz.", (int) param[0], (double) param[1]);
  		ESP_LOGW(UART_TAG, "%s", text);
    }

  // ==== MEME: DST parameter storage (deprecated w/ 96 kHz)==== //
  /*
  } else if (strcmp(cmd,"DST") == 0) {
    if (debug && !lock) {
      if ((int) param[0] == 1) {
        ESP_LOGI(DSP_TAG, "Voice: HIFI distortion parameters stored.");
        write_dsp_meme_dst(0, (double) param[1], (double) param[2], (int) param[3]);
      } else if ((int) param[0] == 2) {
        ESP_LOGI(DSP_TAG, "Voice: FLAT distortion parameters stored.");
        write_dsp_meme_dst(3, (double) param[1], (double) param[2], (int) param[3]);
      } else if ((int) param[0] == 3) {
        ESP_LOGI(DSP_TAG, "Voice: OLDSCL distortion parameters stored.");
        write_dsp_meme_dst(1, (double) param[1], (double) param[2], (int) param[3]);
      } else if ((int) param[0] == 4) {
        ESP_LOGI(DSP_TAG, "Voice: CUBE distortion parameters stored.");
        write_dsp_meme_dst(2, (double) param[1], (double) param[2], (int) param[3]);
      } else {
        ESP_LOGW(DSP_TAG, "Invalid MEME voicing specified.");
      }
    }
  */

    // === SW: sets the level select positions //
  } else if (strcmp(cmd,"SW") == 0) {
    if (debug && !lock) {
      set_level_sw_type(reg[0]);
    }

  // ==== MEME: SpOC parameter storage ==== //
  } else if (strcmp(cmd,"SPOC") == 0) {
    if (debug && !lock) {
      if ((int) param[0] == 1) {
        ESP_LOGI(DSP_TAG, "Voice: HIFI distortion parameters stored.");
        write_dsp_meme_spoc(0, (double) param[1], (double) param[2], (int) param[3], (int) param[4]);
      } else if ((int) param[0] == 2) {
        ESP_LOGI(DSP_TAG, "Voice: FLAT distortion parameters stored.");
        write_dsp_meme_spoc(3, (double) param[1], (double) param[2], (int) param[3], (int) param[4]);
      } else if ((int) param[0] == 3) {
        ESP_LOGI(DSP_TAG, "Voice: OLDSCL distortion parameters stored.");
        write_dsp_meme_spoc(1, (double) param[1], (double) param[2], (int) param[3], (int) param[4]);
      } else if ((int) param[0] == 4) {
        ESP_LOGI(DSP_TAG, "Voice: CUBE distortion parameters stored.");
        write_dsp_meme_spoc(2, (double) param[1], (double) param[2], (int) param[3], (int) param[4]);
      } else {
        ESP_LOGW(DSP_TAG, "Invalid MEME voicing specified.");
      }
    }

	// === CLREQ: Clear all EQ parameters === //
	} else if (strcmp(cmd,"CLREQ") == 0) {
		if(!lock) { clear_dsp_filters(); }
		if (debug) { ESP_LOGW(UART_TAG, "Clearing all EQ parameters."); }

	// === PRINTEQ: Print out all EQ parameters === //
	} else if (strcmp(cmd,"PRINTEQ") == 0) {
		if(debug && !lock) { print_dsp_filters(reg[0]); }

	// === PRINTGAIN: Print out all gain parameters //
	} else if (strcmp(cmd,"PRINTGAIN") == 0) {
		if(debug && !lock) { print_dsp_gain(); }

  // === PRINTINFO: Print out all stored info parameters //
  } else if (strcmp(cmd,"PRINTINFO") == 0) {
  	if(debug && !lock) { print_dsp_info(); }

    // === PRINTINFO: Print out all stored info parameters //
    } else if (strcmp(cmd,"PRINTDELAY") == 0) {
    	if(debug && !lock) { print_dsp_delay(); }

  // === PRINTXOVR: Print out all stored crossover parameters //
  } else if (strcmp(cmd,"PRINTXOVR") == 0) {
    if ((reg[0] > 0) && (reg[0] < 5)) {
      if (debug && !lock) { print_dsp_xovr(reg[0]); }
    } else {
      if (debug && !lock) { ESP_LOGW(UART_TAG, "Invalid crossover designation."); }
    }

  // === PRINTDST: Print out all stored DST parameters for specified voicing (deprecated w/ 96 kHz)//
  /* --------------------
  } else if (strcmp(cmd,"PRINTDST") == 0) {
    if ((reg[0] > 0) && (reg[0] < 5)) {
      if (debug && !lock) {
        if ((int) param[0] == 1) {
          print_dsp_meme_dst(0);
        } else if ((int) param[0] == 2) {
          print_dsp_meme_dst(3);
        } else if ((int) param[0] == 3) {
          print_dsp_meme_dst(1);
        } else if ((int) param[0] == 4) {
          print_dsp_meme_dst(2);
        } else {
          ESP_LOGW(DSP_TAG, "Invalid MEME voicing specified.");
        }
      }
    } else {
      if (debug && !lock) { ESP_LOGW(UART_TAG, "Invalid MEME voicing specified."); }
    }
  -------------------------- */

  // === PRINTSPOC: Print out all stored DST parameters for specified voicing //
  } else if (strcmp(cmd,"PRINTSPOC") == 0) {
    if ((reg[0] > 0) && (reg[0] < 5)) {
      if (debug && !lock) {
        if ((int) param[0] == 1) {
          print_dsp_meme_spoc(0);
        } else if ((int) param[0] == 2) {
          print_dsp_meme_spoc(3);
        } else if ((int) param[0] == 3) {
          print_dsp_meme_spoc(1);
        } else if ((int) param[0] == 4) {
          print_dsp_meme_spoc(2);
        } else {
          ESP_LOGW(DSP_TAG, "Invalid MEME voicing specified.");
        }
      }
    } else {
      if (debug && !lock) { ESP_LOGW(UART_TAG, "Invalid MEME voicing specified."); }
    }

  // === PRINTSW: print the level select positions //
  } else if (strcmp(cmd,"PRINTSW") == 0) {
    int pos = get_level_sw_type();
    if (debug) { ESP_LOGI(DSP_TAG, "Level Sw: %d", (int) pos); }

  // === VOICE: set the voice select //
	} else if (strcmp(cmd,"VOICE") == 0) {
		dsp_voice_select(reg[0]);

	// === LMT: Set limiter parameters === //
	// e.g. LMT [NUM] [THRESH] [RMSTC] [DECAY]
	} else if (strcmp(cmd,"LMT") == 0) {
    if(!lock) {
  		if (reg[0] == 1) {
  			// HF Limiter
  			set_dsp_limiter((int) reg[0], (int) MOD_TWT_LIMITER_ALG0_THRESHOLD_ADDR, (double) param[1], (double) reg[2], (int) reg[3]);
      } else if (reg[0] == 2) {
        // WFR limiter
        set_dsp_limiter((int) reg[0], (int) MOD_MID_LIMITER_ALG0_THRESHOLD_ADDR, (double) param[1], (double) reg[2], (int) reg[3]);
      } else if (reg[0] == 3) {
  			// WFR limiter
  			set_dsp_limiter((int) reg[0], (int) MOD_WFR_LIMITER_ALG0_THRESHOLD_ADDR, (double) param[1], (double) reg[2], (int) reg[3]);
  		} else {
          if (debug) { ESP_LOGW(UART_TAG, "Invalid limiter designation."); }
      }
  		if (debug) { ESP_LOGW(UART_TAG, "Limiter parameters updated."); }
    }

  // === PRINTLMT: Print limiter parameters === //
	} else if (strcmp(cmd,"PRINTLMT") == 0) {
    if ((reg[0] > 0) && (reg[0] < 4)) {
      if (!lock) { print_dsp_limiter(reg[0]); }
    } else {
      if (debug) { ESP_LOGW(UART_TAG, "Invalid limiter designation."); }
    }

	// === LDPROG: Load DSP program into EEPROM //
	} else if (strcmp(cmd,"LDPROG") == 0) {
		if (debug) { ESP_LOGW(UART_TAG, "Reloading DSP programming..."); }
    if (!lock) {
  		int prog_size = sizeof(dspProg);
  		dsp_load_prog(dspProg, prog_size);
  		if (debug) { ESP_LOGW(UART_TAG, "DSP programming complete."); }
    }

  // === DEBUG: Enable/Disable the debug output //
  } else if (strcmp(cmd,"DEBUG") == 0) {
    if (!lock) {
      set_debug((int32_t) reg[0]);
      //barefoot_logo();
    }

  // === STATUS: Report unlock (0) or locked (1) status //
  } else if (strcmp(cmd,"STATUS") == 0) {

    if (!lock) {
      if(debug) {ESP_LOGW(UART_TAG, "Lock Status: 0");}
      else {
        esp_log_level_set("*", ESP_LOG_INFO);
        ESP_LOGI(UART_TAG, "Lock Status: 0");
        esp_log_level_set("*", ESP_LOG_NONE);
        //sprintf(text, "UART: Lock Status: 0\n\r");
        //uart_write_bytes(EX_UART_NUM, text, strlen(text));
        //uart_write_bytes(EX_UART_NUM, "\r\n", 4);
      }

    } else {
      // uart_write_bytes(EX_UART_NUM, (const char*) "1\n\r", 3);
      if(debug) {ESP_LOGW(UART_TAG, "Lock Status: 1");}
      else {
        esp_log_level_set("*", ESP_LOG_INFO);
        ESP_LOGI(UART_TAG, "Lock Status: 1");
        esp_log_level_set("*", ESP_LOG_NONE);
        // sprintf(text, "UART: Lock Status: 1\n\r");
        // uart_write_bytes(EX_UART_NUM, text, strlen(text));
        // uart_write_bytes(EX_UART_NUM, "\r\n", 4);
      }
    }

  // === LOCK: Enable/Disable DSP programming  //
  } else if (sscanf(cmd_buffer,"LOCK %s", key) == 1) {
      set_lock(key);

  // === KEY: Set the key for OTP encryption  //
  } else if (sscanf(cmd_buffer,"KEY %s", key) == 1) {
    //write_otp((int32_t) param[0]);
    //if (debug) { ESP_LOGW(UART_TAG, "Key entered: %s", key); }
    if (debug) {
      if(!lock) {
          set_key(key);
      } else {
        ESP_LOGW(DSP_TAG, "DSP programming is disabled.");
      }
    }

  // === BOOT: Prints current boot partition  //
  } else if (strcmp(cmd,"BOOT") == 0) {
    running = esp_ota_get_running_partition();
    if (debug) { ESP_LOGI(UART_TAG, "Running partition type %d subtype %d (offset 0x%08x).", running->type, running->subtype, running->address); }

  // === RESTART: restarts the ESP32 and DSP system  //
  } else if (strcmp(cmd,"RESTART") == 0) {
    ESP_LOGW(TAG, "Restarting system...");
    vTaskDelay(4000 / portTICK_RATE_MS);				 	// delay 2000 ms
    esp_restart();

  // === OTASTART: Start OTA firmware update  //
  } else if (strcmp(cmd,"OTASTART") == 0) {
    start_time = xTaskGetTickCount(); // get start time
    if (debug) { ESP_LOGI(UART_TAG, "Start time: %d", start_time); }
    update_partition = esp_ota_get_next_update_partition(NULL);
    if(debug) { ESP_LOGI(UART_TAG, "Update partition set with subtype %d at offset 0x%x.", update_partition->subtype, update_partition->address); }
    assert(update_partition != NULL);

    // Detect the start of binary upload
    if (!binary_upload_started) {
      ota_incoming_bytes = param[0];                  // store expected bytes and checksum
      ota_incoming_checksum = param[1];
      configured = esp_ota_get_boot_partition();      // get partition info before starting OTA
      running = esp_ota_get_running_partition();
      if (configured != running) {
        if (debug) {
          ESP_LOGW(UART_TAG, "Configured OTA boot partition at offset 0x%08x, but running from offset 0x%08x", configured->address, running->address);
          ESP_LOGW(UART_TAG, "(This can happen if either the OTA boot data or preferred boot image become corrupted somehow.)");
        }
      }
      if (debug) { ESP_LOGI(UART_TAG, "Running partition type %d subtype %d (offset 0x%08x).", running->type, running->subtype, running->address); }
      ota_err = esp_ota_begin(update_partition, OTA_SIZE_UNKNOWN, &ota_handle);
      if ((ota_err != ESP_OK) || (param[0] == 0) || (param[1] == 0)) {
        if (debug) { ESP_LOGE(UART_TAG, "Failed to begun update: %d", ota_err); }
        binary_upload_started = false;
      } else {
        if (debug) { ESP_LOGI(UART_TAG, "OTA update started. Expected %d bytes (CRC %d)", (int) param[0], (int) param[1]); }
        binary_upload_started = true;
        uart_state = STATE_BINARY;
        calculated_checksum = 0; // Reset checksum
        image_header_was_checked = true; // setting for now. need to flesh out if needed.
      }
    }

  // === OTAEND: Finalize OTA firmware update  //
  } else if (strcmp(cmd,"OTAEND") == 0) {
    if (debug) { ESP_LOGI(UART_TAG, "Finalizing OTA data. %d bytes recieved of %d expected.", binary_file_length, ota_incoming_bytes); }
    ota_running_checksum = ota_running_checksum ^ 0xFFFFFFFF;
    if (debug) { ESP_LOGI(UART_TAG, "Checksum: %d vs %d", ota_incoming_checksum, ota_running_checksum); }
    if (binary_file_length < ota_incoming_bytes) {
      if (debug) { ESP_LOGE(UART_TAG, "Data stream interrupted. OTA aborted..."); }
      esp_ota_abort(ota_handle);
      esp_restart();
    } else {
      ota_err = esp_ota_end(ota_handle);
      if (ota_err == ESP_OK) {
        if (debug) { ESP_LOGI(UART_TAG, "App image is valid. Setting next boot partition..."); }
        ota_err = esp_ota_set_boot_partition(update_partition);
        if(ota_err == ESP_OK) {
          if (debug) { ESP_LOGI(UART_TAG, "OTA transfer complete. Restarting DSP..."); }
          esp_restart();
        } else {
          if (debug) { ESP_LOGE(UART_TAG, "Error: Could not set boot partition."); }
        }
      } else {
        if (debug) { ESP_LOGE(UART_TAG, "Error: App image not valid."); }
      }
    }
  }

  // carriage return
  if (debug) { uart_write_bytes(EX_UART_NUM, (const char*) "\n\r>> \0", 7); }

	free(text);
	return;
}

/* =========================================== */
/* =========== BLUETOOTH FUNCTIONS =========== */
/* =========================================== */
static char *bda2str(uint8_t *bda, char *str, size_t size)
{
    if (bda == NULL || str == NULL || size < 18) {
        return NULL;
    }

    uint8_t *p = bda;
    sprintf(str, "%02x:%02x:%02x:%02x:%02x:%02x",
            p[0], p[1], p[2], p[3], p[4], p[5]);
    return str;
}

static void esp_spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param)
{
    char bda_str[18] = {0};
    char data[128] = {0};
    //char* recv = "OK\r\n";
    //int tmp = 0;


    switch (event) {
    case ESP_SPP_INIT_EVT:
        if (param->init.status == ESP_SPP_SUCCESS) {
            if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_INIT_EVT: %s", dev_name); }
            esp_spp_start_srv(sec_mask, role_slave, 0, dev_name);
        } else {
            if(debug) { ESP_LOGE(SPP_TAG, "ESP_SPP_INIT_EVT status:%d", param->init.status); }
        }
        break;
    case ESP_SPP_DISCOVERY_COMP_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_DISCOVERY_COMP_EVT"); }
        break;
    case ESP_SPP_OPEN_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_OPEN_EVT"); }
        break;
    case ESP_SPP_CLOSE_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_CLOSE_EVT status:%d handle:%d close_by_remote:%d", param->close.status,
                 param->close.handle, param->close.async); }
        break;
    case ESP_SPP_START_EVT:
        if (param->start.status == ESP_SPP_SUCCESS) {
            if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_START_EVT handle:%d sec_id:%d scn:%d", param->start.handle, param->start.sec_id,
                     param->start.scn); }
            esp_bt_dev_set_device_name(dev_name);
            esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        } else {
            if(debug) { ESP_LOGE(SPP_TAG, "ESP_SPP_START_EVT status:%d", param->start.status); }
        }
        break;
    case ESP_SPP_CL_INIT_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_CL_INIT_EVT"); }
        break;
    case ESP_SPP_DATA_IND_EVT:
        //ESP_LOGI(SPP_TAG, "ESP_SPP_DATA_IND_EVT len:%d handle:%d", param->data_ind.len, param->data_ind.handle);
        memset(data, 0, sizeof(data));
        if (param->data_ind.len < 128) {
          // Step 1) prep the incoming data for string format...
          for(int i = 0; i < (param->data_ind.len + 1); i++) {
            // ESP_LOGI(SPP_TAG, "HEX: %x", param->data_ind.data[i]);
            if(i < param->data_ind.len) {
              data[i] = (char) param->data_ind.data[i];  // grab the ASCII character from the incoming data
            } else {
                data[i] = '\0';
            }
          }

          if(debug) { ESP_LOGI(SPP_TAG, "data[128]: %s", data); }

          // int end = sizeof((char*) param->data_ind.data) - 1;
          for(int i = 0; i < sizeof(data); i++) {
            if (data[i] == '\r') {
                spp_buffer[spp_index] = data[i];
                spp_buffer[spp_index++] = '\0'; // Null-terminate the buffer
                if(debug) { ESP_LOGI(SPP_TAG, "spp_buffer: %s", spp_buffer); }
                cli(spp_buffer);
                //ESP_LOGI(SPP_TAG, "IND: %d", spp_index);
                //ESP_LOGI(SPP_TAG, "STR: %s", spp_buffer);
                //printf("Received: %s\n", spp_buffer); // Print captured data
                // Clear buffer for the next set of data
                memset(spp_buffer, 0, sizeof(spp_buffer));
                spp_index = 0;
            } else if (data[i] != '\0') {
                //ESP_LOGI(SPP_TAG, "IND: %d", spp_index);
                spp_buffer[spp_index] = data[i];
                spp_index++;
            }
          }

          /*
          for(int i = 0; i < sizeof((char*) param->data_ind.data); i++) {
            ESP_LOGI(SPP_TAG, "HEX: %x", param->data_ind.data[i]);
            if(i == 0) {

            }
          }
            //esp_log_buffer_hex("", param->data_ind.data, param->data_ind.len);
          if (strcmp(data,"\r") == 0) {
              //uart_write_bytes(EX_UART_NUM, (const char*) "\n\f", event.size);										  // print a new line on the local console
              //uart_write_bytes(EX_UART_NUM, (const char*) uart_buffer, BUF_SIZE);									// this would each byte read (local echo)
              //tx_flag = 1;																																				// depcricated for WiFi communications
              // if (debug) { ESP_LOGI(UART_TAG, "UART BUFF: %s", uart_buffer);	}											// print out the whole string read after \r

              // strcpy(rx_buffer, "");
            ESP_LOGI(SPP_TAG, "STR: %s", data);

          } else {
            // strcat(rx_buffer, (char) param->data_ind.data);


            ESP_LOGI(SPP_TAG, "SIZE: %zu bytes", sizeof((char*) param->data_ind.data));
            ESP_LOGI(SPP_TAG, "VAL: %d", (int) param->data_ind.data);
            tmp = (int*) param->data_ind.data;
            ESP_LOGI(SPP_TAG, "VAL: %d", tmp);

            // sprintf(data, "%s", (char*) param->data_ind.data[i]);
            // esp_spp_write(param->data_ind.handle, sizeof(recv), (uint8_t*) recv);                  // WORKS!
            //data[0] = (char*) tmp;
            //ESP_LOGI(SPP_TAG, "STR: %s", data);
          }
          */
        }

        break;
    case ESP_SPP_CONG_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_CONG_EVT"); }
        break;
    case ESP_SPP_WRITE_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_WRITE_EVT"); }
        break;
    case ESP_SPP_SRV_OPEN_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_SRV_OPEN_EVT status:%d handle:%d, rem_bda:[%s]", param->srv_open.status,
                 param->srv_open.handle, bda2str(param->srv_open.rem_bda, bda_str, sizeof(bda_str)));
        gettimeofday(&time_old, NULL);
        }
        break;
    case ESP_SPP_SRV_STOP_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_SRV_STOP_EVT"); }
        break;
    case ESP_SPP_UNINIT_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_SPP_UNINIT_EVT"); }
        break;
    default:
        break;
    }
}

void esp_bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    char bda_str[18] = {0};

    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT:{
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            if(debug) { ESP_LOGI(SPP_TAG, "authentication success: %s bda:[%s]", param->auth_cmpl.device_name,
                     bda2str(param->auth_cmpl.bda, bda_str, sizeof(bda_str))); }
        } else {
            if(debug) { ESP_LOGE(SPP_TAG, "authentication failed, status:%d", param->auth_cmpl.stat); }
        }
        break;
    }
    case ESP_BT_GAP_PIN_REQ_EVT:{
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_BT_GAP_PIN_REQ_EVT min_16_digit:%d", param->pin_req.min_16_digit); }
        if (param->pin_req.min_16_digit) {
            if(debug) { ESP_LOGI(SPP_TAG, "Input pin code: 0000 0000 0000 0000"); }
            esp_bt_pin_code_t pin_code = {0};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 16, pin_code);
        } else {
            if(debug) { ESP_LOGI(SPP_TAG, "Input pin code: 1234"); }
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
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_BT_GAP_CFM_REQ_EVT Please compare the numeric value: %d", param->cfm_req.num_val); }
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_KEY_NOTIF_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_BT_GAP_KEY_NOTIF_EVT passkey:%d", param->key_notif.passkey); }
        break;
    case ESP_BT_GAP_KEY_REQ_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_BT_GAP_KEY_REQ_EVT Please enter passkey!"); }
        break;
#endif

    case ESP_BT_GAP_MODE_CHG_EVT:
        if(debug) { ESP_LOGI(SPP_TAG, "ESP_BT_GAP_MODE_CHG_EVT mode:%d bda:[%s]", param->mode_chg.mode,
                 bda2str(param->mode_chg.bda, bda_str, sizeof(bda_str))); }
        break;

    default: {
        if(debug) { ESP_LOGI(SPP_TAG, "event: %d", event); }
        break;
    }
    }
    return;
}

/* ----------- BT Audio GAP CB --------------------------------
void bt_app_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param) {
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT: {
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            if (debug) { ESP_LOGI(BT_AV_TAG, "authentication success: %s", param->auth_cmpl.device_name); }
            esp_log_buffer_hex(BT_AV_TAG, param->auth_cmpl.bda, ESP_BD_ADDR_LEN);
        } else {
            if (debug) { ESP_LOGE(BT_AV_TAG, "authentication failed, status:%d", param->auth_cmpl.stat); }
        }
        break;
    }

#if (CONFIG_BT_SSP_ENABLED == true)
    case ESP_BT_GAP_CFM_REQ_EVT:
        if (debug) { ESP_LOGI(BT_AV_TAG, "ESP_BT_GAP_CFM_REQ_EVT Please compare the numeric value: %d", param->cfm_req.num_val); }
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_KEY_NOTIF_EVT:
        if (debug) { ESP_LOGI(BT_AV_TAG, "ESP_BT_GAP_KEY_NOTIF_EVT passkey:%d", param->key_notif.passkey); }
        break;
    case ESP_BT_GAP_KEY_REQ_EVT:
        if (debug) { ESP_LOGI(BT_AV_TAG, "ESP_BT_GAP_KEY_REQ_EVT Please enter passkey!"); }
        break;
#endif

    default: {
        if (debug) { ESP_LOGI(BT_AV_TAG, "event: %d", event); }
        break;
    }
    }
    return;
}


void bt_avrc_tg_cb(int vol_ratio) {
	int volume[15] = {0, 83886, 132950, 167375, 265271, 333956, 529285, 666331, 1056063, 1329505, 2107123, 2652711, 4204263, 5292854, MAX_VOLUME};
	int n = ceil(vol_ratio / 7);


	if (debug) { ESP_LOGI(BT_RC_TG_TAG, "Updating volume level (%d) on DSP.", vol_ratio); }
	// sprintf(txt_buffer, "Updating volume level (%d) on DSP.", vol_ratio);
	txt_flag = 1;
	i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLTWO_ADDR, volume[n]);	// Left Channel Volume
	//i2c_dsp_param_write(1, MOD_BTR_LVL_GAIN1940ALGNS4_ADDR_R, volume[n]);	// Right Channel Volume
    return;
}

void bt_set_dsp_volume(int vol_ratio, int channel) {
	int volume[15] = {0, 83886, 132950, 167375, 265271, 333956, 529285, 666331, 1056063, 1329505, 2107123, 2652711, 4204263, 5292854, MAX_VOLUME};
	int n = ceil(vol_ratio / 7);

	if(channel == 0) {
		if (debug) { ESP_LOGI(BT_RC_TG_TAG, "Updating left channel volume level (%d) on DSP.", vol_ratio); }
		i2c_dsp_param_write(1, MOD_INPUT_MIXER_ALG0_STAGE0_VOLTWO_ADDR, volume[n]);	// Left Channel Volume
	} else if (channel == 1) {
		if (debug) { ESP_LOGI(BT_RC_TG_TAG, "Updating right channel volume level (%d) on DSP.", vol_ratio); }
		//i2c_dsp_param_write(1, MOD_BTR_LVL_GAIN1940ALGNS4_ADDR_R, volume[n]);	// Right Channel Volume
	}
    return;
}
---------------------------------------------------------------- */

/* ------------------- BT Audio --------------------------
static void bt_av_hdl_stack_evt(uint16_t event, void *p_param) {
    if (debug) { ESP_LOGD(BT_AV_TAG, "%s evt %d", __func__, event); }
    switch (event) {
    case BT_APP_EVT_STACK_UP: {
        char *dev_name = "Footprint03 (X)";

        // set up device name
        int spkr = get_dsp_info(2);                            // is this the left or right unit?
        if (spkr == 0) {
          dev_name = "Footprint03 (L)";
        } else {
          dev_name = "Footprint03 (R)";
        }

        esp_bt_dev_set_device_name(dev_name);

        esp_bt_gap_register_callback(bt_app_gap_cb);

        // initialize AVRCP controller
        esp_avrc_ct_init();
        esp_avrc_ct_register_callback(bt_app_rc_ct_cb);
        // initialize AVRCP target
        assert (esp_avrc_tg_init() == ESP_OK);
        esp_avrc_tg_register_callback(bt_app_rc_tg_cb);

        esp_avrc_rn_evt_cap_mask_t evt_set = {0};
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set, ESP_AVRC_RN_VOLUME_CHANGE);
        assert(esp_avrc_tg_set_rn_evt_cap(&evt_set) == ESP_OK);

        // initialize A2DP sink
        esp_a2d_register_callback(&bt_app_a2d_cb);
        esp_a2d_sink_register_data_callback(bt_app_a2d_data_cb);
        esp_a2d_sink_init();

        // set discoverable and connectable mode, wait to be connected
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        break;
    }
    default:
        if (debug) { ESP_LOGE(BT_AV_TAG, "%s unhandled evt %d", __func__, event); }
        break;
    }
}
--------------------------------------------------------------------- */

void bt_init() {
	esp_err_t err;
  char bda_str[18] = {0};

	if (debug) { ESP_LOGI(TAG, "Initializing Bluetooth..."); }

  // Bluetooth Controller setup
  ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

  esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  if ((err = esp_bt_controller_init(&bt_cfg)) != ESP_OK) {
      if (debug) { ESP_LOGE(BT_AV_TAG, "%s initialize controller failed: %s\n", __func__, esp_err_to_name(err)); }
      return;
  }

  if ((err = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT)) != ESP_OK) {
      if (debug) { ESP_LOGE(BT_AV_TAG, "%s enable controller failed: %s\n", __func__, esp_err_to_name(err)); }
      return;
  }

  if ((err = esp_bluedroid_init()) != ESP_OK) {
      if (debug) { ESP_LOGE(BT_AV_TAG, "%s initialize bluedroid failed: %s\n", __func__, esp_err_to_name(err)); }
      return;
  }

  if ((err = esp_bluedroid_enable()) != ESP_OK) {
      if (debug) { ESP_LOGE(BT_AV_TAG, "%s enable bluedroid failed: %s\n", __func__, esp_err_to_name(err)); }
      return;
  }

  if ((err = esp_bt_gap_register_callback(esp_bt_gap_cb)) != ESP_OK) {
      ESP_LOGE(SPP_TAG, "%s gap register failed: %s\n", __func__, esp_err_to_name(err));
      return;
  }

  if ((err = esp_spp_register_callback(esp_spp_cb)) != ESP_OK) {
      ESP_LOGE(SPP_TAG, "%s spp register failed: %s\n", __func__, esp_err_to_name(err));
      return;
  }

  if ((err = esp_spp_init(esp_spp_mode)) != ESP_OK) {
      ESP_LOGE(SPP_TAG, "%s spp init failed: %s\n", __func__, esp_err_to_name(err));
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

  ESP_LOGI(SPP_TAG, "Own address:[%s]", bda2str((uint8_t *)esp_bt_dev_get_address(), bda_str, sizeof(bda_str)));

/* --------------------- Old bt_init() for Bluetooth audio -------------------
  // create application task
  bt_app_task_start_up();

  // Bluetooth device name, connection mode and profile set up
  bt_app_work_dispatch(bt_av_hdl_stack_evt, BT_APP_EVT_STACK_UP, NULL, 0, NULL);

#if (CONFIG_BT_SSP_ENABLED == true)
    // Set default parameters for Secure Simple Pairing
    esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
    esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));
#endif

   // Set default parameters for Legacy Pairing
   // Use fixed pin code

    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_FIXED;
    esp_bt_pin_code_t pin_code;
    pin_code[0] = '1';
    pin_code[1] = '2';
    pin_code[2] = '3';
    pin_code[3] = '4';
    esp_bt_gap_set_pin(pin_type, 4, pin_code);

---------------------------------------------------------------------------- */

}

/* =========================================== */
/* ============= TCP FUNCTIONS =============== */
/* =========================================== */
void tcp_text(char *buf) {
	strcpy(txt_buffer, buf);
	txt_flag = 1;
}

static void tcp_transmit(const int sock, char *buf) {
	char tx_buffer[128] = "temp array";
	strcpy(tx_buffer, buf);
	if (debug) { ESP_LOGI(TCP_TAG, "Buffer content: %s", tx_buffer); }
	int len = sizeof(tx_buffer);
	int to_write = len;
	if (debug) { ESP_LOGI(TCP_TAG, "Buffer Length: %d", len); }
	tx_buffer[len] = 0;	// null terminate the buffer

	do {

			len = send(sock, tx_buffer + (len - to_write), to_write, 0);
			if (len < 0) {
				if (debug) { ESP_LOGE(TCP_TAG, "Error occurred during sending: errno %d", errno); }
			}
			to_write -= len;


	} while (len > 0);

}

/* -- WiFi produces noise in speaker output --
static void tcp_client_task(void *pvParameters)
{
    char rx_buffer[128];
    char host_ip[] = HOST_IP_ADDR;
    int addr_family = 0;
    int ip_protocol = 0;
    //char *text = malloc(128);

    while (1) {
        struct sockaddr_in dest_addr;
        dest_addr.sin_addr.s_addr = inet_addr(host_ip);
        dest_addr.sin_family = AF_INET;
        dest_addr.sin_port = htons(PORT);
        addr_family = AF_INET;
        ip_protocol = IPPROTO_IP;
        //int
        sock = socket(addr_family, SOCK_STREAM, ip_protocol);
        if (sock < 0) {
            ESP_LOGE(TCP_TAG, "Unable to create socket: errno %d", errno);
            break;
        }
        //ESP_LOGI(TCP_TAG, "Socket created, connecting to %s:%d", host_ip, PORT);

        int err = connect(sock, (struct sockaddr *)&dest_addr, sizeof(struct sockaddr_in6));
        if (err != 0) {
            //ESP_LOGE(TCP_TAG, "Socket unable to connect: errno %d", errno);
        	tcp_status = 0;
            esp_wifi_disconnect();					// if we lost the socket, the wifi probably went with it
            esp_wifi_connect();						// attempt wifi reconnect before retrying the socket
            vTaskDelay(1000 / portTICK_RATE_MS);	// delay 1 second before attempting to reconnect
            //break;
        } else {
        	//ESP_LOGI(TCP_TAG, "Successfully connected");
        	tcp_status = 1;
        }

        while (1) {
            //int err = send(sock, payload, strlen(payload), 0);
            if (txt_flag == 1) {
            	if (tcp_status > 0) {tcp_transmit(sock, txt_buffer);}			// transmit what's in the buffer
            	txt_flag = 0;							// set the flag back to low after transmit
            }

            if (err < 0) {
                //ESP_LOGE(TCP_TAG, "Error occurred during sending: errno %d", errno);
                break;
            } else {
            	//ESP_LOGI(TCP_TAG, "Successfully connected");

            }

            int len = recv(sock, rx_buffer, sizeof(rx_buffer) - 1, 0);
            // Error occurred during receiving
            if (len < 0) {
                ESP_LOGE(TCP_TAG, "recv failed: errno %d", errno);
                break;
            }

            // Data received
            else {
                rx_buffer[len] = 0; // Null-terminate whatever we received and treat like a string
                //ESP_LOGI(TCP_TAG, "Received %d bytes from %s:", len, host_ip);
                if (strcmp(rx_buffer, "")) { ESP_LOGI(TCP_TAG, "RX: %s", rx_buffer); }
                cli(rx_buffer);
            }
        }

        if (sock != -1) {
            //ESP_LOGE(TCP_TAG, "Shutting down socket and restarting...");
            shutdown(sock, 0);
            close(sock);
        }
    }
    vTaskDelete(NULL);
}
*/

/* =========================================== */
/* ============= I2S FUNCTIONS ============== */
/* =========================================== */
void i2s_init() {
  //esp_err_t err;
  if (debug) { ESP_LOGI(TAG, "Initializing I2S and MCLK..."); }
    // ---------- Initialize I2S routines --------------- //
    i2s_config_t i2s_config = {
        .mode = I2S_MODE_MASTER | I2S_MODE_TX,                                  // Only TX
        .sample_rate = 48000,
        .bits_per_sample = 16,
        .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,                           //2-channels
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .dma_buf_count = 8,
        .dma_buf_len = 64,
        .intr_alloc_flags = 0,                                                  //Default interrupt priority
        .tx_desc_auto_clear = true,                                             //Auto clear tx descriptor on underflow
        .use_apll = true,
        // .fixed_mclk = 24576000,
        .fixed_mclk = 12288000,
    };

    i2s_driver_install(0, &i2s_config, 0, NULL);
    i2s_pin_config_t pin_config = {
      .bck_io_num = 26, //.bck_io_num = CONFIG_EXAMPLE_I2S_BCK_PIN,
      .ws_io_num = 22,  //.ws_io_num = CONFIG_EXAMPLE_I2S_LRCK_PIN,
      .data_out_num = 25, //.data_out_num = CONFIG_EXAMPLE_I2S_DATA_PIN,
      .data_in_num = -1                                                       //Not used
    };
    i2s_set_pin(0, &pin_config);                // MCLK pin set
    vTaskDelay(250 / portTICK_RATE_MS);				 	// delay 10 ms
}

/* =========================================== */
/* ============= UART FUNCTIONS ============== */
/* =========================================== */
static void uart_event_task(void *pvParameters) {
	char uart_buffer[128] = {};
  uint8_t ota_write_data[RD_BUF_SIZE + 1] = {0};
  uart_event_t event;
  size_t buffered_size;
  uint8_t* dtmp = (uint8_t*) malloc(RD_BUF_SIZE);
	char* ptr;
  int i = 0;
  int b = 0;  // binary upload index counter
	int len = 0;
  int data_read = 0;

  for(;;) {
      //Waiting for UART event.
      if(xQueueReceive(uart0_queue, (void * )&event, (portTickType)portMAX_DELAY)) {
          bzero(dtmp, RD_BUF_SIZE);
          //ESP_LOGI(UART_TAG, "uart[%d] event:", EX_UART_NUM);
          switch(event.type) {
              //Event of UART receving data
              /*We'd better handler data event fast, there would be much more data events than
              other types of events. If we take too much time on data event, the queue might
              be full.*/
              case UART_DATA:
                  switch(uart_state) {
                    case STATE_ASCII:
                      uart_read_bytes(EX_UART_NUM, dtmp, event.size, portMAX_DELAY);
                      uart_write_bytes(EX_UART_NUM, (const char*) dtmp, event.size);
                      ptr = strstr((const char*) dtmp,"\r");

                      if (ptr) {
        			           //ESP_LOGI(UART_TAG, "PTR: %s", ptr); 																	            // print out the whole string read after \r
                      	uart_write_bytes(EX_UART_NUM, (const char*) "\n\f\0", event.size);										// print a new line on the local console
            						len = strlen((const char*) dtmp);
            						for (int f = 0; f < (len - 1); f++) {
            							uart_buffer[f] = (char) dtmp[f];
            					   }

                      	uart_write_bytes(EX_UART_NUM, (const char*) dtmp, event.size);
                      	cli(uart_buffer);
                      	strcpy(uart_buffer, "");
                      	if (i < 1) { i++; }
        		          } else if ((strcmp((const char*) dtmp,"\r") == 0) || (i < 1)) {
                      	uart_write_bytes(EX_UART_NUM, (const char*) "\n\r\0", event.size);										  // print a new line on the local console
                      	cli(uart_buffer);
                      	strcpy(uart_buffer, "");
                      	strcpy((char*) dtmp, "");
                      	if (i < 1) { i++; }

                      } else {
                      	strcat(uart_buffer, (const char*) dtmp);
                      }
                    break;

                    case STATE_BINARY:
                      data_read = uart_read_bytes(EX_UART_NUM, ota_write_data, event.size, (portTickType)portMAX_DELAY);
                      if (data_read > 0 && binary_upload_started == true) {
                        // ESP_LOGI(UART_TAG, "Byte Read: \t%d bytes", event.size);
                        if(b != (ota_incoming_bytes - 1)) {
                          ota_err = esp_ota_write_with_offset(ota_handle, (const void *) ota_write_data, event.size, b);
                          if (ota_err == ESP_OK) {
                            b = b + event.size;
                            // ESP_LOGI(UART_TAG, "Written: \t%d bytes", b);
                          } else {
                              if (debug) { ESP_LOGE(UART_TAG, "Error writing to OTA partition."); }
                          }
                        }

                        if ((event.size == 4) && (memcmp(ota_write_data, ota_end_cmd, 4) == 0)) {
                          binary_file_length = b;
                          b = 0;                   // reset binary index counter
                          uart_state = STATE_ASCII;
                          if (debug) { ESP_LOGI(UART_TAG, "Returning to ASCII mode."); }
                        }
                      }
                    break;
                  }
                  break;

                  /* ------- Pre OTA update
                  uart_read_bytes(EX_UART_NUM, dtmp, event.size, portMAX_DELAY);
                  uart_write_bytes(EX_UART_NUM, (const char*) dtmp, event.size);
                  //uart_write_bytes(EX_UART_NUM, "\r\n", event.size);
                  //ESP_LOGI(UART_TAG, "%s", uart_buffer);																		// read out current buffer
                  //ESP_LOGI(UART_TAG, "%s", dtmp);																				// read out current temp buffer
				          ptr = strstr((const char*) dtmp,"\r");
                  if (ptr) {
					           //ESP_LOGI(UART_TAG, "PTR: %s", ptr); 																	// print out the whole string read after \r
                  	uart_write_bytes(EX_UART_NUM, (const char*) "\n\f", event.size);										// print a new line on the local console
        						len = strlen((const char*) dtmp);
        						for (int f = 0; f < (len - 1); f++) {
        							uart_buffer[f] = dtmp[f];
        					  }
                  	//strcat(uart_buffer, (const char*) dtmp);
                  	//ESP_LOGI(UART_TAG, "%s", uart_buffer);																	// print out the whole string read after \r
                      //uart_write_bytes(EX_UART_NUM, "\r", event.size);
                  	//strcpy((char*) dtmp, "\r");
                  	uart_write_bytes(EX_UART_NUM, (const char*) dtmp, event.size);
                  	//ESP_LOGI(UART_TAG, "UART BUFF: %s", uart_buffer);																	// print out the whole string read after \r
                  	cli(uart_buffer);
                  	strcpy(uart_buffer, "");
                  	if (i < 1) { i++; }
				          } else if ((strcmp((const char*) dtmp,"\r") == 0) || (i < 1)) {
                  	uart_write_bytes(EX_UART_NUM, (const char*) "\n\f", event.size);										  // print a new line on the local console
                  	//uart_write_bytes(EX_UART_NUM, (const char*) uart_buffer, BUF_SIZE);									// this would each byte read (local echo)
                  	//tx_flag = 1;																																				// depcricated for WiFi communications
                  	// if (debug) { ESP_LOGI(UART_TAG, "UART BUFF: %s", uart_buffer);	}											// print out the whole string read after \r
                  	cli(uart_buffer);
                  	strcpy(uart_buffer, "");
                  	strcpy((char*) dtmp, "");
                  	if (i < 1) { i++; }
                  } else {
                  	strcat(uart_buffer, (const char*) dtmp);
                  	//ESP_LOGI(UART_TAG, "%s", uart_buffer);																	// print out the whole string read after \r
                  }
                  break;
                  -------------------- */
              //Event of HW FIFO overflow detected
              case UART_FIFO_OVF:
                  if (debug) { ESP_LOGI(UART_TAG, "hw fifo overflow"); }
                  // If fifo overflow happened, you should consider adding flow control for your application.
                  // The ISR has already reset the rx FIFO,
                  // As an example, we directly flush the rx buffer here in order to read more data.
                  uart_flush_input(EX_UART_NUM);
                  xQueueReset(uart0_queue);
                  break;
              //Event of UART ring buffer full
              case UART_BUFFER_FULL:
                  if (debug) { ESP_LOGI(UART_TAG, "ring buffer full"); }
                  // If buffer full happened, you should consider encreasing your buffer size
                  // As an example, we directly flush the rx buffer here in order to read more data.
                  uart_flush_input(EX_UART_NUM);
                  xQueueReset(uart0_queue);
                  break;
              //Event of UART RX break detected
              case UART_BREAK:
                  if (debug) { ESP_LOGI(UART_TAG, "uart rx break"); }
                  break;
              //Event of UART parity check error
              case UART_PARITY_ERR:
                  if (debug) { ESP_LOGI(UART_TAG, "uart parity error"); }
                  break;
              //Event of UART frame error
              case UART_FRAME_ERR:
                  if (debug) { ESP_LOGI(UART_TAG, "uart frame error"); }
                  break;
              //UART_PATTERN_DET
              case UART_PATTERN_DET:
                  uart_get_buffered_data_len(EX_UART_NUM, &buffered_size);
                  int pos = uart_pattern_pop_pos(EX_UART_NUM);
                  if (debug) { ESP_LOGI(UART_TAG, "[UART PATTERN DETECTED] pos: %d, buffered size: %d", pos, buffered_size); }
                  if (pos == -1) {
                      // There used to be a UART_PATTERN_DET event, but the pattern position queue is full so that it can not
                      // record the position. We should set a larger queue size.
                      // As an example, we directly flush the rx buffer here.
                      uart_flush_input(EX_UART_NUM);
                  } else {
                      uart_read_bytes(EX_UART_NUM, dtmp, pos, 100 / portTICK_PERIOD_MS);
                      uint8_t pat[PATTERN_CHR_NUM + 1];
                      memset(pat, 0, sizeof(pat));
                      uart_read_bytes(EX_UART_NUM, pat, PATTERN_CHR_NUM, 100 / portTICK_PERIOD_MS);
                      //ESP_LOGI(UART_TAG, "read data: %s", dtmp);
                      if (debug) { ESP_LOGI(UART_TAG, "read pat : %s", pat); }
                  }
                  break;
              //Others
              default:
                  if (debug) { ESP_LOGI(UART_TAG, "uart event type: %d", event.type); }
                  break;
          }
      }
  }
  free(dtmp);
  dtmp = NULL;
  vTaskDelete(NULL);
}

/* =========================================== */
/* ============== MAIN PROGRAM =============== */
/* =========================================== */
void app_main(void) {
  esp_log_level_set("*", ESP_LOG_NONE);
	printf("%c%c%c%c",0x1B,0x5B,0x32,0x4A);

	// ---------- Initialize NVS routines --------------- //
  esp_err_t err = nvs_flash_init();
  init_debug();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);

	 // ---------- Initialize GPIO Pins ------------------ //
	 if (debug) { ESP_LOGI(TAG, "// ---------- Initialize GPIO Pins ----------------- //"); }
   gpio_config_init();									                 // GPIO Initialization routine
   gpio_set_level(GPIO_OUTPUT_LED0, 1);				           // LED back to Red

    // ---------- Initialize MCLK on GPIO0 -------------- //
	 if (debug) { ESP_LOGI(TAG, "// ---------- Initialize MCLK on GPIO0 -------------- //"); }
	 REG_WRITE(PIN_CTRL, 0b111111110000);
	 PIN_FUNC_SELECT(PERIPHS_IO_MUX_GPIO0_U, FUNC_GPIO0_CLK_OUT1);
   gpio_set_level(GPIO_OUTPUT_LED0, 1);				// LED back to Red
   gpio_set_level(GPIO_OUTPUT_MUTE_TWT, 0);
   gpio_set_level(GPIO_OUTPUT_MUTE, 0);

   i2s_init();

   gpio_set_level(GPIO_OUTPUT_RST, 0);				            // Let's reset the DSP
   vTaskDelay(200 / portTICK_RATE_MS);				            // delay 200 ms
   gpio_set_level(GPIO_OUTPUT_RST, 1);				            // Let's reset the DSP
   vTaskDelay(200 / portTICK_RATE_MS);				            // delay 200 ms

   // ---------- Initialize BT routines --------------- //
   if (debug) { ESP_LOGI(TAG, "// ---------- Initialize BT routines --------------- //"); }
   int sn = get_dsp_info(0);                            // is this the left or right unit?
   //ESP_LOGI(TAG, "SerialNumber: %d", sn);
   sprintf(dev_name, "FP03 (%d)", sn);
   //dev_name = "Footprint03";
   bt_init();
    /*
   if (spkr == 0) {
     dev_name = "Footprint03 (L)";
   } else {
     dev_name = "Footprint03 (R)";
   }
   */

  // ---------- Initialize I2C routines --------------- //
  if (debug) { ESP_LOGI(TAG, "// ---------- Initialize I2C routines --------------- //"); }
  ESP_ERROR_CHECK(i2c_master_init());
  gpio_set_level(GPIO_OUTPUT_LED0, 1);				          // LED back to Red
  vTaskDelay(500 / portTICK_RATE_MS);				 	          // delay 100 ms
  i2c_dsp_param_write(1, MOD_TWT_MUTE_MUTENOSLEWALG3MUTE_ADDR, DSP_LOW);				// Mute the HF output in the DSP
  i2c_dsp_param_write(1, MOD_MID_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_LOW);				// Mute the HF output in the DSP
  i2c_dsp_param_write(1, MOD_WFR_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_LOW);			  // Mute the WFR output in the DSP
  //i2c_dsp_param_write(1, MOD_BTR_MUTE_MUTENOSLEWALG4MUTE_ADDR, DSP_LOW);			  // Mute the BT right channel out in the DSP
  //set_dsp_btr_level(-7);								                // Attenuate right channel by 7 dB
  //int spkr = get_dsp_info(2);                            // is this the left or right unit?
  //i2c_dsp_param_write(1, MOD_BT_CH_SEL_MONOSWSLEW_ADDR, spkr);


  // ---------- Initialize WIFI routines ------------- //
  //if (debug) { ESP_LOGI(TAG, "// ---------- Initialize WIFI routines ------------- //"); }
  //wifi_init();
  //espnow_init();

  /*
  // ---------- Initialize TCP routines --------------- //
  if (debug) { ESP_LOGI(TAG, "// ---------- Initialize TCP routines --------------- //"); }
  xTaskCreate(tcp_client_task, "tcp_client", 4096, NULL, 5, NULL);
 */

  // ---------- Load DSP settings/parameters from NVS---------- //
  if (debug) { ESP_LOGI(TAG, "// ---------- Load DSP settings/parameters from NVS ---------- //"); }
  nvs_load_parameters(err);
  dsp_level_init();							  		// Grabs value from level select and writes to DSP

  // ---------- Initialize UART routines --------------- //
  if (debug) { ESP_LOGI(TAG, "// ---------- Initialize UART routines --------------- //"); }

  uart_config_t uart_config = {
      .baud_rate = 115200,
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .source_clk = UART_SCLK_APB,
  };

  uart_driver_install(EX_UART_NUM, BUF_SIZE * 2, BUF_SIZE * 2, 20, &uart0_queue, 0);
  uart_param_config(EX_UART_NUM, &uart_config);

  //esp_log_level_set(UART_TAG, ESP_LOG_INFO);
  uart_set_pin(EX_UART_NUM, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

  uart_enable_pattern_det_baud_intr(EX_UART_NUM, '+', PATTERN_CHR_NUM, 9, 0, 0);
  uart_pattern_queue_reset(EX_UART_NUM, 20);
  xTaskCreate(uart_event_task, "uart_event_task", 8192, NULL, 12, NULL);

  // ---------- Enable Audio Output on DSP ------------ //
  if (debug) { ESP_LOGI(TAG, "// ---------- Enable Audio Output on DSP ----------- //"); }
  i2c_dsp_param_write(1, MOD_TWT_MUTE_MUTENOSLEWALG3MUTE_ADDR, DSP_HIGH);		// un-Mute the TWT output in the DSP
  i2c_dsp_param_write(1, MOD_MID_MUTE_MUTENOSLEWALG1MUTE_ADDR, DSP_HIGH);		// un-Mute the MID output in the DSP
  i2c_dsp_param_write(1, MOD_WFR_MUTE_MUTENOSLEWALG2MUTE_ADDR, DSP_HIGH);		// un-Mute the WFR output in the DSP
  //dsp_meme(1, MOD_BTR_MUTE_MUTENOSLEWALG4MUTE_ADDR, DSP_HIGH);		// un-Mute the BT right channel out in the DSP
  vTaskDelay(2000 / portTICK_RATE_MS);				 	    // delay 100 ms
  gpio_set_level(GPIO_OUTPUT_LED0, 0);				      // LED back to Blue
  gpio_set_level(GPIO_OUTPUT_MUTE, 1);				      // un-MUTE the amplifier output
  gpio_set_level(GPIO_OUTPUT_MUTE_TWT, 1);		      // un-MUTE the on-board amplifier output
  dsp_status = 1;                                   // load sequqnce finished
  mute_status = 0;

  if (debug) { ESP_LOGI(TAG, "// ---------- Initialization complete -------------- //"); }
  //set_key("12345");
	footprint_ascii();
	barefoot_logo();
}
