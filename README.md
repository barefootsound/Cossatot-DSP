
# Cossatot DSP Firmware (LFE Gen2)
This firmware is written for the ESP32 microcontroller platform and is responsible for sending commands to the Analog Devices DSP hardware, writing the DSP program to the EEPROM, and wireless communication between Bluetooth hardware and wireless controller.

Author: Abram Morphew

## How to use this example

### Configure the project

```
idf.py menuconfig
```

* Set the use of external I2S codec or internal DAC for audio output, and configure the output PINs under A2DP Example Configuration

* Enable Classic Bluetooth and A2DP under Component config --> Bluetooth --> Bluedroid Enable

### Build and Flash

Build the project and flash it to the board, then run monitor tool to view serial output.

```
idf.py -p PORT flash monitor
```

(To exit the serial monitor, type ``Ctrl-]``.)

## Terminal Commands
Commands can be sent to the ESP32 controller via a serial terminal program (PuTTY, TeraTerm, etc.) or via a Bluetooth SPP connection. This section provides a list of commands and their arguments for calibrating the speaker unit. In most cases, the parameters are store in non-volatile memory resulting in no need for recompiling the target DSP program. Once the DSP program is loaded to the EEPROM, filters and gain level parameters can be accessed and updated directly with the following commands.

### ----------- Metadata --------------

#### INFO [PARAM] [VALUE]

The INFO command is intended to store metadata values into the ESP32's non-volatile memory storage system. Information types that can be stored here include serial number, model (Barefoot internet part number), speaker designation (0 or 1 for stereo pairs), DSP board part number, and date of calibration. The [PARAM] field expects a single integer designator and the [VALUE] field is also an integer value of a particular format for each parameter itself. More information regarding the assigned parameter and expected value is given here.

| Description  | Parameter # | Value Format | Notes                                 |
|--------------|-------------|--------------|---------------------------------------|
| SerialNumber | 0           | NNNNNNNN     | Standard serial number format         |
| Model        | 1           | NNNNNNNN     | e.g. 01-0123-01 -> 01012301           |
| Speaker      | 2           | N            | Value current 0 or 1 only             |
| PartNumber   | 3           | NNNNNNNN     | e.g. 05-0516-01 -> 05051601           |
| ChannelCount | 4           | N            | Number of audio outputs to amplifier. |
| Calibration  | 5           | NNNNNN       | Calibration date as YYMMDD.           |
| Region       | 6           | NN           | Storage for region code               |

#### PRINTINFO

This command displays the metadata currently store in the DSP system. Returns all metadata parameters, their designator value, and current value stored in NVS.

### ---------- Unrestricted Controls -----------

#### MUTE [VALUE]

The MUTE command controls the MUTE lines for the amplifier, DSP, and LED control signals. It expects a numerical value of 0 through 3, which mute and unmute different channels. A value of 0 unmutes all muted channels. A value of 1 mutes the amplifier. A value of 2 applies a mute signal to the TWT channel, a value of 3 mutes the MID channel, etc. See the table below for more information.

| Value | Description           |
|-------|-----------------------|
| 0     | Unmute ALL channels   |
| 1     | Mute ALL channels     |
| 2     | Mute LFE Channel only |
| 3     | Mute BST Channel only |

#### LEVEL [LEVEL_DB]

The LEVEL adjusts the overall output level of the unit just as the physical level select controls on the back of the unit. This command is not lock restricted and is able to be used via USB and Bluetooth connections.

#### VOICE [VALUE]

The VOICE command allows the client to access different MEME modes and custom EQ settings of the unit through a corresponding value. The MEME modes occupy values 0 - 3 while values 4 - 13 act as custom EQ settings, which are also programmable via the EQ command (documentation TBD). The following table lists the various MEME modes and their corresponding values.

| Value | Description           |
|-------|-----------------------|
| 0     | Default (HIFI)        |

#### PWM [DUTY_CYCLE]

The PWM command sets the maximum brightness of the LED by setting the PWM duty cycle. This is an unrestricted command and can be set by the user. The maximum value is 255 and the minimum value is 0 (no light).

#### LED [VALUE]

This command changes the functional LED mode. All modes are available by this command in the event that a user-facing program needs to change the LED mode to convey feedback to the user. For example, LED mode 4 is used when a calibration update is in progress. This can be helpful for service technicians when dealing with updates via remote sessions.  

### --------- Network ----------

#### WIFI [ENABLE] [SSID] [WPA2_PASSWORD]

This command will connect the unit to a WiFi network SSID using WPA2 authentication. This ENABLE parameter expects a value of "ON" or "OFF". The SSID information is then stored in NVS and will reconnect automatically after being power cycled. 

#### BT [ENABLE]

This command will enable or disable the Bluetooth SPP interface. The ENABLE parameter expects a value of "ON" or "OFF". The Bluetooth SSID will be similar to the serial number of the unit (e.g. FP02000023).

### ----------- Gains -----------

#### XVOL [LEVEL_DB]

This command is used to set the gain level on the XLR analog input. The value is expected to be in dB and is automatically stored in non-volatile memory and loaded during boot up.

#### GAIN [CH_SELECT] [LEVEL_DB]

This command is used to set the gain level for the TWT, MID, and WFR audio channels. The value is expected to be in dB and is automatically stored in non-volatile memory and loaded during boot up.

#### PRINTGAIN

This command is used to set the gain levels for all audio channels (e.g. XLR, BTR, TWT, MID, and WFR).

### ----------- Filters -----------


#### INVERT [CHANNEL] [VALUE]

The INVERT command manipulates the inversion option in the Crossover function block supplied by SigmaStudio. Being a three-channel DSP, the crossover block only inverts two of the channels as that is all that is needed for initial tuning. This command accepts three possible values. Sending a value of 1 or -1 will disable or enable the inversion respectively. A value of 0 for either channel will print the current 28-bit formatted integer value (8388608) stored in memory and will either be positive or negative depending on its configuration. A map of the invert channels is given below.

| Channel # |           Description           |
|-----------|---------------------------------|
| 1         | Invert CH1                      |
| 2         | Invert CH2                     |

#### EQ [VOICE] [FILTER_NUM] [FREQUENCY_HZ] [Q] [GAIN_DB] [BOOST_DB]

This command is used to set filter parameters for custom EQ voicings. All filter are parametric EQ parameters except for filters 1 and 10, which are highpass and lowpass filters respectively. To edit filters for the MEME modes, use the following commands with the same parameters: HIFI, FLAT, OLDSCL, and CUBE. The first available EQ voice parameter is 4 and the last is 7 yielding a total of 8 voices (0-7).

#### CLREQ

This command clears all EQ filters by setting them back to their default values. This command takes no additional arguments. Currently deprecated.

#### SPOC [VOICE] [FREQ] [LVL] [MUTE] [INV]

This command has been deprecated for LFE models. 

#### PRINTEQ [EQ_VALUE]

This command prints a list of parameters for all EQ filters. Not specifying the EQ_VALUE will result in the displaying of the TweakEQ values (designator is 0). A table of EQ designator values is given below.

| EQ Description | [EQ_VALUE] |
|----------------|------------|
| HiFi           | 0          |
| OldScl         | 1          |
| Cube           | 2          |
| Flat           | 3          |


#### DELAY [CHANNEL] [SAMPLES] [VOICE]

This command sets the time delay in samples for the TWT (Ch 1) and MID (Ch 2) channels. Drastic differences in channel delays may result in a audible pop when switching between MEME modes. For best results, mute before changing or minimize the amount of delay for each MEME setting. 

### ----------- Limiters -----------

#### LMT [LIMITER_NUM] [THRESHOLD_DB] [RMSTC_S] [DECAY_S]

This command is used to program the limiters for both channels of the DSP. The table below gives the channel assignment for each limiter number.

| Lmt # | Channel |
|-------|---------|
| 1     | TWT     |
| 2     | MID     |
| 3     | WFR     |

#### PRINTLMT [LIMITER_NUM]

Prints out the specified limiter configuration. For LFE, there is only a single limiter in the audio path.

#### LMTDELAY [TIME_MS]

This command corresponds to how the LED follows the knee of the limiter by setting a delay time in milliseconds. 

#### LMTMODE [LED_MODE]

This command will set the corresponding LED mode. This will default to the value of 5

### ----------- Phase Adjustment -----------

#### PHASE [PATH] [FREQUENCY] [Q] [GAIN]

This command allows for incremental phase adjustment of the input signal into the amplifier. The PATH option accepts a value of 0 or 1 and is the output of a Hilbert transform offering a 0 or 90 degree phase shift. This is then fed into a second order allpass filter to provide further incremental adjustments by setting the FREQUENCY, Q, and GAIN parameters. 

### ----------- Special Commands -----------

#### WR [ADDR] [VALUE]

This is the DSP address write command that allows for writing a 28-bit value to any parameter address inside the DSP hardware. All values are sent in decimal from the command interface.

#### RD [ADDR]

This is the DSP address read command. It follows the same structure as a WR command, but only accepts an address location. It is currently disabled for devices in self-boot mode and will likely be available in future revisions of the hardware.

#### EEPROM [ADDR_1] [ADDR_2] [VALUE_0]... [VALUE_31]

This command writes a series of values to the EEPROM. This should only be used during the initial storing of the DSP program out of Sigma Studio. A 16-bit memory address is contained in the first two bytes starting the page write. The first value of the 32-byte page is written to the supplied address and then the address is updated for each subsequent byte. The address values are incremented by multiples of 32 as a result.

#### GPW [PIN_NUM] [BOOL]

This command permits the user to update GPIO outputs in the system by calling the ESP32 I/O pin designator (e.g. IO23 on ESP32-WROOM). These pins include MUTE, RESET, and LED control lines maintained by the ESP32 microcontroller. The bool parameter can only be a 0 for logic LOW and 1 for logic HIGH.

#### GPR [PIN_NUM]

This command permits the user to readback GPIO inputs in the system by calling the ESP32 pin designator (e.g. IO15 on ESP32-WROOM). The microcontroller will then return a statement indicating the value of the GPIO input.

#### LDPROG

Re-loads the DSP program into the EEPROM. This command can be run from the CLI at any time and does not require flashing the ESP32.

#### KEY [KEY_STR]

This function sets the encryption key for the DSP system. This key is used to enable and disable DSP programming via the USB port. This command can only be run when the DSP system is unlocked (lock status of 0). The key should be a randomly generated string of alphanumeric characters. See the LOCK command for more information regarding locking.

#### LOCK [KEY_STR]

This function is required for locking the DSP system once it has been programmed and calibrated. In order to lock the system, a key must be issued to the system using the KEY command. Once a key has been set, sending the LOCK command with the alphanumeric key will toggle the lock status. Once the lock status is set to enabled, no commands can be issued via the USB communications port. When attempting to use a previously locked device, the key should be stored in the CSV formatted calibration file created by the custom

#### STATUS

This command returns the status of the lock. Returns a 1 for LOCKED and 0 for UNLOCKED. This is used by the tuning and calibration application in order to determine if the DSP is connected to the COM port.

#### RESTART

Issuing this command with no arguments will restart the system.

### ----------- Firmware Update Commands -----------

All of the following commands are unrestricted, meaning that they can be run even when the DSP is locked. However, they do not return any information if the system is locked or not in a debug state. This is important for developing software clients with different use-cases.

#### BOOT

This command reports the currently running partition if in debug mode.

#### OTASTART [BYTES_INCOMING] [CHECKSUM]

This command initiates a binary firmware update process. The command expects two arguments that include the number of incoming bytes during the transfer and a checksum value. After the command is issued, the COM port leaves the command-line interpreter mode and expects the incoming binary data. The binary stream expected should be broken into 64-byte pages with 25ms delay between each page resulting in a binary stream of 2560 bytes per second to ensure accurate data transfer. A 4-byte binary command (0x4F,0x54,0x41,0x45) issued at the end of the transfer will return the UART port to its normal command-line mode. To complete the update, issue the OTAEND command to verify the uploaded binary application and set the next boot partition.

#### OTAEND

After the 4-byte binary termination command has been issued over the UART port, the device returns to command-line mode. In order to finalize and select the updated partition with the new firmware, this command needs to be executed without any arguments. This will restart the ESP32 and boot off the newly uploaded firmware if the transfer was successful and free of errors.

## Troubleshooting
* For current stage, the supported audio codec in ESP32 A2DP is SBC. SBC data stream is transmitted to ADAU1701 and then decoded into PCM samples as output. The PCM data format is normally of 48 kHz sampling rate with a two-channel 16-bit sample stream.
* As a usage limitation, ESP32 A2DP sink can support at most one connection with remote A2DP source devices. Also, A2DP sink cannot be used together with A2DP source at the same time, but can be used with other profiles such as SPP and HFP.
