/*
 * This file is part of EmuFlight. It is derived from Betaflight.
 *
 * This is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * This software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// From the Betaflight unified target HBRD/HUMMINGBIRD_200RS (betaflight/config, configs/HBRD/HUMMINGBIRD_200RS/config.h)

#pragma once

#define BOARD_NAME        HUMMINGBIRD_200RS
#define MANUFACTURER_ID   HBRD
#define TARGET_MANUFACTURER_IDENTIFIER "HBRD"
#define USBD_PRODUCT_STRING "HUMMINGBIRD_200RS"

#define FC_TARGET_MCU     AT32F435G
#define SYSTEM_HSE_MHZ    8

#define USE_TARGET_CONFIG // battery meter scales, see config.c

#define USE_ACC
#define USE_ACC_SPI_ICM42688P
#define USE_GYRO
#define USE_GYRO_SPI_ICM42688P
#define USE_ACCGYRO_BMI270
// #define USE_ACCGYRO_LSM6DSK320X // not supported in EmuFlight
// #define USE_ACCGYRO_BMI423      // not supported in EmuFlight
// #define USE_GYRO_CLKIN          // not supported in EmuFlight (GYRO_1_CLKIN_PIN PB12)
#define USE_FLASH
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25N01G
#define USE_MAX7456
#define USE_OSD
#define USE_VCP

#define USE_LED
#define LED0_PIN             PA8
#define LED_STRIP_PIN        PB1

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN         PA5
#define SPI1_SDI_PIN         PA6
#define SPI1_SDO_PIN         PA7
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN         PB10
#define SPI2_SDI_PIN         PB14
#define SPI2_SDO_PIN         PB15
#define USE_SPI_DEVICE_4
#define SPI4_SCK_PIN         PB13
#define SPI4_SDI_PIN         PB8
#define SPI4_SDO_PIN         PB9

#define USE_SPI_GYRO
#define USE_EXTI // notice - REQUIRED when USE_GYRO_EXTI
#define USE_GYRO_EXTI
#define USE_MPU_DATA_READY_SIGNAL

// Betaflight ENABLE_BMI270_ALIGN_AS_ICM: both chips use the default alignment
#define GYRO_1_CS_PIN        PA4
#define GYRO_1_EXTI_PIN      PB11
#define GYRO_1_SPI_BUS       SPIDEV_1
#define MPU_INT_EXTI         PB11
#define ICM42688P_CS_PIN     PA4
#define ICM42688P_SPI_BUS    SPIDEV_1
#define BMI270_CS_PIN        PA4
#define BMI270_SPI_BUS       SPIDEV_1

#define USE_UART1
#define UART1_TX_PIN         PA15
#define UART1_RX_PIN         PB7
#define USE_UART2
#define UART2_TX_PIN         NONE
#define UART2_RX_PIN         PB0   // ESC telemetry in Betaflight
#define USE_UART5
#define UART5_TX_PIN         PB6
#define UART5_RX_PIN         PB5
#define USE_UART7
#define UART7_TX_PIN         PB4
#define UART7_RX_PIN         PB3
#define SERIAL_PORT_COUNT    5 // VCP + 4 UARTs

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C_DEVICE           (I2CDEV_2)
#define I2C2_SCL_PIN         PH2
#define I2C2_SDA_PIN         PH3
#define BARO_I2C_INSTANCE    (I2CDEV_2)
#define MAG_I2C_INSTANCE     (I2CDEV_2)

#define FLASH_CS_PIN         PC15
#define FLASH_SPI_INSTANCE   SPI2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN   PC14
#define MAX7456_SPI_INSTANCE SPI4

#define USE_ADC
#define ADC_INSTANCE         ADC1
#define ADC1_DMA_OPT         12
#define VBAT_ADC_PIN         PA2
#define CURRENT_METER_ADC_PIN PA3
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define DEFAULT_VOLTAGE_METER_SCALE  110
#define DEFAULT_CURRENT_METER_SCALE  307

#define PINIO1_PIN           PC13 // VTX 10V
#define PINIO1_BOX           40
#define PINIO1_CONFIG        129

#define DEFAULT_RX_FEATURE   FEATURE_RX_SERIAL
#define SERIALRX_UART        SERIAL_PORT_USART1

#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB1 , 2,  0) /* led strip */ \
    TIMER_PIN_MAP( 1, PA10, 1,  1) /* motor 1 */ \
    TIMER_PIN_MAP( 2, PA9 , 1,  2) /* motor 2 */ \
    TIMER_PIN_MAP( 3, PA1 , 2,  3) /* motor 3 */ \
    TIMER_PIN_MAP( 4, PA0 , 2,  4) /* motor 4 */

#define MOTOR1_PIN           PA10
#define MOTOR2_PIN           PA9
#define MOTOR3_PIN           PA1
#define MOTOR4_PIN           PA0
