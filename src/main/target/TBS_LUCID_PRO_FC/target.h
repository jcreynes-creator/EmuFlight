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

// From the Betaflight unified target TEBS/TBS_LUCID_PRO_FC (betaflight/config, configs/TEBS/TBS_LUCID_PRO_FC/config.h)

#pragma once

#define BOARD_NAME        TBS_LUCID_PRO_FC
#define MANUFACTURER_ID   TEBS
#define TARGET_MANUFACTURER_IDENTIFIER "TEBS"
#define USBD_PRODUCT_STRING "TBS_LUCID_PRO_FC"

#define FC_TARGET_MCU     AT32F435M

#define USE_TARGET_CONFIG // board alignment, see config.c

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_BARO
// #define USE_BARO_BMP388 // BMP388 is not supported in EmuFlight
#define USE_FLASH
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_MAX7456
#define USE_OSD
#define USE_VCP

#define USE_LED
#define LED0_PIN             PC14
#define LED1_PIN             PC15
#define LED_STRIP_PIN        PA8
#define USE_BEEPER
#define BEEPER_PIN           PC13
#define BEEPER_INVERTED
#define CAMERA_CONTROL_PIN   PC5

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN         PA5
#define SPI1_SDI_PIN         PA6
#define SPI1_SDO_PIN         PA7
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN         PB13
#define SPI2_SDI_PIN         PB14
#define SPI2_SDO_PIN         PB15
#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN         PC10
#define SPI3_SDI_PIN         PC11
#define SPI3_SDO_PIN         PC12
#define SPI3_TX_DMA_OPT      5

#define USE_SPI_GYRO
#define USE_EXTI // notice - REQUIRED when USE_GYRO_EXTI
#define USE_GYRO_EXTI
#define USE_MPU_DATA_READY_SIGNAL

#define GYRO_1_CS_PIN        PA4
#define GYRO_1_EXTI_PIN      PC4
#define GYRO_1_SPI_BUS       SPIDEV_1
#define MPU_INT_EXTI         PC4
#define MPU6000_CS_PIN       PA4
#define MPU6000_SPI_BUS      SPIDEV_1

#define USE_UART1
#define UART1_TX_PIN         PA9
#define UART1_RX_PIN         PA10
#define USE_UART2
#define UART2_TX_PIN         NONE
#define UART2_RX_PIN         PB0
#define USE_UART3
#define UART3_TX_PIN         PB11
#define UART3_RX_PIN         PB10
#define USE_UART4
#define UART4_TX_PIN         PH3
#define UART4_RX_PIN         PH2
#define USE_UART5
#define UART5_TX_PIN         PB9
#define UART5_RX_PIN         PD2
#define USE_UART7
#define UART7_TX_PIN         PB4
#define UART7_RX_PIN         PB3
#define USE_UART8
#define UART8_TX_PIN         PC2
#define UART8_RX_PIN         PC3
#define SERIAL_PORT_COUNT    8 // VCP + 7 UARTs

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE           (I2CDEV_1)
#define I2C1_SCL_PIN         PB6
#define I2C1_SDA_PIN         PC7
#define BARO_I2C_INSTANCE    (I2CDEV_1)
#define MAG_I2C_INSTANCE     (I2CDEV_1)

#define FLASH_CS_PIN         PA15
#define FLASH_SPI_INSTANCE   SPI3
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN   PB12
#define MAX7456_SPI_INSTANCE SPI2

#define USE_ADC
#define ADC_INSTANCE         ADC1
#define ADC1_DMA_OPT         0
#define VBAT_ADC_PIN         PC0
#define CURRENT_METER_ADC_PIN PC1
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define DEFAULT_RX_FEATURE   FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER    SERIALRX_CRSF
#define SERIALRX_UART        SERIAL_PORT_UART5

#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PC6 , 1,  9) /* motor 1 */ \
    TIMER_PIN_MAP( 1, PB5 , 1, 10) /* motor 2 */ \
    TIMER_PIN_MAP( 2, PC8 , 1, 11) /* motor 3 */ \
    TIMER_PIN_MAP( 3, PC9 , 1, 12) /* motor 4 */ \
    TIMER_PIN_MAP( 4, PA0 , 1, -1) /* motor 5 */ \
    TIMER_PIN_MAP( 5, PA1 , 1, -1) /* motor 6 */ \
    TIMER_PIN_MAP( 6, PA2 , 1, -1) /* motor 7 */ \
    TIMER_PIN_MAP( 7, PA3 , 1, -1) /* motor 8 */ \
    TIMER_PIN_MAP( 8, PA8 , 1,  8) /* led strip */ \
    TIMER_PIN_MAP( 9, PB7 , 1, -1) /* servo 1 */ \
    TIMER_PIN_MAP(10, PB8 , 2, -1) /* servo 2 */ \
    TIMER_PIN_MAP(11, PC5 , 1, -1) /* camera control */

#define MOTOR1_PIN           PC6
#define MOTOR2_PIN           PB5
#define MOTOR3_PIN           PC8
#define MOTOR4_PIN           PC9
#define MOTOR5_PIN           PA0
#define MOTOR6_PIN           PA1
#define MOTOR7_PIN           PA2
#define MOTOR8_PIN           PA3
#define SERVO1_PIN           PB7
#define SERVO2_PIN           PB8
