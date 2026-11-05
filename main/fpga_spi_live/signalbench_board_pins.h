#pragma once

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "sdkconfig.h"

// One SPI host shared by the FPGA and the write-only TFT device.
#define SB_FPGA_SPI_HOST           SPI2_HOST

#define SB_PIN_I2C_SCL             GPIO_NUM_0
#define SB_PIN_I2C_SDA             GPIO_NUM_1
#define SB_PIN_BQ27411_PROG        GPIO_NUM_2
#define SB_PIN_LCD_CS              GPIO_NUM_3
#define SB_PIN_LCD_DC              GPIO_NUM_4
#define SB_PIN_LCD_RST             GPIO_NUM_5
#define SB_PIN_BOOT_BUTTON         GPIO_NUM_9
#define SB_PIN_LCD_BL              GPIO_NUM_12
#define SB_PIN_PB_INT              GPIO_NUM_13
#define SB_PIN_PWR_KILL            GPIO_NUM_14
#define SB_PIN_UART0_RX            GPIO_NUM_23
#define SB_PIN_UART0_TX            GPIO_NUM_24

#if CONFIG_SIGNALBENCH_FPGA_SPI_PIN_PROFILE_DEVKIT
#define SB_PIN_FPGA_SPI_SCK        GPIO_NUM_10
#define SB_PIN_FPGA_SPI_MOSI       GPIO_NUM_12
#define SB_PIN_FPGA_SPI_MISO       GPIO_NUM_11
#define SB_PIN_FPGA_SPI_CSN        GPIO_NUM_22
#elif CONFIG_SIGNALBENCH_FPGA_SPI_PIN_PROFILE_CUSTOM
#define SB_PIN_FPGA_SPI_SCK        ((gpio_num_t)CONFIG_SIGNALBENCH_FPGA_SPI_SCK_GPIO)
#define SB_PIN_FPGA_SPI_MOSI       ((gpio_num_t)CONFIG_SIGNALBENCH_FPGA_SPI_MOSI_GPIO)
#define SB_PIN_FPGA_SPI_MISO       ((gpio_num_t)CONFIG_SIGNALBENCH_FPGA_SPI_MISO_GPIO)
#define SB_PIN_FPGA_SPI_CSN        ((gpio_num_t)CONFIG_SIGNALBENCH_FPGA_SPI_CSN_GPIO)
#else
// SignalBench PCB since 2026-10-11 (notes/MCU_PINOUT_ESP32-H2-MINI-1-H4S.md):
// MOSI runs on GPIO22 (old FPGA_IRQn net -> FPGA pin 48); CS on GPIO27 (USB D+,
// pad reclaimed). GPIO26 (USB D-, old MOSI net -> FPGA pin 18) is unused.
#define SB_PIN_FPGA_SPI_SCK        GPIO_NUM_10
#define SB_PIN_FPGA_SPI_MOSI       GPIO_NUM_22
#define SB_PIN_FPGA_SPI_MISO       GPIO_NUM_11
#define SB_PIN_FPGA_SPI_CSN        GPIO_NUM_27
#define SB_PIN_UNUSED_LINK         GPIO_NUM_26
#endif
