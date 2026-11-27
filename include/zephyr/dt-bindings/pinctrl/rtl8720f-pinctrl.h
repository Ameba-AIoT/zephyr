/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_RTL8720F_PINCTRL_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_RTL8720F_PINCTRL_H_

/* PINMUX Function definitions, see PINMUX_FUNCTION_* in ameba_pinmux.h */
#define AMEBA_GPIO           0
#define AMEBA_LOG_UART       1
#define AMEBA_SPIC0_FLASH    2
#define AMEBA_SPIC1_FLASH    3
#define AMEBA_SPIC1_PSRAM    4
#define AMEBA_ADC            5
#define AMEBA_SPI0           6
#define AMEBA_SPI1           7
#define AMEBA_SWD            8
#define AMEBA_SDIO_DEVICE    9
#define AMEBA_SIC            10
#define AMEBA_DEBUG          11
#define AMEBA_I2S0_BCLK      32
#define AMEBA_I2S0_MCLK      33
#define AMEBA_I2S0_WS        34
#define AMEBA_I2S0_DIN       35
#define AMEBA_I2S0_DOUT      36
#define AMEBA_SPI0_CLK       37
#define AMEBA_SPI0_MISO      38
#define AMEBA_SPI0_MOSI      39
#define AMEBA_SPI0_CS        40
#define AMEBA_SPI1_CLK       41
#define AMEBA_SPI1_MISO      42
#define AMEBA_SPI1_MOSI      43
#define AMEBA_SPI1_CS        44
#define AMEBA_TIM4_PWM0      45
#define AMEBA_TIM4_PWM1      46
#define AMEBA_TIM4_PWM2      47
#define AMEBA_TIM4_PWM3      48
#define AMEBA_TIM5_PWM0      49
#define AMEBA_TIM5_PWM1      50
#define AMEBA_TIM5_PWM2      51
#define AMEBA_TIM5_PWM3      52
#define AMEBA_TIM5_PWM4      53
#define AMEBA_TIM5_PWM5      54
#define AMEBA_PWM_TIM4_TRIG  55
#define AMEBA_PWM_TIM5_TRIG  56
#define AMEBA_PWM_TIM6_TRIG  57
#define AMEBA_PWM_TIM5_BRAKE 58
#define AMEBA_I2C0_SCL       59
#define AMEBA_I2C0_SDA       60
#define AMEBA_I2C1_SCL       61
#define AMEBA_I2C1_SDA       62
#define AMEBA_SWD_CLK        63
#define AMEBA_SWD_DAT        64
#define AMEBA_UART0_TXD      65
#define AMEBA_UART0_RXD      66
#define AMEBA_UART0_CTS      67
#define AMEBA_UART0_RTS      68
#define AMEBA_UART1_TXD      69
#define AMEBA_UART1_RXD      70
#define AMEBA_UART1_CTS      71
#define AMEBA_UART1_RTS      72
#define AMEBA_UART2_TXD      73
#define AMEBA_UART2_RXD      74
#define AMEBA_IR_TX          75
#define AMEBA_IR_RX          76
#define AMEBA_ANT_SEL_P      77
#define AMEBA_ANT_SEL_N      78
#define AMEBA_GNT_WL         79
#define AMEBA_GNT_BT         80
#define AMEBA_BT_CLK_REQ     81
#define AMEBA_WLAN_ACT       82
#define AMEBA_BT_ACT         83
#define AMEBA_BT_STE         84
#define AMEBA_BT_CK          85
#define AMEBA_ZB_REQ         86
#define AMEBA_ZB_GRANT       87
#define AMEBA_ZB_PRI         88

/* Define pins number: bit[14:13] port, bit[12:8] pin, bit[7:0] function ID */
#define AMEBA_PORT_PIN(port, line)       ((((port) - 'A') << 5) + (line))
#define AMEBA_PINMUX(port, line, funcid) (((AMEBA_PORT_PIN(port, line)) << 8) | (funcid))

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_RTL8720F_PINCTRL_H_ */
