// STM32 serial
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_SERIAL_BAUD
#include "board/armcm_boot.h" // armcm_enable_irq
#include "board/gpio.h" // gpio_out_write
#include "board/io.h" // readl
#include "board/irq.h" // irq_save
#include "board/misc.h" // timer_read_time
#include "board/serial_irq.h" // serial_rx_byte
#include "command.h" // DECL_CONSTANT_STR
#include "internal.h" // enable_pclock
#include "sched.h" // DECL_INIT

// Select the configured serial port
#if CONFIG_STM32_SERIAL_USART1
  DECL_CONSTANT_STR("RESERVE_PINS_serial", "PA10,PA9");
  #define GPIO_Rx GPIO('A', 10)
  #define GPIO_Tx GPIO('A', 9)
  #define GPIO_AF_MODE 7
  #define USARTx USART1
  #define USARTx_IRQn USART1_IRQn
#elif CONFIG_STM32_SERIAL_USART1_ALT_PB7_PB6
  DECL_CONSTANT_STR("RESERVE_PINS_serial", "PB7,PB6");
  #define GPIO_Rx GPIO('B', 7)
  #define GPIO_Tx GPIO('B', 6)
  #define GPIO_AF_MODE 7
  #define USARTx USART1
  #define USARTx_IRQn USART1_IRQn
#elif CONFIG_STM32_SERIAL_USART2
  DECL_CONSTANT_STR("RESERVE_PINS_serial", "PA3,PA2");
  #define GPIO_Rx GPIO('A', 3)
  #define GPIO_Tx GPIO('A', 2)
  #define GPIO_AF_MODE 7
  #define USARTx USART2
  #define USARTx_IRQn USART2_IRQn
#elif CONFIG_STM32_SERIAL_USART2_ALT_PD6_PD5
  DECL_CONSTANT_STR("RESERVE_PINS_serial", "PD6,PD5");
  #define GPIO_Rx GPIO('D', 6)
  #define GPIO_Tx GPIO('D', 5)
  #define GPIO_AF_MODE 7
  #define USARTx USART2
  #define USARTx_IRQn USART2_IRQn
#elif CONFIG_STM32_SERIAL_USART3
  DECL_CONSTANT_STR("RESERVE_PINS_serial", "PB11,PB10");
  #define GPIO_Rx GPIO('B', 11)
  #define GPIO_Tx GPIO('B', 10)
  #define GPIO_AF_MODE 7
  #define USARTx USART3
  #define USARTx_IRQn USART3_IRQn
#elif CONFIG_STM32_SERIAL_USART3_ALT_PD9_PD8
  DECL_CONSTANT_STR("RESERVE_PINS_serial", "PD9,PD8");
  #define GPIO_Rx GPIO('D', 9)
  #define GPIO_Tx GPIO('D', 8)
  #define GPIO_AF_MODE 7
  #define USARTx USART3
  #define USARTx_IRQn USART3_IRQn
#elif CONFIG_STM32_SERIAL_USART6
  DECL_CONSTANT_STR("RESERVE_PINS_serial", "PA12,PA11");
  #define GPIO_Rx GPIO('A', 12)
  #define GPIO_Tx GPIO('A', 11)
  #define GPIO_AF_MODE 8
  #define USARTx USART6
  #define USARTx_IRQn USART6_IRQn
#elif CONFIG_STM32_SERIAL_USART6_ALT_PC7_PC6
  DECL_CONSTANT_STR("RESERVE_PINS_serial", "PC7,PC6");
  #define GPIO_Rx GPIO('C', 7)
  #define GPIO_Tx GPIO('C', 6)
  #define GPIO_AF_MODE 8
  #define USARTx USART6
  #define USARTx_IRQn USART6_IRQn
#endif

#define CR1_FLAGS (USART_CR1_UE | USART_CR1_RE | USART_CR1_TE   \
                   | USART_CR1_RXNEIE)

#if CONFIG_STM32_SERIAL_RS485
  DECL_CONSTANT_STR("RESERVE_PINS_serial_de", CONFIG_STM32_SERIAL_RS485_DE_PIN);
  // Parse "PA12" style pin names; the compiler folds this to a constant
  #define DE_STR CONFIG_STM32_SERIAL_RS485_DE_PIN
  #define GPIO_DE GPIO(DE_STR[1], DE_STR[3]                              \
                       ? (DE_STR[2] - '0') * 10 + DE_STR[3] - '0'        \
                       : DE_STR[2] - '0')
  // Once the buffer drains, wait for the last stop bit before releasing DE
  #define CR1_TX_DONE (CR1_FLAGS | USART_CR1_TCIE)
  static struct gpio_out de_pin;
  // Responder turnaround: after the last received byte, stay off the bus
  // until the host has had time to release its own driver.
  static uint32_t last_rx_time;
  static uint8_t de_active;
#else
  #define CR1_TX_DONE CR1_FLAGS
#endif

void
USARTx_IRQHandler(void)
{
    uint32_t sr = USARTx->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        // The ORE flag is automatically cleared by reading SR, followed
        // by reading DR.
#if CONFIG_STM32_SERIAL_RS485
        last_rx_time = timer_read_time();
#endif
        serial_rx_byte(USARTx->DR);
    }
    uint32_t cr1 = USARTx->CR1;
    if (sr & USART_SR_TXE && cr1 & USART_CR1_TXEIE) {
        uint8_t data;
        int ret = serial_get_tx_byte(&data);
        if (ret)
            USARTx->CR1 = cr1 = CR1_TX_DONE;
        else
            USARTx->DR = data;
    }
#if CONFIG_STM32_SERIAL_RS485
    // TC is cleared by the SR read + DR write above, so a set TC here
    // means the shift register really is empty.
    if (sr & USART_SR_TC && cr1 & USART_CR1_TCIE) {
        USARTx->CR1 = CR1_FLAGS;
        gpio_out_write(de_pin, 0);
        de_active = 0;
    }
#endif
}

void
serial_enable_tx_irq(void)
{
#if CONFIG_STM32_SERIAL_RS485
    if (!readb(&de_active)) {
        // Wait out the turnaround time (irqs enabled; restarts while the
        // host is still sending)
        uint32_t gap = timer_from_us(CONFIG_STM32_SERIAL_RS485_TURNAROUND_US);
        while (timer_read_time() - readl(&last_rx_time) < gap)
            ;
    }
    // Raise DE and cancel any pending TC release together, so the IRQ
    // can't drop DE between the two.
    irqstatus_t flag = irq_save();
    de_active = 1;
    gpio_out_write(de_pin, 1);
    USARTx->CR1 = CR1_FLAGS | USART_CR1_TXEIE;
    irq_restore(flag);
#else
    USARTx->CR1 = CR1_FLAGS | USART_CR1_TXEIE;
#endif
}

void
serial_init(void)
{
#if CONFIG_STM32_SERIAL_RS485
    de_pin = gpio_out_setup(GPIO_DE, 0);
#endif
    enable_pclock((uint32_t)USARTx);

    uint32_t pclk = get_pclock_frequency((uint32_t)USARTx);
    uint32_t div = DIV_ROUND_CLOSEST(pclk, CONFIG_SERIAL_BAUD);
    USARTx->BRR = (((div / 16) << USART_BRR_DIV_Mantissa_Pos)
                   | ((div % 16) << USART_BRR_DIV_Fraction_Pos));
    USARTx->CR1 = CR1_FLAGS;
    armcm_enable_irq(USARTx_IRQHandler, USARTx_IRQn, 0);

    gpio_peripheral(GPIO_Rx, GPIO_FUNCTION(GPIO_AF_MODE), 1);
    gpio_peripheral(GPIO_Tx, GPIO_FUNCTION(GPIO_AF_MODE), 0);
}
DECL_INIT(serial_init);
