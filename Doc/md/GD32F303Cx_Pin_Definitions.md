# GD32F303Cx LQFP48/QFN48 Pin Definitions

| Pin Name | Pins | Pin Type | I/O Level | Functions Description |
|----------|------|----------|-----------|-----------------------|
| VBAT | 1 | P | - | Default: VBAT |
| PC13-TAMPER-RTC | 2 | I/O | - | Default: PC13 Alternate: TAMPER-RTC |
| PC14-OSC32IN | 3 | I/O | - | Default: PC14 Alternate: OSC32IN |
| PC15-OSC32OUT | 4 | I/O | - | Default: PC15 Alternate: OSC32OUT |
| OSCIN | 5 | I | - | Default: OSCIN Remap: PD0(4) |
| OSCOUT | 6 | O | - | Default: OSCOUT Remap: PD1(4) |
| NRST | 7 | I/O | - | Default: NRST |
| VSSA | 8 | P | - | Default: VSSA |
| VDDA | 9 | P | - | Default: VDDA |
| PA0-WKUP | 10 | I/O | - | Default: PA0 Alternate: WKUP, USART1_CTS, ADC012_IN0, TIMER1_CH0, TIMER1_ETI, TIMER4_CH0 |
| PA1 | 11 | I/O | - | Default: PA1 Alternate: USART1_RTS, ADC012_IN1, TIMER1_CH1, TIMER4_CH1 |
| PA2 | 12 | I/O | - | Default: PA2 Alternate: USART1_TX, ADC012_IN2, TIMER1_CH2, TIMER4_CH2, TIMER8_CH0(3), SPI0_IO2 |
| PA3 | 13 | I/O | - | Default: PA3 Alternate: USART1_RX, ADC012_IN3, TIMER1_CH3, TIMER4_CH3, TIMER8_CH1(3), SPI0_IO3 |
| PA4 | 14 | I/O | - | Default: PA4 Alternate: SPI0_NSS, USART1_CK, ADC01_IN4, DAC0_OUT0 Remap:SPI2_NSS, I2S2_WS |
| PA5 | 15 | I/O | - | Default: PA5 Alternate: SPI0_SCK, ADC01_IN5, DAC0_OUT1 |
| PA6 | 16 | I/O | - | Default: PA6 Alternate: SPI0_MISO, ADC01_IN6, TIMER2_CH0, TIMER12_CH0(3) Remap: TIMER0_BRKIN |
| PA7 | 17 | I/O | - | Default: PA7 Alternate: SPI0_MOSI, ADC01_IN7, TIMER2_CH1, TIMER13_CH0(3) Remap: TIMER0_CH0_ON |
| PB0 | 18 | I/O | - | Default: PB0 Alternate: ADC01_IN8, TIMER2_CH2 Remap: TIMER0_CH1_ON |
| PB1 | 19 | I/O | - | Default: PB1 Alternate: ADC01_IN9, TIMER2_CH3 Remap: TIMER0_CH2_ON |
| PB2 | 20 | I/O | 5VT | Default: PB2, BOOT1 |
| PB10 | 21 | I/O | 5VT | Default: PB10 Alternate: I2C1_SCL, USART2_TX Remap: TIMER1_CH2 |
| PB11 | 22 | I/O | 5VT | Default: PB11 Alternate: I2C1_SDA, USART2_RX Remap: TIMER1_CH3 |
| VSS_1 | 23 | P | - | Default: VSS_1 |
| VDD_1 | 24 | P | - | Default: VDD_1 |
| PB12 | 25 | I/O | 5VT | Default: PB12 Alternate: SPI1_NSS, I2C1_SMBA, USART2_CK, TIMER0_BRKIN, I2S1_WS |
| PB13 | 26 | I/O | 5VT | Default: PB13 Alternate: SPI1_SCK, USART2_CTS, TIMER0_CH0_ON, I2S1_CK |
| PB14 | 27 | I/O | 5VT | Default: PB14 Alternate: SPI1_MISO, USART2_RTS, TIMER0_CH1_ON, TIMER11_CH0(3) |
| PB15 | 28 | I/O | 5VT | Default: PB15 Alternate: SPI1_MOSI, TIMER0_CH2_ON, I2S1_SD, TIMER11_CH1(3) |
| PA8 | 29 | I/O | 5VT | Default: PA8 Alternate: USART0_CK, TIMER0_CH0, CK_OUT0, CTC_SYNC |
| PA9 | 30 | I/O | 5VT | Default: PA9 Alternate: USART0_TX, TIMER0_CH1 |
| PA10 | 31 | I/O | 5VT | Default: PA10 Alternate: USART0_RX, TIMER0_CH2 |
| PA11 | 32 | I/O | 5VT | Default: PA11 Alternate: USART0_CTS, CAN0_RX, USBDM, TIMER0_CH3 |
| PA12 | 33 | I/O | 5VT | USBDP Default: PA12 Alternate: USART0_RTS, CAN0_TX, TIMER0_ETI, |
| PA13 | 34 | I/O | 5VT | Default: JTMS, SWDIO Remap: PA13 |
| VSS_2 | 35 | P | - | Default: VSS_2 |
| VDD_2 | 36 | P | - | Default: VDD_2 |
| PA14 | 37 | I/O | 5VT | Default: JTCK, SWCLK Remap: PA14 |
| PA15 | 38 | I/O | 5VT | Default: JTDI Alternate: SPI2_NSS, I2S2_WS Remap: TIMER1_CH0, TIMER1_ETI, PA15, SPI0_NSS |
| PB3 | 39 | I/O | 5VT | Default: JTDO Alternate:SPI2_SCK, I2S2_CK Remap: PB3, TRACESWO, TIMER1_CH1, SPI0_SCK |
| PB4 | 40 | I/O | 5VT | Default: NJTRST Alternate: SPI2_MISO Remap: TIMER2_CH0, PB4, SPI0_MISO |
| PB5 | 41 | I/O | - | Default: PB5 Alternate: I2C0_SMBA, SPI2_MOSI, I2S2_SD Remap: TIMER2_CH1, SPI0_MOSI |
| PB6 | 42 | I/O | 5VT | Default: PB6 Alternate: I2C0_SCL, TIMER3_CH0 Remap: USART0_TX, SPI0_IO2 |
| PB7 | 43 | I/O | 5VT | Default: PB7 Alternate: I2C0_SDA , TIMER3_CH1 Remap: USART0_RX, SPI0_IO3 |
| BOOT0 | 44 | I | - | Default: BOOT0 |
| PB8 | 45 | I/O | 5VT | Default: PB8 Alternate: TIMER3_CH2, TIMER9_CH0(3) Remap: I2C0_SCL, CAN0_RX |
| PB9 | 46 | I/O | 5VT | Default: PB9 Alternate: TIMER3_CH3, TIMER10_CH0(3) Remap: I2C0_SDA, CAN0_TX |
| VSS_3 | 47 | P | - | Default: VSS_3 |
| VDD_3 | 48 | P | - | Default: VDD_3 |
