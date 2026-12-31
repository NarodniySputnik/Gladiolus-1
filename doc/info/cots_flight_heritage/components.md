# COTS Heritage Database — полный текстовый каталог компонентов с лётной историей

**Источник:** MHz Labs COTS Heritage Database — <https://db.mhzlabs.com/components/search> · **дата выгрузки:** 23.12.2026 · **записей:** 794 (все компоненты базы с `flight_heritage=true`)

Каталог содержит 21 категорию: микроконтроллеры, ПЛИС, память, интерфейсные ИС, РЧ-трансиверы и усилители, ГНСС-приёмники, ИМУ, камера, датчик Солнца, термодатчики, DC-DC-преобразователи, стабилизаторы, управление питанием, батареи, солнечная панель, драйверы двигателей, конструктив, дискретные полупроводники, разъёмы и пассивные компоненты.

**Как читать таблицы:**

- **Component** — название / партномер; ссылка ведёт на карточку компонента в веб-базе (`?part=<id>`).
- **Manufacturer** — производитель; **Subcategory** — подкатегория; **TRL** — уровень готовности по оценке базы.
- **Missions (year)** — миссии и годы; для коротких исходов (например, `success`) исход добавлен в скобки, полные описания исходов — в CSV и JSON.
- **Specs** — компактная выжимка из `key_specs`: электрические/механические параметры, если они заполнены в базе, иначе значение из BOM (`bom_description`). Полный набор параметров — в CSV и JSON.
- **Src** — число первоисточников (полётные BOM, статьи, даташиты); их список — в CSV (`source_urls`) и JSON (`source_papers`).

**Важно:** heritage здесь означает, что компонент входит в полётную BOM спутника, который был запущен. Это не квалификация и не заменяет анализ радиационной стойкости (TID/SEE/SEL) и деритинг. Полное описание полей, форматов и ограничений — в [README.md](README.md).

## Состав каталога

| Категория | Записей |
|---|---:|
| Microcontroller | 20 |
| FPGA | 2 |
| Memory | 6 |
| Interface/Logic IC | 56 |
| RF Transceiver | 12 |
| RF Amplifier | 11 |
| GPS/GNSS | 7 |
| IMU | 9 |
| Camera | 1 |
| Sun Sensor | 1 |
| Thermal | 5 |
| DC-DC Converter | 19 |
| Voltage Regulator | 12 |
| Power Management | 34 |
| Battery | 5 |
| Solar Panel | 1 |
| Motor Driver | 5 |
| Structure | 5 |
| Discrete Semiconductor | 54 |
| Connector | 76 |
| Passive Component | 453 |
| **Итого** | **794** |

---

## Microcontroller (20)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [STM32F050G6U6](https://db.mhzlabs.com/components/search?part=384) | STMicroelectronics | 32-bit MCU | 9 | UPSat (2017, success) | 32-bit ARM Cortex-M0 MCU, UFQFPN-28 | 2 |
| [STM32F405RGT6](https://db.mhzlabs.com/components/search?part=377) | STMicroelectronics | 32-bit MCU | 9 | UPSat (2017, success) | 32-bit ARM Cortex-M4 MCU, LQFP-64 | 3 |
| [STM32F407VG](https://db.mhzlabs.com/components/search?part=391) | STMicroelectronics | 32-bit MCU | 9 | UPSat (2017, success) | 32-bit ARM Cortex-M4 MCU, TQFP-100 | 2 |
| [Arduino Nano (ATmega328P)](https://db.mhzlabs.com/components/search?part=20) | Arduino / Microchip | 8-bit AVR microcontroller board | 9 | SBUDNIC (2022, success) | clock_mhz=16; flash_kb=32; ram_kb=2; voltage_v=5.0; power_w=0.025 | 1 |
| [PIC16F1787-E/MV](https://db.mhzlabs.com/components/search?part=344) | Microchip | 8-bit MCU | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | 8-bit MCU, 40-pin UQFN | 2 |
| [PIC18F67J94-I/MR](https://db.mhzlabs.com/components/search?part=447) | Microchip | 8-bit MCU | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | 8-bit MCU, 64-QFN | 5 |
| [ATMEGA328P-AUR](https://db.mhzlabs.com/components/search?part=287) | Microchip / Atmel | 8-bit MCU | 9 | Quetzal-1 (2020, success) | 8-bit MCU, 32KB flash, 32-TQFP | 3 |
| [Microchip ATSAMD21G18](https://db.mhzlabs.com/components/search?part=12) | Microchip Technology | ARM Cortex-M0+ MCU | 8 | ArduSat (2013, success) | flash_kb=256; ram_kb=32; power_w=0.013; voltage_v=3.3; clock_mhz=48 | 1 |
| [STM32F4 series](https://db.mhzlabs.com/components/search?part=18) | STMicroelectronics | ARM Cortex-M4 MCU | 9 | UPSat (QB50) (2017, success) | clock_mhz=168; flash_kb=1024; ram_kb=192; voltage_v=3.3; power_w=0.025 | 1 |
| [STM32H7 series](https://db.mhzlabs.com/components/search?part=19) | STMicroelectronics | ARM Cortex-M7 MCU | 9 | NanoAvionics M6P constellation (2021, success) | clock_mhz=480; flash_kb=2048; ram_kb=1024; voltage_v=3.3; power_w=0.06 | 1 |
| [AT91M55800A](https://db.mhzlabs.com/components/search?part=29) | Atmel (Microchip) | ARM7TDMI-based OBC MCU | 9 | SwissCube (2009, success) | voltage_v=3.3 | 1 |
| [STM32F091CBT6](https://db.mhzlabs.com/components/search?part=704) | STMicroelectronics | Microcontroller | 9 | OreSat0 (Astra LV0009) (2022, success) | ARM® Cortex®-M0 STM32F0 Microcontroller IC 32-Bit 48MHz 128KB (128K x 8) FLASH 48-LQFP (7x7) | 3 |
| [STM32L476RGT6](https://db.mhzlabs.com/components/search?part=641) | STMicroelectronics | Microcontroller | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | STM32L476RGTx | 6 |
| [MSP430F6659IPZ](https://db.mhzlabs.com/components/search?part=883) | Texas Instruments | Microcontroller | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 16-bit Microcontrollers - MCU Mixed Signal MCU | 3 |
| [MSP430F6659IPZR](https://db.mhzlabs.com/components/search?part=884) | Texas Instruments | Microcontroller | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 16-bit Microcontrollers - MCU Mixed Signal MCU | 3 |
| [MSP430FR5994IPMR](https://db.mhzlabs.com/components/search?part=946) | Texas Instruments | Microcontroller | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | MSP430FR5994IPM | 3 |
| [OSD3358-512M-BSM](https://db.mhzlabs.com/components/search?part=788) | Octavo Systems | Processor/SIP | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [Raspberry Pi CM4](https://db.mhzlabs.com/components/search?part=2) | Raspberry Pi Ltd | System-on-Module | 8 | WREN (2023, success) | mass_g=17; power_w=2.5; voltage_v=5.0; ram_mb=4096 | 1 |
| [Raspberry Pi Zero W](https://db.mhzlabs.com/components/search?part=21) | Raspberry Pi Ltd | System-on-Module | 9 | GASPACS (2022, success) | clock_mhz=1000; ram_mb=512; voltage_v=5.0; power_w=0.7; mass_g=9 | 1 |
| [MSP430F1611](https://db.mhzlabs.com/components/search?part=28) | Texas Instruments | Ultra-low-power 16-bit MCU | 9 | SwissCube (2009, success) | flash_kb=48; ram_kb=10; voltage_v=3.3; power_w=0.001 | 1 |

## FPGA (2)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [Xilinx Artix-7 XC7A35T](https://db.mhzlabs.com/components/search?part=3) | AMD (Xilinx) | Low-power SRAM FPGA | 9 | GOMX-4 (2018, success) | luts=33280; power_w=0.3; voltage_v=1.0; package=FTG256 | 1 |
| [Alinx ZYNQ-7000 SOM XC7Z020](https://db.mhzlabs.com/components/search?part=469) | Alinx | Zynq SoC Module | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Alinx system-on-module carrying a Xilinx Zynq-7000 XC7Z020 SoC (dual-core ARM Cortex-A9 + FPGA fabric), used as the onboard FPGA processing module | 4 |

## Memory (6)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [SDINBDG4-8G](https://db.mhzlabs.com/components/search?part=553) | SanDisk | eMMC | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | SanDisk 8 GB embedded MMC (eMMC) flash memory module, BGA-153 | 4 |
| [SFEM064GB2ED1TO-A-6F-111-STD](https://db.mhzlabs.com/components/search?part=810) | Swissbit | eMMC Flash | 9 | OreSat0.5 (Transporter-11) (2024) | SFEM016GB1EA1TO-I-GE-121-STD | 5 |
| [FM24CL64B-G](https://db.mhzlabs.com/components/search?part=767) | Cypress Semiconductor Corp | FRAM | 9 | OreSat0.5 (Transporter-11) (2024) | FM24CL64B-GTR | 5 |
| [MR25H40MDF](https://db.mhzlabs.com/components/search?part=997) | Everspin Technologies | MRAM | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [IS25LP128-JBLE](https://db.mhzlabs.com/components/search?part=375) | ISSI (Integrated Silicon Solution) | NOR Flash | 9 | UPSat (2017, success) | 128 Mbit SPI NOR flash memory, SOIC-8 | 2 |
| [MT25QL01GBBB8ESF-0SIT](https://db.mhzlabs.com/components/search?part=446) | Micron | NOR Flash | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | 1Gb SPI NOR flash memory, 16-SOIC | 5 |

## Interface/Logic IC (56)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [AD7298BCPZ-RL7](https://db.mhzlabs.com/components/search?part=340) | Analog Devices | ADC | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | 8-channel 12-bit ADC with integrated temperature sensor, 20-lead LFCSP-WQ | 2 |
| [AD7689BCPZ](https://db.mhzlabs.com/components/search?part=382) | Analog Devices | ADC | 9 | UPSat (2017, success) | 16-channel, 16-bit ADC, LFCSP | 3 |
| [ADC128D818CIMTX/NOPB](https://db.mhzlabs.com/components/search?part=301) | Texas Instruments | ADC | 9 | Quetzal-1 (2020, success) | 12-bit, 8-channel ADC with system monitor, 16-TSSOP | 2 |
| [ADS1115BQDGSRQ1](https://db.mhzlabs.com/components/search?part=905) | Texas Instruments | ADC | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | ADS1115-Q1 | 3 |
| [SN74CB3Q3305PWR](https://db.mhzlabs.com/components/search?part=349) | Texas Instruments | Analog Bus Switch | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Dual SPDT analog bus switch, 8-TSSOP | 2 |
| [SN74CB3Q3257DBQR](https://db.mhzlabs.com/components/search?part=449) | Texas Instruments | Analog Switch | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Quad SPDT analog bus switch, 16-SSOP | 5 |
| [TS3A27518EPW](https://db.mhzlabs.com/components/search?part=564) | Texas Instruments | Analog Switch | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Texas Instruments dual 4:1 (8:1) analog multiplexer/switch, TSSOP-24 | 4 |
| [TS5A21366DCUR](https://db.mhzlabs.com/components/search?part=699) | Texas Instruments | Analog Switch | 9 | OreSat0 (Astra LV0009) (2022, success) | 2 Circuit IC Switch 1:1 1Ohm 8-VSSOP | 3 |
| [TS5A23157DGST](https://db.mhzlabs.com/components/search?part=565) | Texas Instruments | Analog Switch | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Texas Instruments dual SPDT analog switch, VSSOP-10 | 5 |
| [SMT-0440-S-R](https://db.mhzlabs.com/components/search?part=816) | PUI Audio, Inc. | Buzzer | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [F2972NEGK](https://db.mhzlabs.com/components/search?part=522) | Renesas / IDT | Clock Generator/Buffer | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Renesas/IDT (Integrated Device Technology) low-jitter clock/PLL buffer IC | 6 |
| [MAX941EUA+](https://db.mhzlabs.com/components/search?part=786) | Maximum Integrated | Comparator | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [TLV1704AMPWPSEP](https://db.mhzlabs.com/components/search?part=826) | Texas Instruments | Comparator | 9 | OreSat0.5 (Transporter-11) (2024) | TLV1704-SEP | 5 |
| [TLV7041DBVR](https://db.mhzlabs.com/components/search?part=828) | Texas Instruments | Comparator | 9 | OreSat0.5 (Transporter-11) (2024) | TLV7041DBV | 5 |
| [INA226AIDGSR](https://db.mhzlabs.com/components/search?part=1015) | Texas Instruments | Current & Power Monitor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | INA226 | 3 |
| [MAX4372TEUK+T](https://db.mhzlabs.com/components/search?part=995) | Analog Devices / Maxim | Current Sense Amplifier | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [MAX9934TAUA+](https://db.mhzlabs.com/components/search?part=880) | Analog Devices / Maxim | Current Sense Amplifier | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Current Sense Amplifier 1 Circuit 8-uMAX | 3 |
| [MAX7310ATE+](https://db.mhzlabs.com/components/search?part=695) | Maxim Integrated | I2C I/O Expander | 9 | OreSat0 (Astra LV0009) (2022, success) | I/O Expander 8 I²C, SMBus 400kHz 16-TQFN (4x4) | 3 |
| [TCA9539QPWRQ1](https://db.mhzlabs.com/components/search?part=302) | Texas Instruments | I2C I/O Expander | 9 | Quetzal-1 (2020, success) | 16-bit I2C I/O expander, 24-TSSOP | 2 |
| [MS-156C3](https://db.mhzlabs.com/components/search?part=574) | Hirose | Interface IC | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | - | 5 |
| [MIC842LYC5-TR](https://db.mhzlabs.com/components/search?part=696) | Microchip | Interface IC | 9 | OreSat0 (Astra LV0009) (2022, success) | Comparator with Voltage Reference Push-Pull SC-70-5 | 3 |
| [BD2264G-MGTR](https://db.mhzlabs.com/components/search?part=572) | ROHM | Interface IC | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | BD226xG-M | 5 |
| [FXMA108](https://db.mhzlabs.com/components/search?part=524) | onsemi | Level Shifter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 8-bit bidirectional voltage-level translator with auto-direction sensing, WQFN-20 | 4 |
| [LSF0204QPWRQ1](https://db.mhzlabs.com/components/search?part=941) | Texas Instruments | Level Shifter | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | LSF0204 | 3 |
| [TXB0108PWR](https://db.mhzlabs.com/components/search?part=381) | Texas Instruments | Level Shifter | 9 | UPSat (2017, success) | 8-bit bidirectional voltage-level translator, TSSOP-20 | 2 |
| [SN74LVC1G125DCKR](https://db.mhzlabs.com/components/search?part=343) | Texas Instruments | Logic Buffer | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Single bus buffer / line driver with 3-state output, SC-70-5 | 2 |
| [74AUP1G08SE-7](https://db.mhzlabs.com/components/search?part=300) | Diodes Incorporated | Logic Gate | 9 | Quetzal-1 (2020, success) | Single 2-input AND logic gate, SOT-353 | 2 |
| [74AUP2G14DW-7](https://db.mhzlabs.com/components/search?part=575) | Diodes Incorporated | Logic Gate | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 74AUP2G14 | 5 |
| [74AUP1G04GW](https://db.mhzlabs.com/components/search?part=625) | Nexperia | Logic Gate | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 74AUP1G04 | 6 |
| [74LVC1G00GV-Q100H](https://db.mhzlabs.com/components/search?part=458) | Nexperia | Logic Gate | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Nexperia single 2-input AND gate, automotive-qualified, SOT-23-5 | 4 |
| [74LVC1G17GV-Q100,1](https://db.mhzlabs.com/components/search?part=459) | Nexperia | Logic Gate | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Nexperia single Schmitt-trigger buffer, automotive-qualified, SOT-23-5 | 4 |
| [SN74LVC2G34DCKR](https://db.mhzlabs.com/components/search?part=443) | Texas Instruments | Logic Gate | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Dual buffer/driver, SC-70-6 | 5 |
| [74LVC2G34GW-Q100,1](https://db.mhzlabs.com/components/search?part=735) | Nexperia USA Inc. | Logic Gate/Buffer | 9 | OreSat0.5 (Transporter-11) (2024) | 74LVC2G34 | 5 |
| [SN74AUC1G07DCKR](https://db.mhzlabs.com/components/search?part=818) | Texas Instruments | Logic Gate/Buffer | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [SN74LVC1G04QDCKRQ1](https://db.mhzlabs.com/components/search?part=820) | Texas Instruments | Logic Gate/Buffer | 9 | OreSat0.5 (Transporter-11) (2024) | SN74LVC1G04DCKR | 5 |
| [SN74LVC1G11IDCKRQ1](https://db.mhzlabs.com/components/search?part=822) | Texas Instruments | Logic Gate/Buffer | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [MCP6422-E/MS](https://db.mhzlabs.com/components/search?part=353) | Microchip | Op-Amp | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Dual op-amp, 8-lead MSOP | 2 |
| [TSV7723IST](https://db.mhzlabs.com/components/search?part=570) | ST | Op-Amp | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | TSV7723 | 5 |
| [OPA320](https://db.mhzlabs.com/components/search?part=395) | Texas Instruments | Op-Amp | 9 | UPSat (2017, success) | Precision, low-noise operational amplifier, SOT23-5 | 2 |
| [TLV341AIDBVR](https://db.mhzlabs.com/components/search?part=897) | Texas Instruments | Op-Amp | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | General Purpose Amplifier 1 Circuit Rail-to-Rail SOT-23-6 | 3 |
| [TLV8544DT](https://db.mhzlabs.com/components/search?part=959) | Texas Instruments | Op-Amp | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | - | 3 |
| [RV-3028-C7 32.768KHZ 1PPM-TA-QA](https://db.mhzlabs.com/components/search?part=808) | Micro Crystal AG | Real-Time Clock | 9 | OreSat0.5 (Transporter-11) (2024) | RV-3028-C7 | 5 |
| [RM3000-f](https://db.mhzlabs.com/components/search?part=390) | Ricoh | Real-Time Clock | 9 | UPSat (2017, success) | Real-time clock module | 2 |
| [PE014006](https://db.mhzlabs.com/components/search?part=999) | Panasonic | Relay | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [LTC5507ES6#TRPBF](https://db.mhzlabs.com/components/search?part=585) | Analog | RF Power Detector | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | LTC5507ES6PBF | 5 |
| [AD8318ACPZ-REEL7](https://db.mhzlabs.com/components/search?part=461) | Analog Devices | RF Power Detector | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 1 MHz to 8 GHz, 70 dB logarithmic RF power detector, QFN-16 | 5 |
| [LT5534ESC6#TRPBF](https://db.mhzlabs.com/components/search?part=782) | Analog Devices Inc | RF Power Detector | 9 | OreSat0.5 (Transporter-11) (2024) | LT5534 | 5 |
| [QPC1022TR7](https://db.mhzlabs.com/components/search?part=791) | Qorvo | RF Switch | 9 | OreSat0.5 (Transporter-11) (2024) | QPC1022 | 5 |
| [SKYA21003](https://db.mhzlabs.com/components/search?part=588) | Skyworks | RF Switch | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | - | 5 |
| [SKY13421-486LF](https://db.mhzlabs.com/components/search?part=554) | Skyworks Solutions | RF Switch | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Skyworks GaAs SPDT RF switch, 0.1-3 GHz, QFN-14 | 4 |
| [SI4112-D-GM](https://db.mhzlabs.com/components/search?part=812) | Silicon Labs | RF Synthesizer | 9 | OreSat0.5 (Transporter-11) (2024) | SI4112-GM | 5 |
| [ADM3202ARUZ-REEL](https://db.mhzlabs.com/components/search?part=448) | Analog Devices | Transceiver | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | RS-232 transceiver, 16-TSSOP | 5 |
| [TCAN330GDCNT](https://db.mhzlabs.com/components/search?part=703) | Texas Instruments | Transceiver | 9 | OreSat0 (Astra LV0009) (2022, success) | 1/1 Transceiver  CANbus SOT-23-8 | 3 |
| [TCAN334GDCNT](https://db.mhzlabs.com/components/search?part=560) | Texas Instruments | Transceiver | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Texas Instruments CAN transceiver, 5 Mbps, SOT-23-8 | 4 |
| [FT232RL-REEL](https://db.mhzlabs.com/components/search?part=299) | FTDI | USB-UART Bridge | 9 | Quetzal-1 (2020, success) | USB full-speed to serial UART bridge, 28-SSOP | 3 |
| [STWD100NYWY3F](https://db.mhzlabs.com/components/search?part=445) | STMicroelectronics | Watchdog Timer | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Watchdog timer IC, SOT-23-5 | 5 |

## RF Transceiver (12)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [Semtech SX1278](https://db.mhzlabs.com/components/search?part=16) | Semtech | LoRa sub-GHz transceiver | 9 | FossaSat-1 (2019, success) | frequency_mhz=433; sensitivity_dbm=-148; power_w=0.12; package=QFN-28 | 1 |
| [CC1120](https://db.mhzlabs.com/components/search?part=17) | Texas Instruments | Narrowband sub-GHz RF transceiver | 9 | UPSat (QB50) (2017, success) | frequency_mhz=437; sensitivity_dbm=-123; power_w=0.13; package=QFN-20 | 1 |
| [AT86RF215-ZUR](https://db.mhzlabs.com/components/search?part=467) | Microchip Technology / Atmel | Sub-1 GHz/2.4 GHz Transceiver | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Dual-band (sub-1 GHz + 2.4 GHz) IEEE 802.15.4 RF transceiver IC, QFN-48 | 4 |
| [AX5043-1-TA05](https://db.mhzlabs.com/components/search?part=626) | onsemi | Sub-GHz Transceiver | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | AX5043 | 6 |
| [RFM23BP](https://db.mhzlabs.com/components/search?part=1000) | HopeRF | Sub-GHz Transceiver Module | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [RF4463F30-170](https://db.mhzlabs.com/components/search?part=892) | NiceRF | Sub-GHz Transceiver Module | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RF4463F30 High Power Wireless Transceiver Module | 3 |
| [RF4463F30-433](https://db.mhzlabs.com/components/search?part=893) | NiceRF | Sub-GHz Transceiver Module | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RF4463F30 High Power Wireless Transceiver Module | 3 |
| [CC1110F32RHHR](https://db.mhzlabs.com/components/search?part=920) | Texas Instruments | Sub-GHz Transceiver SoC | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | MCU | 3 |
| [CC430F5137IRGZR](https://db.mhzlabs.com/components/search?part=978) | Texas Instruments | Sub-GHz Transceiver SoC | 9 | KickSat-2 Sprite chipsats (2019) | ***CC430F513X***RGZ48 ** | 3 |
| [GomSpace NanoCom AX100](https://db.mhzlabs.com/components/search?part=11) | GomSpace | UHF transceiver | 9 | GOMX-1 (2013, success); GOMX-3 (2015, success) | power_w=1.0; frequency_mhz=437; data_rate_bps=19200; mass_g=40 | 1 |
| [AstroDev Helios-2](https://db.mhzlabs.com/components/search?part=9) | AstroDev | UHF/VHF transceiver | 9 | DICE (2011, success); PhoneSat (2013, success) | power_w=2.0; frequency_mhz=437; data_rate_bps=9600; mass_g=55 | 1 |
| [RFFC5071](https://db.mhzlabs.com/components/search?part=550) | Qorvo | Wideband Synthesizer/Mixer | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Qorvo (RFMD) 85-4200 MHz wideband synthesizer with integrated mixer, QFN-32 | 4 |

## RF Amplifier (11)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [SKY66292-11](https://db.mhzlabs.com/components/search?part=555) | Skyworks Solutions | Front-End Module | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Skyworks integrated Front-End Module (PA + LNA + switch), S-band | 4 |
| [BGB741L7ESDE6327XTSA1](https://db.mhzlabs.com/components/search?part=739) | Infineon Technologies | Low-Noise Amplifier | 9 | OreSat0.5 (Transporter-11) (2024) | BGB741L7ESD | 5 |
| [MMZ09332BT1](https://db.mhzlabs.com/components/search?part=630) | NXP | Power Amplifier | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | MMZ09332B | 6 |
| [QPL9057TR7](https://db.mhzlabs.com/components/search?part=545) | Qorvo | Power Amplifier | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Qorvo GaAs MMIC power amplifier, DFN-8 | 4 |
| [TQP3M9036](https://db.mhzlabs.com/components/search?part=562) | Qorvo | Power Amplifier | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Qorvo GaAs HBT power amplifier MMIC, DFN-8 | 4 |
| [TQP7M9105](https://db.mhzlabs.com/components/search?part=838) | Qorvo | Power Amplifier | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [TQP7M9106](https://db.mhzlabs.com/components/search?part=563) | Qorvo | Power Amplifier | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Qorvo GaAs HBT power amplifier MMIC, QFN-24 | 4 |
| [QPA4263C](https://db.mhzlabs.com/components/search?part=597) | Qorvo | RF amplifier | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | - | 5 |
| [SKY66115-11](https://db.mhzlabs.com/components/search?part=957) | Skyworks Solutions | RF Front-End Module | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | RF Front End | 3 |
| [RF5110G](https://db.mhzlabs.com/components/search?part=394) | Qorvo (RFMD) | RF Power Amplifier | 9 | UPSat (2017, success) | 2W RF power amplifier IC, 800-2500MHz | 2 |
| [ADL5330ACPZ-REEL7](https://db.mhzlabs.com/components/search?part=462) | Analog Devices | Variable Gain Amplifier | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 45 MHz to 3 GHz analog linear-in-dB variable gain amplifier (VGA), LFCSP-24 | 5 |

## GPS/GNSS (7)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [Septentrio PolaRx2](https://db.mhzlabs.com/components/search?part=35) | Septentrio | Dual-frequency GPS receiver | 9 | TET-1 (2012, success) | mass_g=190; channels=48; frequency_mhz=1575 | 1 |
| [S1216V8](https://db.mhzlabs.com/components/search?part=1001) | SkyTraq | GPS Receiver Module | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [NovAtel OEM719](https://db.mhzlabs.com/components/search?part=34) | NovAtel (Hexagon) | Multi-constellation GNSS receiver | 9 | Bobcat-1 (2020, success) | mass_g=31; power_w=1.8; channels=555; frequency_mhz=1575 | 1 |
| [u-blox M8Q](https://db.mhzlabs.com/components/search?part=15) | u-blox | Multi-constellation GNSS receiver | 9 | Planet Labs Dove (2014, success); Spire LEMUR-2 (2015, success) | mass_g=0.4; power_w=0.12; frequency_mhz=1575; accuracy_m=2.5 | 1 |
| [u-blox NEO-M8T](https://db.mhzlabs.com/components/search?part=22) | u-blox | Multi-constellation GNSS timing receiver | 9 | Astrocast (SSO-A) (2018, success) | mass_g=0.9; power_w=0.15; time_pulse_accuracy_ns=30; velocity_limit_ms=500 | 2 |
| [NovAtel OEM4-G2L](https://db.mhzlabs.com/components/search?part=33) | NovAtel (Hexagon) | Single-frequency GPS receiver | 9 | CanX-2 (2008, success); CASSIOPE (2013, success) | mass_g=56; power_w=1.6; channels=24; frequency_mhz=1575 | 1 |
| [NovAtel OEMV-1G](https://db.mhzlabs.com/components/search?part=32) | NovAtel (Hexagon) | Single-frequency GPS receiver | 9 | RAX (2010, success); CanX-4/5 (2014, success) | mass_g=21; power_w=1.0; channels=14; frequency_mhz=1575 | 1 |

## IMU (9)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [HMC1043](https://db.mhzlabs.com/components/search?part=27) | Honeywell | 3-axis AMR magnetometer | 9 | SwissCube (2009, success) | - | 1 |
| [MPU-6050](https://db.mhzlabs.com/components/search?part=1) | InvenSense (TDK) | 6-axis MEMS IMU | 9 | KySat-2 (2013, success); DICE (2011, success) | mass_g=0.08; power_w=0.005; voltage_v=3.3; package=QFN-24 | 1 |
| [LSM9DS1TR](https://db.mhzlabs.com/components/search?part=942) | STMicroelectronics | 9-Axis IMU | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | LSM9DS1 | 3 |
| [Adafruit 2472 (BNO055)](https://db.mhzlabs.com/components/search?part=286) | Adafruit Industries / Bosch Sensortec | 9-DOF IMU | 9 | Quetzal-1 (2020, success) | 9-DOF absolute orientation IMU breakout (accelerometer + gyroscope + magnetometer + on-chip sensor fusion) | 2 |
| [LSM9DS0TR](https://db.mhzlabs.com/components/search?part=388) | STMicroelectronics | 9-DOF IMU | 9 | UPSat (2017, success) | 9-DOF IMU (accelerometer + gyroscope + magnetometer), QFN-24 | 2 |
| [FXAS21002](https://db.mhzlabs.com/components/search?part=992) | NXP Semiconductors | Gyroscope | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [BMX055](https://db.mhzlabs.com/components/search?part=855) | Bosch Sensortec | IMU | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Bosch Adx/Gyro/Magneto 3 axis | 3 |
| [MPU-9250](https://db.mhzlabs.com/components/search?part=882) | TDK InvenSense | IMU | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | GYRO/ACCEL/COMPASS/9-AXIS | 3 |
| [ADXRS401](https://db.mhzlabs.com/components/search?part=26) | Analog Devices | Single-axis MEMS rate gyroscope | 9 | SwissCube (2009, success) | full_scale_dps=75; voltage_v=5.0; package=BGA-32 | 1 |

## Camera (1)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [Sony IMX219](https://db.mhzlabs.com/components/search?part=5) | Sony Semiconductor | CMOS image sensor | 9 | SPIRE constellation (2016, success) | resolution_mp=8; pixel_size_um=1.12; power_w=0.27; interface=MIPI CSI-2 | 1 |

## Sun Sensor (1)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [ALS-PT19-315C/L177/TR8](https://db.mhzlabs.com/components/search?part=977) | Everlight Electronics Co. Ltd | Ambient Light Sensor | 9 | KickSat-2 Sprite chipsats (2019) | Ambient Light Sensor | 3 |

## Thermal (5)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [LM94022](https://db.mhzlabs.com/components/search?part=30) | Texas Instruments | Analog temperature sensor | 9 | SwissCube (2009, success) | voltage_v=1.5; accuracy_deg_c=1.8 | 1 |
| [ADT7420UCPZ-R2](https://db.mhzlabs.com/components/search?part=383) | Analog Devices | Digital Temperature Sensor | 9 | UPSat (2017, success) | Digital temperature sensor, QFN-16 | 3 |
| [TMP100AQDBVRQ1](https://db.mhzlabs.com/components/search?part=290) | Texas Instruments | Digital Temperature Sensor | 9 | Quetzal-1 (2020, success) | Digital temperature sensor, -55C to 125C, SOT23-6 | 2 |
| [HK6903](https://db.mhzlabs.com/components/search?part=669) | Minco | Heater | 9 | OreSat0 (Astra LV0009) (2022, success) | Polyimide Thermofoil™ Heater, Acrylic PSA, 4.0 x 0.5 inches, 28V, 16 W, 48.91 ohms | 3 |
| [TMP100NA/3KG4](https://db.mhzlabs.com/components/search?part=1019) | Texas Instruments | Temperature Sensor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | - | 3 |

## DC-DC Converter (19)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [TPS61235PRWLT](https://db.mhzlabs.com/components/search?part=442) | Texas Instruments | Boost Converter | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Synchronous boost converter, 9-pin VQFN | 5 |
| [LM2700](https://db.mhzlabs.com/components/search?part=403) | National Semiconductor (acquired by Texas Instruments in 2011; part is now sold and documented as TI LM2700, datasheet SNVS152C) | Boost Regulator | 9 | ESTCube-1 (2013, success) | vin_min_v=2.2; vin_max_v=12.0; iout_a=2.5 [uncertain]; topology=boost; switching_freq_khz=600; package=14-lead TSSOP (PW) or 14-lead WSON (LD); tem... | 7 |
| [TPS61089](https://db.mhzlabs.com/components/search?part=404) | Texas Instruments | Boost Regulator | 9 | Quetzal-1 (2020, success) | vin_min_v=2.7; vin_max_v=12.0; iout_a=7.0; topology=boost; package=VQFN-HR-11 (2.0 mm x 2.5 mm); temp_min_c=-40; temp_max_c=125 | 3 |
| [SPV1040](https://db.mhzlabs.com/components/search?part=402) | STMicroelectronics | Boost Regulator (MPPT) | 9 | ESTCube-1 (2013, success); Quetzal-1 (2020, success) | vin_min_v=0.3; vin_max_v=5.5; iout_a=0.6; topology=boost; switching_freq_khz=100; package=TSSOP8 (3 x 4.4 mm); temp_min_c=-40; temp_max_c=125 | 5 |
| [TPS54226PWP](https://db.mhzlabs.com/components/search?part=1002) | Texas Instruments | Buck Converter | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [TPS62913](https://db.mhzlabs.com/components/search?part=561) | Texas Instruments | Buck Converter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Texas Instruments 3 A synchronous step-down (buck) converter, VQFN-10 | 4 |
| [TPS5430](https://db.mhzlabs.com/components/search?part=406) | Texas Instruments | Buck Regulator | 8 | PW-Sat2 (2018, success) | vin_min_v=5.5; vin_max_v=36; iout_a=3; topology=buck; switching_freq_khz=500; package=DDA (8-pin HSOIC / SO PowerPAD, thermal pad); temp_min_c=-40;... | 8 |
| [TPS63000IDRCRQ1](https://db.mhzlabs.com/components/search?part=961) | Texas Instruments | Buck-Boost Converter | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | TPS63000-Q1 | 3 |
| [LTC3530EDD#PBF](https://db.mhzlabs.com/components/search?part=450) | Analog Devices (Linear Technology) | Buck-Boost Regulator | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | 600mA synchronous buck-boost DC/DC converter, 10-DFN | 5 |
| [LTC3119](https://db.mhzlabs.com/components/search?part=400) | Linear Technology (acquired by Analog Devices, 2017) | Buck-Boost Regulator | 9 | BIRDS-3 constellation (2019, success); BIRDS-4 constellation (2021, success) | vin_min_v=2.5; vin_max_v=18; iout_a=5; topology=buck-boost; temp_min_c=-55; temp_max_c=150 | 6 |
| [LTC3440](https://db.mhzlabs.com/components/search?part=398) | Linear Technology (now Analog Devices) | Buck-Boost Regulator | 9 | ESTCube-1 (2013, success) | vin_min_v=2.5; vin_max_v=5.5; iout_a=0.6; topology=buck-boost; switching_freq_khz=300; temp_min_c=-40; temp_max_c=85 | 5 |
| [TPS63020-Q1](https://db.mhzlabs.com/components/search?part=401) | Texas Instruments | Buck-Boost Regulator | 9 | BIRDS-3 constellation (2019, success); BIRDS-4 constellation (2021, success) | vin_min_v=1.8; vin_max_v=5.5; iout_a=2.0; topology=buck-boost; switching_freq_khz=2400; package=VSON-14 (3 mm x 4 mm, DSJ); temp_min_c=-40; temp_ma... | 3 |
| [TPS63070](https://db.mhzlabs.com/components/search?part=399) | Texas Instruments | Buck-Boost Regulator | 9 | Quetzal-1 (2020, success) | vin_min_v=2.0; vin_max_v=16.0; iout_a=2.0; topology=buck-boost; switching_freq_khz=2400 [uncertain]; package=VQFN-HR (RNM), 15-pin, 3.0 mm x 2.5 mm... | 5 |
| [Vicor BCM3423](https://db.mhzlabs.com/components/search?part=134) | Vicor Corporation | Bus Converter | 9 | O3b mPOWER (Boeing/SES) (2022, success) | vin_max_v=100; power_w=300; topology=fixed-ratio Sine Amplitude Converter (K = 1/3); isolation=non-isolated fixed-ratio; package=SM-ChiP BGA 34 x 2... | 2 |
| [MCP1252-33X50I/MS](https://db.mhzlabs.com/components/search?part=405) | Microchip Technology | Charge Pump Regulator | 9 | Quetzal-1 (2020, success) | vin_min_v=2.0; vin_max_v=5.5; iout_a=0.12; topology=buck-boost; switching_freq_khz=650; package=8-lead MSOP (MS suffix); temp_min_c=-40; temp_max_c=85 | 6 |
| [Interpoint SMFL / SMFLHP Series](https://db.mhzlabs.com/components/search?part=163) | Crane Aerospace & Electronics (Interpoint) | DC-DC Converter | 9 | Mars 2020 / Perseverance rover (2020, success) | vin_min_v=16; vin_max_v=40; power_w=100; topology=isolated hybrid DC-DC converter (high power); tid_krad=100; sel_let_mev_cm2_mg=86; package=hermet... | 1 |
| [Interpoint SMRT Series](https://db.mhzlabs.com/components/search?part=160) | Crane Aerospace & Electronics (Interpoint) | DC-DC Converter | 9 | Mars 2020 / Perseverance rover (2020, success) | vin_min_v=19; vin_max_v=56; power_w=35; tid_krad=100; sel_let_mev_cm2_mg=86; package=hermetic hybrid | 2 |
| [Interpoint SMSA Series](https://db.mhzlabs.com/components/search?part=162) | Crane Aerospace & Electronics (Interpoint) | DC-DC Converter | 9 | Mars 2020 / Perseverance rover (2020, success) | vin_min_v=16; vin_max_v=40; vout_v=5; iout_a=1; power_w=5; tid_krad=100; package=hermetic hybrid | 1 |
| [Interpoint SMTR Series](https://db.mhzlabs.com/components/search?part=161) | Crane Aerospace & Electronics (Interpoint) | DC-DC Converter | 9 | Mars 2020 / Perseverance rover (2020, success) | vin_min_v=16; vin_max_v=40; power_w=30; efficiency_pct=84; topology=isolated hybrid DC-DC converter; tid_krad=100; temp_min_c=-55; temp_max_c=125; ... | 1 |

## Voltage Regulator (12)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [LTC3624IDD-5#PBF](https://db.mhzlabs.com/components/search?part=783) | Analog Devices Inc. | Buck Converter | 9 | OreSat0.5 (Transporter-11) (2024) | LTC3624-5 | 5 |
| [TPS62111RSA](https://db.mhzlabs.com/components/search?part=698) | Texas Instruments | Buck Converter | 9 | OreSat0 (Astra LV0009) (2022, success) | Buck Switching Regulator IC Positive Fixed 3.3V 1 Output 1.5A 16-VQFN Exposed Pad | 3 |
| [MIC5320-JGYD6](https://db.mhzlabs.com/components/search?part=542) | Microchip | LDO | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Microchip (Micrel) 300 mA dual-output LDO regulator, TSOT-23-6 | 4 |
| [LDL1117S33R](https://db.mhzlabs.com/components/search?part=601) | STMicroelectronics | LDO | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | - | 6 |
| [AP2112K-3.3TRG1](https://db.mhzlabs.com/components/search?part=289) | Diodes Incorporated | LDO / Linear Regulator | 9 | Quetzal-1 (2020, success) | LDO linear regulator, 3.3V, 0.6A, SOT25 | 2 |
| [TPS79930](https://db.mhzlabs.com/components/search?part=392) | Texas Instruments | LDO / Linear Regulator | 9 | UPSat (2017, success) | Low-noise LDO regulator, SOT23-5 | 2 |
| [LP2985AIM5-3.3/NOPB](https://db.mhzlabs.com/components/search?part=776) | Texas Instruments | LDO Regulator | 9 | OreSat0.5 (Transporter-11) (2024) | LP2985AIM5-3.3 | 5 |
| [XC6210B332MR](https://db.mhzlabs.com/components/search?part=1022) | Torex Semiconductor | LDO Regulator | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | - | 3 |
| [Peregrine PE99155](https://db.mhzlabs.com/components/search?part=132) | Peregrine Semiconductor (pSemi / Murata) | Point-of-Load Regulator | 9 | STP-H4 / SpaceCube 2.0 (ISS external payload) (2013, success) | iout_a=3; topology=monolithic SOS synchronous buck; package=32-lead ceramic QFP or die; tid_krad=100; sel_let_mev_cm2_mg=90 | 2 |
| [Vicor VTM2919](https://db.mhzlabs.com/components/search?part=136) | Vicor Corporation | Point-of-Load Regulator | 9 | O3b mPOWER (Boeing/SES) (2022, success) | vout_v=0.8-3.4; iout_a=150; package=SM-ChiP 29 x 19 mm; tid_krad=50 | 2 |
| [Vicor PRM2919](https://db.mhzlabs.com/components/search?part=135) | Vicor Corporation | Switching Regulator | 9 | O3b mPOWER (Boeing/SES) (2022, success) | vout_v=33; power_w=200; topology=non-isolated ZVS buck-boost regulator (PRM); package=SM-ChiP 29 x 19 mm; tid_krad=50 | 2 |
| [LM4120AIM5-3.3](https://db.mhzlabs.com/components/search?part=288) | Texas Instruments | Voltage Reference | 9 | Quetzal-1 (2020, success) | Series voltage reference, 3.3V, SOT23-5 | 2 |

## Power Management (34)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [MCP73831T-2ATI/OT](https://db.mhzlabs.com/components/search?part=297) | Microchip | Battery Charge Regulator | 9 | Quetzal-1 (2020, success) | Li-ion/Li-Po linear charge management controller, 4.2V, SOT23-5 | 2 |
| [LTC4121-4.2](https://db.mhzlabs.com/components/search?part=994) | Analog Devices | Battery Charger | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [MAX17205G+T](https://db.mhzlabs.com/components/search?part=702) | Maxim Integrated | Battery Fuel Gauge | 9 | OreSat0 (Astra LV0009) (2022, success) | Battery Multi-Function Controller IC  14-TDFN (3x3) | 3 |
| [BQ27441DRZR-G1A](https://db.mhzlabs.com/components/search?part=294) | Texas Instruments | Battery Fuel Gauge | 9 | Quetzal-1 (2020, success) | Li-ion battery fuel gauge, 12-SON | 2 |
| [ACS722LLCTR-05AB-T](https://db.mhzlabs.com/components/search?part=347) | Allegro MicroSystems | Current & Power Monitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Hall-effect current sensor, +/-5A, 8-lead SOIC | 2 |
| [ACS722LLCTR-10AU](https://db.mhzlabs.com/components/search?part=341) | Allegro MicroSystems | Current & Power Monitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Hall-effect current sensor, +/-10A, 8-lead SOIC | 2 |
| [LT6106HS5#TRMPBF](https://db.mhzlabs.com/components/search?part=441) | Analog Devices (Linear Technology) | Current & Power Monitor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | High-side current-sense amplifier, 5-pin TSOT-23 | 5 |
| [MAX4211FETE](https://db.mhzlabs.com/components/search?part=697) | Maxim Integrated | Current & Power Monitor | 9 | OreSat0 (Astra LV0009) (2022, success) | Current Monitor Regulator High-Side  16-TQFN (4x4) | 3 |
| [INA139](https://db.mhzlabs.com/components/search?part=387) | Texas Instruments | Current & Power Monitor | 9 | UPSat (2017, success) | High-side current-shunt monitor | 2 |
| [INA169NA/3K](https://db.mhzlabs.com/components/search?part=292) | Texas Instruments | Current & Power Monitor | 9 | Quetzal-1 (2020, success) | Current-sense monitor, 0.5% accuracy, SOT23-5 | 2 |
| [INA214BIDCKT](https://db.mhzlabs.com/components/search?part=374) | Texas Instruments | Current & Power Monitor | 9 | UPSat (2017, success) | Current-sense amplifier, SC-70-6 | 2 |
| [INA260AIPWR](https://db.mhzlabs.com/components/search?part=291) | Texas Instruments | Current & Power Monitor | 9 | Quetzal-1 (2020, success) | Precision digital power/current monitor with integrated shunt, 16-TSSOP | 2 |
| [LMP8640MK-F/NOPB](https://db.mhzlabs.com/components/search?part=342) | Texas Instruments | Current & Power Monitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Precision current-sense amplifier, 6-pin SOT | 2 |
| [TPS259620DDAT](https://db.mhzlabs.com/components/search?part=834) | Texas Instruments | eFuse | 9 | OreSat0.5 (Transporter-11) (2024) | TPS259620DDA | 5 |
| [TPS259621DDAT](https://db.mhzlabs.com/components/search?part=836) | Texas Instruments | eFuse | 9 | OreSat0.5 (Transporter-11) (2024) | TPS259621DDA | 5 |
| [ECMF02-3HSM6](https://db.mhzlabs.com/components/search?part=380) | STMicroelectronics | EMI Filter | 9 | UPSat (2017, success) | EMI filter with integrated ESD protection array, 6-pin | 2 |
| [SPV1040T](https://db.mhzlabs.com/components/search?part=958) | STMicroelectronics | Energy Harvesting / MPPT | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | SPV1040 | 3 |
| [MAX892LEUA+T](https://db.mhzlabs.com/components/search?part=785) | Maxim Integrated | Load Switch | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [TPS22965TDSGRQ1](https://db.mhzlabs.com/components/search?part=298) | Texas Instruments | Load Switch | 9 | Quetzal-1 (2020, success) | Load switch, 6A, 8-WSON | 2 |
| [TPS2553DBVR](https://db.mhzlabs.com/components/search?part=1020) | Texas Instruments | Load Switch | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | - | 3 |
| [SIP32431DNP3-T1GE4](https://db.mhzlabs.com/components/search?part=956) | Vishay | Load Switch | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | - | 3 |
| [LTC4412ES6#TRPBF](https://db.mhzlabs.com/components/search?part=701) | Analog Devices | ORing Controller | 9 | OreSat0 (Astra LV0009) (2022, success) | OR Controller Source Selector Switch P-Channel 2:1 TSOT-23-6 | 3 |
| [LTC4352IMS#PBF](https://db.mhzlabs.com/components/search?part=293) | Analog Devices / Linear Technology | ORing Controller | 9 | Quetzal-1 (2020, success) | Ideal-diode OR controller for N+1 power redundancy, 12-MSOP | 2 |
| [TPS2551QDBVRQ1](https://db.mhzlabs.com/components/search?part=296) | Texas Instruments | Power Distribution Switch | 9 | Quetzal-1 (2020, success) | Adjustable power distribution switch, SOT23-6 | 2 |
| [TPS2557DRBT](https://db.mhzlabs.com/components/search?part=295) | Texas Instruments | Power Distribution Switch | 9 | Quetzal-1 (2020, success) | Adjustable power distribution switch, 8-SON | 2 |
| [Apex Microtechnology PA12A (PA12M/883)](https://db.mhzlabs.com/components/search?part=152) | Apex Microtechnology | Power Op-Amp | 9 | OSIRIS-REx (2016, success) | vin_max_v=45; iout_a=10; package=hermetic power package (TO-3 style) | 2 |
| [S-8209AAA-T8T1U](https://db.mhzlabs.com/components/search?part=700) | Ablic | Protection Controller | 9 | OreSat0 (Astra LV0009) (2022, success) | Battery Multi-Function Controller IC Lithium Ion/Polymer 8-TSSOP | 3 |
| [LTC4361IDC-2#TRMPBF](https://db.mhzlabs.com/components/search?part=351) | Analog Devices / Linear Technology | Protection Controller | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Overvoltage and overcurrent protection controller, 8-pin DFN | 2 |
| [MAX6369KA+T](https://db.mhzlabs.com/components/search?part=1016) | Analog Devices / Maxim | Supervisor/Watchdog | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | - | 3 |
| [MAX708RESA-T](https://db.mhzlabs.com/components/search?part=996) | Maxim Integrated | Supervisor/Watchdog | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [TPS3806I33QDBVRQ1](https://db.mhzlabs.com/components/search?part=960) | Texas Instruments | Supervisor/Watchdog | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | TPS3806 | 3 |
| [TPS3823-33QDBVRQ1](https://db.mhzlabs.com/components/search?part=898) | Texas Instruments | Supervisor/Watchdog | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | IC SUPERVISORY CIRCUIT SOT23-5 | 3 |
| [REF5030AQDRQ1](https://db.mhzlabs.com/components/search?part=891) | Texas Instruments | Voltage Reference | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Voltage References Low NoiseVery Low DriftPrec Vltg Ref - 3V | 3 |
| [TLVH431BCDBZT](https://db.mhzlabs.com/components/search?part=830) | Texas Instruments | Voltage Reference | 9 | OreSat0.5 (Transporter-11) (2024) | TLVH431 | 5 |

## Battery (5)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [SMTM1632](https://db.mhzlabs.com/components/search?part=379) | Renata | Coin Cell | 9 | UPSat (2017, success) | Rechargeable coin-cell battery (Li-ion), SMT | 2 |
| [MS621FE-FL11E](https://db.mhzlabs.com/components/search?part=544) | Seiko Instruments Micro Energy | Coin Cell | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Seiko Instruments rechargeable manganese-lithium coin cell, 3V, used as an RTC/backup keep-alive cell distinct from the satellite's main battery pack | 4 |
| [MH48285](https://db.mhzlabs.com/components/search?part=655) | Tenergy | Li-ion Cell | 9 | OreSat0 (Astra LV0009) (2022, success) | 2600 mAh 18650 Li-Po (w/ tabs) | 3 |
| [Panasonic NCR18650B](https://db.mhzlabs.com/components/search?part=8) | Panasonic | Li-ion cylindrical cell | 9 | MarCO (2018, success); LightSail 2 (2019, success) | capacity_mah=3350; voltage_v=3.6; mass_g=47.5; energy_density_whkg=256 | 1 |
| [VARTA LiPo 1.2 Ah](https://db.mhzlabs.com/components/search?part=31) | VARTA | Lithium-Ion Polymer pouch cell | 9 | SwissCube (2009, success) | capacity_mah=1200 | 1 |

## Solar Panel (1)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [HNR 0003805-01-01](https://db.mhzlabs.com/components/search?part=285) | AZUR SPACE | - | 9 | Quetzal-1 (2020, success) | Triple-junction solar cell assembly, 3G30A | 2 |

## Motor Driver (5)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [DRV8833PWPR](https://db.mhzlabs.com/components/search?part=871) | Texas Instruments | Brushed DC Motor Driver | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | IC MOTOR DRIVER PAR 16HTSSOP | 3 |
| [Infineon IFX007T](https://db.mhzlabs.com/components/search?part=13) | Infineon Technologies | H-bridge motor driver | 8 | TUMnanoSAT (2021, success) | current_a=5.5; voltage_v=5.5; mass_g=0.2; package=PG-TDSON-8 | 1 |
| [LV8417CS-TE-L-H](https://db.mhzlabs.com/components/search?part=345) | ON Semiconductor (Sanyo) | Motor Driver IC | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Motor driver IC, 9-pin UFBGA | 2 |
| [DRV8837DSGR](https://db.mhzlabs.com/components/search?part=385) | Texas Instruments | Motor Driver IC | 9 | UPSat (2017, success) | Motor driver IC, 1.8A, 8-pin SON | 2 |
| [EPC Space eGaN FET family](https://db.mhzlabs.com/components/search?part=23) | EPC Space | Rad-hard GaN power transistor | 9 | Multiple LEO/GEO reaction wheel drives (2017, success); Astranis GEO satellite (2021, success) | voltage_v=100; current_a=160; tid_krad=1000; let_mev_cm2_mg=85; package=LGA | 1 |

## Structure (5)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [BMI-S-209-C](https://db.mhzlabs.com/components/search?part=741) | Laird Technologies EMI | EMI Shield | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [BMI-S-209-F](https://db.mhzlabs.com/components/search?part=742) | Laird Technologies EMI | EMI Shield | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [G6KU-2F-Y-DC3](https://db.mhzlabs.com/components/search?part=346) | Omron | Relay | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Mechanical relay, DPDT, 3V coil | 2 |
| [KMR631NGULCLFS](https://db.mhzlabs.com/components/search?part=283) | ITT C&K | Switch | 9 | Quetzal-1 (2020, success) | Tactile switch, SPST-NO, 50mA, 32V, SMD | 2 |
| [ESE-18L11C](https://db.mhzlabs.com/components/search?part=284) | Panasonic | Switch | 9 | Quetzal-1 (2020, success) | Detector switch, SPST-NO, 10mA, 5V, SMD | 1 |

## Discrete Semiconductor (54)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [PMBT2907A,215](https://db.mhzlabs.com/components/search?part=790) | Nexperia | BJT | 9 | OreSat0.5 (Transporter-11) (2024) | MMBT2907 | 5 |
| [2N5088](https://db.mhzlabs.com/components/search?part=986) | onsemi | BJT | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [NSR1030QMUTAG](https://db.mhzlabs.com/components/search?part=980) | ON Semiconductor | Bridge Rectifier | 9 | KickSat-2 Sprite chipsats (2019) | Full bridge rectifier integrated circuit | 3 |
| [DFLS130L](https://db.mhzlabs.com/components/search?part=990) | Diodes Incorporated | Diode | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [BZV49-C5V6](https://db.mhzlabs.com/components/search?part=906) | Nexperia | Diode | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | D_Zener_AKA | 3 |
| [BZX84J-B3V3,115](https://db.mhzlabs.com/components/search?part=907) | Nexperia | Diode | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 3.3V | 3 |
| [NRVB120VLSFT1G](https://db.mhzlabs.com/components/search?part=947) | onsemi | Diode | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | schottky | 3 |
| [TSZU52C3V3 RGG](https://db.mhzlabs.com/components/search?part=566) | Taiwan Semiconductor | Diode | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Taiwan Semiconductor 3.3V Zener/TVS protection diode, SOD-323 | 4 |
| [1N4148W-E3-08](https://db.mhzlabs.com/components/search?part=649) | Vishay | Diode | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 1N4148W | 6 |
| [1N4151WS-E3-08](https://db.mhzlabs.com/components/search?part=666) | Vishay | Diode | 9 | OreSat0 (Astra LV0009) (2022, success) | Diode Standard 50V 150mA Surface Mount SOD-323 | 3 |
| [PESD5V0C1BSF](https://db.mhzlabs.com/components/search?part=624) | Nexperia | ESD Protection | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | D_ESD | 6 |
| [USBLC6-2SC6](https://db.mhzlabs.com/components/search?part=643) | STMicroelectronics | ESD Protection | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | - | 6 |
| [0437.375WR](https://db.mhzlabs.com/components/search?part=843) | Littelfuse | Fuse | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | FUSE BOARD MNT 375MA 125VAC/VDC | 3 |
| [IN-S63AT5A](https://db.mhzlabs.com/components/search?part=664) | Inolux | LED | 9 | OreSat0 (Astra LV0009) (2022, success) | Amber 605nm LED Indication - Discrete 1.9V 0603 (1608 Metric) | 3 |
| [APT1608SGC](https://db.mhzlabs.com/components/search?part=281) | Kingbright | LED | 9 | Quetzal-1 (2020, success) | Green chip LED, clear lens, SMD 0603 | 3 |
| [APT1608SYCK](https://db.mhzlabs.com/components/search?part=280) | Kingbright | LED | 9 | Quetzal-1 (2020, success) | Yellow chip LED, clear lens, SMD 0603 | 3 |
| [LTST-C170KFKT](https://db.mhzlabs.com/components/search?part=876) | Lite-On | LED | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Orange 605nm LED Indication - Discrete 2V 0805 (2012 Metric) | 3 |
| [LTST-C171GKT](https://db.mhzlabs.com/components/search?part=877) | Lite-On | LED | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Green 569nm LED Indication - Discrete 2.1V 0805 (2012 Metric) | 3 |
| [LG Q396-PS-35](https://db.mhzlabs.com/components/search?part=937) | OSRAM Opto Semiconductors | LED | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | Green LED (573 nm); If 20 mA; Vf 2.4 V; -30 - +85 C | 3 |
| [LG L29K-G2J1-24-Z](https://db.mhzlabs.com/components/search?part=979) | OSRAM Opto Semiconductors Inc. | LED | 9 | KickSat-2 Sprite chipsats (2019) | LEDs | 3 |
| [SML-E12M8WT86](https://db.mhzlabs.com/components/search?part=665) | ROHM | LED | 9 | OreSat0 (Astra LV0009) (2022, success) | Green 572nm LED Indication - Discrete 2.2V 0603 (1608 Metric) | 3 |
| [150060AS75000](https://db.mhzlabs.com/components/search?part=730) | Wurth | LED | 9 | OreSat0.5 (Transporter-11) (2024) | AMBER | 5 |
| [150060BS75000](https://db.mhzlabs.com/components/search?part=731) | Wurth | LED | 9 | OreSat0.5 (Transporter-11) (2024) | BLUE | 5 |
| [150060GS75000](https://db.mhzlabs.com/components/search?part=732) | Wurth | LED | 9 | OreSat0.5 (Transporter-11) (2024) | GREEN | 5 |
| [150060RS75000](https://db.mhzlabs.com/components/search?part=733) | Wurth | LED | 9 | OreSat0.5 (Transporter-11) (2024) | RED | 5 |
| [TEMD6010FX01](https://db.mhzlabs.com/components/search?part=282) | Vishay Semiconductors | Photodetector | 9 | Quetzal-1 (2020, success) | Ambient light sensor / PIN photodiode, miniflat SMD | 2 |
| [DMG3415U-7](https://db.mhzlabs.com/components/search?part=220) | Diodes Incorporated | Power MOSFET | 9 | Quetzal-1 (2020, success) | vds_v=20; id_a=4; package=SOT-23-3; channel=P-channel | 2 |
| [DMN3028LQ-7](https://db.mhzlabs.com/components/search?part=761) | Diodes Incorporated | Power MOSFET | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [DMP2035UQ-7](https://db.mhzlabs.com/components/search?part=762) | Diodes Incorporated | Power MOSFET | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [DMP2240UDM-7](https://db.mhzlabs.com/components/search?part=674) | Diodes Incorporated | Power MOSFET | 9 | OreSat0 (Astra LV0009) (2022, success) | Mosfet Array 2 P-Channel (Dual) 20V 2A 600mW Surface Mount SOT-26 | 3 |
| [DMP3050LVT-7](https://db.mhzlabs.com/components/search?part=676) | Diodes Incorporated | Power MOSFET | 9 | OreSat0 (Astra LV0009) (2022, success) | P-Channel 30V 4.5A (Ta) 1.8W (Ta) Surface Mount TSOT-26 | 3 |
| [IRLML2803TRPBF](https://db.mhzlabs.com/components/search?part=993) | Infineon Technologies | Power MOSFET | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [PMV45EN2R](https://db.mhzlabs.com/components/search?part=675) | Nexperia | Power MOSFET | 9 | OreSat0 (Astra LV0009) (2022, success) | N-Channel 30V 4.1A (Ta) 510mW (Ta), 5W (Tc) Surface Mount TO-236AB | 3 |
| [FDN308P](https://db.mhzlabs.com/components/search?part=523) | onsemi | Power MOSFET | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | onsemi (Fairchild) P-channel power MOSFET, SOT-23 | 4 |
| [FDN359BN](https://db.mhzlabs.com/components/search?part=1014) | onsemi | Power MOSFET | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | - | 3 |
| [NDS8434](https://db.mhzlabs.com/components/search?part=998) | onsemi | Power MOSFET | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [NTR4101PT1G](https://db.mhzlabs.com/components/search?part=677) | onsemi | Power MOSFET | 9 | OreSat0 (Astra LV0009) (2022, success) | P-Channel 20V 1.8A (Ta) 420mW (Ta) Surface Mount SOT-23-3 (TO-236) | 3 |
| [FDC6333C](https://db.mhzlabs.com/components/search?part=389) | onsemi (Fairchild) | Power MOSFET | 9 | UPSat (2017, success) | Dual complementary MOSFET, SuperSOT-6 | 2 |
| [CSD16412Q5A](https://db.mhzlabs.com/components/search?part=219) | Texas Instruments | Power MOSFET | 9 | Quetzal-1 (2020, success) | vds_v=25; id_a=52; package=8-SON; channel=N-channel | 2 |
| [SSM6K411TU](https://db.mhzlabs.com/components/search?part=327) | Toshiba | Power MOSFET | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | MOSFET, UF6 package | 2 |
| [SI7625DN-T1-GE3](https://db.mhzlabs.com/components/search?part=678) | Vishay | Power MOSFET | 9 | OreSat0 (Astra LV0009) (2022, success) | P-Channel 30V 35A (Tc) 3.7W (Ta), 52W (Tc) Surface Mount PowerPAK® 1212-8 | 3 |
| [SiA447DJ-T1-GE3](https://db.mhzlabs.com/components/search?part=325) | Vishay | Power MOSFET | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Dual N-channel MOSFET, SC-70-6 | 2 |
| [SI1401EDH-T1-GE3](https://db.mhzlabs.com/components/search?part=378) | Vishay Siliconix | Power MOSFET | 9 | UPSat (2017, success) | Dual P-channel MOSFET, SC-70-6 | 3 |
| [SI7106DN-T1-E](https://db.mhzlabs.com/components/search?part=350) | Vishay Siliconix | Power MOSFET | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Dual MOSFET | 2 |
| [SI7232DN-T1-GE3](https://db.mhzlabs.com/components/search?part=352) | Vishay Siliconix | Power MOSFET | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Dual MOSFET | 2 |
| [DFLS2100Q-7](https://db.mhzlabs.com/components/search?part=322) | Diodes Incorporated | Schottky Diode | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Schottky diode, 2A, PowerDI123 | 2 |
| [BAS40-05W](https://db.mhzlabs.com/components/search?part=323) | NXP | Schottky Diode | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Dual small-signal Schottky diode | 2 |
| [MBR120VLSFT3G](https://db.mhzlabs.com/components/search?part=216) | ON Semiconductor | Schottky Diode | 9 | Quetzal-1 (2020, success) | vr_v=20; if_a=1; package=SOD-123F; topology=Schottky rectifier | 2 |
| [RB051MM-2YTR](https://db.mhzlabs.com/components/search?part=218) | Rohm Semiconductor | Schottky Diode | 9 | Quetzal-1 (2020, success) | vr_v=20; if_a=3; package=PMDU; topology=Schottky rectifier | 2 |
| [PDTA144EU,115](https://db.mhzlabs.com/components/search?part=326) | Nexperia | Transistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Digital transistor (PNP with integrated bias resistors), SOT-323-3 | 2 |
| [DTC144EET1G](https://db.mhzlabs.com/components/search?part=422) | onsemi | Transistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | NPN digital transistor (built-in bias resistors), SC-75 | 5 |
| [UMD5NTR](https://db.mhzlabs.com/components/search?part=348) | Rohm | Transistor Array | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Dual transistor array with bias resistors, UMT6 | 2 |
| [RCLAMP0504FBTCT](https://db.mhzlabs.com/components/search?part=792) | Semtech Corporation | TVS Diode | 9 | OreSat0.5 (Transporter-11) (2024) | RCLAMP0504FB | 5 |
| [SMM4F5.0A-TR](https://db.mhzlabs.com/components/search?part=217) | STMicroelectronics | TVS Diode | 9 | Quetzal-1 (2020, success) | vwm_v=5; ppp_w=400; package=DO-222AA; topology=unidirectional TVS | 2 |

## Connector (76)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [3000](https://db.mhzlabs.com/components/search?part=640) | Keystone Electronics | Battery Holder | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | CR1220 | 6 |
| [961103-6404-AR](https://db.mhzlabs.com/components/search?part=849) | 3M | Connector | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | CONN HEADER VERT SGL 3POS GOLD | 3 |
| [961104-6404-AR](https://db.mhzlabs.com/components/search?part=850) | 3M | Connector | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | CONN HEADER VERT SGL 4POS GOLD | 3 |
| [10112690-G03-02LF](https://db.mhzlabs.com/components/search?part=312) | Amphenol FCI | Connector | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Pin header, 2x2 position, 2mm pitch, right-angle SMT | 2 |
| [67997-106HLF](https://db.mhzlabs.com/components/search?part=272) | Amphenol FCI | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 6-position, 0.1in pitch, straight, gold | 2 |
| [10033526-N3212LF](https://db.mhzlabs.com/components/search?part=273) | Amphenol ICC | Connector | 9 | Quetzal-1 (2020, success) | Mini-USB Type B receptacle, right-angle SMD | 2 |
| [10118193-0001LF](https://db.mhzlabs.com/components/search?part=646) | Amphenol ICC | Connector | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | USB_B_Micro | 6 |
| [10118194-0001LF](https://db.mhzlabs.com/components/search?part=985) | Amphenol ICC | Connector | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [68000-406HLF](https://db.mhzlabs.com/components/search?part=848) | Amphenol ICC | Connector | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | CONN HEADER 6POS .100 STR TIN | 3 |
| [A-1JB](https://db.mhzlabs.com/components/search?part=904) | Amphenol RF | Connector | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 50 Ohm impedance; 6 GHz max. freq.; Straight; -40 - +155 C | 3 |
| [BU-SMA-V](https://db.mhzlabs.com/components/search?part=988) | Amphenol RF | Connector | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [DCJ0303](https://db.mhzlabs.com/components/search?part=989) | CUI Devices | Connector | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [SJ1-2535-SMT](https://db.mhzlabs.com/components/search?part=313) | CUI Inc | Connector | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Stereo phone jack, SMT | 2 |
| [M20-9990246](https://db.mhzlabs.com/components/search?part=879) | Harwin | Connector | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | SIL VERTICAL PC TAIL PIN HEADER | 3 |
| [CONMMCX002-SMD](https://db.mhzlabs.com/components/search?part=614) | Hirose | Connector | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | ANT | 6 |
| [df11-6dp-2ds](https://db.mhzlabs.com/components/search?part=569) | Hirose | Connector | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Hirose board-to-board connector, 6-position, 2.0mm pitch | 4 |
| [DF13C-7P-1.25V(21)](https://db.mhzlabs.com/components/search?part=508) | Hirose | Connector | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Hirose wire-to-board connector, 7-position, 1.25mm pitch (eMMC card socket) | 4 |
| [DM3BT-DSF-PEJS](https://db.mhzlabs.com/components/search?part=760) | Hirose | Connector | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [DM3D-SF](https://db.mhzlabs.com/components/search?part=651) | Hirose | Connector | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | Micro_SD_Card_Det_Hirose_DM3AT | 6 |
| [U.FL-R-SMT-1(10)](https://db.mhzlabs.com/components/search?part=1021) | Hirose | Connector | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | U.FL-R | 3 |
| [DF11-4DP-2DSA](https://db.mhzlabs.com/components/search?part=370) | Hirose Electric | Connector | 9 | UPSat (2017, success) | Connector, 4-position, 2mm pitch | 2 |
| [DF11-6DP-2DSA](https://db.mhzlabs.com/components/search?part=368) | Hirose Electric | Connector | 9 | UPSat (2017, success) | Connector, 6-position, 2mm pitch | 3 |
| [DF11-8DP-2DSA](https://db.mhzlabs.com/components/search?part=369) | Hirose Electric | Connector | 9 | UPSat (2017, success) | Connector, 8-position, 2mm pitch | 2 |
| [DM3CS-SF](https://db.mhzlabs.com/components/search?part=371) | Hirose Electric | Connector | 9 | UPSat (2017, success) | Board-to-board connector | 2 |
| [PSR-210154-12](https://db.mhzlabs.com/components/search?part=306) | Hirose Electric | Connector | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Connector socket, 12-position, 2.00mm pitch, right-angle | 2 |
| [LPC-50M2LG](https://db.mhzlabs.com/components/search?part=303) | Honda Tsushin Kogyo | Connector | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | 2-row 50-pin pin socket connector | 2 |
| [B04B-PASK-1 (LF) (SN)](https://db.mhzlabs.com/components/search?part=424) | JST | Connector | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Wire-to-board connector socket, 4-position, 2.00mm pitch | 5 |
| [B04B-PASK-1(LF)(SN)](https://db.mhzlabs.com/components/search?part=305) | JST | Connector | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Connector socket, 4-position, 2.00mm pitch | 2 |
| [B10B-PASK-1 (LF) (SN)](https://db.mhzlabs.com/components/search?part=423) | JST | Connector | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Wire-to-board connector socket, 10-position, 2.00mm pitch | 5 |
| [B10B-PASK-1(LF)(SN)](https://db.mhzlabs.com/components/search?part=304) | JST | Connector | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Connector socket, 10-position, 2.00mm pitch | 2 |
| [S2B-PH-SM4-TB(LF)(SN)](https://db.mhzlabs.com/components/search?part=270) | JST | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 2-position, 2mm pitch, side-entry SMD | 2 |
| [SM02B-SRSS-TB](https://db.mhzlabs.com/components/search?part=1018) | JST | Connector | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | JST SH 2 circuits | 3 |
| [SM04B-SRSS-TB](https://db.mhzlabs.com/components/search?part=599) | JST | Connector | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | AUX | 6 |
| [SM06B-SRSS-TB](https://db.mhzlabs.com/components/search?part=600) | JST | Connector | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | SWD | 6 |
| [SM14B-SHLS-TF](https://db.mhzlabs.com/components/search?part=814) | JST | Connector | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [S4B-PH-KS (LF) (SN)](https://db.mhzlabs.com/components/search?part=425) | JST Sales America | Connector | 9 | BIRDS-3 constellation (2019, success) | Wire-to-board connector, 3-position (burner circuit connector) | 4 |
| [1508-0-57-15-00-00-03-0](https://db.mhzlabs.com/components/search?part=975) | Mill-Max Manufacturing Corp. | Connector | 9 | KickSat-2 Sprite chipsats (2019) | Pins | 3 |
| [0532610371](https://db.mhzlabs.com/components/search?part=276) | Molex | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 3-position, 1.25mm pitch, right-angle SMD | 1 |
| [0533980371](https://db.mhzlabs.com/components/search?part=279) | Molex | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 3-position, 1.25mm pitch, vertical SMD | 1 |
| [0533981271](https://db.mhzlabs.com/components/search?part=844) | Molex | Connector | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 12 Positions Header, Shrouded Connector 0.049" (1.25mm) Surface Mount Tin | 3 |
| [5031821852](https://db.mhzlabs.com/components/search?part=847) | Molex | Connector | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 9 (8 + 1) Position Card Connector microSD™ Surface Mount, Right Angle Gold | 3 |
| [503182-1852](https://db.mhzlabs.com/components/search?part=987) | Molex | Connector | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [53047-0310](https://db.mhzlabs.com/components/search?part=277) | Molex | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 3-position, 1.25mm pitch, vertical | 1 |
| [53261-0271](https://db.mhzlabs.com/components/search?part=268) | Molex | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 2-position, 1.25mm pitch, right-angle SMD | 1 |
| [53398-0271](https://db.mhzlabs.com/components/search?part=269) | Molex | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 2-position, 1.25mm pitch, vertical SMD | 1 |
| [53398-0471](https://db.mhzlabs.com/components/search?part=271) | Molex | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 4-position, 1.25mm pitch, vertical SMD | 2 |
| [53398-0671](https://db.mhzlabs.com/components/search?part=278) | Molex | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 6-position, 1.25mm pitch, SMD | 1 |
| [73415-0961](https://db.mhzlabs.com/components/search?part=457) | Molex | Connector | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Molex MMCX RF coaxial connector, horizontal PCB mount | 5 |
| [CLM-103-02-F-D](https://db.mhzlabs.com/components/search?part=310) | Samtec | Connector | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | SMD socket connector, 3x2 position, 1mm pitch | 2 |
| [ESQ-126-14-G-D](https://db.mhzlabs.com/components/search?part=267) | Samtec | Connector | 9 | Quetzal-1 (2020, success) | Board-to-board socket connector, 52-position, 0.1in pitch, gold | 1 |
| [ESQ-126-39-G-D](https://db.mhzlabs.com/components/search?part=873) | Samtec | Connector | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | CONN RCPT 64POS .100" DUAL GOLD | 3 |
| [FTS-101-01-L-D](https://db.mhzlabs.com/components/search?part=671) | Samtec | Connector | 9 | OreSat0 (Astra LV0009) (2022, success) | Connector Header Through Hole 2 position 0.050" (1.27mm) | 3 |
| [SBH11-PBPC-D07-ST-BK](https://db.mhzlabs.com/components/search?part=895) | Samtec | Connector | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | CONN HEADER 2.54MM 14POS GOLD | 3 |
| [SFMC-102-01-S-D](https://db.mhzlabs.com/components/search?part=308) | Samtec | Connector | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Socket connector, 2x2 position, 1.27mm pitch | 2 |
| [SFMC-104-01-S-D](https://db.mhzlabs.com/components/search?part=307) | Samtec | Connector | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Socket connector, 4x2 position, 1.27mm pitch | 2 |
| [SFMC-105-01-S-D](https://db.mhzlabs.com/components/search?part=309) | Samtec | Connector | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Socket connector, 5x2 position, 1.27mm pitch | 2 |
| [SQT-109-03-LS](https://db.mhzlabs.com/components/search?part=648) | Samtec | Connector | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | PQ9-Connector | 6 |
| [TFM-120-01-L-D-RA](https://db.mhzlabs.com/components/search?part=670) | Samtec | Connector | 9 | OreSat0 (Astra LV0009) (2022, success) | Connector Header Through Hole, Right Angle 40 position 0.050" (1.27mm) | 3 |
| [TSW-102-05-G-S](https://db.mhzlabs.com/components/search?part=962) | Samtec | Connector | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | Male headers; 2 pin | 3 |
| [TSW-102-26-T-S](https://db.mhzlabs.com/components/search?part=963) | Samtec | Connector | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | Male headers; 2 pin | 3 |
| [TSW-103-05-G-S](https://db.mhzlabs.com/components/search?part=964) | Samtec | Connector | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | Male headers; 3 pin | 3 |
| [TSW-103-26-T-S](https://db.mhzlabs.com/components/search?part=965) | Samtec | Connector | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | Male headers; 3 pin | 3 |
| [TSW-104-05-G-S](https://db.mhzlabs.com/components/search?part=966) | Samtec | Connector | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | Male headers; 4 pin | 3 |
| [TSW-104-26-T-S](https://db.mhzlabs.com/components/search?part=967) | Samtec | Connector | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | Male headers; 4 pin | 3 |
| [TSW-116-05-G-S](https://db.mhzlabs.com/components/search?part=968) | Samtec | Connector | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | Male headers; 16 pin | 3 |
| [TSW-116-26-T-S](https://db.mhzlabs.com/components/search?part=969) | Samtec | Connector | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | Male headers; 16 pin | 3 |
| [TSW-126-07-G-D](https://db.mhzlabs.com/components/search?part=901) | Samtec | Connector | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Headers & Wire Housings .100" Terminal Strip | 3 |
| [GRPB041VWVN-RC](https://db.mhzlabs.com/components/search?part=771) | Sullins Connector Solutions | Connector | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [GRPB122VWQS-RC](https://db.mhzlabs.com/components/search?part=426) | Sullins Connector Solutions | Connector | 9 | BIRDS-3 constellation (2019, success) | Board-to-board connector, SMD (access pin) | 4 |
| [1-1337583-0](https://db.mhzlabs.com/components/search?part=846) | TE Connectivity | Connector | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RF Connectors / Coaxial Connectors R/A SMT Skt 50Ohm Gold Pltd | 3 |
| [2-1734592-0](https://db.mhzlabs.com/components/search?part=672) | TE Connectivity | Connector | 9 | OreSat0 (Astra LV0009) (2022, success) | 20 Position FPC Connector Contacts, Bottom 0.020" (0.50mm) Surface Mount, Right Angle | 3 |
| [2477330-1](https://db.mhzlabs.com/components/search?part=734) | TE Connectivity Linx | Connector | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [61300211121](https://db.mhzlabs.com/components/search?part=275) | Wurth Electronics | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 2-position, 2.54mm pitch, vertical | 3 |
| [61300311121](https://db.mhzlabs.com/components/search?part=274) | Wurth Electronics | Connector | 9 | Quetzal-1 (2020, success) | Header connector, 3-position, 2.54mm pitch, vertical | 1 |
| [HWC-2P-G](https://db.mhzlabs.com/components/search?part=311) | MAC8 | Jumper | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | 2-position SMT jumper shunt | 2 |
| [D2F-5L3](https://db.mhzlabs.com/components/search?part=694) | Omron | Switch | 9 | OreSat0 (Astra LV0009) (2022, success) | Switch SPDT Chassis Mount | 3 |

## Passive Component (453)

| Компонент | Производитель | Подкатегория | TRL | Миссии (год) | Параметры | Ист. |
|---|---|---|---:|---|---|---:|
| [1720BL15B0050E](https://db.mhzlabs.com/components/search?part=454) | Johanson Technology | Balun | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Johanson Technology RF balun/matching component, surface-mount | 4 |
| [1720BL15B0200E](https://db.mhzlabs.com/components/search?part=455) | Johanson Technology | Balun | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Johanson Technology RF balun/matching component, surface-mount | 4 |
| [2450BL15B050](https://db.mhzlabs.com/components/search?part=456) | Johanson Technology | Balun | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Johanson Technology RF balun/matching component, surface-mount | 5 |
| [NCS2-62+](https://db.mhzlabs.com/components/search?part=787) | Mini-Circuits | Balun | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [02013D222KAT2A](https://db.mhzlabs.com/components/search?part=842) | AVX | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Multilayer Ceramic Capacitors MLCC - SMD/SMT 25V 2200pF X5R 0201 10% | 3 |
| [04025A390FAT2A](https://db.mhzlabs.com/components/search?part=452) | AVX | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 39p, package per footprint C_0402_1005Metric | 4 |
| [06035J180FBSTR](https://db.mhzlabs.com/components/search?part=631) | AVX | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 18pF | 6 |
| [06035J2R4ABSTR](https://db.mhzlabs.com/components/search?part=635) | AVX | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 2.4pF | 6 |
| [06035U6R8BAT2A](https://db.mhzlabs.com/components/search?part=613) | AVX | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 6.8pF | 6 |
| [08051A100FAT2A](https://db.mhzlabs.com/components/search?part=845) | AVX | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 10pF 100V Ceramic Capacitor C0G, NP0 0805 | 3 |
| [TPSR106K006R1000](https://db.mhzlabs.com/components/search?part=900) | AVX | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Tantalum Capacitors - Solid SMD 6.3V 10uF 10% 0805 ESR= 1 Ohm | 3 |
| [08055C103KAT2A](https://db.mhzlabs.com/components/search?part=971) | AVX Corp. | Capacitor | 9 | KickSat-2 Sprite chipsats (2019) | Capacitor | 3 |
| [08055C104JAT2A](https://db.mhzlabs.com/components/search?part=972) | AVX Corp. | Capacitor | 9 | KickSat-2 Sprite chipsats (2019) | Capacitor | 3 |
| [0805YC474KAT2A](https://db.mhzlabs.com/components/search?part=973) | AVX Corp. | Capacitor | 9 | KickSat-2 Sprite chipsats (2019) | Capacitor | 3 |
| [0805ZD106KAT2A](https://db.mhzlabs.com/components/search?part=974) | AVX Corp. | Capacitor | 9 | KickSat-2 Sprite chipsats (2019) | Capacitor | 3 |
| [C0402C100C8GACTU](https://db.mhzlabs.com/components/search?part=473) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 10p, package per footprint C_0402_1005Metric | 4 |
| [C0402C101J5GACAUTO](https://db.mhzlabs.com/components/search?part=744) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 100p | 5 |
| [C0402C102J3GACAUTO](https://db.mhzlabs.com/components/search?part=745) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 1n | 5 |
| [C0402C102K5GECAUTO7411](https://db.mhzlabs.com/components/search?part=474) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 1n, package per footprint C_0402_1005Metric | 4 |
| [C0402C102K8RACAUTO](https://db.mhzlabs.com/components/search?part=475) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 1n, package per footprint C_0402_1005Metric | 6 |
| [C0402C103K9RACTU](https://db.mhzlabs.com/components/search?part=476) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 10n, package per footprint C_0402_1005Metric | 6 |
| [C0402C104K4RACTU](https://db.mhzlabs.com/components/search?part=477) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 100n, package per footprint C_0402_1005Metric | 9 |
| [C0402C105K8PAC7411](https://db.mhzlabs.com/components/search?part=478) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 1u, package per footprint C_0402_1005Metric | 8 |
| [C0402C150J8HACTU](https://db.mhzlabs.com/components/search?part=584) | KEMET | Capacitor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 15pF | 5 |
| [C0402C181K5RACAUTO](https://db.mhzlabs.com/components/search?part=479) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 180p, package per footprint C_0402_1005Metric | 4 |
| [C0402C270J5GACAUTO](https://db.mhzlabs.com/components/search?part=746) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 27p | 5 |
| [C0402C330J4RACAUTO](https://db.mhzlabs.com/components/search?part=480) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 33p, package per footprint C_0402_1005Metric | 4 |
| [C0402C331K5RACAUTO](https://db.mhzlabs.com/components/search?part=481) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 330p, package per footprint C_0402_1005Metric | 4 |
| [C0402C332J5RECAUTO](https://db.mhzlabs.com/components/search?part=482) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 3300p, package per footprint C_0402_1005Metric | 4 |
| [C0402C473K4RACAUTO](https://db.mhzlabs.com/components/search?part=595) | KEMET | Capacitor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 47nF | 5 |
| [C0402C561J5GACAUTO](https://db.mhzlabs.com/components/search?part=747) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 560p | 5 |
| [C0603C100J1GACAUTO](https://db.mhzlabs.com/components/search?part=748) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 10p | 5 |
| [C0603C101K5HACAUTO](https://db.mhzlabs.com/components/search?part=749) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 100p | 5 |
| [C0603C102J3RACAUTO](https://db.mhzlabs.com/components/search?part=657) | KEMET | Capacitor | 9 | OreSat0 (Astra LV0009) (2022, success) | 1000pF ±5% 25V Ceramic Capacitor X7R 0603 (1608 Metric) | 3 |
| [C0603C102J5GAC3190](https://db.mhzlabs.com/components/search?part=908) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 1000 pF +/- 5%; 50 VDC; NP0; -55 - +125 C | 3 |
| [C0603C102J5RACAUTO](https://db.mhzlabs.com/components/search?part=750) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 1n | 5 |
| [C0603C102K8RACTU](https://db.mhzlabs.com/components/search?part=909) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 1nF | 3 |
| [C0603C103F3GACTU](https://db.mhzlabs.com/components/search?part=910) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 10nF | 3 |
| [C0603C103J3GECAUTO](https://db.mhzlabs.com/components/search?part=658) | KEMET | Capacitor | 9 | OreSat0 (Astra LV0009) (2022, success) | 10000pF ±10% 50V Ceramic Capacitor X7R 0603 (1608 Metric) | 3 |
| [C0603C103J5RACAUTO](https://db.mhzlabs.com/components/search?part=751) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 10n | 5 |
| [C0603C103K9RACTU](https://db.mhzlabs.com/components/search?part=617) | KEMET | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 10nF | 7 |
| [C0603C104J4RACTU](https://db.mhzlabs.com/components/search?part=316) | KEMET | Capacitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Ceramic capacitor, 0.1uF, 16V, X7R, +/-5%, 1608 metric | 2 |
| [C0603C104K4RACTU](https://db.mhzlabs.com/components/search?part=361) | KEMET | Capacitor | 9 | UPSat (2017, success) | Ceramic capacitor, 100nF, 0603 | 2 |
| [C0603C104K5RACAUTO](https://db.mhzlabs.com/components/search?part=752) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 100n | 5 |
| [C0603C104K5RAL](https://db.mhzlabs.com/components/search?part=856) | Kemet | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Multilayer Ceramic Capacitors MLCC - SMD/SMT 50V 0.1uF 0603 X7R 10% | 3 |
| [C0603C104K8RACAUTO](https://db.mhzlabs.com/components/search?part=911) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 100nF | 3 |
| [C0603C104K8RACTU](https://db.mhzlabs.com/components/search?part=226) | KEMET | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 0.1uF, 10V, X7R, 0603 | 1 |
| [C0603C104K9RACTU](https://db.mhzlabs.com/components/search?part=483) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 100n, package per footprint C_0603_1608Metric | 8 |
| [C0603C105K8RACTU](https://db.mhzlabs.com/components/search?part=912) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 1uF | 3 |
| [C0603C180F5GACAUTO](https://db.mhzlabs.com/components/search?part=753) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 18p | 5 |
| [C0603C200J5GACAUTO](https://db.mhzlabs.com/components/search?part=656) | KEMET | Capacitor | 9 | OreSat0 (Astra LV0009) (2022, success) | 20pF ±5% 50V Ceramic Capacitor C0G, NP0 0603 (1608 Metric) | 3 |
| [C0603C221J5GAC3190](https://db.mhzlabs.com/components/search?part=913) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 220 pF +/- 5%; 50 VDC; NP0; -55 - +125 C | 3 |
| [C0603C223K1RACAUTO](https://db.mhzlabs.com/components/search?part=754) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 22n | 5 |
| [C0603C225K8RACTU](https://db.mhzlabs.com/components/search?part=914) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 2.2uF | 3 |
| [C0603C330K4RAC7867](https://db.mhzlabs.com/components/search?part=417) | KEMET | Capacitor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Ceramic capacitor, 33pF, 1608, +/-10%, 16V | 5 |
| [C0603C472K5RACAUTO](https://db.mhzlabs.com/components/search?part=755) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 4.7n | 5 |
| [C0603C473K5RACAUTO](https://db.mhzlabs.com/components/search?part=756) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 47n | 5 |
| [C0805C104Z3VACTU](https://db.mhzlabs.com/components/search?part=235) | KEMET | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 0.1uF, 25V, Y5V, 0805 | 2 |
| [C0805C180J5GAC-TU](https://db.mhzlabs.com/components/search?part=232) | KEMET | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 18pF, 50V, C0G/NP0, 0805 | 2 |
| [C0805C473J3GACTU](https://db.mhzlabs.com/components/search?part=857) | KEMET | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 0.047µF 25V Ceramic Capacitor C0G, NP0 0805 | 3 |
| [C0805C474K5RACTU](https://db.mhzlabs.com/components/search?part=858) | KEMET | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 0.47µF 50V Ceramic Capacitor X7R 0805 | 3 |
| [CBR04C101J3GAC](https://db.mhzlabs.com/components/search?part=485) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 100p, package per footprint C_0402_1005Metric | 7 |
| [CBR04C120F3GAC](https://db.mhzlabs.com/components/search?part=486) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 12p, package per footprint C_0402_1005Metric | 4 |
| [CBR04C180J5GACAUTO](https://db.mhzlabs.com/components/search?part=757) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 18p | 5 |
| [CBR04C220J5GACAUTO](https://db.mhzlabs.com/components/search?part=758) | KEMET | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 22p | 5 |
| [CBR04C829B5GAC](https://db.mhzlabs.com/components/search?part=487) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 8.2p, package per footprint C_0402_1005Metric | 4 |
| [CBR06C101F5GAC](https://db.mhzlabs.com/components/search?part=608) | KEMET | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 100pF | 7 |
| [CBR06C110F5GAC](https://db.mhzlabs.com/components/search?part=618) | KEMET | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 11pF | 6 |
| [CBR06C120FAGAC](https://db.mhzlabs.com/components/search?part=629) | KEMET | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | NP | 7 |
| [CBR06C399B5GAC](https://db.mhzlabs.com/components/search?part=915) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 3.9 +/- 0.1 pF; 50 VDC; NP0; -55 - +125 C | 3 |
| [CBR06C409B5GAC](https://db.mhzlabs.com/components/search?part=916) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 4.0 +/- 0.1 pF; 50 VDC; NP0; -55 - +125 C | 3 |
| [CBR06C439B5GAC](https://db.mhzlabs.com/components/search?part=612) | KEMET | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 4.3pF | 6 |
| [CBR06C499B5GAC](https://db.mhzlabs.com/components/search?part=917) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 4.9 +/- 0.1 pF; 50 VDC; NP0; -55 - +125 C | 3 |
| [CBR06C519B5GAC](https://db.mhzlabs.com/components/search?part=610) | KEMET | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 5.1pF | 6 |
| [CBR06C529B5GAC](https://db.mhzlabs.com/components/search?part=918) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 5.2 +/- 0.1 pF; 50 VDC; NP0; -55 - +125 C | 3 |
| [CBR06C569B5GAC](https://db.mhzlabs.com/components/search?part=609) | KEMET | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 5.6pF | 6 |
| [CBR06C609B5GAC](https://db.mhzlabs.com/components/search?part=919) | KEMET | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 6.0 +/- 0.1 pF; 50 VDC; NP0; -55 - +125 C | 3 |
| [CGB3B3X6S1A105K055AB](https://db.mhzlabs.com/components/search?part=632) | KEMET | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 1uF | 7 |
| [F920J106MPA](https://db.mhzlabs.com/components/search?part=874) | KEMET | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 10µF Molded Tantalum Cap 6.3V 0805 | 3 |
| [T495C106K035ATE400](https://db.mhzlabs.com/components/search?part=556) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 10u, package per footprint CP_EIA-6032-28_Kemet-C | 4 |
| [TAJA475K016R](https://db.mhzlabs.com/components/search?part=559) | KEMET | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 4.7u, package per footprint CP_EIA-3216-18_Kemet-A | 4 |
| [06035C104K4T4A](https://db.mhzlabs.com/components/search?part=902) | KYOCERA AVX | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 0.1 uF +/- 10%; 50 VDC; X7R; -55 - +125 C | 3 |
| [F921C105MPA](https://db.mhzlabs.com/components/search?part=234) | Kyocera AVX | Capacitor | 9 | Quetzal-1 (2020, success) | Tantalum capacitor, 1uF, 16V, 20%, 0805 | 1 |
| [KGM05ACG1C180JH](https://db.mhzlabs.com/components/search?part=598) | KYOCERA AVX | Capacitor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 18pF | 5 |
| [TBJE227K016LBSZ0000](https://db.mhzlabs.com/components/search?part=824) | KYOCERA AVX | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 220u | 5 |
| [TPSP106M010R2000](https://db.mhzlabs.com/components/search?part=899) | KYOCERA AVX | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 10µF Molded Tantalum Capacitors 10V | 3 |
| [GCD188R71H102KA01D](https://db.mhzlabs.com/components/search?part=616) | Murata | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 1nF | 7 |
| [GCM155R71H223KA55D](https://db.mhzlabs.com/components/search?part=236) | Murata | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 0.022uF, 50V, X7R, 0402 | 1 |
| [GCM188R70J225KE22D](https://db.mhzlabs.com/components/search?part=359) | Murata | Capacitor | 9 | UPSat (2017, success) | Ceramic capacitor, 2.2uF, 0603 | 2 |
| [GCQ1555C1H8R2BB01D](https://db.mhzlabs.com/components/search?part=770) | Murata | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 8.2p | 5 |
| [GQM1875C2E120GB12D](https://db.mhzlabs.com/components/search?part=875) | Murata | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Multilayer Ceramic Capacitors MLCC - SMD/SMT 0603 12pF 250volts C0G 2% | 3 |
| [GRM1555C1H200JA01D](https://db.mhzlabs.com/components/search?part=580) | Murata | Capacitor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 20pF | 5 |
| [GRM1882C1H120JA01D](https://db.mhzlabs.com/components/search?part=416) | Murata | Capacitor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Ceramic capacitor, 12pF, 1608, C0G, -5%, 50V | 5 |
| [GRM1882C1H560JZ01D](https://db.mhzlabs.com/components/search?part=418) | Murata | Capacitor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Ceramic capacitor, 560pF, 1608, 50V | 5 |
| [GRM1885C1H621JA01D](https://db.mhzlabs.com/components/search?part=318) | Murata | Capacitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Ceramic capacitor, 620pF, 100V, C0G/NP0, +/-5%, 1608 metric | 2 |
| [GRM1885C2A200JA01D](https://db.mhzlabs.com/components/search?part=356) | Murata | Capacitor | 9 | UPSat (2017, success) | Ceramic capacitor, 20pF, C0G/NP0, 0603 | 2 |
| [GRM188C71A475KE11D](https://db.mhzlabs.com/components/search?part=319) | Murata | Capacitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Ceramic capacitor, 4.7uF, 10V, X7R, +/-10%, 1608 metric | 2 |
| [GRM188C80J226ME15D](https://db.mhzlabs.com/components/search?part=653) | Murata | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 22uF | 6 |
| [GRM188C81A106KA73D](https://db.mhzlabs.com/components/search?part=602) | Murata | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 10uF | 6 |
| [GRM188R60E476ME15D](https://db.mhzlabs.com/components/search?part=233) | Murata | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 47uF, 2.5V, X5R, 0603 | 1 |
| [GRM188R60J226MEA0D](https://db.mhzlabs.com/components/search?part=225) | Murata | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 22uF, 6.3V, X5R, 0603 | 1 |
| [GRM188R60J475KE19D](https://db.mhzlabs.com/components/search?part=603) | Murata | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 4.7uF | 8 |
| [GRM188R71C103KA01D](https://db.mhzlabs.com/components/search?part=415) | Murata | Capacitor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Ceramic capacitor, 10nF, 1608, X7R, +/-10%, 16V | 5 |
| [GRM188R71C105KA12J](https://db.mhzlabs.com/components/search?part=315) | Murata | Capacitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Ceramic capacitor, 1uF, 16V, X7R, +/-10%, 1608 metric | 2 |
| [GRM21BD71A226ME44L](https://db.mhzlabs.com/components/search?part=321) | Murata | Capacitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Ceramic capacitor, 22uF, 10V, X7R, +/-20%, 2012 metric | 2 |
| [GRM21BR60G336ME15L](https://db.mhzlabs.com/components/search?part=223) | Murata | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 33uF, 4V, X5R, 0805 | 1 |
| [GRM21BR61E226ME44L](https://db.mhzlabs.com/components/search?part=238) | Murata | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 22uF, 25V, X5R, 0805 | 1 |
| [GRM21BR71A106KE51L](https://db.mhzlabs.com/components/search?part=314) | Murata | Capacitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Ceramic capacitor, 10uF, 10V, X7R, +/-10%, 2012 metric | 2 |
| [GRM32EC70J107ME15L](https://db.mhzlabs.com/components/search?part=320) | Murata | Capacitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Ceramic capacitor, 100uF, 6.3V, X7R, +/-20%, 3225 metric | 2 |
| [GCJ188C70J475KE02D](https://db.mhzlabs.com/components/search?part=930) | Murata Electronics | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 4.7uF | 3 |
| [GCM188R71E105KA64J](https://db.mhzlabs.com/components/search?part=931) | Murata Electronics | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 1 uF +/- 10%; 25 VDC; X7R; -55 - +125 C | 3 |
| [GCM188R72A472KA37D](https://db.mhzlabs.com/components/search?part=525) | Murata Electronics | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 4.7u, package per footprint C_0603_1608Metric | 4 |
| [GCQ1555C1H3R0CB01D](https://db.mhzlabs.com/components/search?part=768) | Murata Electronics | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 3p | 5 |
| [GCQ1555C1H3R9WB01D](https://db.mhzlabs.com/components/search?part=769) | Murata Electronics | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 3.9p | 5 |
| [GJM1555C1H2R0WB01D](https://db.mhzlabs.com/components/search?part=526) | Murata Electronics | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 2p, package per footprint C_0402_1005Metric | 4 |
| [GJM1555C1H330FB01D](https://db.mhzlabs.com/components/search?part=527) | Murata Electronics | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 33p, package per footprint C_0402_1005Metric | 4 |
| [GJM1555C1H3R3WB01D](https://db.mhzlabs.com/components/search?part=528) | Murata Electronics | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 3.3p, package per footprint C_0402_1005Metric | 4 |
| [GJM1555C1H4R0BB01D](https://db.mhzlabs.com/components/search?part=932) | Murata Electronics | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 4pF | 3 |
| [GRM1555C1H8R0DA01D](https://db.mhzlabs.com/components/search?part=933) | Murata Electronics | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 8pF | 3 |
| [GRM1885C1E102JA01D](https://db.mhzlabs.com/components/search?part=529) | Murata Electronics | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 1000p, package per footprint C_0603_1608Metric | 5 |
| [GRM21BR61A226ME44L](https://db.mhzlabs.com/components/search?part=530) | Murata Electronics | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 22u, package per footprint C_0805_2012Metric | 5 |
| [GRM32EE70J107ME15L](https://db.mhzlabs.com/components/search?part=934) | Murata Electronics | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 100uF | 3 |
| [GRT188C71E225KE13D](https://db.mhzlabs.com/components/search?part=772) | Murata Electronics | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 2.2u | 5 |
| [GRT188R71E105KE13D](https://db.mhzlabs.com/components/search?part=773) | Murata Electronics | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 1u | 5 |
| [GRT21BC71E106KE13K](https://db.mhzlabs.com/components/search?part=774) | Murata Electronics | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 10u | 5 |
| [GRT21BR61C226ME13L](https://db.mhzlabs.com/components/search?part=663) | Murata Electronics | Capacitor | 9 | OreSat0 (Astra LV0009) (2022, success) | 22µF ±20% 16V Ceramic Capacitor X5R 0805 (2012 Metric) | 3 |
| [GRT32ER60J107ME13L](https://db.mhzlabs.com/components/search?part=775) | Murata Electronics | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 100u | 5 |
| [CL05A106MP8NUB8](https://db.mhzlabs.com/components/search?part=576) | Samsung | Capacitor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 10uF | 5 |
| [CL10A105KP8NNNC](https://db.mhzlabs.com/components/search?part=221) | Samsung | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 1uF, 10V, X5R, 0603 | 1 |
| [CL10A106MQ8NNNC](https://db.mhzlabs.com/components/search?part=228) | Samsung | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 10uF, 6.3V, X5R, 0603 | 1 |
| [CL10B474KA8NFNC](https://db.mhzlabs.com/components/search?part=227) | Samsung | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 0.47uF, 25V, X7R, 0603 | 1 |
| [CL10C102JB8NNNC](https://db.mhzlabs.com/components/search?part=224) | Samsung | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 1000pF, 50V, C0G/NP0, 0603 | 1 |
| [CL21A226MQQNNNE](https://db.mhzlabs.com/components/search?part=222) | Samsung | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 22uF, 6.3V, X5R, 0805 | 1 |
| [CL10B332KB8SFNC](https://db.mhzlabs.com/components/search?part=414) | Samsung Electro-Mechanics | Capacitor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Ceramic capacitor, 3300pF, 1608, +/-10%, 50V | 5 |
| [CL21B103KAANNNC](https://db.mhzlabs.com/components/search?part=865) | Samsung Electro-Mechanics | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | CAP CER 0.01uF 25V 10% X7R 0805 | 3 |
| [CL21C120FBANNNC](https://db.mhzlabs.com/components/search?part=866) | Samsung Electro-Mechanics | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 12pF 50V Ceramic Capacitor C0G, NP0 0805 | 3 |
| [AMK063ABJ105MP-F](https://db.mhzlabs.com/components/search?part=1004) | Taiyo Yuden | Capacitor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 1uf | 3 |
| [AMK107BBJ106MK-T](https://db.mhzlabs.com/components/search?part=1005) | Taiyo Yuden | Capacitor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 10uf | 3 |
| [EMK107B7224KA-T](https://db.mhzlabs.com/components/search?part=229) | Taiyo Yuden | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 0.22uF, 16V, X7R, 0603 | 1 |
| [EMK107SD103KA-T](https://db.mhzlabs.com/components/search?part=1009) | Taiyo Yuden | Capacitor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 1nf | 3 |
| [EMK212BB7106KG-T](https://db.mhzlabs.com/components/search?part=510) | Taiyo Yuden | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 10u, package per footprint C_0805_2012Metric | 6 |
| [LMK105B7474KV-F](https://db.mhzlabs.com/components/search?part=536) | Taiyo Yuden | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 470n, package per footprint C_0402_1005Metric | 4 |
| [LMK212BJ106KG-T](https://db.mhzlabs.com/components/search?part=230) | Taiyo Yuden | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 10uF, 10V, X5R, 0805 | 3 |
| [MAASH105SB7472KFCA01](https://db.mhzlabs.com/components/search?part=540) | Taiyo Yuden | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 4.7u, package per footprint C_0402_1005Metric | 4 |
| [TMK107BJ104KAHT](https://db.mhzlabs.com/components/search?part=659) | Taiyo Yuden | Capacitor | 9 | OreSat0 (Astra LV0009) (2022, success) | 0.1µF ±10% 25V Ceramic Capacitor X5R 0603 (1608 Metric) | 3 |
| [TMK107BJ105KAHT](https://db.mhzlabs.com/components/search?part=661) | Taiyo Yuden | Capacitor | 9 | OreSat0 (Astra LV0009) (2022, success) | 1µF ±10% 25V Ceramic Capacitor X5R 0603 (1608 Metric) | 3 |
| [TMK107BJ474KAHT](https://db.mhzlabs.com/components/search?part=660) | Taiyo Yuden | Capacitor | 9 | OreSat0 (Astra LV0009) (2022, success) | 0.47 µF ±10% 25V Ceramic Capacitor X5R 0603 (1608 Metric) | 3 |
| [TMK212BBJ106KGHT](https://db.mhzlabs.com/components/search?part=662) | Taiyo Yuden | Capacitor | 9 | OreSat0 (Astra LV0009) (2022, success) | 10µF ±10% 25V Ceramic Capacitor X5R 0805 (2012 Metric) | 3 |
| [TMK325B7226KMHP](https://db.mhzlabs.com/components/search?part=832) | Taiyo Yuden | Capacitor | 9 | OreSat0.5 (Transporter-11) (2024) | 22u | 5 |
| [C1608C0G1E472J080AA](https://db.mhzlabs.com/components/search?part=317) | TDK | Capacitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Ceramic capacitor, 4700pF, 25V, C0G/NP0, +/-5%, 1608 metric | 2 |
| [C1608X5R1A156M080AC](https://db.mhzlabs.com/components/search?part=1006) | TDK | Capacitor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 15uf | 3 |
| [C1608X7R1H474K080AE](https://db.mhzlabs.com/components/search?part=859) | TDK | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Multilayer Ceramic Capacitors MLCC - SMD/SMT SOFT 0603 50V 0.47uF X7R 10% T: 0.85mm | 3 |
| [C1608X7S0J106M080AC](https://db.mhzlabs.com/components/search?part=366) | TDK | Capacitor | 9 | UPSat (2017, success) | Ceramic capacitor, 10uF, 0603 | 2 |
| [C2012X5R1E685K125AC](https://db.mhzlabs.com/components/search?part=484) | TDK | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 6.8u, package per footprint C_0805_2012Metric | 4 |
| [C2012X7R1C225K125AB](https://db.mhzlabs.com/components/search?part=860) | TDK | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 2.2µF 16V Ceramic Capacitor X7R 0805 | 3 |
| [C2012X7R1H104K085AA](https://db.mhzlabs.com/components/search?part=231) | TDK | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 0.1uF, 50V, X7R, 0805 | 2 |
| [C3225X7R1C226K250AC](https://db.mhzlabs.com/components/search?part=861) | TDK | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 22µF 16V Ceramic Capacitor X7R 1210 | 3 |
| [CGA2B2X7R1H222K050BA](https://db.mhzlabs.com/components/search?part=489) | TDK | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 2.2n, package per footprint C_0402_1005Metric | 5 |
| [CGA2B3X5R1H104K050BB](https://db.mhzlabs.com/components/search?part=490) | TDK | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 100n, package per footprint C_0402_1005Metric | 4 |
| [CGA3E1X7R0J225K080AC](https://db.mhzlabs.com/components/search?part=921) | TDK | Capacitor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 2.2 uF +/- 10%; 6.3 VDC; X7R; -55 - +125 C | 3 |
| [CGA4J2C0G1H223J125AA](https://db.mhzlabs.com/components/search?part=864) | TDK | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 0.022µF ±5% 50V Ceramic Capacitor C0G, NP0 0805 | 3 |
| [VJ0603A6R8DXAPW1BC](https://db.mhzlabs.com/components/search?part=354) | Vishay | Capacitor | 9 | UPSat (2017, success) | Ceramic capacitor, 6.8pF, 0603 | 2 |
| [VJ0603D221KXAAJ](https://db.mhzlabs.com/components/search?part=611) | Vishay | Capacitor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 220pF | 7 |
| [VJ0603Y103KXAAC](https://db.mhzlabs.com/components/search?part=358) | Vishay | Capacitor | 9 | UPSat (2017, success) | Ceramic capacitor, 10nF, 0603 | 2 |
| [885012005015](https://db.mhzlabs.com/components/search?part=582) | Wurth Elektronik | Capacitor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 220pF | 5 |
| [CC0805JRNPO9BN180](https://db.mhzlabs.com/components/search?part=862) | Yageo | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 18pF 50V Ceramic Capacitor C0G, NP0 0805 | 3 |
| [CC0805KKX7R7BB105](https://db.mhzlabs.com/components/search?part=237) | Yageo | Capacitor | 9 | Quetzal-1 (2020, success) | Ceramic capacitor, 1uF, 16V, X7R, 0805 | 1 |
| [CC0805KRX7R8BB104](https://db.mhzlabs.com/components/search?part=863) | Yageo | Capacitor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | CAP CER 0.1UF 25V 10% X7R 0805 | 3 |
| [CC1206KKX7R7BB225](https://db.mhzlabs.com/components/search?part=488) | Yageo | Capacitor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Ceramic/tantalum chip capacitor, 2.2u, package per footprint C_1206_3216Metric | 4 |
| [ABM3-12.000MHZ-D2Y-T](https://db.mhzlabs.com/components/search?part=373) | Abracon | Crystal | 9 | UPSat (2017, success) | Crystal, 12MHz | 3 |
| [ABM7-8.000MHZ-D2Y-T](https://db.mhzlabs.com/components/search?part=241) | Abracon | Crystal | 9 | Quetzal-1 (2020, success) | Crystal, 8.0000 MHz, 18pF load, SMD | 2 |
| [ABM8X-102-32.000MHZ-T](https://db.mhzlabs.com/components/search?part=851) | Abracon | Crystal | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 32MHz ±10ppm Crystal 10pF 60 Ohm -40°C ~ 125°C Surface Mount 4-SMD | 3 |
| [ABS06-32.768KHZ-T](https://db.mhzlabs.com/components/search?part=852) | Abracon | Crystal | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Crystals 32.768KHz 20ppm 12.5pF -40C +85C | 3 |
| [ABS07-32.768KHZ-7-T](https://db.mhzlabs.com/components/search?part=642) | Abracon | Crystal | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 32768Hz | 6 |
| [ABS07-32.768KHZ-T](https://db.mhzlabs.com/components/search?part=737) | Abracon LLC | Crystal | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [CX5032GA08000H0PST02](https://db.mhzlabs.com/components/search?part=451) | AVX Corp / Kyocera Corp | Crystal | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | 8MHz crystal, 2-pin SMD (5032) | 5 |
| [ST3215SB32768H5HPWAA](https://db.mhzlabs.com/components/search?part=984) | AVX Corp./Kyocera Corp. | Crystal | 9 | KickSat-2 Sprite chipsats (2019) | Oscillator | 3 |
| [ECS-240-12-30BQ-AEN-TR](https://db.mhzlabs.com/components/search?part=763) | ECS Inc | Crystal | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [ABS07-32.768KHZ-7-T](https://db.mhzlabs.com/components/search?part=372) | ECS Inc. | Crystal | 9 | UPSat (2017, success) | Crystal, 32.768kHz | 3 |
| [ECS-.327-12.5-34S-TR](https://db.mhzlabs.com/components/search?part=872) | ECS Inc. | Crystal | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | 32.768kHz ±20ppm Crystal 12.5pF 70 kOhm -40°C ~ 125°C Surface Mount 2-SMD | 3 |
| [ECS-.327-6-34QCS-TR](https://db.mhzlabs.com/components/search?part=925) | ECS Inc. | Crystal | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 32.768kHz | 3 |
| [ECS-160-10-36Q-ES-TR](https://db.mhzlabs.com/components/search?part=705) | ECS Inc. | Crystal | 9 | OreSat0 (Astra LV0009) (2022, success) | 16MHz ±30ppm Crystal 10pF 80 Ohms 4-SMD, No Lead | 3 |
| [ECS-240-10-47Q-CES-TR](https://db.mhzlabs.com/components/search?part=926) | ECS Inc. | Crystal | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 24MHz | 3 |
| [ECS-TXO-5032-120-TR](https://db.mhzlabs.com/components/search?part=386) | ECS Inc. | Crystal | 9 | UPSat (2017, success) | TCXO (temperature-compensated crystal oscillator) | 2 |
| [FA-128](https://db.mhzlabs.com/components/search?part=396) | Epson | Crystal | 9 | UPSat (2017, success) | Crystal unit (fundamental) | 2 |
| [TG-5021CG](https://db.mhzlabs.com/components/search?part=393) | Epson | Crystal | 9 | UPSat (2017, success) | TCXO (temperature-compensated crystal oscillator) | 2 |
| [OV-7604-C7-STD-020](https://db.mhzlabs.com/components/search?part=444) | Micro Crystal | Crystal | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | TCXO/oscillator module, SMD | 5 |
| [CSTNR4M00GH5L000R0](https://db.mhzlabs.com/components/search?part=870) | Murata | Crystal | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Resonators 4.0000MHz 39pF SMD CHP Resntr Tol 0.07% | 3 |
| [CSTCE8M00G55A-R0](https://db.mhzlabs.com/components/search?part=1008) | Murata Electronics | Crystal | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 8MHz | 3 |
| [BLE32PN300SN1L](https://db.mhzlabs.com/components/search?part=853) | Murata | Ferrite Bead | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Ferrite Beads 1210 30ohms10A +/-10ohms | 3 |
| [BLM15HG102SN1D](https://db.mhzlabs.com/components/search?part=397) | Murata | Ferrite Bead | 9 | UPSat (2017, success) | Ferrite bead, 1000 Ohm @ 100MHz, 0402 | 2 |
| [BLM18AG331SN1D](https://db.mhzlabs.com/components/search?part=376) | Murata | Ferrite Bead | 9 | UPSat (2017, success) | Ferrite bead, 330 Ohm @ 100MHz | 2 |
| [BLM18KG331SN1D](https://db.mhzlabs.com/components/search?part=472) | Murata Electronics | Ferrite Bead | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Murata ferrite bead, 330 Ohm @ 100MHz, 0603 | 4 |
| [BLM21PG300SN1D](https://db.mhzlabs.com/components/search?part=854) | Murata Electronics | Ferrite Bead | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | FERRITE BEAD 30 OHM 0805 1LN | 3 |
| [BLM21PG331SN1D](https://db.mhzlabs.com/components/search?part=740) | Murata Electronics | Ferrite Bead | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [MMZ1608R601ATD25](https://db.mhzlabs.com/components/search?part=543) | TDK | Ferrite Bead | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | TDK ferrite bead, 600 Ohm @ 100MHz, 0603 | 4 |
| [ILHB0603ER600V](https://db.mhzlabs.com/components/search?part=627) | Vishay | Ferrite Bead | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | Ferrite_Bead | 6 |
| [742792662](https://db.mhzlabs.com/components/search?part=903) | Wurth Elektronik | Ferrite Bead | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | Ferrite bead; 1 kOhm impedance; 600 mA max. DC current; 25%; -55 - +125 C | 3 |
| [742792664](https://db.mhzlabs.com/components/search?part=623) | Wurth Elektronik | Ferrite Bead | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | Ferrite_Bead | 7 |
| [1206L150/12SLYR](https://db.mhzlabs.com/components/search?part=668) | Littelfuse Inc. | Fuse | 9 | OreSat0 (Astra LV0009) (2022, success) | Polymeric PTC Resettable Fuse 12V 1.5A Ih Surface Mount 1206 (3216 Metric), Concave | 3 |
| [1206L500/12SLPR](https://db.mhzlabs.com/components/search?part=667) | Littelfuse Inc. | Fuse | 9 | OreSat0 (Astra LV0009) (2022, success) | Polymeric PTC Resettable Fuse 12V 5A Ih Surface Mount 1206 (3216 Metric), Concave | 3 |
| [AISC-0402-47NG-T](https://db.mhzlabs.com/components/search?part=464) | ABRACON | Inductor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Power/RF inductor, 47n, package per footprint L_0402_1005Metric | 4 |
| [AISC-0402-5N6G-T](https://db.mhzlabs.com/components/search?part=465) | ABRACON | Inductor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Power/RF inductor, 5.6n, package per footprint L_0402_1005Metric | 4 |
| [ASPI-0520LR-2R2M-T2](https://db.mhzlabs.com/components/search?part=466) | ABRACON | Inductor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Abracon shielded power inductor, 2.2uH, low-profile SMD | 4 |
| [SRR1206-100ML](https://db.mhzlabs.com/components/search?part=239) | Bourns | Inductor | 9 | Quetzal-1 (2020, success) | Fixed power inductor, 10uH, 3.3A, 35 mOhm DCR, SMD | 1 |
| [0402CS-3N9XGL](https://db.mhzlabs.com/components/search?part=728) | Coilcraft | Inductor | 9 | OreSat0.5 (Transporter-11) (2024) | 3.9n | 5 |
| [0402DC-68NXJRW](https://db.mhzlabs.com/components/search?part=453) | Coilcraft | Inductor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Power/RF inductor, 68n, package per footprint L_0402_1005Metric | 4 |
| [0603CT-5N6XJLW](https://db.mhzlabs.com/components/search?part=636) | Coilcraft | Inductor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 5.6nH | 6 |
| [0603HC-12NXJLU](https://db.mhzlabs.com/components/search?part=638) | Coilcraft | Inductor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 12nH | 6 |
| [0603HP-15NXJLU](https://db.mhzlabs.com/components/search?part=637) | Coilcraft | Inductor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 15nH | 6 |
| [0603HP-22NXJLU](https://db.mhzlabs.com/components/search?part=619) | Coilcraft | Inductor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 22nH | 7 |
| [0603HP-4N7XGLW](https://db.mhzlabs.com/components/search?part=607) | Coilcraft | Inductor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 4.7nH | 6 |
| [36501JR10J](https://db.mhzlabs.com/components/search?part=604) | Coilcraft | Inductor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 100nH | 6 |
| [LQW15AN18NJ80D](https://db.mhzlabs.com/components/search?part=539) | Coilcraft | Inductor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Power/RF inductor, 18n, package per footprint L_0402_1005Metric | 4 |
| [XFL4020-152MEB](https://db.mhzlabs.com/components/search?part=240) | Coilcraft | Inductor | 9 | Quetzal-1 (2020, success) | Fixed power inductor, 1.5uH, 9.1A, 15.8 mOhm DCR, SMD | 1 |
| [0402HP-18NXGL](https://db.mhzlabs.com/components/search?part=729) | Delta Electronics/Components | Inductor | 9 | OreSat0.5 (Transporter-11) (2024) | 18n | 5 |
| [ECS-MPI4040R3-3R3-R](https://db.mhzlabs.com/components/search?part=764) | ECS | Inductor | 9 | OreSat0.5 (Transporter-11) (2024) | 3.3u | 5 |
| [ECS-MPI4040R4-6R8-R](https://db.mhzlabs.com/components/search?part=673) | ECS Inc. | Inductor | 9 | OreSat0 (Astra LV0009) (2022, success) | 6.8µH Shielded  Inductor 2.4A 91mOhm Nonstandard | 3 |
| [L-07W18NGV4T](https://db.mhzlabs.com/components/search?part=532) | Johanson Technology | Inductor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Power/RF inductor, 18n, package per footprint L_0402_1005Metric | 4 |
| [DFE18SANR47ME0L](https://db.mhzlabs.com/components/search?part=652) | Murata | Inductor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 470nH | 6 |
| [FDVE1040-H-3R3M=P3](https://db.mhzlabs.com/components/search?part=324) | Murata | Inductor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Fixed power inductor, 3.3uH, 9A rated | 2 |
| [LQG15WZ43NG02D](https://db.mhzlabs.com/components/search?part=589) | Murata | Inductor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 43 nH | 5 |
| [LQW15AN18NJ00D](https://db.mhzlabs.com/components/search?part=590) | Murata | Inductor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 18nH | 5 |
| [LQW15AN8N2J80D](https://db.mhzlabs.com/components/search?part=573) | Murata | Inductor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 8.2nH | 5 |
| [LQW18AN27NJ8ZD](https://db.mhzlabs.com/components/search?part=605) | Murata | Inductor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 27nH | 6 |
| [LQW18AN43NJ8ZD](https://db.mhzlabs.com/components/search?part=606) | Murata | Inductor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 43nH | 6 |
| [LQW18AN68NJ8ZD](https://db.mhzlabs.com/components/search?part=586) | Murata | Inductor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 68nH | 5 |
| [LQG15WZ3N2B02D](https://db.mhzlabs.com/components/search?part=537) | Murata Electronics | Inductor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Power/RF inductor, 3.2n, package per footprint L_0402_1005Metric | 4 |
| [LQG15WZR12J02D](https://db.mhzlabs.com/components/search?part=538) | Murata Electronics | Inductor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Power/RF inductor, 120n, package per footprint L_0402_1005Metric | 5 |
| [LQW15AN4N1B00D](https://db.mhzlabs.com/components/search?part=777) | Murata Electronics | Inductor | 9 | OreSat0.5 (Transporter-11) (2024) | 4.1n | 5 |
| [LQW18AN10NG00D](https://db.mhzlabs.com/components/search?part=778) | Murata Electronics | Inductor | 9 | OreSat0.5 (Transporter-11) (2024) | 10n | 5 |
| [LQW18AN10NG80D](https://db.mhzlabs.com/components/search?part=938) | Murata Electronics | Inductor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 10 nH +/- 2%; 1.6 A; 52 mOhm; -55 - +125 C | 3 |
| [LQW18AN22NG0ZD](https://db.mhzlabs.com/components/search?part=779) | Murata Electronics | Inductor | 9 | OreSat0.5 (Transporter-11) (2024) | 22n | 5 |
| [LQW18AN28NG80D](https://db.mhzlabs.com/components/search?part=939) | Murata Electronics | Inductor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 28 nH +/- 2%; 1.2 A; 98 mOhm; -55 - +125 C | 3 |
| [LQW18AN68NG8ZD](https://db.mhzlabs.com/components/search?part=780) | Murata Electronics | Inductor | 9 | OreSat0.5 (Transporter-11) (2024) | 68n | 5 |
| [LQW18ANR10G80D](https://db.mhzlabs.com/components/search?part=940) | Murata Electronics | Inductor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 100 nH +/- 2%; 0.49 A; 630 mOhm; -55 - +125 C | 3 |
| [LQW2BAN22NG00L](https://db.mhzlabs.com/components/search?part=781) | Murata Electronics | Inductor | 9 | OreSat0.5 (Transporter-11) (2024) | 22n | 5 |
| [PE-0402CC120JTT](https://db.mhzlabs.com/components/search?part=981) | Pulse Electronics Corp. | Inductor | 9 | KickSat-2 Sprite chipsats (2019) | Inductors | 3 |
| [CDRH3D28NP-4R7NC](https://db.mhzlabs.com/components/search?part=421) | Sumida | Inductor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Power inductor, 4.7uH, 3.8x3.8mm, 3.4A | 5 |
| [NRS5040T100MMGJV](https://db.mhzlabs.com/components/search?part=1017) | Taiyo Yuden | Inductor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 10uH | 3 |
| [MHQ1005P4N7BTD25](https://db.mhzlabs.com/components/search?part=541) | TDK | Inductor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Power/RF inductor, DNP, 4.7n, package per footprint L_0402_1005Metric | 4 |
| [SPM5020T-1R0M](https://db.mhzlabs.com/components/search?part=420) | TDK | Inductor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Power inductor, 1uH, 5.6x5.3mm, 8.6A (9.6A sat) | 5 |
| [IFSC1008ABER2R2M01](https://db.mhzlabs.com/components/search?part=935) | Vishay | Inductor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 2.2uH | 3 |
| [IHLP2525CZER150M8A](https://db.mhzlabs.com/components/search?part=936) | Vishay | Inductor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 15uH | 3 |
| [74438357015](https://db.mhzlabs.com/components/search?part=419) | Wurth Elektronik | Inductor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Power inductor, 1.5uH, 4.0x4.0mm, 6.2A (8.5A sat) | 5 |
| [782853200](https://db.mhzlabs.com/components/search?part=460) | Wurth Elektronik | Inductor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Power/RF inductor, 0u, package per footprint L_0805_2012Metric | 4 |
| [ECS-TXO-2016-33-320](https://db.mhzlabs.com/components/search?part=647) | ECS Inc. | Oscillator | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | ECS-TXO-2016 | 6 |
| [ECS-TXO-2520](https://db.mhzlabs.com/components/search?part=509) | ECS Inc. | Oscillator | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | ECS Inc. TCXO/oscillator module, SMD 2.5x2.0mm | 4 |
| [KT1612A26000AAW19TBT](https://db.mhzlabs.com/components/search?part=615) | Epson Toyocom | Oscillator | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | KT1612A | 6 |
| [FOX924B-27](https://db.mhzlabs.com/components/search?part=929) | Fox Electronics | Oscillator | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | TCXO oscillator; 27 MHz; 3.3 V; 2.5 PPM; 15 pF; 6 mA; -30 - +85 C | 3 |
| [XLH535100.000000X](https://db.mhzlabs.com/components/search?part=568) | Renesas / IDT | Oscillator | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Renesas/IDT low-phase-noise quartz-based PLL oscillator module, 100 MHz | 4 |
| [TYETACSANF-26.000000](https://db.mhzlabs.com/components/search?part=840) | Taitien | Oscillator | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [7Z-26.000MDG-T](https://db.mhzlabs.com/components/search?part=976) | TXC Corporation | Oscillator | 9 | KickSat-2 Sprite chipsats (2019) | RF oscillator | 3 |
| [CR0402-FX-1003GLF](https://db.mhzlabs.com/components/search?part=492) | Bourns | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 100k, package per footprint R_0402_1005Metric | 7 |
| [CR0402-FX-3302GLF](https://db.mhzlabs.com/components/search?part=493) | Bourns | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 33k, package per footprint R_0402_1005Metric | 4 |
| [CR0603-FX-5363ELF](https://db.mhzlabs.com/components/search?part=494) | Bourns | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 536k, package per footprint R_0603_1608Metric | 4 |
| [CR0603-JW-104ELF](https://db.mhzlabs.com/components/search?part=249) | Bourns | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 100K, 5%, 1/10W, 0603 | 1 |
| [RK73B1JTTD101J](https://db.mhzlabs.com/components/search?part=338) | KOA Speer | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Resistor, 100 Ohm, 5%, 1608 metric | 2 |
| [RK73B1JTTD102J](https://db.mhzlabs.com/components/search?part=328) | KOA Speer | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Resistor, 1K, 5%, 1608 metric | 2 |
| [RK73B1JTTD103J](https://db.mhzlabs.com/components/search?part=330) | KOA Speer | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Resistor, 10K, 5%, 1608 metric | 2 |
| [RK73B1JTTD104J](https://db.mhzlabs.com/components/search?part=336) | KOA Speer | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Resistor, 100K, 5%, 1608 metric | 2 |
| [RK73B1JTTD152J](https://db.mhzlabs.com/components/search?part=438) | KOA Speer | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Chip resistor, 15K, +/-5%, 1608, 0.1W | 5 |
| [RK73H1JTTD1000F](https://db.mhzlabs.com/components/search?part=432) | KOA Speer | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Chip resistor, 100 Ohm, +/-1%, 1608, 0.125W | 5 |
| [RK73H1JTTD1002F](https://db.mhzlabs.com/components/search?part=329) | KOA Speer | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Precision resistor, 10K, 1%, 1608 metric | 2 |
| [RK73H1JTTD1003F](https://db.mhzlabs.com/components/search?part=331) | KOA Speer | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Precision resistor, 100K, 1%, 1608 metric | 2 |
| [RK73H1JTTD1004F](https://db.mhzlabs.com/components/search?part=429) | KOA Speer | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Chip resistor, 1M, +/-1%, 1608, 0.1W | 5 |
| [RK73H1JTTD1803F](https://db.mhzlabs.com/components/search?part=430) | KOA Speer | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Chip resistor, 180K, +/-1%, 1608, 0.1W | 5 |
| [RK73H1JTTD2001F](https://db.mhzlabs.com/components/search?part=437) | KOA Speer | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Chip resistor, 2.0K, +/-1%, 1608, 0.1W | 5 |
| [RK73H1JTTD4303F](https://db.mhzlabs.com/components/search?part=335) | KOA Speer | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Precision resistor, 430K, 1%, 1608 metric | 2 |
| [RK73H1JTTD56R0F](https://db.mhzlabs.com/components/search?part=552) | KOA Speer | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 56, package per footprint R_0603_1608Metric | 4 |
| [RK73H1JTTD7501F](https://db.mhzlabs.com/components/search?part=332) | KOA Speer | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Precision resistor, 7.5K, 1%, 1608 metric | 2 |
| [RK73H1JTTD8252F](https://db.mhzlabs.com/components/search?part=435) | KOA Speer | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Chip resistor, 82.5K, +/-1%, 1608, 0.1W | 5 |
| [RK73Z1JTTD](https://db.mhzlabs.com/components/search?part=434) | KOA Speer | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Chip resistor, 0 Ohm jumper, 1608 | 5 |
| [CR0805F81503G](https://db.mhzlabs.com/components/search?part=1007) | LIZ Electronics | Resistor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 150K | 3 |
| [CPF0402B18RE1](https://db.mhzlabs.com/components/search?part=491) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 18, package per footprint R_0402_1005Metric | 6 |
| [CRCW0402470RFKEDC](https://db.mhzlabs.com/components/search?part=503) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 470, package per footprint R_0402_1005Metric | 5 |
| [ERA-1AEB102C](https://db.mhzlabs.com/components/search?part=1010) | Panasonic | Resistor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 1k | 3 |
| [ERA-1AEB151C](https://db.mhzlabs.com/components/search?part=1011) | Panasonic | Resistor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 150mohm | 3 |
| [ERA-2AEB121X](https://db.mhzlabs.com/components/search?part=578) | Panasonic | Resistor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 120 | 5 |
| [ERA-2AEB820X](https://db.mhzlabs.com/components/search?part=511) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 82, package per footprint R_0402_1005Metric | 4 |
| [ERA-2AED331X](https://db.mhzlabs.com/components/search?part=512) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 330, package per footprint R_0402_1005Metric | 7 |
| [ERA-3AEB4991V](https://db.mhzlabs.com/components/search?part=433) | Panasonic | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Precision chip resistor, 4.99K, +/-0.1%, 1608 | 5 |
| [ERA6AEB5902V](https://db.mhzlabs.com/components/search?part=260) | Panasonic | Resistor | 9 | Quetzal-1 (2020, success) | Precision resistor, 59K, 0.1%, 1/8W, 0805 | 1 |
| [ERJ-1GNF4300C](https://db.mhzlabs.com/components/search?part=1012) | Panasonic | Resistor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 430kohm | 3 |
| [ERJ-1GNJ181C](https://db.mhzlabs.com/components/search?part=1013) | Panasonic | Resistor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 180kohm | 3 |
| [ERJ-2RHD4990X](https://db.mhzlabs.com/components/search?part=513) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 499, package per footprint R_0402_1005Metric | 5 |
| [ERJ-2RKF2202X](https://db.mhzlabs.com/components/search?part=514) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 22k, package per footprint R_0402_1005Metric | 4 |
| [ERJ-2RKF5102X](https://db.mhzlabs.com/components/search?part=515) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 51k, package per footprint R_0402_1005Metric | 4 |
| [ERJ-3BWFR033V](https://db.mhzlabs.com/components/search?part=436) | Panasonic | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Current-sense chip resistor, 0.033 Ohm, +/-1%, 1608, 0.333W | 5 |
| [ERJ-3EKF1200V](https://db.mhzlabs.com/components/search?part=516) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 120, package per footprint R_0603_1608Metric_Pad0.98x0.95mm_HandSolder | 4 |
| [ERJ-3EKF1963V](https://db.mhzlabs.com/components/search?part=517) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 196k, package per footprint R_0603_1608Metric | 4 |
| [ERJ-3EKF2943V](https://db.mhzlabs.com/components/search?part=518) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 294k, package per footprint R_0603_1608Metric | 4 |
| [ERJ3EKF7502V](https://db.mhzlabs.com/components/search?part=252) | Panasonic | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 75K, 1%, 1/10W, 0603 | 1 |
| [ERJ-6BWFR025V](https://db.mhzlabs.com/components/search?part=431) | Panasonic | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Current-sense chip resistor, 0.025 Ohm, +/-1%, 2012, 0.5W | 5 |
| [ERJ-L03KF50MV](https://db.mhzlabs.com/components/search?part=337) | Panasonic | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Current-sense resistor, 0.05 Ohm, 1%, 1608 metric | 2 |
| [ERJ-PA3F1603V](https://db.mhzlabs.com/components/search?part=927) | Panasonic | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 160k | 3 |
| [ERJ-PA3F5103V](https://db.mhzlabs.com/components/search?part=928) | Panasonic | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 510k | 3 |
| [ERJ-PB3B1801V](https://db.mhzlabs.com/components/search?part=633) | Panasonic | Resistor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 1.8K | 6 |
| [ERJ-PB3B2001V](https://db.mhzlabs.com/components/search?part=634) | Panasonic | Resistor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 2K | 6 |
| [ERJ-U03J104V](https://db.mhzlabs.com/components/search?part=519) | Panasonic | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 100k, package per footprint R_0603_1608Metric | 4 |
| [EXB-28V472JX](https://db.mhzlabs.com/components/search?part=593) | Panasonic | Resistor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 4.7k | 5 |
| [EXB-A10P103J](https://db.mhzlabs.com/components/search?part=765) | Panasonic Electronic Components | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 10k | 5 |
| [EXB-A10P473J](https://db.mhzlabs.com/components/search?part=766) | Panasonic Electronic Components | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 47k | 5 |
| [RF1419D](https://db.mhzlabs.com/components/search?part=579) | RFMi | Resistor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | - | 5 |
| [CSR1206-0R01F1](https://db.mhzlabs.com/components/search?part=679) | Riedon | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 10 mOhms ±1% 1W Chip Resistor 1206 (3216 Metric) Current Sense, Non-Inductive Metal Element | 3 |
| [ESR03EZPJ102](https://db.mhzlabs.com/components/search?part=244) | Rohm | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 1K, 5%, 1/4W, 0603 | 1 |
| [SFR03EZPF4702](https://db.mhzlabs.com/components/search?part=896) | Rohm | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Thick Film Resistors - SMD 0603 47Kohm 1% Anti-Sulfur AEC-Q200 | 3 |
| [UCR03EWPFSR024](https://db.mhzlabs.com/components/search?part=428) | ROHM | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Current-sense chip resistor, 0.025 Ohm, +/-1%, 1608, 0.25W | 5 |
| [RU1608FR100CS](https://db.mhzlabs.com/components/search?part=256) | Samsung | Resistor | 9 | Quetzal-1 (2020, success) | Current-sense resistor, 0.1 Ohm, 1%, 1/4W, 0603 | 1 |
| [CSR1206FTR100](https://db.mhzlabs.com/components/search?part=680) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 100 mOhms ±1% 0.5W, 1/2W Chip Resistor 1206 (3216 Metric) Current Sense Thick Film | 3 |
| [CSRN2010FK10L0](https://db.mhzlabs.com/components/search?part=248) | Stackpole Electronics | Resistor | 9 | Quetzal-1 (2020, success) | Current-sense resistor, 0.01 Ohm, 1%, 1W, 2010 | 1 |
| [RMCF0603FT100K](https://db.mhzlabs.com/components/search?part=689) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 100 kOhms ±5% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT100R](https://db.mhzlabs.com/components/search?part=682) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 100 Ohms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT10K0](https://db.mhzlabs.com/components/search?part=687) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 10 kOhms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT10R0](https://db.mhzlabs.com/components/search?part=681) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 10 Ohms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT1K00](https://db.mhzlabs.com/components/search?part=684) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 1 kOhms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT1M00](https://db.mhzlabs.com/components/search?part=692) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 1 MOhms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT20K0](https://db.mhzlabs.com/components/search?part=688) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 20 kOhms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT237K](https://db.mhzlabs.com/components/search?part=948) | Stackpole Electronics | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 237k | 3 |
| [RMCF0603FT2K70](https://db.mhzlabs.com/components/search?part=685) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 2.7 kOhms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT330K](https://db.mhzlabs.com/components/search?part=690) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 330 kOhms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT453K](https://db.mhzlabs.com/components/search?part=949) | Stackpole Electronics | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 453k | 3 |
| [RMCF0603FT470R](https://db.mhzlabs.com/components/search?part=683) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 470 Ohms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT4K70](https://db.mhzlabs.com/components/search?part=686) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 4.7 kOhms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT4M02](https://db.mhzlabs.com/components/search?part=950) | Stackpole Electronics | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 4M | 3 |
| [RMCF0603FT510K](https://db.mhzlabs.com/components/search?part=247) | Stackpole Electronics | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 510K, 1%, 1/10W, 0603 | 1 |
| [RMCF0603FT665K](https://db.mhzlabs.com/components/search?part=691) | Stackpole Electronics | Resistor | 9 | OreSat0 (Astra LV0009) (2022, success) | 665 kOhms ±1% 0.1W, 1/10W Chip Resistor 0603 (1608 Metric) Automotive AEC-Q200 Thick Film | 3 |
| [RMCF0603FT68K1](https://db.mhzlabs.com/components/search?part=255) | Stackpole Electronics | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 68.1K, 1%, 1/10W, 0603 | 1 |
| [RMCF0603FT6M04](https://db.mhzlabs.com/components/search?part=951) | Stackpole Electronics | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 6M | 3 |
| [RMCF0603JT10M0](https://db.mhzlabs.com/components/search?part=952) | Stackpole Electronics | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 10M | 3 |
| [RMCF0603ZT0R00](https://db.mhzlabs.com/components/search?part=246) | Stackpole Electronics | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 0 Ohm jumper, 1/10W, 0603 | 1 |
| [RNCF0603BKC1M00](https://db.mhzlabs.com/components/search?part=953) | Stackpole Electronics | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 1M | 3 |
| [RNCF0603BTE213K](https://db.mhzlabs.com/components/search?part=254) | Stackpole Electronics | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 213K, 0.1%, 1/10W, 0603 | 1 |
| [RNCF0603DTE178K](https://db.mhzlabs.com/components/search?part=954) | Stackpole Electronics | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 178k | 3 |
| [RNCF0603DTE330K](https://db.mhzlabs.com/components/search?part=955) | Stackpole Electronics | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 330k | 3 |
| [RNCP0603FTD10K0](https://db.mhzlabs.com/components/search?part=242) | Stackpole Electronics | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 10K, 1%, 1/8W, 0603 | 1 |
| [RNCP0805FTD1K00](https://db.mhzlabs.com/components/search?part=262) | Stackpole Electronics | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 1K, 1%, 1/4W, 0805 | 1 |
| [RPC0805JT100K](https://db.mhzlabs.com/components/search?part=264) | Stackpole Electronics | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 100K, 5%, 1/4W, 0805 | 1 |
| [RMCF0603FG1M00](https://db.mhzlabs.com/components/search?part=793) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 1M | 5 |
| [RMCF0603FT150R](https://db.mhzlabs.com/components/search?part=794) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 150 | 5 |
| [RMCF0603FT15K0](https://db.mhzlabs.com/components/search?part=795) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 15k | 5 |
| [RMCF0603FT22K0](https://db.mhzlabs.com/components/search?part=796) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 22k | 5 |
| [RMCF0603FT3K00](https://db.mhzlabs.com/components/search?part=797) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 3.0k | 5 |
| [RMCF0603FT40K2](https://db.mhzlabs.com/components/search?part=798) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 40.2k | 5 |
| [RMCF0603FT47K0](https://db.mhzlabs.com/components/search?part=799) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 47k | 5 |
| [RMCF0603FT499R](https://db.mhzlabs.com/components/search?part=800) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 499 | 5 |
| [RMCF0603FT4M70](https://db.mhzlabs.com/components/search?part=801) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 4.7M | 5 |
| [RMCF0603FT5K60](https://db.mhzlabs.com/components/search?part=802) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 5.6k | 5 |
| [RMCF0603FT75R0](https://db.mhzlabs.com/components/search?part=804) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 75 | 5 |
| [RMCF1206FT10R0](https://db.mhzlabs.com/components/search?part=806) | Stackpole Electronics Inc | Resistor | 9 | OreSat0.5 (Transporter-11) (2024) | 10 (1206) | 5 |
| [RG1005P-52R3-B-T5](https://db.mhzlabs.com/components/search?part=551) | Susumu | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 52.3, package per footprint R_0402_1005Metric | 5 |
| [RL1220S-R20-F](https://db.mhzlabs.com/components/search?part=894) | Susumu | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RES SMD 0.2 OHM 1% 1/3W 0805 | 3 |
| [RR1220P-103-D](https://db.mhzlabs.com/components/search?part=261) | Susumu | Resistor | 9 | Quetzal-1 (2020, success) | Precision resistor, 10K, 0.5%, 1/10W, 0805 | 1 |
| [CRGCQ0603F330K](https://db.mhzlabs.com/components/search?part=259) | TE Connectivity | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 330K, 1%, 1/10W, 0603 | 1 |
| [CRGCQ0603F33K](https://db.mhzlabs.com/components/search?part=250) | TE Connectivity | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 33K, 1%, 1/10W, 0603 | 1 |
| [RLP73N3AR091FTDF](https://db.mhzlabs.com/components/search?part=243) | TE Connectivity | Resistor | 9 | Quetzal-1 (2020, success) | Current-sense resistor, 0.091 Ohm, 1%, 2W, 2512 | 1 |
| [0603WAJ0624T5E](https://db.mhzlabs.com/components/search?part=1003) | UniOhm | Resistor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) | 10K | 3 |
| [CR0402-FX-1003GLF](https://db.mhzlabs.com/components/search?part=594) | Vishay | Resistor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 100k | 5 |
| [CRCW0402100RFKEDC](https://db.mhzlabs.com/components/search?part=495) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 100, package per footprint R_0402_1005Metric | 6 |
| [CRCW040210K0FKEDC](https://db.mhzlabs.com/components/search?part=496) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 10k, package per footprint R_0402_1005Metric | 7 |
| [CRCW040218K2FKED](https://db.mhzlabs.com/components/search?part=497) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 18.2k, package per footprint R_0402_1005Metric | 4 |
| [CRCW04021K00FKEDC](https://db.mhzlabs.com/components/search?part=498) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 1k, package per footprint R_0402_1005Metric | 7 |
| [CRCW040220K0JNEDC](https://db.mhzlabs.com/components/search?part=499) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 20k, package per footprint R_0402_1005Metric | 7 |
| [CRCW0402220RFKEDC](https://db.mhzlabs.com/components/search?part=500) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 220, package per footprint R_0402_1005Metric | 5 |
| [CRCW040225K5FKED](https://db.mhzlabs.com/components/search?part=501) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 25.5k, package per footprint R_0402_1005Metric | 4 |
| [CRCW0402270RFKEDHP](https://db.mhzlabs.com/components/search?part=581) | Vishay | Resistor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 270 | 5 |
| [CRCW04022K70FKED](https://db.mhzlabs.com/components/search?part=571) | Vishay | Resistor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 2k7 | 5 |
| [CRCW04023K90FKEDC](https://db.mhzlabs.com/components/search?part=587) | Vishay | Resistor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 3k9 | 5 |
| [CRCW0402412RFKED](https://db.mhzlabs.com/components/search?part=502) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 412, package per footprint R_0402_1005Metric | 5 |
| [CRCW0402453RFKED](https://db.mhzlabs.com/components/search?part=592) | Vishay | Resistor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 453 | 5 |
| [CRCW04024K87FKEDC](https://db.mhzlabs.com/components/search?part=504) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 4.87k, package per footprint R_0402_1005Metric | 4 |
| [CRCW040254R9FKED](https://db.mhzlabs.com/components/search?part=583) | Vishay | Resistor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 54.9 | 5 |
| [CRCW04025K10FKEDC](https://db.mhzlabs.com/components/search?part=505) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 5.1k, package per footprint R_0402_1005Metric | 4 |
| [CRCW06030000Z0EAHP](https://db.mhzlabs.com/components/search?part=922) | Vishay | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 0 | 3 |
| [CRCW060310K0FKEAHP](https://db.mhzlabs.com/components/search?part=923) | Vishay | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 10k | 3 |
| [CRCW060310K0FKEI](https://db.mhzlabs.com/components/search?part=506) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 10k, package per footprint R_0603_1608Metric | 4 |
| [CRCW0603120RFKEA](https://db.mhzlabs.com/components/search?part=650) | Vishay | Resistor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 120 | 6 |
| [CRCW06031K00FKEAHP](https://db.mhzlabs.com/components/search?part=924) | Vishay | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 1k | 3 |
| [CRCW060320K0FKEAC](https://db.mhzlabs.com/components/search?part=622) | Vishay | Resistor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 20k | 6 |
| [CRCW0603330RFKEAHP](https://db.mhzlabs.com/components/search?part=867) | Vishay | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Thick Film Resistors - SMD 0.33W 330ohms 1% High Power AEC-Q200 | 3 |
| [CRCW060347K0FKEAC](https://db.mhzlabs.com/components/search?part=645) | Vishay | Resistor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 47K | 6 |
| [CRCW060368K0FKEAC](https://db.mhzlabs.com/components/search?part=644) | Vishay | Resistor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 68K | 6 |
| [CRCW080510K0FKEA](https://db.mhzlabs.com/components/search?part=868) | Vishay | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RES 10K OHM 1/8W 1%  0805 | 3 |
| [CRCW12060000Z0EAHP](https://db.mhzlabs.com/components/search?part=869) | Vishay | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Thick Film Resistors - SMD 3/4W Zeroohm Jumper High Power AEC-Q200 | 3 |
| [LVK12R050DER](https://db.mhzlabs.com/components/search?part=878) | Vishay | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RES SMD 0.05 OHM 0.5% 1/2W 1206 | 3 |
| [MCT06030C1000FP500](https://db.mhzlabs.com/components/search?part=943) | Vishay | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 100 Ohm +/- 1%; 75 V; 125 mW; 50 PPM/C; -55 - +125 C | 3 |
| [MCT06030C1001FP500](https://db.mhzlabs.com/components/search?part=620) | Vishay | Resistor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 1k | 6 |
| [MCT06030C2200FP500](https://db.mhzlabs.com/components/search?part=357) | Vishay | Resistor | 9 | UPSat (2017, success) | Resistor, 220 Ohm, 1%, 0603 | 2 |
| [MCT06030C3301FP500](https://db.mhzlabs.com/components/search?part=628) | Vishay | Resistor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 3.3k | 7 |
| [MCT06030C3302FP500](https://db.mhzlabs.com/components/search?part=944) | Vishay | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 33 kOhm +/- 1%; 75 V; 125 mW; 50 PPM/C; -55 - +125 C | 3 |
| [MCT06030C4702FP500](https://db.mhzlabs.com/components/search?part=362) | Vishay | Resistor | 9 | UPSat (2017, success) | Resistor, 47K, 1%, 0603 | 2 |
| [MCT06030C5602FP500](https://db.mhzlabs.com/components/search?part=945) | Vishay | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 56 kOhm +/- 1%; 75 V; 125 mW; 50 PPM/C; -55 - +125 C | 3 |
| [MCT0603MC1002FP500](https://db.mhzlabs.com/components/search?part=881) | Vishay | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | Thin Film Resistors - SMD .15W 10Kohms 1% 0603 50ppm Auto | 3 |
| [PCF0805R-1K65BT1](https://db.mhzlabs.com/components/search?part=885) | Vishay | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RES SMD 1.65KOHM 0.1% 1/10W 0805 | 3 |
| [RE0603BRE0710KL](https://db.mhzlabs.com/components/search?part=621) | Vishay | Resistor | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 10k | 8 |
| [WSLP0805R0200FEA](https://db.mhzlabs.com/components/search?part=567) | Vishay | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 20m, package per footprint R_0805_2012Metric | 4 |
| [WSLP12061L000FEA](https://db.mhzlabs.com/components/search?part=970) | Vishay | Resistor | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) | 1m | 3 |
| [CRCW06030000Z0EA](https://db.mhzlabs.com/components/search?part=360) | Vishay Dale | Resistor | 9 | UPSat (2017, success) | Resistor, 0 Ohm jumper, 0603 | 2 |
| [CRCW0603100KFKEA](https://db.mhzlabs.com/components/search?part=363) | Vishay Dale | Resistor | 9 | UPSat (2017, success) | Resistor, 100K, 1%, 0603 | 2 |
| [CRCW060310K0FKEA](https://db.mhzlabs.com/components/search?part=355) | Vishay Dale | Resistor | 9 | UPSat (2017, success) | Resistor, 10K, 1%, 0603 | 2 |
| [CRCW06031K00FKEA](https://db.mhzlabs.com/components/search?part=367) | Vishay Dale | Resistor | 9 | UPSat (2017, success) | Resistor, 1K, 1%, 0603 | 2 |
| [CRCW0603470RJNEA](https://db.mhzlabs.com/components/search?part=364) | Vishay Dale | Resistor | 9 | UPSat (2017, success) | Resistor, 470 Ohm, 1%, 0603 | 2 |
| [MFR50SFTE52-5R6](https://db.mhzlabs.com/components/search?part=266) | Yageo | Resistor | 9 | Quetzal-1 (2020, success) | Metal-film resistor, 5.6 Ohm, 1%, 1/2W, axial, leaded | 1 |
| [RC0402FR-07280RL](https://db.mhzlabs.com/components/search?part=546) | YAGEO | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 280, package per footprint R_0402_1005Metric | 5 |
| [RC0402JR-7D0RL](https://db.mhzlabs.com/components/search?part=547) | Yageo | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 0, package per footprint R_0402_1005Metric | 7 |
| [RC0402JR-7D0RL](https://db.mhzlabs.com/components/search?part=577) | YAGEO | Resistor | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | 0 Ohm | 5 |
| [RC0603FR-07105KL](https://db.mhzlabs.com/components/search?part=333) | Yageo | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Precision resistor, 1M, 1%, 1608 metric | 2 |
| [RC0603FR-07110KL](https://db.mhzlabs.com/components/search?part=251) | Yageo | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 110K, 1%, 1/10W, 0603 | 1 |
| [RC0603FR-071KP](https://db.mhzlabs.com/components/search?part=548) | YAGEO | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 1k, package per footprint R_0603_1608Metric | 4 |
| [RC0603FR-071RL](https://db.mhzlabs.com/components/search?part=339) | Yageo | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Precision resistor, 1 Ohm, 1%, 1608 metric | 2 |
| [RC0603FR-0733K2L](https://db.mhzlabs.com/components/search?part=439) | Yageo | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Chip resistor, 33.2K, +/-1%, 1608, 0.1W | 5 |
| [RC0603FR-07576KL](https://db.mhzlabs.com/components/search?part=440) | Yageo | Resistor | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | Chip resistor, 576K, +/-1%, 1608, 0.1W | 5 |
| [RC0603FR-101ML](https://db.mhzlabs.com/components/search?part=549) | YAGEO | Resistor | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Chip resistor, 1M, package per footprint R_0603_1608Metric | 4 |
| [RC0603JR-0713KL](https://db.mhzlabs.com/components/search?part=257) | Yageo | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 13K, 5%, 1/10W, 0603 | 1 |
| [RC0603JR-071M2L](https://db.mhzlabs.com/components/search?part=245) | Yageo | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 1.2M, 5%, 1/10W, 0603 | 1 |
| [RC0805FR-0710KL](https://db.mhzlabs.com/components/search?part=253) | Yageo | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 10K, 1%, 1/8W, 0805 | 3 |
| [RC0805FR-0710ML](https://db.mhzlabs.com/components/search?part=263) | Yageo | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 10M, 1%, 1/8W, 0805 | 1 |
| [RC0805FR-071KL](https://db.mhzlabs.com/components/search?part=886) | Yageo | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RES SMD 1K OHM 1% 1/8W 0805 | 3 |
| [RC0805FR-07330RL](https://db.mhzlabs.com/components/search?part=887) | Yageo | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RES SMD 330 OHM 1% 1/8W 0805 | 3 |
| [RC0805FR-0733KL](https://db.mhzlabs.com/components/search?part=888) | Yageo | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RES SMD 33K OHM 1% 1/8W 0805 | 3 |
| [RC0805FR-073K3L](https://db.mhzlabs.com/components/search?part=889) | Yageo | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RES SMD 3.3K OHM 1% 1/8W 0805 | 3 |
| [RC0805FR-0747KL](https://db.mhzlabs.com/components/search?part=890) | Yageo | Resistor | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) | RES SMD 47K OHM 1% 1/8W 0805 | 3 |
| [RC0805FR-0756KL](https://db.mhzlabs.com/components/search?part=982) | Yageo | Resistor | 9 | KickSat-2 Sprite chipsats (2019) | Resistor | 3 |
| [RC0805JR-070RL](https://db.mhzlabs.com/components/search?part=265) | Yageo | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 0 Ohm jumper, 1/8W, 0805 | 1 |
| [RC0805JR-071KL](https://db.mhzlabs.com/components/search?part=983) | Yageo | Resistor | 9 | KickSat-2 Sprite chipsats (2019) | Resistor | 3 |
| [RL0603FR-070R02L](https://db.mhzlabs.com/components/search?part=365) | Yageo | Resistor | 9 | UPSat (2017, success) | Current-sense resistor, 0.02 Ohm, 1%, 0603 | 2 |
| [RT0603BRD0764K9L](https://db.mhzlabs.com/components/search?part=334) | Yageo | Resistor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021, success) | Precision resistor, 64.9K, 1%, 1608 metric | 2 |
| [RT0805FRE071ML](https://db.mhzlabs.com/components/search?part=258) | Yageo | Resistor | 9 | Quetzal-1 (2020, success) | Resistor, 1M, 1%, 1/8W, 0805 | 1 |
| [EXB-28V101JX](https://db.mhzlabs.com/components/search?part=520) | Panasonic | Resistor Network | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Bussed resistor network, 100, package per footprint R_Array_Convex_4x0402 | 4 |
| [EXB-28V103JX](https://db.mhzlabs.com/components/search?part=427) | Panasonic | Resistor Network | 9 | BIRDS-3 constellation (2019, success); BIRDS-5 constellation (2022, success) | 4-resistor bussed network, 10K x4, 2010, +/-5%, 0.063W/element | 5 |
| [EXB-28V471JX](https://db.mhzlabs.com/components/search?part=521) | Panasonic | Resistor Network | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Bussed resistor network, 470, package per footprint R_Array_Convex_4x0402 | 5 |
| [EXBD10C473J](https://db.mhzlabs.com/components/search?part=654) | Panasonic | Resistor Network | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | 47K | 6 |
| [PAT0816-C-10DB](https://db.mhzlabs.com/components/search?part=596) | Susumu | RF Attenuator | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024, success) | - | 5 |
| [PAT0816-C-10DB-T5](https://db.mhzlabs.com/components/search?part=789) | Susumu | RF Attenuator | 9 | OreSat0.5 (Transporter-11) (2024) | 10dB | 5 |
| [PAT1220-C-5DB](https://db.mhzlabs.com/components/search?part=639) | Susumu | RF Attenuator | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022, success) | - | 6 |
| [CH0402-50RJNPA](https://db.mhzlabs.com/components/search?part=759) | Vishay Sfernice | RF Attenuator | 9 | OreSat0.5 (Transporter-11) (2024) | 50 | 5 |
| [BDCN-20-13+](https://db.mhzlabs.com/components/search?part=738) | Mini-Circuits | RF Coupler | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [BP0805A1308ASTR](https://db.mhzlabs.com/components/search?part=743) | AVX Corp | RF Filter | 9 | OreSat0.5 (Transporter-11) (2024) | BP0805A1308 | 5 |
| [BFCN-2491+](https://db.mhzlabs.com/components/search?part=470) | Mini-Circuits | RF Filter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Mini-Circuits ceramic bandpass filter, 2491 MHz center, surface-mount | 4 |
| [BFTC-500+](https://db.mhzlabs.com/components/search?part=471) | Mini-Circuits | RF Filter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Mini-Circuits tubular bandpass filter module, 500 MHz band | 4 |
| [HFCN-1000+](https://db.mhzlabs.com/components/search?part=531) | Mini-Circuits | RF Filter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Mini-Circuits ceramic high-pass filter, 1000 MHz cutoff, surface-mount | 4 |
| [LFCG-1400+](https://db.mhzlabs.com/components/search?part=533) | Mini-Circuits | RF Filter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Mini-Circuits low-pass filter, 1400 MHz cutoff, surface-mount | 4 |
| [LFCG-2250+](https://db.mhzlabs.com/components/search?part=534) | Mini-Circuits | RF Filter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Mini-Circuits low-pass filter, 2250 MHz cutoff, surface-mount | 4 |
| [LFCG-490+](https://db.mhzlabs.com/components/search?part=535) | Mini-Circuits | RF Filter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Mini-Circuits low-pass filter, 490 MHz cutoff, surface-mount | 4 |
| [856930](https://db.mhzlabs.com/components/search?part=736) | Qorvo | RF Filter | 9 | OreSat0.5 (Transporter-11) (2024) | Qorvo 856930 | 5 |
| [DEA142450BT-3028A1](https://db.mhzlabs.com/components/search?part=507) | TDK | RF Filter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | TDK RF bandpass filter component, integrated SMD package | 4 |
| [MAC-24+](https://db.mhzlabs.com/components/search?part=784) | Mini-Circuits | RF Mixer | 9 | OreSat0.5 (Transporter-11) (2024) | - | 5 |
| [EP2W+](https://db.mhzlabs.com/components/search?part=991) | Mini-Circuits | RF Splitter | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) | - | 3 |
| [ATB2012-50011-T000](https://db.mhzlabs.com/components/search?part=468) | TDK | RF Transformer | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | TDK RF transformer, 1:1, surface-mount | 4 |
| [AFS434S3-T](https://db.mhzlabs.com/components/search?part=463) | ABRACON | SAW Filter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Abracon surface acoustic wave (SAW) filter, 433/434 MHz ISM band | 4 |
| [TA0700B](https://db.mhzlabs.com/components/search?part=557) | Taisaw | SAW Filter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Taisaw surface acoustic wave (SAW) filter, 700 MHz band | 4 |
| [TA0993A](https://db.mhzlabs.com/components/search?part=558) | Taisaw | SAW Filter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024, success) | Taisaw surface acoustic wave (SAW) filter, S-band | 4 |
| [197-103LAG-A01](https://db.mhzlabs.com/components/search?part=693) | Honeywell | Thermistor | 9 | OreSat0 (Astra LV0009) (2022, success) | NTC Thermistor 10k Bead | 3 |

---

Данные: MHz Labs COTS Heritage Database, выгрузка 23.12.2026. Полные описания, параметры и ссылки на первоисточники — в `components.csv` и `components.json`; описание форматов — в [README.md](README.md).
