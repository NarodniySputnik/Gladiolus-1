# Коммерчески доступные компоненты с летной историей на спутниках

**Проект Gladiolus-1 («Народный Спутник»)** · дата среза: 23.12.2026

## 1. Главное

В интернете найден профильный бесплатный справочник ровно по теме запроса — **MHz Labs COTS Heritage Database**:

- **Веб-интерфейс:** <https://db.mhzlabs.com/components/search> (вход с <https://db.mhzlabs.com/>)
- **API (используется сайтом):** `https://api.mhzlabs.com/api/v1/search?q=*&per_page=50&flight_heritage=true&page=1` (`per_page` ≤ 50); карточка компонента — `https://api.mhzlabs.com/api/v1/components/{id}`.
- **Содержимое** (по данным satsearch, обновлено 01.12.2026): **883 COTS-компонента, из них 794 — с документально подтвержденной летной историей, 841 миссия, 192 производителя**. Каждая запись содержит производителя, категорию, TRL, список миссий и годов, описание и ссылки на доказательства: полетные BOM, статьи, даташиты.
- **Что означает heritage в этой базе:** компонент входит в полетную BOM спутника, который был запущен. Это **не квалификация** и не заменяет собственный анализ радиационной стойкости (TID/SEE/SEL) и деритинга. Цитата с карточки базы на satsearch: *«Heritage here means the part is on the bill of materials of a satellite that launched. It is not a qualification and does not replace your own radiation and derating analysis.»*
- **Охват:** компоненты уровня микросхем, плат, пассивных элементов и разъёмов. Готовые подсистемы (приборы, панели, двигатели) база не покрывает — для них см. satsearch, SatNow, CubeSat.Market и каталоги производителей (раздел 2).

Через API скачаны все 794 записи с `flight_heritage=true`; полная текстовая база сохранена в репозитории в папке **`doc/info/cots_flight_heritage/`**:

- **`components.csv`** — плоская таблица: 794 строки, 19 полей (`id, name, manufacturer, category, subcategory, trl, flight_heritage, verified, itar_status, missions, mission_years, mission_outcomes, key_specs, heritage_evidence_strength, description, datasheet_url, source_count, source_urls, db_url`).
- **`components.json`** — полная вложенная структура (`key_specs`, `missions` с исходом и высотой орбиты, `source_papers` с названиями, годами и DOI).
- **`components.md`** — человекочитаемый каталог по 21 категории (все 794 компонента, включая пассивные).
- **`README.md`** — описание форматов, полей, примеры запросов и порядок обновления.

Непассивная часть (341 запись: все категории, кроме Passive Component) при необходимости получается фильтром по `category` в CSV/JSON/MD.

Ниже: другие каталоги (раздел 2), состав базы (раздел 3), сопоставление с компонентами Gladiolus-1 и аналоги с летной историей (раздел 4), полные таблицы по категориям (раздел 5), ограничения и порядок использования (раздел 6), ссылки (раздел 7).

## 2. Другие каталоги и справочники

| Ресурс | Что даёт | Ссылка |
|---|---|---|
| **MHz Labs COTS Heritage Database** | Основной источник: 794 COTS-компонента с летной историей, ссылки на полетные BOM и миссии; бесплатно | <https://db.mhzlabs.com/components/search> |
| **satsearch** | Маркетплейс/каталог: 5 220 продуктов «Satellites and subsystems» и 1 804 — «Electrical and electronic equipment (EEE)». У многих поставщиков на странице товара указана летная история (например, CubeSpace CubeADCS — «10 Years of Flight Heritage, 350+ satellites controlled»; Redwire Star Tracker — COTS-компонент, опирающийся на многолетний опыт компании в звездных датчиках). Здесь же размещена карточка MHz Labs | <https://satsearch.co/products> |
| **SatNow** | «Over 90,000 Satellite Components… 150+ manufacturers»; параметрический поиск, среди фильтров есть поле **Space Heritage** | <https://www.satnow.com/> |
| **CubeSat.Market** | Маркетплейс «Flight proven TRL-9 components» для кубсатов: антенны, ADCS, питание, солнечные панели и элементы, механика, готовые платформы, связь, БКУ. Примеры: BA01S Battery Array, DSA-K/1B Solar Array, KRATOS 1U CubeSat Platform, SST01 UHF Transceiver | <https://www.cubesat.market/> |
| **SmallSat.Market** | Аналогичный маркетплейс для малых спутников (ITAR-free): BA-06 Battery Array, Space Hinges, Colossus L2A и др. | <https://www.smallsat.market/> |
| **NASA State-of-the-Art Small Spacecraft Technology** | Обзор состояния технологий малых КА по подсистемам (включая TRL и примеры). Отчёт 2024 г.: PDF `soa-2024.pdf`, NTRS 20250000142 | <https://www.nasa.gov/smallsat-institute/sst-soa/> |
| **ESCC Qualified Parts List (QPL)** | Перечень EEE-компонентов, квалифицированных по правилам ESCC для космоса. Это квалификация, а не летная история; полезно как дополнение для критических узлов | <https://escies.org> |
| **Радиационные базы: NASA NEPP / GSFC Radiation DB, JPL Radiation Effects DB, Zero-G Radiation Assurance** | Данные наземных радиационных испытаний COTS (TID/SEE) — следующий шаг после проверки heritage | <https://nepp.nasa.gov/> · <https://nepp.nasa.gov/radhome/RadDatabase/RadDataBase.html> · <https://zerogradiation.com/cots-in-space> |

Пояснение: MHz Labs — единственная из найденных баз, которая даёт именно **список COTS-компонентов с летной историей на уровне партномеров** со ссылками на полетные BOM. satsearch, SatNow и CubeSat.Market/SmallSat.Market дополняют её на уровне **подсистем и готовых приборов**, а также помогают проверить коммерческую доступность.

## 3. Что есть в базе MHz Labs (срез 23.12.2026)

Через API выгружено 794 записи с `flight_heritage=true`: TRL 9 — 790, TRL 8 — 4; все записи помечены `verified=true`.

| Категория | Кол-во | Категория | Кол-во |
|---|---:|---|---:|
| Passive Component | 453 | Voltage Regulator | 12 |
| Connector | 76 | RF Amplifier | 11 |
| Interface/Logic IC | 56 | IMU | 9 |
| Discrete Semiconductor | 54 | GPS/GNSS | 7 |
| Power Management | 34 | Memory | 6 |
| Microcontroller | 20 | Motor Driver / Battery / Structure / Thermal | по 5 |
| DC-DC Converter | 19 | FPGA | 2 |
| RF Transceiver | 12 | Camera / Solar Panel / Sun Sensor | по 1 |

**Откуда взята летная история.** Значительная часть записей — из открытых полетных BOM кубсатов (число компонентов в выборке): Curium One — 118, OreSat0.5 — 94, Quetzal-1 — 91, Tartan Artibeus (TA-1) — 69, FloripaSat-1 — 60, Qubik-3/4 — 56, BIRDS-4 — 51, OreSat0 — 51, UPSat — 44, BIRDS-3 — 40, BIRDS-5 — 36, SIDLOC/Curium One — 28, FOSSASat-1 — 20, KickSat-2 — 18, KickSat-2 Sprites — 14, SwissCube — 6, Mars 2020 — 4, O3b mPOWER — 3, ESTCube-1 — 3. Поэтому база хорошо покрывает COTS-электронику малых спутников и открытые проекты; для больших КА, военной и радиационно-стойкой электроники покрытие неполное — проверяйте ESCC QPL и каталоги производителей.

Пример запроса к API (все компоненты с heritage, страница 1):

```text
GET https://api.mhzlabs.com/api/v1/search?q=*&per_page=50&flight_heritage=true&page=1
```

## 4. Gladiolus-1: что уже имеет летную историю

### 4.1. Компоненты, которые используются или рассматриваются в проекте

| Позиция / компонент проекта | Ближайшая запись в базе MHz Labs | Миссия, год | Вывод и рекомендация |
|---|---|---|---|
| **БЦВМ-1: Raspberry Pi Zero v1.3** (README; `hardware/library/.../Raspberry_Pi_Zero`) | **Raspberry Pi Zero W** — SoM, TRL 9 | GASPACS (1U CubeSat, Utah State University), 2022 | Heritage подтвержден для семейства Raspberry Pi Zero: GASPACS — первый спутник с Raspberry Pi Zero в качестве полетного компьютера; в перечне комплектующих статьи Raspberry Pi указан **Zero W**, в базе — тоже Zero W. Версия **v1.3** (без Wi-Fi) отдельно в базе не выделена — тот же SoC BCM2835 и та же платформа; в обосновании корректно ссылаться на GASPACS как heritage семейства Zero. Watchdog — DFRobot Beetle, камера — Raspberry Pi Camera Module 2 (статья Raspberry Pi); по данным базы (GASPACS Mission Report) — 117 суток на орбите 417 км, пережил несколько вспышек класса X. |
| **БЦВМ-2: STM32 (модель не выбрана)** (README) | **STM32F405RGT6, STM32F407VG, STM32F050G6U6, STM32F4 series** (UPSat, 2017); **STM32F091CBT6** (OreSat0, 2022); **STM32L476RGT6** (Qubik-3/4, 2022); **STM32H7 series** (NanoAvionics M6P / SatBus 3C2, 2021) — TRL 9 | см. слева | Серия STM32 подтверждена на нескольких миссиях. Конкретную модель выбирать из списка с heritage (таблица 5.1); например, STM32F405RGT6 (UPSat OBC/ADCS) или STM32L476RGT6 (PQ9ISH, Qubik-3/4). |
| **Модемный блок: MSP430FR5994IPNR** (README; `doc/ds`) | **MSP430FR5994IPMR** — TRL 9 | Tartan Artibeus (TA-1, Transporter-3), 2022 | Тот же кристалл MSP430FR5994; отличие — корпус: **IPNR** = LQFP (PN), 80 выводов; **IPMR** = LQFP (PM), 64 вывода (по данным TI). В базе подтвержден IPMR (открытая BOM `ta-ctrl`). Дополнительно: MSP430F6659IPZ/IPZR (FloripaSat-1, 2019), MSP430F1611 (SwissCube, 2009). |
| **Модемный блок / `RadioComm.kicad_sch`: Ai-Thinker Ra-02 (SX1278, 433 МГц)** | **Semtech SX1278** — RF Transceiver, TRL 9 | FossaSat-1 (PocketQube), 2019 | Heritage подтвержден на уровне чипа SX1278: в открытой полетной BOM FOSSASat-1 (Beacon v4) указан `SX1278T`. Сам модуль Ra-02 в базе отдельно не выделен — ссылаться на чип. |
| **Питание: LTC3119** (`hardware/LTC3119-5V-500kHz`) | **LTC3119** — Buck-Boost, TRL 9 | BIRDS-3 (2019), BIRDS-4 (2021) | Прямое совпадение с проектом; heritage подтвержден (2.5–18 В вход, 5 А, MPPC; применялся в EPS BIRDS). |
| **Материнская плата: ключи питания +5 В (TPS255x)** (README) | **TPS2553DBVR** (FOSSASat-1, 2019); **TPS2557DRBT**, **TPS2551QDBVRQ1** (Quetzal-1, 2020) — Load Switch / Power Distribution Switch, TRL 9 | см. слева | Семейство TPS255x подтверждено. На Quetzal-1 TPS2551QDBVRQ1 применены 6 шт. как индивидуально ограничиваемые ключи подсистем в EPS. Точный суффикс/корпус (DBV/DRB и т.д.) проверять по своей схеме. |
| **Материнская плата: watchdog MAX6301** (README) | записи нет | — | Аналоги с heritage: **MAX6369KA+T** (FOSSASat-1, 2019; watchdog), **TPS3823-33QDBVRQ1** (FloripaSat-1, 2019), **TPS3806I33QDBVRQ1** (Tartan Artibeus, 2022), **STWD100NYWY3F** (BIRDS-3/5, 2019/2022), **MAX708RESA-T** (KickSat-2, 2019; супервизор/сброс). |
| **Питание: LDO REG103, LP3961, TPS73xx** (`doc/info/Предложения_по_компонентам.txt`) | записей нет | — | LDO с heritage: **LDL1117S33R** (Qubik-3/4, 2022; 3.3 В; уже применён в `RadioComm`), **AP2112K-3.3TRG1** (Quetzal-1, 2020; 3.3 В / 0.6 А), **TPS79930** (UPSat, 2017; 3.0 В), **XC6210B332MR** (FOSSASat-1, 2019; 3.3 В), **LP2985AIM5-3.3/NOPB** (OreSat0.5, 2024; 3.3 В), **MIC5320-JGYD6** (Curium One, 2024; сдвоенный 300 мА). Для 5 В из шины 3.2–8.4 В: **TPS63070** (Quetzal-1; 2.0–16 В вход, 2 А, 2.5–9 В выход) и **LTC3119** (уже в проекте). |
| **`RadioComm.kicad_sch`: LDL1117S33R (2 шт.)** | **LDL1117S33R** — LDO, TRL 9 | Qubik-3 и Qubik-4, 2022 | Подтверждено: PQ9ISH COMMS/OBC flight-model (тег 0.9.6), вышел на орбиту на Firefly Alpha FLTA002 01.10.2022, телеметрия принималась ~2 суток до входа 03.10.2022. |
| **Термометрия: DS18B20 и 1-Wire DS24xx** (`doc/ds/1-Wire`) | записей нет | — | Термодатчики с heritage: **TMP100AQDBVRQ1** (Quetzal-1, 2020; −55…+125 °C, SOT-23-6), **TMP100NA/3KG4** (FOSSASat-1, 2019), **ADT7420UCPZ-R2** (UPSat, 2017), **LM94022** (SwissCube, 2009). Интерфейс I2C/аналог вместо 1-Wire. |
| **`3axis-magnitometer.kicad_pcb`: LSM6DS3** | записи нет | — | IMU с heritage: **LSM9DS1TR** (Tartan Artibeus, 2022), **LSM9DS0TR** (UPSat, 2017), **MPU-6050** (KySat-2, 2013; DICE, 2011), **MPU-9250** (FloripaSat-1, 2019), **BMX055** (FloripaSat-1, 2019), **FXAS21002** (KickSat-2, 2019), **BNO055** (Quetzal-1, 2020). |
| **`3axis-magnitometer`: QMC5883P** | записи нет | — | Магнитометрия в IMU с heritage: **HMC1043** (SwissCube, 2009), **LSM9DS0TR / LSM9DS1TR**, **MPU-9250**, **BMX055**, **BNO055**. |
| **`3axis-magnitometer`: W25Q128JVS (128 Мбит SPI NOR)** | записи нет | — | NOR flash с heritage: **IS25LP128-JBLE** (UPSat, 2017; 128 Мбит SPI NOR, SOIC-8), **MT25QL01GBBB8ESF-0SIT** (BIRDS-3/5; 1 Гбит NOR). Также **FM24CL64B-G** (FRAM, OreSat0.5, 2024), **MR25H40MDF** (MRAM, KickSat-2, 2019). |
| **`RadioComm` / `3axis-magnitometer`: MAX3485, ST3485EB, SP3485CN (RS-485)** | записей нет | — | В базе **нет ни одного RS-485-трансивера** — пробел покрытия. Радиационные данные и квалификацию проверять отдельно (NEPP/GSFC, JPL, собственные испытания). |
| **`3axis-magnitometer`: TXB0104PW** | **TXB0108PWR** — Level Shifter, TRL 9 | UPSat, 2017 | В базе 8-канальный TXB0108PWR; 4-канальный TXB0104 отдельно не выделен (то же семейство). |
| **`3axis-magnitometer`: ATmega1284P-A** | записи нет | — | AVR с heritage: **ATMEGA328P-AUR** (Quetzal-1, 2020), **Arduino Nano (ATmega328P)** (SBUDNIC, 2022); ATmega1284P отдельно не выделен. |
| **`3axis-magnitometer`: PCF8563T (RTC)** | записи нет | — | RTC с heritage: **RV-3028-C7** (OreSat0.5, 2024), **RM3000-f** (UPSat, 2017). |
| **`3axis-magnitometer`: AMS1117-3.3 (2 шт.)** | записи нет | — | Замена: **LDL1117S33R** (Qubik-3/4, 2022; уже на `RadioComm`), **AP2112K-3.3TRG1** (Quetzal-1), **TPS79930** (UPSat, 3.0 В), **XC6210B332MR** (FOSSASat-1), **LP2985AIM5-3.3/NOPB** (OreSat0.5). |
| **Антенный модуль: CX4002LNL (направленный ответвитель)** (`doc/ds/Antenna_Module`) | записи нет | — | В базе отсутствует; проверять отдельно. |
| **Радиотракт: AB-IOT-433 (РА 433 МГц)** (`doc/ds/RF`) | записи нет | — | РЧ-усилители с heritage: **RF5110G** (UPSat, 2017), **SKY66115-11** (Tartan Artibeus, 2022), **SKY66292-11**, **QPA4263C**, **TQP3M9036**, **TQP7M9105**, **TQP7M9106**, **QPL9057TR7**, **ADL5330ACPZ-REEL7** (Curium One 2024 / OreSat0.5 2024), **MMZ09332BT1** (Qubik-3/4, 2022), **BGB741L7ESDE6327XTSA1** (OreSat0.5, 2024). |
| **Камера (планируется; DCMI)** | **Sony IMX219** — CMOS-сенсор, TRL 9 | SPIRE constellation, 2016 | IMX219 стоит в Raspberry Pi Camera Module 2 (использовалась на GASPACS) — готовый вариант с heritage на уровне сенсора. |

### 4.2. Полезные для проекта компоненты с летной историей (не входят в текущий BOM)

- **Мониторинг тока/питания:** INA226AIDGSR (FOSSASat-1, 2019); INA260AIPWR, INA169NA/3K (Quetzal-1, 2020); INA214BIDCKT, INA139 (UPSat, 2017); MAX4372TEUK+T (KickSat-2, 2019); MAX9934TAUA+ (FloripaSat-1, 2019); LT6106HS5#TRMPBF (BIRDS-3/5, 2019/2022); LMP8640MK-F/NOPB, ACS722LLCTR-05AB-T/10AU (BIRDS-4, 2021); MAX4211FETE (OreSat0, 2022).
- **eFuse, ключи, защита:** TPS259620DDAT и TPS259621DDAT (eFuse, OreSat0.5, 2024); TPS22965TDSGRQ1 (Quetzal-1, 2020); SIP32431DNP3-T1GE4 (Tartan Artibeus, 2022); MAX892LEUA+T (OreSat0.5, 2024); LTC4361IDC-2#TRMPBF (BIRDS-4, 2021); LTC4412ES6#TRPBF (OreSat0, 2022); LTC4352IMS#PBF (Quetzal-1, 2020); S-8209AAA-T8T1U (OreSat0, 2022).
- **I2C-мультиплексоры/переключатели, расширители, сдвиг уровней:** SN74CB3Q3257DBQR (BIRDS-3/5); TS3A27518EPW (Curium One, 2024); TS5A21366DCUR (OreSat0, 2022); SN74CB3Q3305PWR (BIRDS-4, 2021); TXB0108PWR (UPSat, 2017); FXMA108 (Curium One, 2024); LSF0204QPWRQ1 (Tartan Artibeus, 2022); TCA9539QPWRQ1 (Quetzal-1, 2020); MAX7310ATE+ (OreSat0, 2022).
- **АЦП и компараторы:** ADS1115BQDGSRQ1 (Tartan Artibeus, 2022); ADC128D818CIMTX/NOPB (Quetzal-1, 2020); AD7298BCPZ-RL7 (BIRDS-4, 2021); AD7689BCPZ (UPSat, 2017); TLV7041DBVR, TLV1704AMPWPSEP, MAX941EUA+ (OreSat0.5, 2024).
- **DC-DC, buck-boost, MPPT:** TPS63070 (Quetzal-1, 2020); LTC3119 (BIRDS-3/4); TPS63020-Q1 (BIRDS-3/4); TPS63000IDRCRQ1 (Tartan Artibeus, 2022); LTC3530EDD#PBF (BIRDS-3/5); TPS61089 (Quetzal-1, 2020); TPS61235PRWLT (BIRDS-3/5); TPS62913, TPS54226PWP (Curium One 2024 / KickSat-2 2019); TPS5430 (PW-Sat2, 2018; TRL 8); LTC3624IDD-5#PBF (OreSat0.5, 2024; 5 В); TPS62111RSA (OreSat0, 2022; 3.3 В / 1.5 А); SPV1040 (MPPT; ESTCube-1 2013, Quetzal-1 2020), SPV1040T (Tartan Artibeus, 2022).
- **Батареи:** Panasonic NCR18650B (MarCO, 2018; LightSail 2, 2019); Tenergy MH48285 (OreSat0, 2022); VARTA LiPo 1.2 Ah (SwissCube, 2009); Renata SMTM1632 (UPSat, 2017) и Seiko MS621FE-FL11E (Curium One, 2024) — часовые/резервные ячейки.

## 5. Полные таблицы по категориям (из базы MHz Labs)

Ниже — основные категории (211 записей); данные и названия миссий — как в базе, сокращений нет. Пассивные компоненты (453), дискретные полупроводники (54) и разъёмы (76) в этот раздел не вынесены — они есть в полном каталоге `doc/info/cots_flight_heritage/components.md` (а также в `components.csv` и `components.json`).

### 5.1. Микроконтроллеры и SoM

#### Microcontroller (20)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| STM32F050G6U6 | STMicroelectronics | 32-bit MCU | 9 | UPSat (2017) |
| STM32F405RGT6 | STMicroelectronics | 32-bit MCU | 9 | UPSat (2017) |
| STM32F407VG | STMicroelectronics | 32-bit MCU | 9 | UPSat (2017) |
| Arduino Nano (ATmega328P) | Arduino / Microchip | 8-bit AVR microcontroller board | 9 | SBUDNIC (2022) |
| PIC16F1787-E/MV | Microchip | 8-bit MCU | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| PIC18F67J94-I/MR | Microchip | 8-bit MCU | 9 | BIRDS-3 constellation (2019); BIRDS-5 constellation (2022) |
| ATMEGA328P-AUR | Microchip / Atmel | 8-bit MCU | 9 | Quetzal-1 (2020) |
| Microchip ATSAMD21G18 | Microchip Technology | ARM Cortex-M0+ MCU | 8 | ArduSat (2013) |
| STM32F4 series | STMicroelectronics | ARM Cortex-M4 MCU | 9 | UPSat (QB50) (2017) |
| STM32H7 series | STMicroelectronics | ARM Cortex-M7 MCU | 9 | NanoAvionics M6P constellation (2021) |
| AT91M55800A | Atmel (Microchip) | ARM7TDMI-based OBC MCU | 9 | SwissCube (2009) |
| STM32F091CBT6 | STMicroelectronics | Microcontroller | 9 | OreSat0 (Astra LV0009) (2022) |
| STM32L476RGT6 | STMicroelectronics | Microcontroller | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022) |
| MSP430F6659IPZ | Texas Instruments | Microcontroller | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| MSP430F6659IPZR | Texas Instruments | Microcontroller | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| MSP430FR5994IPMR | Texas Instruments | Microcontroller | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| OSD3358-512M-BSM | Octavo Systems | Processor/SIP | 9 | OreSat0.5 (Transporter-11) (2024) |
| Raspberry Pi CM4 | Raspberry Pi Ltd | System-on-Module | 8 | WREN (2023) |
| Raspberry Pi Zero W | Raspberry Pi Ltd | System-on-Module | 9 | GASPACS (2022) |
| MSP430F1611 | Texas Instruments | Ultra-low-power 16-bit MCU | 9 | SwissCube (2009) |

### 5.2. РЧ-тракт: трансиверы и усилители

#### RF Transceiver (12)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| Semtech SX1278 | Semtech | LoRa sub-GHz transceiver | 9 | FossaSat-1 (2019) |
| CC1120 | Texas Instruments | Narrowband sub-GHz RF transceiver | 9 | UPSat (QB50) (2017) |
| AT86RF215-ZUR | Microchip Technology / Atmel | Sub-1 GHz/2.4 GHz Transceiver | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| AX5043-1-TA05 | onsemi | Sub-GHz Transceiver | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022) |
| RFM23BP | HopeRF | Sub-GHz Transceiver Module | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) |
| RF4463F30-170 | NiceRF | Sub-GHz Transceiver Module | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| RF4463F30-433 | NiceRF | Sub-GHz Transceiver Module | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| CC1110F32RHHR | Texas Instruments | Sub-GHz Transceiver SoC | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| CC430F5137IRGZR | Texas Instruments | Sub-GHz Transceiver SoC | 9 | KickSat-2 Sprite chipsats (2019) |
| GomSpace NanoCom AX100 | GomSpace | UHF transceiver | 9 | GOMX-1 (2013); GOMX-3 (2015) |
| AstroDev Helios-2 | AstroDev | UHF/VHF transceiver | 9 | DICE (2011); PhoneSat (2013) |
| RFFC5071 | Qorvo | Wideband Synthesizer/Mixer | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |

#### RF Amplifier (11)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| SKY66292-11 | Skyworks Solutions | Front-End Module | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| BGB741L7ESDE6327XTSA1 | Infineon Technologies | Low-Noise Amplifier | 9 | OreSat0.5 (Transporter-11) (2024) |
| MMZ09332BT1 | NXP | Power Amplifier | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022) |
| QPL9057TR7 | Qorvo | Power Amplifier | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| TQP3M9036 | Qorvo | Power Amplifier | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| TQP7M9105 | Qorvo | Power Amplifier | 9 | OreSat0.5 (Transporter-11) (2024) |
| TQP7M9106 | Qorvo | Power Amplifier | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| QPA4263C | Qorvo | RF amplifier | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024) |
| SKY66115-11 | Skyworks Solutions | RF Front-End Module | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| RF5110G | Qorvo (RFMD) | RF Power Amplifier | 9 | UPSat (2017) |
| ADL5330ACPZ-REEL7 | Analog Devices | Variable Gain Amplifier | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |

### 5.3. Память и ПЛИС

#### Memory (6)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| SDINBDG4-8G | SanDisk | eMMC | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| SFEM064GB2ED1TO-A-6F-111-STD | Swissbit | eMMC Flash | 9 | OreSat0.5 (Transporter-11) (2024) |
| FM24CL64B-G | Cypress Semiconductor Corp | FRAM | 9 | OreSat0.5 (Transporter-11) (2024) |
| MR25H40MDF | Everspin Technologies | MRAM | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) |
| IS25LP128-JBLE | ISSI (Integrated Silicon Solution) | NOR Flash | 9 | UPSat (2017) |
| MT25QL01GBBB8ESF-0SIT | Micron | NOR Flash | 9 | BIRDS-3 constellation (2019); BIRDS-5 constellation (2022) |

#### FPGA (2)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| Xilinx Artix-7 XC7A35T | AMD (Xilinx) | Low-power SRAM FPGA | 9 | GOMX-4 (2018) |
| Alinx ZYNQ-7000 SOM XC7Z020 | Alinx | Zynq SoC Module | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |

### 5.4. Навигация, ориентация и датчики

#### GPS/GNSS (7)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| Septentrio PolaRx2 | Septentrio | Dual-frequency GPS receiver | 9 | TET-1 (2012) |
| S1216V8 | SkyTraq | GPS Receiver Module | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) |
| NovAtel OEM719 | NovAtel (Hexagon) | Multi-constellation GNSS receiver | 9 | Bobcat-1 (2020) |
| u-blox M8Q | u-blox | Multi-constellation GNSS receiver | 9 | Planet Labs Dove (2014); Spire LEMUR-2 (2015) |
| u-blox NEO-M8T | u-blox | Multi-constellation GNSS timing receiver | 9 | Astrocast (SSO-A) (2018) |
| NovAtel OEM4-G2L | NovAtel (Hexagon) | Single-frequency GPS receiver | 9 | CanX-2 (2008); CASSIOPE (2013) |
| NovAtel OEMV-1G | NovAtel (Hexagon) | Single-frequency GPS receiver | 9 | RAX (2010); CanX-4/5 (2014) |

#### IMU (9)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| HMC1043 | Honeywell | 3-axis AMR magnetometer | 9 | SwissCube (2009) |
| MPU-6050 | InvenSense (TDK) | 6-axis MEMS IMU | 9 | KySat-2 (2013); DICE (2011) |
| LSM9DS1TR | STMicroelectronics | 9-Axis IMU | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| Adafruit 2472 (BNO055) | Adafruit Industries / Bosch Sensortec | 9-DOF IMU | 9 | Quetzal-1 (2020) |
| LSM9DS0TR | STMicroelectronics | 9-DOF IMU | 9 | UPSat (2017) |
| FXAS21002 | NXP Semiconductors | Gyroscope | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) |
| BMX055 | Bosch Sensortec | IMU | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| MPU-9250 | TDK InvenSense | IMU | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| ADXRS401 | Analog Devices | Single-axis MEMS rate gyroscope | 9 | SwissCube (2009) |

#### Camera (1)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| Sony IMX219 | Sony Semiconductor | CMOS image sensor | 9 | SPIRE constellation (2016) |

#### Sun Sensor (1)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| ALS-PT19-315C/L177/TR8 | Everlight Electronics Co. Ltd | Ambient Light Sensor | 9 | KickSat-2 Sprite chipsats (2019) |

#### Thermal (5)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| LM94022 | Texas Instruments | Analog temperature sensor | 9 | SwissCube (2009) |
| ADT7420UCPZ-R2 | Analog Devices | Digital Temperature Sensor | 9 | UPSat (2017) |
| TMP100AQDBVRQ1 | Texas Instruments | Digital Temperature Sensor | 9 | Quetzal-1 (2020) |
| HK6903 | Minco | Heater | 9 | OreSat0 (Astra LV0009) (2022) |
| TMP100NA/3KG4 | Texas Instruments | Temperature Sensor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) |

### 5.5. Энергия, исполнительные устройства и конструктив

#### Battery (5)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| SMTM1632 | Renata | Coin Cell | 9 | UPSat (2017) |
| MS621FE-FL11E | Seiko Instruments Micro Energy | Coin Cell | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| MH48285 | Tenergy | Li-ion Cell | 9 | OreSat0 (Astra LV0009) (2022) |
| Panasonic NCR18650B | Panasonic | Li-ion cylindrical cell | 9 | MarCO (2018); LightSail 2 (2019) |
| VARTA LiPo 1.2 Ah | VARTA | Lithium-Ion Polymer pouch cell | 9 | SwissCube (2009) |

#### Solar Panel (1)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| HNR 0003805-01-01 | AZUR SPACE |  | 9 | Quetzal-1 (2020) |

#### Motor Driver (5)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| DRV8833PWPR | Texas Instruments | Brushed DC Motor Driver | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| Infineon IFX007T | Infineon Technologies | H-bridge motor driver | 8 | TUMnanoSAT (2021) |
| LV8417CS-TE-L-H | ON Semiconductor (Sanyo) | Motor Driver IC | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| DRV8837DSGR | Texas Instruments | Motor Driver IC | 9 | UPSat (2017) |
| EPC Space eGaN FET family | EPC Space | Rad-hard GaN power transistor | 9 | Multiple LEO/GEO reaction wheel drives (2017); Astranis GEO satellite (2021) |

#### Structure (5)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| BMI-S-209-C | Laird Technologies EMI | EMI Shield | 9 | OreSat0.5 (Transporter-11) (2024) |
| BMI-S-209-F | Laird Technologies EMI | EMI Shield | 9 | OreSat0.5 (Transporter-11) (2024) |
| G6KU-2F-Y-DC3 | Omron | Relay | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| KMR631NGULCLFS | ITT C&K | Switch | 9 | Quetzal-1 (2020) |
| ESE-18L11C | Panasonic | Switch | 9 | Quetzal-1 (2020) |

### 5.6. Питание: DC-DC, стабилизаторы, управление питанием

#### DC-DC Converter (19)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| TPS61235PRWLT | Texas Instruments | Boost Converter | 9 | BIRDS-3 constellation (2019); BIRDS-5 constellation (2022) |
| LM2700 | National Semiconductor (acquired by Texas Instruments in 2011; part is now sold and documented as TI LM2700, datasheet SNVS152C) | Boost Regulator | 9 | ESTCube-1 (2013) |
| TPS61089 | Texas Instruments | Boost Regulator | 9 | Quetzal-1 (2020) |
| SPV1040 | STMicroelectronics | Boost Regulator (MPPT) | 9 | ESTCube-1 (2013); Quetzal-1 (2020) |
| TPS54226PWP | Texas Instruments | Buck Converter | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) |
| TPS62913 | Texas Instruments | Buck Converter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| TPS5430 | Texas Instruments | Buck Regulator | 8 | PW-Sat2 (2018) |
| TPS63000IDRCRQ1 | Texas Instruments | Buck-Boost Converter | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| LTC3530EDD#PBF | Analog Devices (Linear Technology) | Buck-Boost Regulator | 9 | BIRDS-3 constellation (2019); BIRDS-5 constellation (2022) |
| LTC3119 | Linear Technology (acquired by Analog Devices, 2017) | Buck-Boost Regulator | 9 | BIRDS-3 constellation (2019); BIRDS-4 constellation (2021) |
| LTC3440 | Linear Technology (now Analog Devices) | Buck-Boost Regulator | 9 | ESTCube-1 (2013) |
| TPS63020-Q1 | Texas Instruments | Buck-Boost Regulator | 9 | BIRDS-3 constellation (2019); BIRDS-4 constellation (2021) |
| TPS63070 | Texas Instruments | Buck-Boost Regulator | 9 | Quetzal-1 (2020) |
| Vicor BCM3423 | Vicor Corporation | Bus Converter | 9 | O3b mPOWER (Boeing/SES) (2022) |
| MCP1252-33X50I/MS | Microchip Technology | Charge Pump Regulator | 9 | Quetzal-1 (2020) |
| Interpoint SMFL / SMFLHP Series | Crane Aerospace & Electronics (Interpoint) | DC-DC Converter | 9 | Mars 2020 / Perseverance rover (2020) |
| Interpoint SMRT Series | Crane Aerospace & Electronics (Interpoint) | DC-DC Converter | 9 | Mars 2020 / Perseverance rover (2020) |
| Interpoint SMSA Series | Crane Aerospace & Electronics (Interpoint) | DC-DC Converter | 9 | Mars 2020 / Perseverance rover (2020) |
| Interpoint SMTR Series | Crane Aerospace & Electronics (Interpoint) | DC-DC Converter | 9 | Mars 2020 / Perseverance rover (2020) |

#### Voltage Regulator (12)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| LTC3624IDD-5#PBF | Analog Devices Inc. | Buck Converter | 9 | OreSat0.5 (Transporter-11) (2024) |
| TPS62111RSA | Texas Instruments | Buck Converter | 9 | OreSat0 (Astra LV0009) (2022) |
| MIC5320-JGYD6 | Microchip | LDO | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| LDL1117S33R | STMicroelectronics | LDO | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022) |
| AP2112K-3.3TRG1 | Diodes Incorporated | LDO / Linear Regulator | 9 | Quetzal-1 (2020) |
| TPS79930 | Texas Instruments | LDO / Linear Regulator | 9 | UPSat (2017) |
| LP2985AIM5-3.3/NOPB | Texas Instruments | LDO Regulator | 9 | OreSat0.5 (Transporter-11) (2024) |
| XC6210B332MR | Torex Semiconductor | LDO Regulator | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) |
| Peregrine PE99155 | Peregrine Semiconductor (pSemi / Murata) | Point-of-Load Regulator | 9 | STP-H4 / SpaceCube 2.0 (ISS external payload) (2013) |
| Vicor VTM2919 | Vicor Corporation | Point-of-Load Regulator | 9 | O3b mPOWER (Boeing/SES) (2022) |
| Vicor PRM2919 | Vicor Corporation | Switching Regulator | 9 | O3b mPOWER (Boeing/SES) (2022) |
| LM4120AIM5-3.3 | Texas Instruments | Voltage Reference | 9 | Quetzal-1 (2020) |

#### Power Management (34)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| MCP73831T-2ATI/OT | Microchip | Battery Charge Regulator | 9 | Quetzal-1 (2020) |
| LTC4121-4.2 | Analog Devices | Battery Charger | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) |
| MAX17205G+T | Maxim Integrated | Battery Fuel Gauge | 9 | OreSat0 (Astra LV0009) (2022) |
| BQ27441DRZR-G1A | Texas Instruments | Battery Fuel Gauge | 9 | Quetzal-1 (2020) |
| ACS722LLCTR-05AB-T | Allegro MicroSystems | Current & Power Monitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| ACS722LLCTR-10AU | Allegro MicroSystems | Current & Power Monitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| LT6106HS5#TRMPBF | Analog Devices (Linear Technology) | Current & Power Monitor | 9 | BIRDS-3 constellation (2019); BIRDS-5 constellation (2022) |
| MAX4211FETE | Maxim Integrated | Current & Power Monitor | 9 | OreSat0 (Astra LV0009) (2022) |
| INA139 | Texas Instruments | Current & Power Monitor | 9 | UPSat (2017) |
| INA169NA/3K | Texas Instruments | Current & Power Monitor | 9 | Quetzal-1 (2020) |
| INA214BIDCKT | Texas Instruments | Current & Power Monitor | 9 | UPSat (2017) |
| INA260AIPWR | Texas Instruments | Current & Power Monitor | 9 | Quetzal-1 (2020) |
| LMP8640MK-F/NOPB | Texas Instruments | Current & Power Monitor | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| TPS259620DDAT | Texas Instruments | eFuse | 9 | OreSat0.5 (Transporter-11) (2024) |
| TPS259621DDAT | Texas Instruments | eFuse | 9 | OreSat0.5 (Transporter-11) (2024) |
| ECMF02-3HSM6 | STMicroelectronics | EMI Filter | 9 | UPSat (2017) |
| SPV1040T | STMicroelectronics | Energy Harvesting / MPPT | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| MAX892LEUA+T | Maxim Integrated | Load Switch | 9 | OreSat0.5 (Transporter-11) (2024) |
| TPS22965TDSGRQ1 | Texas Instruments | Load Switch | 9 | Quetzal-1 (2020) |
| TPS2553DBVR | Texas Instruments | Load Switch | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) |
| SIP32431DNP3-T1GE4 | Vishay | Load Switch | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| LTC4412ES6#TRPBF | Analog Devices | ORing Controller | 9 | OreSat0 (Astra LV0009) (2022) |
| LTC4352IMS#PBF | Analog Devices / Linear Technology | ORing Controller | 9 | Quetzal-1 (2020) |
| TPS2551QDBVRQ1 | Texas Instruments | Power Distribution Switch | 9 | Quetzal-1 (2020) |
| TPS2557DRBT | Texas Instruments | Power Distribution Switch | 9 | Quetzal-1 (2020) |
| Apex Microtechnology PA12A (PA12M/883) | Apex Microtechnology | Power Op-Amp | 9 | OSIRIS-REx (2016) |
| S-8209AAA-T8T1U | Ablic | Protection Controller | 9 | OreSat0 (Astra LV0009) (2022) |
| LTC4361IDC-2#TRMPBF | Analog Devices / Linear Technology | Protection Controller | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| MAX6369KA+T | Analog Devices / Maxim | Supervisor/Watchdog | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) |
| MAX708RESA-T | Maxim Integrated | Supervisor/Watchdog | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) |
| TPS3806I33QDBVRQ1 | Texas Instruments | Supervisor/Watchdog | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| TPS3823-33QDBVRQ1 | Texas Instruments | Supervisor/Watchdog | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| REF5030AQDRQ1 | Texas Instruments | Voltage Reference | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| TLVH431BCDBZT | Texas Instruments | Voltage Reference | 9 | OreSat0.5 (Transporter-11) (2024) |

### 5.7. Интерфейсные и логические ИС

#### Interface/Logic IC (56)

| Component | Manufacturer | Subcategory | TRL | Flight heritage (mission, year) |
|---|---|---|---|---|
| AD7298BCPZ-RL7 | Analog Devices | ADC | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| AD7689BCPZ | Analog Devices | ADC | 9 | UPSat (2017) |
| ADC128D818CIMTX/NOPB | Texas Instruments | ADC | 9 | Quetzal-1 (2020) |
| ADS1115BQDGSRQ1 | Texas Instruments | ADC | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| SN74CB3Q3305PWR | Texas Instruments | Analog Bus Switch | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| SN74CB3Q3257DBQR | Texas Instruments | Analog Switch | 9 | BIRDS-3 constellation (2019); BIRDS-5 constellation (2022) |
| TS3A27518EPW | Texas Instruments | Analog Switch | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| TS5A21366DCUR | Texas Instruments | Analog Switch | 9 | OreSat0 (Astra LV0009) (2022) |
| TS5A23157DGST | Texas Instruments | Analog Switch | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| SMT-0440-S-R | PUI Audio, Inc. | Buzzer | 9 | OreSat0.5 (Transporter-11) (2024) |
| F2972NEGK | Renesas / IDT | Clock Generator/Buffer | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| MAX941EUA+ | Maximum Integrated | Comparator | 9 | OreSat0.5 (Transporter-11) (2024) |
| TLV1704AMPWPSEP | Texas Instruments | Comparator | 9 | OreSat0.5 (Transporter-11) (2024) |
| TLV7041DBVR | Texas Instruments | Comparator | 9 | OreSat0.5 (Transporter-11) (2024) |
| INA226AIDGSR | Texas Instruments | Current & Power Monitor | 9 | FOSSASat-1 (Electron Running Out Of Fingers) (2019) |
| MAX4372TEUK+T | Analog Devices / Maxim | Current Sense Amplifier | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) |
| MAX9934TAUA+ | Analog Devices / Maxim | Current Sense Amplifier | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| MAX7310ATE+ | Maxim Integrated | I2C I/O Expander | 9 | OreSat0 (Astra LV0009) (2022) |
| TCA9539QPWRQ1 | Texas Instruments | I2C I/O Expander | 9 | Quetzal-1 (2020) |
| MS-156C3 | Hirose | Interface IC | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024) |
| MIC842LYC5-TR | Microchip | Interface IC | 9 | OreSat0 (Astra LV0009) (2022) |
| BD2264G-MGTR | ROHM | Interface IC | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024) |
| FXMA108 | onsemi | Level Shifter | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| LSF0204QPWRQ1 | Texas Instruments | Level Shifter | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| TXB0108PWR | Texas Instruments | Level Shifter | 9 | UPSat (2017) |
| SN74LVC1G125DCKR | Texas Instruments | Logic Buffer | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| 74AUP1G08SE-7 | Diodes Incorporated | Logic Gate | 9 | Quetzal-1 (2020) |
| 74AUP2G14DW-7 | Diodes Incorporated | Logic Gate | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024) |
| 74AUP1G04GW | Nexperia | Logic Gate | 9 | Qubik-3 and Qubik-4 (Firefly Alpha Flight 2, FLTA002) (2022) |
| 74LVC1G00GV-Q100H | Nexperia | Logic Gate | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| 74LVC1G17GV-Q100,1 | Nexperia | Logic Gate | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| SN74LVC2G34DCKR | Texas Instruments | Logic Gate | 9 | BIRDS-3 constellation (2019); BIRDS-5 constellation (2022) |
| 74LVC2G34GW-Q100,1 | Nexperia USA Inc. | Logic Gate/Buffer | 9 | OreSat0.5 (Transporter-11) (2024) |
| SN74AUC1G07DCKR | Texas Instruments | Logic Gate/Buffer | 9 | OreSat0.5 (Transporter-11) (2024) |
| SN74LVC1G04QDCKRQ1 | Texas Instruments | Logic Gate/Buffer | 9 | OreSat0.5 (Transporter-11) (2024) |
| SN74LVC1G11IDCKRQ1 | Texas Instruments | Logic Gate/Buffer | 9 | OreSat0.5 (Transporter-11) (2024) |
| MCP6422-E/MS | Microchip | Op-Amp | 9 | BIRDS-4 (Tsuru / Guarani-1 / Maya-2) (2021) |
| TSV7723IST | ST | Op-Amp | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024) |
| OPA320 | Texas Instruments | Op-Amp | 9 | UPSat (2017) |
| TLV341AIDBVR | Texas Instruments | Op-Amp | 9 | FloripaSat-1 (COSPAR 2019-093G) (2019) |
| TLV8544DT | Texas Instruments | Op-Amp | 9 | Tartan Artibeus (TA-1, Transporter-3) (2022) |
| RV-3028-C7 32.768KHZ 1PPM-TA-QA | Micro Crystal AG | Real-Time Clock | 9 | OreSat0.5 (Transporter-11) (2024) |
| RM3000-f | Ricoh | Real-Time Clock | 9 | UPSat (2017) |
| PE014006 | Panasonic | Relay | 9 | KickSat-2 (PyCubed mainboard-v01) (2019) |
| LTC5507ES6#TRPBF | Analog | RF Power Detector | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024) |
| AD8318ACPZ-REEL7 | Analog Devices | RF Power Detector | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| LT5534ESC6#TRPBF | Analog Devices Inc | RF Power Detector | 9 | OreSat0.5 (Transporter-11) (2024) |
| QPC1022TR7 | Qorvo | RF Switch | 9 | OreSat0.5 (Transporter-11) (2024) |
| SKYA21003 | Skyworks | RF Switch | 9 | SIDLOC / Curium One (Ariane 6 maiden flight, VA262) (2024) |
| SKY13421-486LF | Skyworks Solutions | RF Switch | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| SI4112-D-GM | Silicon Labs | RF Synthesizer | 9 | OreSat0.5 (Transporter-11) (2024) |
| ADM3202ARUZ-REEL | Analog Devices | Transceiver | 9 | BIRDS-3 constellation (2019); BIRDS-5 constellation (2022) |
| TCAN330GDCNT | Texas Instruments | Transceiver | 9 | OreSat0 (Astra LV0009) (2022) |
| TCAN334GDCNT | Texas Instruments | Transceiver | 9 | Curium One (Ariane 6 maiden flight, VA262) (2024) |
| FT232RL-REEL | FTDI | USB-UART Bridge | 9 | Quetzal-1 (2020) |
| STWD100NYWY3F | STMicroelectronics | Watchdog Timer | 9 | BIRDS-3 constellation (2019); BIRDS-5 constellation (2022) |

## 6. Ограничения и порядок использования

1. **Heritage ≠ квалификация.** Запись означает, что компонент был в полетной BOM запущенного КА; она не подтверждает успешную работу в течение заданного срока и не заменяет анализ TID/SEE/SEL и деритинг. К каждой записи в базе приложены ссылки на первоисточники (полетные BOM, статьи, даташиты) — проверяйте их перед включением в документацию проекта.
2. **Смещение выборки.** База собрана в основном по открытым BOM кубсатов (Curium One, OreSat, Quetzal-1, Tartan Artibeus, FloripaSat-1, Qubik, BIRDS, UPSat, FOSSASat-1, KickSat-2 и др.). Для больших КА, военных и rad-hard компонентов используйте ESCC QPL, каталоги производителей (Frontgrade, Microchip, Teledyne, 3D PLUS, VPT, Vicor и др.) и satsearch.
3. **Точность партномера.** Heritage относится к конкретному суффиксу/корпусу. Примеры: MSP430FR5994IPMR (64-pin LQFP) подтвержден, а в проекте — MSP430FR5994IPNR (80-pin LQFP); TPS79930 — это 3.0 В, а не 3.3 В; TXB0108PWR — 8 каналов, а не 4. Проверяйте, что запись в базе соответствует вашему партномеру, корпусу и диапазону температур.
4. **Функциональное соответствие аналогов.** Предложенные замены могут отличаться интерфейсом (1-Wire → I2C), напряжением/током, числом каналов, логикой включения. Их нужно проверять по даташиту и схеме.
5. **Актуальная доступность.** COTS-компоненты с историей могут быть сняты с производства или недоступны для закупки в нужном корпусе. Перед выбором проверяйте наличие у дистрибьюторов и статус жизненного цикла (EOL / Last Time Buy).
6. **Радиационная стойкость.** ТЗ Gladiolus-1 задаёт 20 крад (Si) с сохранением работоспособности и деградацией после 20 крад, до 25 крад — базовая функциональность; heritage этого не гарантирует. Используйте GSFC Radiation Database (NEPP), JPL Radiation Effects Database, Zero-G Radiation Assurance, публикации по TID/SEE и собственные испытания на ускорителе.
7. **Пробелы базы.** В базе нет RS-485-трансиверов, 1-Wire-устройств DS18B20/DS24xx, MAX6301, REG103, LP3961, TPS73xx, CX4002LNL, AB-IOT-433, LSM6DS3, QMC5883P, W25Q128JVS, PCF8563T, AMS1117, ATmega1284P — для них подобраны аналоги с heritage (раздел 4.1) либо требуется отдельный поиск и испытания.

## 7. Ссылки

- **MHz Labs COTS Heritage Database:** <https://db.mhzlabs.com/components/search> · <https://mhzlabs.com/components> · API: `https://api.mhzlabs.com/api/v1/search?q=*&per_page=50&flight_heritage=true&page=1` · карточка на satsearch: <https://satsearch.co/products/mhz-labs-cots-component-flight-heritage-database> · поиск компонента: `https://db.mhzlabs.com/components/search?q=<part number>` · фильтр по категории: `https://db.mhzlabs.com/components/search?category=Microcontroller` (также RF Transceiver, RF Amplifier, Memory, FPGA, IMU, GPS/GNSS, Thermal, Battery, Solar Panel, Sun Sensor, Camera, Motor Driver, Structure, Interface/Logic IC, Discrete Semiconductor, Power Management, DC-DC Converter, Voltage Regulator, Connector, Passive Component)
- **satsearch:** <https://satsearch.co/products> · примеры: <https://satsearch.co/products/cubespace-gen2-cubeadcs-core>, <https://satsearch.co/products/redwirespace-star-tracker>
- **SatNow:** <https://www.satnow.com/>
- **CubeSat.Market / SmallSat.Market:** <https://www.cubesat.market/> · <https://www.smallsat.market/>
- **NASA State-of-the-Art Small Spacecraft Technology:** <https://www.nasa.gov/smallsat-institute/sst-soa/> · PDF: <https://www.nasa.gov/wp-content/uploads/2025/02/soa-2024.pdf> · NTRS: <https://ntrs.nasa.gov/citations/20250000142>
- **ESCC QPL:** <https://escies.org>
- **Радиационные данные:** <https://nepp.nasa.gov/> · <https://nepp.nasa.gov/radhome/RadDatabase/RadDataBase.html> · <https://zerogradiation.com/cots-in-space>
- **GASPACS / Raspberry Pi Zero:** <https://www.raspberrypi.com/news/raspberry-pi-zero-powers-cubesat-space-mission/>
- **Открытые полетные BOM (примеры, на которые опирается база):**
  - FOSSASat-1 (SX1278T, MAX6369KA+T, TPS2553DBVR, INA226AIDGSR, TMP100NA/3KG4) — <https://github.com/FOSSASystems/FOSSASAT-1/blob/master/Hardware/Beacon/BOM_PCBBeaconv4_20191204195310.csv>
  - UPSat (STM32F405RGT6, TPS79930, IS25LP128-JBLE, TXB0108PWR, CC1120) — <https://github.com/librespacefoundation/upsat-obc-hardware> · <https://github.com/librespacefoundation/upsat-comms-hardware>
  - Quetzal-1 (TPS2551QDBVRQ1, TPS2557DRBT, AP2112K-3.3TRG1, TMP100AQDBVRQ1, TPS63070) — <https://github.com/Quetzal-1-CubeSat-Team/quetzal1-hardware>
  - OreSat (STM32F091CBT6, TPS62111RSA) — <https://github.com/oresat/oresat-batteries>
  - Tartan Artibeus TA-1 (MSP430FR5994IPMR, CC1110F32RHHR, LSM9DS1TR) — <https://github.com/CMUAbstract/tartan-artibeus-hw>
  - PQ9ISH / Qubik (STM32L476RGT6, LDL1117S33R, AX5043) — <https://gitlab.com/librespacefoundation/pq9ish/pq9ish-comms-vu-hw>
- **Полная текстовая база (794 компонента):** `doc/info/cots_flight_heritage/README.md`, `components.csv`, `components.json`, `components.md` (выгружено 23.12.2026 через API MHz Labs).
