# COTS Heritage Database — текстовая база компонентов с лётной историей

Полная выгрузка **MHz Labs COTS Heritage Database** (<https://db.mhzlabs.com/components/search>) по состоянию на **23.12.2026**:

- **794 компонента** с документально подтверждённой лётной историей (все записи базы с `flight_heritage=true`);
- **21 категория**, **167 производителей**, **841 миссия** (51 уникальное название), годы миссий 2008–2024;
- **2 798 ссылок на первоисточники** (полётные BOM, статьи, даташиты); у 59 компонентов указан прямой URL даташита;
- TRL: 9 — у 790 записей, 8 — у 4; ITAR-статус: `unknown` — 767, `free` — 24, `restricted` — 3.

Всего в исходной базе 883 записи; 89 записей без лётной истории в выгрузку не включены.

> **Что такое heritage в этой базе.** Компонент входит в полётную BOM спутника, который был запущен. Это **не квалификация** и не заменяет собственный анализ радиационной стойкости (TID/SEE/SEL) и деритинг. Текущая коммерческая доступность и статус жизненного цикла (EOL/LTB) не проверялись — перед закупкой проверяйте у дистрибьюторов.

## Файлы

| Файл | Что внутри |
|---|---|
| `components.csv` | Плоская таблица для Excel/LibreOffice и скриптов: 794 строки, 19 столбцов, кодировка UTF-8 с BOM |
| `components.json` | Полная вложенная структура: `missions` (имя, год, высота орбиты, исход), `source_papers` (название, URL, год, DOI), `key_specs` (объект), описание, даташит, ссылка на карточку |
| `components.md` | Человекочитаемый каталог: 21 раздел по категориям, таблицы «компонент — производитель — подкатегория — TRL — миссии — параметры — число источников» |
| `README.md` | Это описание: состав, поля, примеры запросов, порядок обновления |

## Состав по категориям

| Категория | Записей | Категория | Записей |
|---|---:|---|---:|
| Passive Component | 453 | Battery | 5 |
| Connector | 76 | Motor Driver | 5 |
| Interface/Logic IC | 56 | Structure | 5 |
| Discrete Semiconductor | 54 | Thermal | 5 |
| Power Management | 34 | FPGA | 2 |
| Microcontroller | 20 | Camera | 1 |
| DC-DC Converter | 19 | Solar Panel | 1 |
| RF Transceiver | 12 | Sun Sensor | 1 |
| Voltage Regulator | 12 | IMU | 9 |
| RF Amplifier | 11 | Memory | 6 |
| GPS/GNSS | 7 | **Итого** | **794** |

Категории `Microcontroller` (20), `RF Transceiver` (12), `RF Amplifier` (11), `Memory` (6), `FPGA` (2), `GPS/GNSS` (7), `IMU` (9), `Camera` (1), `Sun Sensor` (1), `Thermal` (5), `DC-DC Converter` (19), `Voltage Regulator` (12), `Power Management` (34), `Battery` (5), `Solar Panel` (1), `Motor Driver` (5), `Structure` (5), `Interface/Logic IC` (56), `Discrete Semiconductor` (54) и `Connector` (76) вместе дают 341 непассивную запись (`Passive Component` — 453 записи).

## Поля CSV

| Поле | Описание |
|---|---|
| `id` | ID записи в MHz Labs DB; используется в ссылке на карточку |
| `name` | Название / партномер компонента (как в базе) |
| `manufacturer` | Производитель |
| `category`, `subcategory` | Категория и подкатегория |
| `trl` | TRL по оценке базы (9 или 8) |
| `flight_heritage`, `verified` | Флаги базы (в этой выгрузке всегда `True`) |
| `itar_status` | `unknown`, `free` или `restricted` |
| `missions`, `mission_years` | Миссии и годы через `; ` |
| `mission_outcomes` | Исход/описание миссии через ` | ` (в порядке `missions`) |
| `key_specs` | Плоский список `ключ=значение; ...`: электрические параметры, корпус, заметки по TID/SEL, а для многих записей — BOM-метаданные (плата, позиционные обозначения, дистрибьюторский номер) |
| `heritage_evidence_strength` | Оценка силы доказательств из базы (`high` и т.п.), если указана |
| `description` | Текстовое описание из базы |
| `datasheet_url` | Прямая ссылка на даташит (заполнена у 59 записей) |
| `source_count` | Число первоисточников |
| `source_urls` | URL первоисточников через ` | ` (полётные BOM, статьи, даташиты, записи о миссиях) |
| `db_url` | Ссылка на карточку компонента в веб-базе: `https://db.mhzlabs.com/components/search?part=<id>` |

## Формат JSON

```json
{
  "source": "MHz Labs COTS Heritage Database",
  "source_url": "https://db.mhzlabs.com/components/search",
  "api": "https://api.mhzlabs.com/api/v1",
  "retrieved": "2026-12-23",
  "count": 794,
  "components": [
    {
      "id": 399,
      "name": "TPS63070",
      "manufacturer": "Texas Instruments",
      "category": "DC-DC Converter",
      "subcategory": "Buck-Boost Regulator",
      "trl": 9,
      "flight_heritage": true,
      "verified": true,
      "itar_status": "unknown",
      "description": "...",
      "key_specs": { "vin_min_v": 2.0, "vin_max_v": 16.0, "...": "..." },
      "heritage_evidence_strength": "high",
      "missions": [
        { "name": "Quetzal-1", "year": 2020, "orbit_altitude_km": null, "outcome": "success" }
      ],
      "source_papers": [
        { "title": "...", "url": "...", "year": 2023, "doi": null }
      ],
      "datasheet_url": "",
      "db_url": "https://db.mhzlabs.com/components/search?part=399",
      "updated_at": "2026-..."
    }
  ]
}
```

Компоненты отсортированы по `category → subcategory → manufacturer → name`.

## Как искать

- **Веб-база:** <https://db.mhzlabs.com/components/search> — поиск по названию (`?q=TPS63070`), фильтр по категории (`?category=Microcontroller`), карточка (`?part=399`).
- **Excel / LibreOffice:** открыть `components.csv` (разделитель — запятая, кодировка UTF-8) и включить автофильтр по нужным столбцам.
- **PowerShell:**

```powershell
$db = Import-Csv .\components.csv -Encoding UTF8
$db | Where-Object { $_.category -in 'Microcontroller','RF Transceiver' } |
    Select-Object name, manufacturer, missions, mission_years, key_specs
```

- **Python:**

```python
import json
db = json.load(open("components.json", encoding="utf-8"))["components"]
for c in db:
    if c["category"] == "Microcontroller":
        print(c["name"], "|", c["manufacturer"], "|", [m["name"] for m in c["missions"]])
```

- **jq:**

```bash
jq -r '.components[] | select(.category == "Microcontroller")
       | [.name, .manufacturer, (.missions | map(.name) | join("; "))] | @tsv' components.json
```

## Как получено и как обновить

1. Список: `GET https://api.mhzlabs.com/api/v1/search?q=*&per_page=50&flight_heritage=true&page=1..16` (794 записи; `per_page` ≤ 50).
2. Детали: `GET https://api.mhzlabs.com/api/v1/components/{id}` для каждого из 794 ID (в ответе — `key_specs`, `missions` с исходами, `source_papers`, `datasheet_url`, даты обновления).
3. Сборка: `components.csv` (UTF-8 BOM), `components.json` (UTF-8 без BOM, вложенный), `components.md` (таблицы по категориям; параметры в таблице — сокращённая выжимка, полный набор — в CSV/JSON).

Данные выгружены 23.12.2026. Для обновления повторите шаги 1–2 и пересоберите файлы; проверяйте, что `count` в JSON совпадает с числом строк в CSV.

## Ограничения и замечания

- **Heritage ≠ квалификация:** запись подтверждает наличие компонента в полётной BOM, но не успешную работу в течение заданного срока и не радиационную стойкость. К каждой записи приложены первоисточники (`source_urls` / `source_papers`) — проверяйте их перед использованием в документации.
- **Точность партномера:** heritage относится к конкретному суффиксу/корпусу; совпадение по названию серии не гарантирует тот же корпус, температуру или электрические параметры.
- **Пассивные компоненты и разъёмы:** для большинства из них `key_specs` содержит только BOM-метаданные (плата, позиционное обозначение, дистрибьюторский номер) и значение из BOM (`bom_description`); электрических параметров в базе может не быть.
- **Покрытие:** база собрана в основном по открытым BOM кубсатов (Curium One, OreSat, Quetzal-1, Tartan Artibeus, FloripaSat-1, Qubik, BIRDS, UPSat, FOSSASat-1, KickSat-2 и др.) и не является полным перечнем всего, что летало на космических аппаратах.
- **Названия** миссий, производителей и исходов приведены как в исходной базе (возможны варианты написания и длинные текстовые исходы).
- **Даты:** `updated_at` записей базы лежат в диапазоне 2026-03-26 … 2026-11-10; выгрузка сделана 2026-12-23.

См. также: [`../flight_heritage_components.md`](../flight_heritage_components.md) — обзор источников и сопоставление компонентов с проектом Gladiolus-1.
