# Yüksek İrtifa Roket Sistemi (A3) — Yer İstasyonu Veri Linki

![CI](https://github.com/barankoc/a3-roket-yer-istasyonu/actions/workflows/ci.yml/badge.svg)
![C11](https://img.shields.io/badge/C-C11-blue)
![STM32](https://img.shields.io/badge/STM32-HAL-03234B)
![Python](https://img.shields.io/badge/Python-3.10%2B-blue)
![Rate](https://img.shields.io/badge/telemetri-10%20Hz-orange)
![License](https://img.shields.io/badge/license-MIT-green)

> A3 kategorisindeki, **15.000 ft** hedef irtifalı bir roketin uçuş verilerini (konum, ivme, basınç) yer
> istasyonuna **10 Hz** ile anlık aktaran ve ekranda görselleştiren veri linki.

| | |
|---|---|
| **Proje türü** | Takım projesi (A3 kategorisi, yüksek irtifa roketi) |
| **Hedef irtifa** | 15.000 ft (4.572 m) |
| **Rolüm** | Yer istasyonu veri linki ve yer istasyonu yazılımı: telemetri paketleme, aktarım, ayrıştırma, görselleştirme |
| **Sonuç** | 10 Hz veri aktarımı; roket telemetrisini yer istasyonunda anlık izlemeyi sağlayan Python modülü |

> **Bu depo hakkında:** Uçuş bilgisayarının sensör sürücüleri, kurtarma (paraşüt) mantığı ve mekanik
> tasarım takımın diğer alt sistemlerine aittir ve burada yer almaz. Bu depoda benim sorumlu olduğum
> **telemetri paketleme (STM32 tarafı)** ve **yer istasyonu yazılımı** bulunur. Grafikler ve örnek çıktılar
> depodaki **uçuş simülatörüyle** üretilmiştir; gerçek uçuş verisi değildir.

---

## İçindekiler
1. [Sistem Mimarisi](#1-sistem-mimarisi)
2. [Telemetri Paketi](#2-telemetri-paketi)
3. [Uçuş Bilgisayarı Tarafı (STM32)](#3-uçuş-bilgisayarı-tarafı-stm32)
4. [Yer İstasyonu Yazılımı (Python)](#4-yer-istasyonu-yazılımı-python)
5. [Kurulum ve Kullanım](#5-kurulum-ve-kullanım)
6. [Testler](#6-testler)
7. [Tasarım Kararları](#7-tasarım-kararları)

---

## 1. Sistem Mimarisi

```mermaid
flowchart LR
    subgraph ROCKET["Roket — STM32 uçuş bilgisayarı"]
        GPS[GPS<br/>NMEA / UART] --> PK
        IMU[İvmeölçer] --> PK
        BARO[Barometre] --> PK
        PK["telemetry_task.c<br/>10 Hz paketleme<br/>48 B, CRC16"] --> DMA[UART DMA]
        DMA --> RFA[Uzun menzilli<br/>RF modül]
    end
    RFA -. "RF link<br/>10 Hz" .-> RFG
    subgraph GS["Yer İstasyonu — Python"]
        RFG[RF modül<br/>USB-UART] --> SP["StreamParser<br/>sync + CRC + seq"]
        SP --> UI["Canlı ekran<br/>irtifa, hız, ivme,<br/>basınç, yer izi"]
        SP --> LOG["Kayıt<br/>.bin + .csv"]
        LOG --> REP["Uçuş sonrası rapor"]
    end
```

| Aşama | Bileşen | Dosya |
|---|---|---|
| Sensör verisinin toplanması | GPS (NMEA GGA), ivmeölçer, barometre arayüzü | `firmware/Core/Src/telemetry_task.c`, `gps_nmea.c` |
| Paketleme | 48 baytlık ikili çerçeve, CRC-16 | `firmware/Core/Src/telemetry.c` |
| Aktarım | 10 Hz zamanlayıcı + bloklamayan UART DMA | `firmware/Core/Src/stm32_integration_example.c` |
| Ayrıştırma | Akış ayrıştırıcı, yeniden senkronizasyon, kayıp sayımı | `ground_station/yer_istasyonu/protocol.py` |
| Görselleştirme | matplotlib canlı panel, olay günlüğü | `ground_station/yer_istasyonu/app.py` |
| Kayıt / rapor | ham bayt + CSV, uçuş özeti | `recorder.py`, `report.py` |

## 2. Telemetri Paketi

48 bayt, little-endian. Tüm değerler **tam sayı** olarak ölçeklenir (FPU yükü ve float taşınabilirlik
sorunu yok).

```
 AA 55 | len=42 | id=01 | seq | t_ms | lat | lon | gps_alt | baro_alt | p | T | ax ay az | vz | state sats fix flags | rsv | CRC16
  2 B     1 B     1 B    2 B   4 B    4 B   4 B    4 B       4 B      4 B 2 B   3×2 B     2 B        4×1 B        2 B     2 B
```

| Alan | Birim | Neden bu ölçek |
|---|---|---|
| `lat_e7`, `lon_e7` | derece × 10⁷ | ~1 cm çözünürlük, GPS ile aynı format |
| `baro_alt_dm`, `gps_alt_dm` | desimetre | 15.000 ft = 45.720 dm, int32 bol yeter |
| `pressure_pa` | Pa | 4.572 m'de ≈ 57.000 Pa |
| `ax/ay/az_mg` | mili-g | ±32 g aralık (motor itkisi + paraşüt şoku) |
| `vz_dms` | dm/s | ±3.276 m/s |
| `seq` | sayaç | yer istasyonunda **paket kaybı** hesabı |
| `state` | enum | PAD, BOOST, COAST, APOGEE, DROGUE, MAIN, LANDED |

**Bant genişliği:** 48 B × 10 Hz = 480 B/s ≈ **3,84 kbps** (RF modül hava hızının rahatça altında).
Ayrıntılar: [docs/PACKET.md](docs/PACKET.md)

## 3. Uçuş Bilgisayarı Tarafı (STM32)

```c
/* 10 Hz: TIM6 kesmesi sadece bayrak kaldırır, iş ana döngüde yapılır */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == htim6.Instance) g_tick_10hz = 1;
}

static int radio_send(const uint8_t *buf, uint16_t len) {
    if (huart1.gState != HAL_UART_STATE_READY) return -1;  /* önceki çerçeve hâlâ gidiyor: atla, bekleme */
    memcpy(g_tx_buf, buf, len);                             /* DMA için statik tampon */
    return HAL_UART_Transmit_DMA(&huart1, g_tx_buf, len) == HAL_OK ? 0 : -1;
}
```

* **Bloklamayan gönderim:** Telemetri hiçbir zaman uçuş kritik döngüyü bekletmez; DMA meşgulse çerçeve
  atlanır ve `send_busy` sayacı artar.
* **NMEA ayrıştırıcı:** `sscanf`/`strtod` kullanmadan, heap olmadan, bayt bayt; checksum doğrulamalı.
* **Barometrik irtifa:** `h = 44330 · (1 − (p/p₀)^0.1903)`, rampadaki basınç p₀ referans alınır;
  dikey hız düşük geçiren filtre ile türetilir.
* **Eskimiş GPS:** 2 s'den eski GGA verisi pakete konmaz (`TLM_F_GPS_OK` bayrağı düşer).
* Sensör sürücüleri `tlm_hooks_t` arayüzü ile bağlanır → modül masaüstünde birim testlenebilir.

CubeMX ayarları ve entegrasyon adımları: [docs/FIRMWARE.md](docs/FIRMWARE.md)

## 4. Yer İstasyonu Yazılımı (Python)

![Simülasyon uçuşu](docs/img/sim_flight_plots.png)
*Simülatörle üretilmiş 15.000 ft profili üzerinde uçuş sonrası rapor grafikleri (sentetik veri).*

**StreamParser** — RF linkten gelen ham baytları anlamlı alanlara çevirir:
1. `AA 55` senkron kelimesini arar,
2. uzunluk, mesaj kimliği ve CRC'yi doğrular,
3. hata olursa **yalnızca bir bayt** atlayıp tekrar arar (bozuk çerçevenin içinde başlayan sağlam
   çerçeve kaybolmaz),
4. 16 bitlik `seq` üzerinden kayıp paketleri sayar (sarma dahil).

**Canlı ekran** (`app.py`): irtifa (barometrik + GPS), dikey hız, eksenel ivme, basınç, yer izi; link
durumu (OK / WEAK / LOST), alım hızı (Hz), kayıp %, CRC hataları, maksimum değerler ve durum geçişi olay
günlüğü. 10 Hz yenilenir. `--headless` ile yalnızca konsol.

**Kayıt ve tekrar oynatma:** Alınan her bayt `.bin` olarak saklanır (uçuş birebir tekrar oynatılabilir),
çözülen her çerçeve `.csv`'ye yazılır. `report.py` uçuş sonrası özet üretir:

```
| Tepe noktası (apogee)        | 4556 m (14946 ft), T+34.4 s |
| Maks. dikey hız              | 313 m/s                     |
| Drogue iniş hızı (ort.)      | -24.8 m/s                   |
| Alınan çerçeve / kayıp       | 2915 / 51 (%1.72)           |
| Ortalama alım hızı           | 9.83 Hz                     |
```
*(Simülatörde %1 paket kaybı ve %0,5 bit hatası enjekte edilmiş koşu.)*

## 5. Kurulum ve Kullanım

```bash
git clone https://github.com/barankoc/a3-roket-yer-istasyonu.git && cd a3-roket-yer-istasyonu

# Firmware modülleri: masaüstünde test
make -C firmware test

# Yer istasyonu
cd ground_station && pip install -r requirements.txt

# Gerçek RF modül ile
python -m yer_istasyonu.app --serial /dev/ttyUSB0 --baud 57600      # Windows: --serial COM5

# Donanımsız: simülatör + canlı ekran (iki terminal)
python -m yer_istasyonu.app --udp 0.0.0.0:5600
python -m yer_istasyonu.simulator --udp 127.0.0.1:5600 --speedup 3 --loss 1 --bitflip 0.5

# Uçuş sonrası
python -m yer_istasyonu.app --replay logs/flight_YYYYMMDD_HHMMSS.bin --speed 5
python -m yer_istasyonu.report logs/flight_YYYYMMDD_HHMMSS.bin --out reports/
```

## 6. Testler

| Seviye | Ne test ediliyor | Komut |
|---|---|---|
| C birim testleri (32 kontrol) | paketleme ↔ çözme, CRC bit hatası, satürasyon, NMEA (N/S/E/W, checksum, çöp veri), barometrik formül, 10 Hz görev (sahte donanımla), eskimiş GPS, DMA meşgul | `make -C firmware test` |
| Python birim testleri | CRC, parçalı UART teslimi, çöp + bozuk çerçeve + kayıp, 16 bit `seq` sarması | `pytest ground_station/tests` |
| **C ↔ Python çapraz test** | C'nin paketlediği 25 çerçeve Python'da birebir aynı alanlara çözülür ve Python aynı baytları üretir | CI: `make vectors` → pytest |
| Cortex-M4 derleme | `arm-none-eabi-gcc -mcpu=cortex-m4 -Werror` | CI |
| Uçtan uca | simülatör (kayıp + bit hatası) → tekrar oynatma → rapor | CI |

## 7. Tasarım Kararları

| Karar | Gerekçe |
|---|---|
| Sabit uzunlukta ikili paket | Basit ayrıştırma, 10 Hz için öngörülebilir bant genişliği |
| CRC sync baytlarını kapsamaz | Sync zaten sabit; CRC uzunluk + yük bütünlüğünü korur |
| 2 baytlık sync (`AA 55`) | Tek bayta göre yanlış senkron olasılığı çok daha düşük |
| `seq` alanı | Yer istasyonunda kayıp oranı ölçülebilir (link kalitesi göstergesi) |
| Ham bayt kaydı | Ayrıştırıcıdaki bir hata sonradan düzeltilip uçuş yeniden çözülebilir |
| Telemetri bloklamaz | Uçuş bilgisayarının asıl görevi (kurtarma) telemetriden etkilenmez |

---

**Baran Koç** — [LinkedIn](https://linkedin.com/in/barankoc) · [GitHub](https://github.com/barankoc)
