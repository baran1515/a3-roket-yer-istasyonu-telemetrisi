# Telemetri Paketi — Bayt Düzeni

Toplam **48 bayt**, little-endian. Kaynak: [`firmware/Core/Inc/telemetry.h`](../firmware/Core/Inc/telemetry.h),
Python karşılığı: [`ground_station/yer_istasyonu/protocol.py`](../ground_station/yer_istasyonu/protocol.py).

| Ofset | Boyut | Alan | Tip | Birim / ölçek |
|---|---|---|---|---|
| 0 | 2 | sync | — | `0xAA 0x55` |
| 2 | 1 | len | u8 | yük uzunluğu = 42 |
| 3 | 1 | msg_id | u8 | `0x01` FLIGHT_DATA |
| 4 | 2 | seq | u16 | paket sayacı |
| 6 | 4 | t_ms | u32 | açılıştan beri ms |
| 10 | 4 | lat_e7 | i32 | derece × 1e7 |
| 14 | 4 | lon_e7 | i32 | derece × 1e7 |
| 18 | 4 | gps_alt_dm | i32 | MSL, dm |
| 22 | 4 | baro_alt_dm | i32 | rampaya göre (AGL), dm |
| 26 | 4 | pressure_pa | u32 | Pa |
| 30 | 2 | temp_cdeg | i16 | 0,01 °C |
| 32 | 2 | ax_mg | i16 | mili-g (roket ekseni) |
| 34 | 2 | ay_mg | i16 | mili-g |
| 36 | 2 | az_mg | i16 | mili-g |
| 38 | 2 | vz_dms | i16 | dm/s |
| 40 | 1 | state | u8 | 0 PAD … 6 LANDED |
| 41 | 1 | sats | u8 | kullanılan uydu |
| 42 | 1 | fix | u8 | 0 yok, 2 2D, 3 3D |
| 43 | 1 | flags | u8 | b0 baro, b1 IMU, b2 GPS, b3 drogue, b4 main |
| 44 | 2 | reserved | u16 | 0 |
| 46 | 2 | crc16 | u16 | CRC-16/CCITT-FALSE, bayt [2..45] |

## Python `struct` karşılığı
```python
PAYLOAD = struct.Struct("<HIiiiiIhhhhhBBBBH")   # 42 B
```

## Örnek çerçeve (C test vektörü)
```
aa552a01 faff 07000000 40bda917 c0e4a0ec 28230000 00000000 cd8b0100 d007 20d1 ffff 0000 b80b 00 06 03 00 0000 1a73
```
→ seq 65530, t 7 ms, lat 39.7°, lon −32.5°, GPS irtifa 900,0 m, basınç 101325 Pa, sıcaklık 20,00 °C,
ax −12,0 g, ay −0,001 g, vz 300,0 m/s, durum PAD, 6 uydu, 3D fix.

## Bant genişliği

| Hız | Bayt/s | bit/s |
|---|---|---|
| 10 Hz | 480 | 3.840 |
| 20 Hz (gelecekte) | 960 | 7.680 |

Seri hat 57600 baud (8N1 → 5.760 B/s) olduğundan UART %8,3 doluluk ile çalışır.
