# Firmware Entegrasyonu (STM32CubeIDE)

Telemetri modülleri HAL'den bağımsızdır; donanıma özel kısım yalnızca
[`stm32_integration_example.c`](../firmware/Core/Src/stm32_integration_example.c) dosyasındadır.

## 1. CubeMX Ayarları

| Çevre birimi | Ayar | Amaç |
|---|---|---|
| **TIM6** | Kesme açık; `f_TIM / ((PSC+1)(ARR+1)) = 10 Hz` (ör. 84 MHz: PSC=8399, ARR=999) | 10 Hz telemetri tetiği |
| **USART1** | 57600 8N1, **TX DMA** (Normal mod), global kesme açık | RF modül |
| **USART2** | GPS baud hızı (9600 veya 115200), RX kesmesi | GPS NMEA |
| **NVIC** | TIM6 < USART2 < DMA önceliği | GPS baytı kaçırılmaz |

## 2. Projeye Ekleme

1. `Core/Inc/*.h` ve `Core/Src/telemetry.c`, `gps_nmea.c`, `telemetry_task.c`,
   `stm32_integration_example.c` dosyalarını projeye kopyalayın.
2. Derleyici tanımlarına `USE_TELEMETRY_EXAMPLE` ekleyin.
3. Aviyonik yazılımı şu fonksiyonları sağlamalıdır:
   ```c
   int     avionics_read_imu(imu_sample_t *out);
   int     avionics_read_baro(baro_sample_t *out);
   uint8_t avionics_flight_state(void);
   uint8_t avionics_recovery_flags(void);
   float   avionics_pad_pressure_pa(void);
   ```
4. `main.c`:
   ```c
   /* USER CODE BEGIN 2 */
   telemetry_app_init();
   /* USER CODE END 2 */
   while (1) {
       telemetry_app_poll();
       /* diğer aviyonik görevler */
   }
   ```

## 3. Zamanlama Bütçesi

| İşlem | Süre (yaklaşık, 84 MHz Cortex-M4) |
|---|---|
| `tlm_task_tick` (sensör okuma hariç) | < 50 µs |
| CRC-16 (44 bayt, bit bit; ~1.800 çevrim) | ~ 20 µs |
| UART DMA 48 bayt @ 57600 | 8,3 ms (CPU'yu meşgul etmez) |
| Periyot | 100 ms |

## 4. Kesme Güvenliği

* TIM6 kesmesi yalnızca `g_tick_10hz` bayrağını kaldırır (`volatile`); paketleme ana döngüdedir.
* GPS RX kesmesinde bayt `nmea_feed`'e verilir; tam bir GGA cümlesi geldiğinde `tlm_task_on_gps` çağrılır.
* DMA kaynak tamponu statiktir (`g_tx_buf`); yığın (stack) üzerindeki bir tampon, fonksiyon döndükten
  sonra DMA tarafından okunacağı için kullanılmaz.
* DMA meşgulse yeni çerçeve **atlanır**; telemetri hiçbir zaman bekleme döngüsüne girmez.

## 5. Masaüstünde Test

```bash
make -C firmware test      # 32 kontrol
make -C firmware vectors   # C ↔ Python çapraz test vektörleri
```
