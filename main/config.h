#pragma once

#include "driver/gpio.h"

/* ---------- Audio capture (I2S0, PDM RX) ---------- */
#define DAQ_SAMPLE_RATE_HZ      48000   /* PDM clock = 64 * fs = 3.072 MHz (MP34DT01-M max 3.25 MHz) */
#define DAQ_NUM_CHANNELS        6
#define DAQ_BLOCK_FRAMES        320     /* frames per DMA buffer / read: 320 * 6 ch * 2 B = 3840 B (< 4092 B limit) */
#define DAQ_DMA_DESC_NUM        16      /* 16 DMA buffers, ~110 ms of buffering */
/* Frames per DMA buffer as given to the driver: MUST be a multiple of 3. The PDM RX driver sizes a DMA buffer as
 * dma_frame_num x (its slot count, which need not be our 6) x 2 B; when a buffer is lost on overflow, a size that is
 * not a whole number of 6-channel frames (12 B) shifts every later sample: the channels rotate (M1 -> M3 ...) and the
 * order changed from one start / build to the next (26.11.2026). 330 x 2 slots x 2 B = 110 frames, 330 x 6 x 2 B =
 * 3960 B (< 4092 B limit): whole frames in both cases. */
#define DAQ_DMA_FRAME_NUM       330
#define DAQ_WARMUP_MS           100     /* discarded after start: mic turn-on (10 ms) + HP filter settling */

/*
 * Variant A: common clock, 3 data lines, each line shared by one body mic (short wire)
 * and one arm mic (long wire). SEL low = left slot, SEL high = right slot.
 */
#define DAQ_PIN_PDM_CLK         GPIO_NUM_4
#define DAQ_PIN_PDM_DIN0        GPIO_NUM_5   /* M1 (body) + M4 (arm) */
#define DAQ_PIN_PDM_DIN1        GPIO_NUM_6   /* M2 (body) + M5 (arm) */
#define DAQ_PIN_PDM_DIN2        GPIO_NUM_7   /* M3 (body) + M6 (arm) */

/* SEL of every mic is driven by its own GPIO, set before the clock starts */
#define DAQ_PIN_MIC_SEL         { GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_8, GPIO_NUM_9, GPIO_NUM_14, GPIO_NUM_21 }  /* M1..M6 */
#define DAQ_MIC_SEL_LEVEL       { 0, 0, 0, 1, 1, 1 }   /* body mics left slot, arm mics right slot */

/*
 * Output channel k (M1..M6) is taken from raw slot DAQ_CHANNEL_MAP[k] of the I2S frame.
 * Raw slots: 0 = line0 L, 1 = line0 R, 2 = line1 L, 3 = line1 R, 4 = line2 L, 5 = line2 R.
 * With the SEL levels above: M1 = 0, M2 = 2, M3 = 4, M4 = 1, M5 = 3, M6 = 5.
 * Confirm with a tap test: tap M1, M2, ... one by one and watch which level rises in the status line.
 */
#define DAQ_CHANNEL_MAP         { 0, 2, 4, 1, 3, 5 }

/* ---------- microSD (SPI, Pololu 2597) ---------- */
#define DAQ_PIN_SD_SCK          GPIO_NUM_12
#define DAQ_PIN_SD_MOSI         GPIO_NUM_11
#define DAQ_PIN_SD_MISO         GPIO_NUM_13
#define DAQ_PIN_SD_CS           GPIO_NUM_10
#define DAQ_SD_FREQ_KHZ         20000
#define DAQ_SD_MOUNT_POINT      "/sdcard"
#define DAQ_SD_RING_BYTES       (512 * 1024)  /* PSRAM, ~0.9 s of audio, absorbs card write stalls */
#define DAQ_SD_CHUNK_BYTES      (32 * 1024)   /* size of a single fwrite */
#define DAQ_SD_FILE_SECONDS     300           /* gapless rotation to a new WAV file */
#define DAQ_SD_CSV_RING_BYTES   (32 * 1024)   /* PSRAM, CSV log lines from dsp.c (~3 s at 31 lines/s) */

/* ---------- USB stream (native USB, USB-Serial-JTAG) ---------- */
#define DAQ_USB_RING_BYTES      (128 * 1024)  /* PSRAM */
#define DAQ_USB_CHUNK_BYTES     4096
#define DAQ_USB_TX_BUFFER_BYTES (16 * 1024)
#define DAQ_USB_WRITE_TIMEOUT_MS 20

/* ---------- UI ---------- */
#define DAQ_PIN_BUTTON          GPIO_NUM_16   /* active low, toggles recording */
#define DAQ_STATUS_PERIOD_MS    1000

/* ---------- System: battery monitor (INA219 on the UPS HAT), status LED ---------- */
#define DAQ_PIN_I2C_SDA         GPIO_NUM_1
#define DAQ_PIN_I2C_SCL         GPIO_NUM_2
#define DAQ_INA219_ADDR         0x43          /* Waveshare UPS HAT (C) default, confirm with an I2C scan */
#define DAQ_INA219_SHUNT_MOHM   10            /* R9 on the HAT */
#define DAQ_BATTERY_CURRENT_SIGN (-1)         /* chosen so that + = charging; flip if the sign is wrong on the device */
#define DAQ_BATTERY_RINT_MOHM   150           /* cell + protection resistance, used to correct voltage under load */
#define DAQ_PIN_LED             GPIO_NUM_48   /* on-board WS2812 (DevKitC-1 v1.0; v1.1 uses GPIO38) */
#define DAQ_LED_BRIGHTNESS      24            /* 0..255 */
#define DAQ_IDENTIFY_MS         3000

/* ---------- BLE (NimBLE, GATT "AudioLoc", see docs/ble_gatt.md) ---------- */
#define DAQ_FW_VERSION_MAJOR    0
#define DAQ_FW_VERSION_MINOR    9
#define DAQ_FW_VERSION_PATCH    0
#define DAQ_BLE_NAME_PREFIX     "AudioLoc-"   /* + last 2 bytes of the BT MAC */
#define DAQ_BLE_HOP_MS          32            /* Result notification period */
#define DAQ_BLE_MAX_SOURCES     2             /* sources per Result frame */
#define DAQ_BLE_MAP_AZ_BINS     36            /* SRP map: 10 deg cells */
#define DAQ_BLE_MAP_EL_BINS     18
#define DAQ_BLE_MAP_RATE_HZ     5             /* default, changed by the app (0 = off, max 10), stored in NVS */
#define DAQ_BLE_SCOPE_FRAMES    256           /* Scope (0008): frames per snapshot, 6 ch at full rate (5.3 ms, 3 kB) */
#define DAQ_BLE_SCOPE_MAX_HZ    5             /* snapshots per second, set by the app (control 0x0B), not stored */
#define DAQ_BLE_TEST_PATTERN    0             /* 1 = send a synthetic moving source and map */

/* ---------- Localization defaults (runtime values live in NVS, see daq_settings_t) ---------- */
#define DAQ_SPEED_OF_SOUND_MPS  343.0f        /* changed from the app (BLE control 0x08) */
#define DAQ_ALGORITHM_DEFAULT   DAQ_ALG_A_GCC_LS
#define DAQ_TRACKER_MODE_DEFAULT DAQ_TRACK_KALMAN      /* speaker tracker (BLE control 0x0A, `trk N`); 1-3 = histogram
                                                         * tracker (several speakers), 4 = Kalman K (one, smoothest) */
#define DAQ_OUTPUT_MASK_DEFAULT (DAQ_OUT_TRACKED | DAQ_OUT_RAW)   /* BLE outputs (BLE control 0x09, `out N`) */
#define DAQ_TRACK_MAX           4             /* tracks kept by the tracker (track.c) */

/* DSP pipeline (dsp.c, 0.9.0): core 1 = capture + front end (FFT, VAD, GCC-PHAT), core 0 = localization (A / B / C),
 * tracker, BLE result, CSV. Frames go from core 1 to core 0 through a queue; the spectra and correlations that B and C
 * need travel in one of DAQ_DSP_SLOTS buffers (PSRAM, ~47 kB each). A voice frame that finds no free buffer (core 0
 * still busy with earlier frames) is passed on without localization and counted in g_daq.loc_skipped. */
#define DAQ_DSP_SLOTS           3
#define DAQ_LOC_QUEUE           16            /* frames waiting for core 0 (~0.5 s) */
#define DAQ_LOC_TASK_PRIO       3             /* core 0, below storage / stream / BLE host */
/* Live VAD floor = quietest frame of the last DAQ_VAD_STEADY_FRAMES frames (940 = ~30 s, as tools/pc_localize.py
 * --vad steady), so a steady source stays "voice". 0 = reference rule of daq-sim (floor rises 0.05 dB per frame:
 * a steady sound stops being voice after ~6 s). Replay always uses the reference rule (comparison with Python). */
#define DAQ_VAD_STEADY_FRAMES   940
/* Live VAD: the floor never counts higher than this (band energy, dB as energy_db in the CSV). A source that plays from
 * the start (a tone) would otherwise become the floor itself and never count as voice. Quiet room on the prototype
 * (26.11.2026): -20 .. -14 dB, music at 1-2 m: -5 .. +8 dB. */
#define DAQ_VAD_ABS_FLOOR_DB    (-17.0f)
/* Live VAD: voice = this many dB above the floor (replay keeps the daq-sim 9 dB). 26.11.2026: 9 dB missed taps. */
#define DAQ_VAD_LIVE_MARGIN_DB  6.0f
/* Common-mode interference (live): the same signal in all channels at the same time (seen on the prototype in quiet
 * frames, e.g. pulses every ~0.2 s) gives time differences ~0 for every pair, which the algorithms explain as a source
 * ~0.5 m straight below the array ("bottom of the sphere"). A frame where at least DAQ_CM_MIN_PAIRS of the 9 body-arm
 * pairs have |tau| < DAQ_CM_TAU_US is not voice. A real source makes that many body-arm delays ~0 only from almost
 * straight above / below, which is lost. 26.11.2026: 5 pairs / 50 us and 7 / 30 us rejected too much on the device (taps
 * counted as noise), now all 9 pairs within 20 us: only a signal that is the same in every channel. */
#define DAQ_CM_TAU_US           20.0f
/* Live: sources below this elevation are dropped (raw result and tracker input). Speakers next to a tripod at head
 * height are not that far down; what is (on the prototype: ~0.5 m straight below) is interference. -90 = off. */
#define DAQ_MIN_ELEVATION_DEG   (-60.0f)
#define DAQ_B_EVERY_N_VOICE      2       /* SRP-PHAT (B) on every 2nd voice frame: ~56 ms on the ESP32-S3, a frame is
                                          * 32 ms (27.11.2026) */
#define DAQ_CM_MIN_PAIRS        9

/*
 * Mic positions M1..M6 in mm, 0.1 mm resolution (pinout DAQ-PIN-01 is the reference):
 * origin = centre of the M1-M3 triangle, x = azimuth 0, y = azimuth 90, z = up.
 * Body: at 90/210/330 deg. The mic holes are 60 mm apart, but the measured M1-M3 delays fit an EFFECTIVE side of 45 mm
 * (fit on the 3 device CSVs of 27.11.2026, source on a circle 20 cm above the plane at 1-1.5 m: body residual 12 us
 * with 45 mm, 34 us with 60 mm; the arm positions below fit as measured). Cause not known yet (common-mode signal
 * pulling small delays to 0, or the housing); physical values: 0 / 34.6, -30 / -17.3, 30 / -17.3.
 * Arms: 400 mm in a straight line from the centre of M1-M3, M4 / M5 / M6 80 / 110 / 80 mm above its plane (measured
 * 27.11.2026), so 391.9 / 384.6 / 391.9 mm horizontally, at 150 (M4) / 270 (M5) / 30 (M6) deg.
 * Measured values are entered from the console (`mic N x y z`) and stored in NVS.
 */
#define DAQ_MIC_XYZ_MM { \
    {    0.0f,   26.0f,    0.0f }, \
    {  -22.5f,  -13.0f,    0.0f }, \
    {   22.5f,  -13.0f,    0.0f }, \
    { -339.4f,  196.0f,   80.0f }, \
    {    0.0f, -384.6f,  110.0f }, \
    {  339.4f,  196.0f,   80.0f }, \
}
