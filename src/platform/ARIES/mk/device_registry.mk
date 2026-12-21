# Declarative per-slot device registry for ARIES v3.0 (Batches 1-4).
# Single source of truth consumed by ARIES.mk and scripts/build_aries.py.
#
# Currently decoupled slots:
#   Batch 1: ARIES_GPS   := none | m10_ubx | ublox_auto
#            ARIES_MAG   := none | lis3mdl | ist8310
#   Batch 2: ARIES_IMU   := none | icm42688p
#            ARIES_BARO  := none | bmp388
#   Batch 3: ARIES_RX    := none | crsf
#            ARIES_TELEM := none | mavlink_usb | mavlink_uart1

ARIES_GPS_CHOICES   := none m10_ubx ublox_auto
ARIES_MAG_CHOICES   := none lis3mdl ist8310
ARIES_IMU_CHOICES   := none icm42688p
ARIES_BARO_CHOICES  := none bmp388
ARIES_RX_CHOICES    := none crsf
ARIES_TELEM_CHOICES := none mavlink_usb mavlink_uart1

# Legacy preset alias: map ARIES_M10_GPS_BENCH when explicit slot vars are unset.
ifeq ($(ARIES_GPS),)
ifeq ($(ARIES_M10_GPS_BENCH),1)
ARIES_GPS := m10_ubx
else
ARIES_GPS := none
endif
endif

ifeq ($(ARIES_MAG),)
ifeq ($(ARIES_M10_GPS_BENCH),1)
ARIES_MAG := ist8310
else
ARIES_MAG := lis3mdl
endif
endif

ifeq ($(ARIES_IMU),)
ARIES_IMU := icm42688p
endif

ifeq ($(ARIES_BARO),)
ARIES_BARO := bmp388
endif

ifeq ($(ARIES_RX),)
ARIES_RX := crsf
endif

ifeq ($(ARIES_TELEM),)
ifneq ($(filter $(ARIES_FLIGHT_MODE),MAVLINK_ONLY BENCH_DUAL_USB),)
ARIES_TELEM := mavlink_usb
else
ARIES_TELEM := none
endif
endif

# Fail-fast validation on unknown slot names (no silent fallback).
ifeq ($(filter $(ARIES_GPS),$(ARIES_GPS_CHOICES)),)
  $(error Invalid ARIES_GPS='$(ARIES_GPS)'; expected one of: $(ARIES_GPS_CHOICES))
endif
ifeq ($(filter $(ARIES_MAG),$(ARIES_MAG_CHOICES)),)
  $(error Invalid ARIES_MAG='$(ARIES_MAG)'; expected one of: $(ARIES_MAG_CHOICES))
endif
ifeq ($(filter $(ARIES_IMU),$(ARIES_IMU_CHOICES)),)
  $(error Invalid ARIES_IMU='$(ARIES_IMU)'; expected one of: $(ARIES_IMU_CHOICES))
endif
ifeq ($(filter $(ARIES_BARO),$(ARIES_BARO_CHOICES)),)
  $(error Invalid ARIES_BARO='$(ARIES_BARO)'; expected one of: $(ARIES_BARO_CHOICES))
endif
ifeq ($(filter $(ARIES_RX),$(ARIES_RX_CHOICES)),)
  $(error Invalid ARIES_RX='$(ARIES_RX)'; expected one of: $(ARIES_RX_CHOICES))
endif
ifeq ($(filter $(ARIES_TELEM),$(ARIES_TELEM_CHOICES)),)
  $(error Invalid ARIES_TELEM='$(ARIES_TELEM)'; expected one of: $(ARIES_TELEM_CHOICES))
endif

# Fail-fast UART1 / flight-mode ownership gates (HD3-01 / HD3-07).
ifeq ($(ARIES_RX),crsf)
ifeq ($(ARIES_TELEM),mavlink_uart1)
  $(error UART1 conflict: ARIES_RX='crsf' and ARIES_TELEM='mavlink_uart1' both claim SERIAL_PORT_USART1 (HD3-01))
endif
endif
ifeq ($(ARIES_TELEM),mavlink_usb)
ifeq ($(filter $(ARIES_FLIGHT_MODE),MAVLINK_ONLY BENCH_DUAL_USB),)
  $(error ARIES_TELEM='mavlink_usb' requires ARIES_FLIGHT_MODE in MAVLINK_ONLY or BENCH_DUAL_USB)
endif
endif
ifeq ($(ARIES_TELEM),none)
ifneq ($(filter $(ARIES_FLIGHT_MODE),MAVLINK_ONLY BENCH_DUAL_USB),)
  $(error ARIES_FLIGHT_MODE='$(ARIES_FLIGHT_MODE)' requires ARIES_TELEM='mavlink_usb')
endif
endif
ifeq ($(ARIES_TELEM),mavlink_uart1)
ifneq ($(filter $(ARIES_FLIGHT_MODE),MAVLINK_ONLY BENCH_DUAL_USB),)
  $(error ARIES_TELEM='mavlink_uart1' conflicts with USB MAVLink mode '$(ARIES_FLIGHT_MODE)'; use ARIES_FLIGHT_MODE=BENCH)
endif
endif

ifneq ($(ARIES_GPS),none)
ifeq ($(filter $(ARIES_FLIGHT_MODE),BENCH MAVLINK_ONLY BENCH_DUAL_USB),)
  $(error ARIES_GPS='$(ARIES_GPS)' requires ARIES_FLIGHT_MODE in BENCH, MAVLINK_ONLY, or BENCH_DUAL_USB)
endif
endif

ARIES_REGISTRY_FLAGS :=

# --- Slot: ARIES_GPS ---
ifeq ($(ARIES_GPS),none)
  ARIES_REGISTRY_FLAGS += -DARIES_GPS_NONE=1
else ifeq ($(ARIES_GPS),m10_ubx)
  MCU_EXCLUDES := $(filter-out io/gps.c common/gps_conversion.c,$(MCU_EXCLUDES))
  ARIES_REGISTRY_FLAGS += \
      -DARIES_GPS_UBLOX=1 \
      -DGPS_UART=SERIAL_PORT_USART2 \
      -DDEFAULT_GPS_PROVIDER=GPS_UBLOX \
      -DDEFAULT_GPS_BAUD=BAUD_230400 \
      -DDEFAULT_GPS_AUTOCONFIG=GPS_AUTOCONFIG_OFF \
      -DDEFAULT_GPS_AUTOBAUD=GPS_AUTOBAUD_OFF \
      -DGPS_FIXED_STREAM_NO_AUTOCONFIG=1 \
      -DGPS_MINIMAL_UBLOX_ONLY=1 \
      -DARIES_GPS_BENCH_RECOVERY=1 \
      -DARIES_GPS_PROBE_STATS=1
else ifeq ($(ARIES_GPS),ublox_auto)
  MCU_EXCLUDES := $(filter-out io/gps.c common/gps_conversion.c,$(MCU_EXCLUDES))
  ARIES_REGISTRY_FLAGS += \
      -DARIES_GPS_UBLOX=1 \
      -DGPS_UART=SERIAL_PORT_USART2 \
      -DDEFAULT_GPS_PROVIDER=GPS_UBLOX \
      -DDEFAULT_GPS_BAUD=BAUD_57600 \
      -DDEFAULT_GPS_AUTOCONFIG=GPS_AUTOCONFIG_ON \
      -DDEFAULT_GPS_AUTOBAUD=GPS_AUTOBAUD_OFF \
      -DGPS_MINIMAL_UBLOX_ONLY=1 \
      -DARIES_GPS_PROBE_STATS=1
endif

# --- Slot: ARIES_MAG (strictly single-driver linking) ---
MCU_EXCLUDES := $(filter-out drivers/compass/compass_ist8310.c drivers/compass/compass_lis3mdl.c,$(MCU_EXCLUDES))
ifeq ($(ARIES_MAG),none)
  MCU_EXCLUDES += drivers/compass/compass_ist8310.c drivers/compass/compass_lis3mdl.c
  ARIES_REGISTRY_FLAGS += -DARIES_MAG_NONE=1
else ifeq ($(ARIES_MAG),ist8310)
  MCU_EXCLUDES += drivers/compass/compass_lis3mdl.c
  ARIES_REGISTRY_FLAGS += -DUSE_MAG -DUSE_MAG_SINGLE_DRIVER -DUSE_MAG_IST8310 -DARIES_MAG_IST8310=1
else ifeq ($(ARIES_MAG),lis3mdl)
  MCU_EXCLUDES += drivers/compass/compass_ist8310.c
  ARIES_REGISTRY_FLAGS += -DUSE_MAG -DUSE_MAG_SINGLE_DRIVER -DUSE_MAG_LIS3MDL -DARIES_MAG_LIS3MDL=1
endif

# --- Slot: ARIES_IMU (Batch 2 — strictly single-driver linking) ---
MCU_EXCLUDES := $(filter-out drivers/accgyro/accgyro_spi_icm426xx.c,$(MCU_EXCLUDES))
ifeq ($(ARIES_IMU),none)
  MCU_EXCLUDES += drivers/accgyro/accgyro_spi_icm426xx.c
  ARIES_REGISTRY_FLAGS += -DARIES_IMU_NONE=1
else ifeq ($(ARIES_IMU),icm42688p)
  ARIES_REGISTRY_FLAGS += -DUSE_GYRO -DUSE_GYRO_SPI_ICM42688P -DUSE_ACC -DUSE_ACC_SPI_ICM42688P -DARIES_IMU_ICM42688P=1
endif

# --- Slot: ARIES_BARO (Batch 2 — strictly single-driver linking) ---
MCU_EXCLUDES := $(filter-out drivers/barometer/barometer_bmp388.c,$(MCU_EXCLUDES))
ifeq ($(ARIES_BARO),none)
  MCU_EXCLUDES += drivers/barometer/barometer_bmp388.c
  ARIES_REGISTRY_FLAGS += -DARIES_BARO_NONE=1
else ifeq ($(ARIES_BARO),bmp388)
  ARIES_REGISTRY_FLAGS += -DUSE_BARO -DUSE_BARO_BMP388 -DARIES_BARO_BMP388=1
endif

# --- Slot: ARIES_RX (Batch 3 — strictly single-driver linking) ---
MCU_EXCLUDES := $(filter-out rx/crsf.c,$(MCU_EXCLUDES))
ifeq ($(ARIES_RX),none)
  MCU_EXCLUDES += rx/crsf.c
  ARIES_REGISTRY_FLAGS += -DARIES_RX_NONE=1
else ifeq ($(ARIES_RX),crsf)
  # common_pre.h defines USE_SERIALRX and USE_SERIALRX_CRSF unconditionally;
  # pass only ARIES_RX_CRSF to avoid -Werror redefinition warnings.
  ARIES_REGISTRY_FLAGS += -DARIES_RX_CRSF=1
endif

# --- Slot: ARIES_TELEM (Batch 3 — USB mux vs dedicated UART1 MAVLink) ---
ifeq ($(ARIES_TELEM),none)
  ARIES_REGISTRY_FLAGS += -DARIES_TELEM_NONE=1
else ifeq ($(ARIES_TELEM),mavlink_usb)
  MCU_EXCLUDES := $(filter-out telemetry/mavlink.c telemetry/mavlink_log.c telemetry/telemetry.c,$(MCU_EXCLUDES))
  ARIES_REGISTRY_FLAGS += -DARIES_TELEM_MAVLINK_USB=1
else ifeq ($(ARIES_TELEM),mavlink_uart1)
  MCU_EXCLUDES := $(filter-out telemetry/mavlink.c telemetry/mavlink_log.c telemetry/telemetry.c,$(MCU_EXCLUDES))
  ARIES_REGISTRY_FLAGS += \
      -DUSE_TELEMETRY \
      -DUSE_TELEMETRY_MAVLINK \
      -DARIES_TELEM_MAVLINK_UART1=1 \
      -DMAVLINK_TELEMETRY_UART=SERIAL_PORT_USART1 \
      -DMAVLINK_TELEMETRY_BAUD=BAUD_57600
endif
