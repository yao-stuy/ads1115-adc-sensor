"""
ADS1115 ADC — Viam Sensor Model
=================================
16-bit, 4-channel ADC over I2C for Raspberry Pi.

Wiring
-------
  ADS1115 VDD  → Pi 3.3V (Pin 1)
  ADS1115 GND  → Pi GND  (Pin 6)
  ADS1115 SDA  → Pi BCM2 / SDA (Pin 3)
  ADS1115 SCL  → Pi BCM3 / SCL (Pin 5)
  ADS1115 ADDR → Pi GND  (Pin 6)  ← sets I2C address to 0x48

  ADDR pin address options:
    ADDR → GND  = 0x48 (default)
    ADDR → VDD  = 0x49
    ADDR → SDA  = 0x4A
    ADDR → SCL  = 0x4B

Readings returned by get_readings()
--------------------------------------
  "channel_N_raw":     int    -32768 to 32767  (16-bit signed ADC count)
  "channel_N_voltage": float  calculated voltage

Configuration attributes (set in app.viam CONFIGURE tab)
----------------------------------------------------------
  i2c_bus         int     I2C bus number, default 1
  i2c_address     int     I2C address in decimal, default 72 (= 0x48)
  gain            str     "2/3", "1", "2", "4", "8", "16" — default "1"
                            "1"   = ±4.096V  (best for 0–3.3V signals)
                            "2/3" = ±6.144V
                            "2"   = ±2.048V
  data_rate       int     Samples per second: 8,16,32,64,128,250,475,860
                          Default 128
  active_channels list    Channels to read e.g. [0,1,2,3]. Default [0]
"""

from __future__ import annotations

import time
from typing import Any, ClassVar, Dict, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self
from viam.components.sensor import Sensor
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import Geometry, ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.utils import SensorReading, ValueTypes


# ── Constants ──────────────────────────────────────────────────────────────────

ADS1115_REG_CONVERT = 0x00   # Conversion register
ADS1115_REG_CONFIG  = 0x01   # Config register
ADC_MAX             = 32767.0  # 16-bit signed max (positive full scale)

DEFAULT_I2C_BUS     = 1
DEFAULT_I2C_ADDRESS = 0x48   # ADDR pin → GND
DEFAULT_GAIN        = "1"
DEFAULT_DATA_RATE   = 128

# Gain: maps gain string → (PGA config bits, full-scale voltage)
GAIN_MAP = {
    "2/3": (0x0000, 6.144),   # ±6.144V
    "1":   (0x0200, 4.096),   # ±4.096V  ← use for 0–3.3V signals
    "2":   (0x0400, 2.048),   # ±2.048V
    "4":   (0x0600, 1.024),   # ±1.024V
    "8":   (0x0800, 0.512),   # ±0.512V
    "16":  (0x0A00, 0.256),   # ±0.256V
}

# Data rate → (DR config bits, conversion wait time in seconds)
DATA_RATE_MAP = {
    8:   (0x0000, 0.130),
    16:  (0x0020, 0.070),
    32:  (0x0040, 0.040),
    64:  (0x0060, 0.020),
    128: (0x0080, 0.010),   # default
    250: (0x00A0, 0.006),
    475: (0x00C0, 0.004),
    860: (0x00E0, 0.002),
}

# Single-ended MUX bits for each channel (AINx vs GND)
CHANNEL_MUX = {
    0: 0x4000,   # AIN0 vs GND
    1: 0x5000,   # AIN1 vs GND
    2: 0x6000,   # AIN2 vs GND
    3: 0x7000,   # AIN3 vs GND
}


# ── I2C helper ─────────────────────────────────────────────────────────────────

class _ADS1115:
    """
    Low-level ADS1115 driver using smbus2.
    Performs single-shot conversions on any of the 4 single-ended channels.
    """

    def __init__(self, bus: int, address: int, gain: str, data_rate: int):
        try:
            import smbus2
            self._bus = smbus2.SMBus(bus)
        except ImportError as exc:
            raise ImportError(
                "smbus2 not installed. Run: pip install smbus2"
            ) from exc

        self._address = address

        if gain not in GAIN_MAP:
            raise ValueError(
                f"Invalid gain '{gain}'. Must be one of: {list(GAIN_MAP.keys())}"
            )
        self._pga_bits, self._full_scale = GAIN_MAP[gain]

        if data_rate not in DATA_RATE_MAP:
            raise ValueError(
                f"Invalid data_rate {data_rate}. Must be one of: {list(DATA_RATE_MAP.keys())}"
            )
        self._dr_bits, self._wait_time = DATA_RATE_MAP[data_rate]

    def read_channel(self, channel: int) -> tuple[int, float]:
        """
        Trigger a single-shot conversion on the given channel (0–3).
        Returns (raw_int, voltage_float).

        raw is a signed 16-bit integer (-32768 to 32767).
        For single-ended measurements it will be 0 to 32767.
        """
        if channel not in CHANNEL_MUX:
            raise ValueError(f"Channel must be 0–3, got {channel}")

        # Build the 16-bit config register value:
        #   Bit 15    OS=1       Start single-shot conversion
        #   Bits 14-12 MUX      Channel select (single-ended vs GND)
        #   Bits 11-9  PGA      Gain setting
        #   Bit 8      MODE=1   Single-shot mode
        #   Bits 7-5   DR       Data rate
        #   Bits 1-0   COMP_QUE Disable comparator (0x03)
        config = (
            0x8000              |   # OS: start conversion
            CHANNEL_MUX[channel]|   # MUX: channel
            self._pga_bits      |   # PGA: gain
            0x0100              |   # MODE: single-shot
            self._dr_bits       |   # DR: data rate
            0x0003                  # COMP_QUE: disable comparator
        )

        # Write config register (big-endian: high byte first)
        high_byte = (config >> 8) & 0xFF
        low_byte  =  config       & 0xFF
        self._bus.write_i2c_block_data(
            self._address, ADS1115_REG_CONFIG, [high_byte, low_byte]
        )

        # Wait for conversion to complete
        time.sleep(self._wait_time)

        # Point to conversion register and read 2 bytes
        data = self._bus.read_i2c_block_data(
            self._address, ADS1115_REG_CONVERT, 2
        )

        # Combine bytes into a signed 16-bit integer (big-endian)
        raw = (data[0] << 8) | data[1]
        if raw > 32767:
            raw -= 65536   # Convert to signed

        # Convert raw count to voltage
        voltage = round((raw / ADC_MAX) * self._full_scale, 5)

        return raw, voltage

    def close(self):
        try:
            self._bus.close()
        except Exception:
            pass


# ── Viam Sensor Model ───────────────────────────────────────────────────────────

class ADS1115(Sensor, EasyResource):
    """
    Viam sensor model for the ADS1115 16-bit 4-channel ADC.

    Register in app.viam as:  your-namespace:ads1115-sensor:ads1115
    Replace 'your-namespace' with your Viam org's public namespace.
    """

    MODEL: ClassVar[Model] = Model(
        ModelFamily("your-namespace", "ads1115-sensor"), "ads1115"
    )

    _adc: _ADS1115 | None
    _active_channels: list[int]

    # ── Config validation ────────────────────────────────────────────────────

    @classmethod
    def validate_config(
        cls, config: ComponentConfig
    ) -> Tuple[Sequence[str], Sequence[str]]:
        fields = config.attributes.fields

        # Validate gain
        if "gain" in fields:
            gain = fields["gain"].string_value
            if gain not in GAIN_MAP:
                raise ValueError(
                    f"'gain' must be one of {list(GAIN_MAP.keys())}, got '{gain}'"
                )

        # Validate data_rate
        if "data_rate" in fields:
            dr = int(fields["data_rate"].number_value)
            if dr not in DATA_RATE_MAP:
                raise ValueError(
                    f"'data_rate' must be one of {list(DATA_RATE_MAP.keys())}, got {dr}"
                )

        # Validate active_channels
        if "active_channels" in fields:
            for v in fields["active_channels"].list_value.values:
                ch = int(v.number_value)
                if ch not in CHANNEL_MUX:
                    raise ValueError(
                        f"Each value in 'active_channels' must be 0–3, got {ch}. "
                        f"ADS1115 has 4 channels: AIN0–AIN3."
                    )

        # Validate I2C address
        if "i2c_address" in fields:
            addr = int(fields["i2c_address"].number_value)
            if addr not in (0x48, 0x49, 0x4A, 0x4B):
                raise ValueError(
                    f"'i2c_address' must be 72 (0x48), 73 (0x49), 74 (0x4A), or 75 (0x4B), got {addr}"
                )

        return [], []

    # ── Constructor ──────────────────────────────────────────────────────────

    @classmethod
    def new(
        cls,
        config: ComponentConfig,
        dependencies: Mapping[ResourceName, ResourceBase],
    ) -> Self:
        sensor = super().new(config, dependencies)
        fields = config.attributes.fields

        # Read config values with defaults
        bus     = int(fields["i2c_bus"].number_value)     if "i2c_bus"     in fields else DEFAULT_I2C_BUS
        address = int(fields["i2c_address"].number_value) if "i2c_address" in fields else DEFAULT_I2C_ADDRESS
        gain    = fields["gain"].string_value              if "gain"        in fields else DEFAULT_GAIN
        dr      = int(fields["data_rate"].number_value)   if "data_rate"   in fields else DEFAULT_DATA_RATE

        if "active_channels" in fields:
            sensor._active_channels = sorted({
                int(v.number_value)
                for v in fields["active_channels"].list_value.values
            })
        else:
            sensor._active_channels = [0]

        sensor._adc = _ADS1115(bus, address, gain, dr)

        sensor.logger.info(
            "ADS1115 ready — I2C bus=%d address=0x%02X gain=%s DR=%d SPS channels=%s",
            bus, address, gain, dr, sensor._active_channels,
        )
        return sensor

    # ── GetReadings ──────────────────────────────────────────────────────────

    async def get_readings(
        self,
        *,
        extra: Optional[Mapping[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Mapping[str, SensorReading]:
        """
        Returns one pair of keys per active channel:
          "channel_N_raw"     — signed int, -32768 to 32767
          "channel_N_voltage" — float volts

        Example with active_channels=[0,1] and gain="1" (±4.096V):
          {
            "channel_0_raw":     16383,
            "channel_0_voltage": 2.048,
            "channel_1_raw":     8191,
            "channel_1_voltage": 1.024
          }
        """
        if self._adc is None:
            raise RuntimeError("ADS1115 not initialized")

        results: dict[str, SensorReading] = {}

        for ch in self._active_channels:
            try:
                raw, voltage = self._adc.read_channel(ch)
                results[f"channel_{ch}_raw"]     = raw
                results[f"channel_{ch}_voltage"] = voltage
                self.logger.debug("AIN%d: raw=%d  voltage=%.5fV", ch, raw, voltage)
            except Exception as exc:
                self.logger.error("Failed to read channel %d: %s", ch, exc)
                results[f"channel_{ch}_raw"]     = -99999
                results[f"channel_{ch}_voltage"] = -99999.0

        return results

    # ── do_command ───────────────────────────────────────────────────────────

    async def do_command(
        self,
        command: Mapping[str, ValueTypes],
        *,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Mapping[str, ValueTypes]:
        """
        Accepts {"read_channel": N} to read a single channel on demand.
        Example: {"read_channel": 2} → {"channel": 2, "raw": 16000, "voltage": 2.001}
        """
        if "read_channel" in command:
            ch = int(command["read_channel"])
            raw, voltage = self._adc.read_channel(ch)
            return {"channel": ch, "raw": raw, "voltage": voltage}
        raise NotImplementedError("Supported commands: {'read_channel': 0-3}")

    # ── Lifecycle ────────────────────────────────────────────────────────────

    async def close(self) -> None:
        if self._adc is not None:
            try:
                self._adc.close()
                self.logger.info("ADS1115: I2C bus closed")
            except Exception as exc:
                self.logger.warning("ADS1115: error closing I2C: %s", exc)
            self._adc = None

    async def get_geometries(
        self,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
    ) -> Sequence[Geometry]:
        raise NotImplementedError()
