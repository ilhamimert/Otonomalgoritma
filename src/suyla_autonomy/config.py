"""Yapılandırma: `config.yaml` okunur ve açılışta doğrulanır."""

from __future__ import annotations

import logging
import math
import re
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any, TypeVar

import yaml

# Yalnızca bu bilgisayar (CLAUDE.md kural 9): gerçek araç bağlantısı henüz desteklenmiyor.
LOCAL_ADDRESS = re.compile(r"tcp:127\.0\.0\.1:(\d{1,5})")
MAX_PORT = 65_535
MAX_RATE_HZ = 50.0
LOG_LEVELS = ("DEBUG", "INFO", "WARNING", "ERROR")


class ConfigError(ValueError):
    """Yapılandırma okunamadı veya geçersiz."""


def _positive(section: str, **values: float) -> None:
    for name, value in values.items():
        if not (math.isfinite(value) and value > 0):
            raise ConfigError(f"{section}.{name} sıfırdan büyük ve sonlu olmalı: {value}")


@dataclass(frozen=True)
class ConnectionConfig:
    """MAVLink bağlantısı."""

    address: str = "tcp:127.0.0.1:5760"
    heartbeat_timeout_s: float = 3.0
    connect_timeout_s: float = 10.0
    reconnect_delay_s: float = 2.0
    request_interval_s: float = 10.0

    def __post_init__(self) -> None:
        match = LOCAL_ADDRESS.fullmatch(self.address)
        if match is None or not 1 <= int(match.group(1)) <= MAX_PORT:
            raise ConfigError(
                "connection.address yalnızca bu bilgisayardaki simülatör olabilir "
                f"(tcp:127.0.0.1:<port>): {self.address!r}"
            )
        _positive(
            "connection",
            heartbeat_timeout_s=self.heartbeat_timeout_s,
            connect_timeout_s=self.connect_timeout_s,
            reconnect_delay_s=self.reconnect_delay_s,
            request_interval_s=self.request_interval_s,
        )


@dataclass(frozen=True)
class TelemetryConfig:
    """Telemetri hızı ve tazelik sınırı."""

    rate_hz: float = 4.0
    stale_after_s: float = 2.0

    def __post_init__(self) -> None:
        _positive("telemetry", rate_hz=self.rate_hz, stale_after_s=self.stale_after_s)
        if self.rate_hz > MAX_RATE_HZ:
            raise ConfigError(f"telemetry.rate_hz en çok {MAX_RATE_HZ:g} olabilir")
        # Mesaj aralığı tazelik sınırını aşarsa bilgi hep "eski" görünür.
        if 1.0 / self.rate_hz >= self.stale_after_s:
            raise ConfigError("telemetry.stale_after_s mesaj aralığından (1/rate_hz) uzun olmalı")


@dataclass(frozen=True)
class DisplayConfig:
    interval_s: float = 1.0

    def __post_init__(self) -> None:
        _positive("display", interval_s=self.interval_s)


@dataclass(frozen=True)
class LoggingConfig:
    level: str = "INFO"

    def __post_init__(self) -> None:
        if self.level not in LOG_LEVELS:
            raise ConfigError(f"logging.level {LOG_LEVELS} değerlerinden biri olmalı: {self.level}")

    @property
    def numeric_level(self) -> int:
        return int(getattr(logging, self.level))


@dataclass(frozen=True)
class AppConfig:
    connection: ConnectionConfig = field(default_factory=ConnectionConfig)
    telemetry: TelemetryConfig = field(default_factory=TelemetryConfig)
    display: DisplayConfig = field(default_factory=DisplayConfig)
    logging: LoggingConfig = field(default_factory=LoggingConfig)


_Section = TypeVar("_Section", ConnectionConfig, TelemetryConfig, DisplayConfig, LoggingConfig)


def _build(cls: type[_Section], raw: Any, name: str) -> _Section:
    if raw is None:
        return cls()
    if not isinstance(raw, dict):
        raise ConfigError(f"'{name}' bölümü anahtar-değer listesi olmalı")
    defaults = cls()
    unknown = sorted(str(k) for k in set(raw) - {f.name for f in fields(cls)})
    if unknown:
        raise ConfigError(f"'{name}' bölümünde bilinmeyen anahtar(lar): {', '.join(unknown)}")
    values: dict[str, Any] = {}
    for key, value in raw.items():
        expected = type(getattr(defaults, key))
        number = isinstance(value, (int, float)) and not isinstance(value, bool)
        if expected is float and number:
            values[key] = float(value)
        elif type(value) is expected:
            values[key] = value
        else:
            raise ConfigError(f"{name}.{key} türü {expected.__name__} olmalı: {value!r}")
    return cls(**values)


def parse_config(raw: Any) -> AppConfig:
    """Ayrıştırılmış YAML verisinden doğrulanmış `AppConfig` üretir."""
    if raw is None:
        return AppConfig()
    if not isinstance(raw, dict):
        raise ConfigError("Yapılandırmanın kökü anahtar-değer listesi olmalı")
    unknown = sorted(str(k) for k in set(raw) - {f.name for f in fields(AppConfig)})
    if unknown:
        raise ConfigError(f"Bilinmeyen bölüm(ler): {', '.join(unknown)}")
    return AppConfig(
        connection=_build(ConnectionConfig, raw.get("connection"), "connection"),
        telemetry=_build(TelemetryConfig, raw.get("telemetry"), "telemetry"),
        display=_build(DisplayConfig, raw.get("display"), "display"),
        logging=_build(LoggingConfig, raw.get("logging"), "logging"),
    )


def load_config(path: Path) -> AppConfig:
    """UTF-8 YAML dosyasını okur ve doğrular.

    Raises:
        ConfigError: Dosya okunamadı, YAML bozuk ya da değerler geçersiz.
    """
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        raise ConfigError(f"Yapılandırma okunamadı: {path} ({exc})") from exc
    return parse_config(raw)
