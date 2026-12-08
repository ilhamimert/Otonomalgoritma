"""Yapılandırma: `config.yaml` okunur ve açılışta doğrulanır."""

from __future__ import annotations

import logging
import math
import re
from dataclasses import dataclass, field, fields, replace
from pathlib import Path
from typing import Any, TypeVar

import yaml

# Yalnızca bu bilgisayar (CLAUDE.md kural 9): gerçek araç bağlantısı henüz desteklenmiyor.
LOCAL_ADDRESS = re.compile(r"tcp:127\.0\.0\.1:(\d{1,5})")
MAX_PORT = 65_535
MAX_RATE_HZ = 50.0
MIN_SYSTEM_ID, MAX_SYSTEM_ID = 1, 254  # 255 yer istasyonlarının varsayılanıdır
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
    source_system: int = 245  # MAVLink sistem kimliği; MAV_GCS_SYSID ile aynı olmalı

    def __post_init__(self) -> None:
        match = LOCAL_ADDRESS.fullmatch(self.address)
        if match is None or not 1 <= int(match.group(1)) <= MAX_PORT:
            raise ConfigError(
                "connection.address yalnızca bu bilgisayardaki simülatör olabilir "
                f"(tcp:127.0.0.1:<port>): {self.address!r}"
            )
        if not MIN_SYSTEM_ID <= self.source_system <= MAX_SYSTEM_ID:
            raise ConfigError(
                f"connection.source_system {MIN_SYSTEM_ID}-{MAX_SYSTEM_ID} olmalı (255 yer "
                f"istasyonlarınındır): {self.source_system}"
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
class SafetyConfig:
    """Güvenlik kapısının sınırları ve denetlenecek ayar dosyası.

    Bunlar ArduPilot'taki sınırların **altında** kalan ek önlemlerdir (CLAUDE.md kural 4).
    """

    max_altitude_m: float = 25.0
    min_voltage_v: float = 6.8
    max_speed_m_s: float = 5.0
    param_file: str = "sitl/suyla-guvenlik.parm"  # config.yaml klasörüne göre

    def __post_init__(self) -> None:
        _positive(
            "safety",
            max_altitude_m=self.max_altitude_m,
            min_voltage_v=self.min_voltage_v,
            max_speed_m_s=self.max_speed_m_s,
        )
        if not self.param_file.strip():
            raise ConfigError("safety.param_file boş olamaz")


CANCEL_MODES = ("LOITER", "RTL")


@dataclass(frozen=True)
class MissionConfig:
    """Görev durum makinesinin süreleri ve toleransları (Aşama 4)."""

    takeoff_altitude_m: float = 10.0
    takeoff_tolerance_m: float = 1.0
    arrival_radius_m: float = 2.0  # hedefe bu yatay uzaklıkta varılmış sayılır
    # Tarama noktalarına bu kadar kala sonrakine geçilir: helikopter uçta durmadan döner. Kamera
    # uçuş yönünde de gördüğü için şerit sonu yine görülür (Aşama 5 varsayımı: 10 m'de 5 m ileri).
    scan_arrival_radius_m: float = 3.0
    # Yalnız tarama şeritleri; pil için (kullanıcı kararı 08.12: 4,5). 4,5'te dönüşlerde gerçek hız
    # 5,48 m/sn'ye çıktı (güvenlik sınırı 5); 4,0'da 5,04'e (SITL 08.12), bu yüzden 3,8.
    scan_speed_m_s: float = 3.8
    altitude_tolerance_m: float = 1.0
    speed_m_s: float = 3.0
    hold_s: float = 5.0  # her noktada bekleme
    command_retry_s: float = (
        1.0  # onaylanmayan mod komutu ve reddedilen komut bu aralıkla yinelenir
    )
    mode_timeout_s: float = 30.0  # GUIDED rotor devir alana kadar reddedilir
    takeoff_timeout_s: float = 40.0
    leg_timeout_s: float = 90.0  # bir noktaya (ya da eve) varış süresi
    landing_timeout_s: float = 120.0
    refusal_timeout_s: float = 10.0  # güvenlik kapısı bu süre boyunca komutu reddederse görev iner
    cancel_mode: str = "LOITER"  # operatör iptalinde geçilecek mod
    ready_hold_s: float = 3.0  # başlama koşulları bu süre kesintisiz sağlanınca görev başlar
    inspect_timeout_s: float = 120.0  # tespit noktasında en çok bekleme; sonra taramaya dönülür

    def __post_init__(self) -> None:
        _positive(
            "mission",
            ready_hold_s=self.ready_hold_s,
            takeoff_altitude_m=self.takeoff_altitude_m,
            takeoff_tolerance_m=self.takeoff_tolerance_m,
            arrival_radius_m=self.arrival_radius_m,
            scan_arrival_radius_m=self.scan_arrival_radius_m,
            scan_speed_m_s=self.scan_speed_m_s,
            altitude_tolerance_m=self.altitude_tolerance_m,
            speed_m_s=self.speed_m_s,
            command_retry_s=self.command_retry_s,
            mode_timeout_s=self.mode_timeout_s,
            takeoff_timeout_s=self.takeoff_timeout_s,
            leg_timeout_s=self.leg_timeout_s,
            landing_timeout_s=self.landing_timeout_s,
            refusal_timeout_s=self.refusal_timeout_s,
            inspect_timeout_s=self.inspect_timeout_s,
        )
        if not (math.isfinite(self.hold_s) and self.hold_s >= 0):
            raise ConfigError(f"mission.hold_s sıfır ya da büyük ve sonlu olmalı: {self.hold_s}")
        if self.cancel_mode not in CANCEL_MODES:
            raise ConfigError(f"mission.cancel_mode {CANCEL_MODES} değerlerinden biri olmalı")


@dataclass(frozen=True)
class VisionConfig:
    """Görüntü işleme mesajları (Aşama 6). Yalnız bu bilgisayardan, yalnız bilgi."""

    port: int = 5006  # görüntü işlemenin ikinci hedefi; panel 5005'i kullanır
    max_age_s: float = 1.0  # zaman damgası bundan eski (ya da ileri) mesaj atılır
    status_timeout_s: float = 2.5  # bu süre "ok" durumu gelmezse tespitler atılır
    min_confidence: float = 0.5  # operatöre sorulacak tespitin en az güveni
    confirm_frames: int = 5  # aynı takip bu kadar kabul edilmiş karede görülünce sorulur
    dedup_radius_m: float = 10.0  # aynı sınıf için daha önce sorulan yere bu kadar yakınsa sorulmaz
    false_alarm_radius_m: float = 3.0  # operatör "yanlış alarm" dediyse hatırlanan yarıçap

    def __post_init__(self) -> None:
        if not 1 <= self.port <= MAX_PORT:
            raise ConfigError(f"vision.port 1-{MAX_PORT} olmalı: {self.port}")
        _positive("vision", max_age_s=self.max_age_s, status_timeout_s=self.status_timeout_s)
        if not 0.0 < self.min_confidence <= 1.0:
            raise ConfigError(f"vision.min_confidence 0-1 arası olmalı: {self.min_confidence}")
        if self.confirm_frames < 1:
            raise ConfigError(f"vision.confirm_frames en az 1 olmalı: {self.confirm_frames}")
        if not (math.isfinite(self.dedup_radius_m) and self.dedup_radius_m >= 0):
            raise ConfigError(
                f"vision.dedup_radius_m sıfır ya da büyük olmalı: {self.dedup_radius_m}"
            )
        if not 0 <= self.false_alarm_radius_m <= self.dedup_radius_m:
            raise ConfigError(
                "vision.false_alarm_radius_m sıfır ile dedup_radius_m arasında olmalı: "
                f"{self.false_alarm_radius_m}"
            )


@dataclass(frozen=True)
class GpsLossConfig:
    """GPS kaybında görevin kendi kararı (Aşama 7). Kaynak geçişini kart üstü Lua betiği yapar."""

    altitude_m: float = 6.0  # lidar menzilinde kalmak için alçalınan irtifa
    confirm_s: float = 2.0  # 3B GPS bu kadar yoksa kayıp sayılır (Lua betiği 1 sn'de geçer)
    # GPS'siz en fazla süre; dolunca iniş (konum hatası yolla birikir). SITL 08.12: kullanıcının
    # alanında kalan 16 şerit ~380 sn sürdü, 414 sn'de sapma en çok 2,8 m. Gerçek zeminde artar.
    max_s: float = 420.0
    # GPS'siz şeritlerde hız. SITL 08.12: 3,0'da taşma 1,76 -> 1,63 m (fark küçük) ama kalan alan
    # max_s içinde bitmedi, tarlada inildi; bu yüzden tarama hızıyla aynı.
    speed_m_s: float = 3.8

    def __post_init__(self) -> None:
        _positive(
            "gps_loss",
            altitude_m=self.altitude_m,
            confirm_s=self.confirm_s,
            max_s=self.max_s,
            speed_m_s=self.speed_m_s,
        )
        if self.confirm_s >= self.max_s:
            raise ConfigError("gps_loss.confirm_s, gps_loss.max_s'den kısa olmalı")


@dataclass(frozen=True)
class OperatorConfig:
    """Operatöre tespit sorma (Aşama 6). Helikopter soru için durmaz."""

    question_interval_s: float = 5.0  # iki soru arasında en az bu kadar
    max_questions: int = 30  # görev başına; sonrası yalnız kaydedilir
    answer_timeout_s: float = 60.0  # cevaplanmayan soru "cevapsız" diye kaydedilip geçilir

    def __post_init__(self) -> None:
        _positive("operator", answer_timeout_s=self.answer_timeout_s)
        if not (math.isfinite(self.question_interval_s) and self.question_interval_s >= 0):
            raise ConfigError("operator.question_interval_s sıfır ya da büyük olmalı")
        if self.max_questions < 0:
            raise ConfigError(
                f"operator.max_questions sıfır ya da büyük olmalı: {self.max_questions}"
            )


@dataclass(frozen=True)
class AppConfig:
    connection: ConnectionConfig = field(default_factory=ConnectionConfig)
    telemetry: TelemetryConfig = field(default_factory=TelemetryConfig)
    display: DisplayConfig = field(default_factory=DisplayConfig)
    logging: LoggingConfig = field(default_factory=LoggingConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)
    mission: MissionConfig = field(default_factory=MissionConfig)
    vision: VisionConfig = field(default_factory=VisionConfig)
    operator: OperatorConfig = field(default_factory=OperatorConfig)
    gps_loss: GpsLossConfig = field(default_factory=GpsLossConfig)


_Section = TypeVar(
    "_Section",
    ConnectionConfig,
    TelemetryConfig,
    DisplayConfig,
    LoggingConfig,
    SafetyConfig,
    MissionConfig,
    VisionConfig,
    OperatorConfig,
    GpsLossConfig,
)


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
        safety=_build(SafetyConfig, raw.get("safety"), "safety"),
        mission=_build(MissionConfig, raw.get("mission"), "mission"),
        vision=_build(VisionConfig, raw.get("vision"), "vision"),
        operator=_build(OperatorConfig, raw.get("operator"), "operator"),
        gps_loss=_build(GpsLossConfig, raw.get("gps_loss"), "gps_loss"),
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
    config = parse_config(raw)
    param_file = str((path.resolve().parent / config.safety.param_file).resolve())
    return replace(config, safety=replace(config.safety, param_file=param_file))
