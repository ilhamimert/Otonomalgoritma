-- SUYLA: GPS bozulunca konum kaynağını optik akışa, düzelince GPS'e geçirir (Aşama 7).
--
-- Kullanıcı kararı 07.12.2026. CLAUDE.md bölüm 3b'deki Lua kuralları geçerlidir:
--   * yalnız EKF kaynak setini seçer ve operatöre mesaj yazar;
--   * servo, motor, mod değişikliği, iniş ya da başka bir komut YOKTUR;
--   * önce yalnız SITL'de denenir; gerçek karta kullanıcı onayıyla alınır.
-- Kaynak setleri: 0 = EK3_SRC1_* (GPS), 1 = EK3_SRC2_* (optik akış + barometre).
-- GPS hiç iyi olmadan (ör. açılışta) akışa geçilmez.

local PERIOD_MS = 200        -- denetim aralığı
local MIN_FIX = 3            -- 3B GPS
local MIN_SATS = 6
local BAD_MS = 1000          -- GPS bu kadar kötü kalırsa akışa geçilir
local GOOD_MS = 10000        -- GPS bu kadar iyi kalırsa GPS'e dönülür
local SOURCE_GPS = 0
local SOURCE_FLOW = 1
local MAV_SEVERITY_WARNING = 4
local MAV_SEVERITY_INFO = 6

local source = SOURCE_GPS
local had_gps = false
local bad_since = nil
local good_since = nil

local function gps_ok()
  local instance = gps:primary_sensor()
  return gps:status(instance) >= MIN_FIX and gps:num_sats(instance) >= MIN_SATS
end

local function use_source(new_source, severity, text)
  ahrs:set_posvelyaw_source_set(new_source)
  source = new_source
  gcs:send_text(severity, text)
end

local function update()
  local now = millis():tofloat()
  if gps_ok() then
    had_gps = true
    bad_since = nil
    good_since = good_since or now
    if source == SOURCE_FLOW and now - good_since >= GOOD_MS then
      use_source(SOURCE_GPS, MAV_SEVERITY_INFO, "SUYLA: GPS dondu, kaynak GPS")
    end
  else
    good_since = nil
    bad_since = bad_since or now
    if had_gps and source == SOURCE_GPS and now - bad_since >= BAD_MS then
      use_source(SOURCE_FLOW, MAV_SEVERITY_WARNING, "SUYLA: GPS yok, kaynak optik akis")
    end
  end
  return update, PERIOD_MS
end

gcs:send_text(MAV_SEVERITY_INFO, "SUYLA: kaynak gecisi betigi calisiyor")
return update, PERIOD_MS
