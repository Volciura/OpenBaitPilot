#!/usr/bin/env python3
"""Create a self-contained offline viewer from an inspect_trip.py export."""
import argparse
import csv
import json
import math
from pathlib import Path


MISSIONS = ("Ожидание", "Заход", "К цели", "Выгрузка", "Подтверждение",
            "Ожидание пульта", "Возврат", "Якорь", "Завершено", "Остановка", "На базе")
MODES = ("Нет режима", "Ручной", "Запись точек", "Автоматический")
TRIPS = ("", "Ручное управление", "К точке", "Доставка", "Возврат", "Промер", "Якорь")


def label(table, index):
    return table[index] if isinstance(index, int) and 0 <= index < len(table) else "—"


def event_label(event):
    if "settings" in event:
        return "Изменение настроек"
    if "diagnostics" in event:
        return "Диагностика · потери {}".format(event["diagnostics"].get("dropped", "—"))
    old, new = event["old"], event["new"]
    parts = []
    for key, name, table in (
        ("mode", "", MODES), ("mission_state", "", MISSIONS),
        ("mission_reason", "Причина ", ()), ("drop_phase", "Фаза выгрузки ", ()),
        ("rc_ok", "Пульт ", ("потерян", "на связи")),
        ("gps_ok", "GPS ", ("потерян", "восстановлен")),
        ("orientation_ok", "Компас ", ("недоступен", "доступен")),
        ("failsafe_flags", "Флаги защиты ", ()), ("line_status", "Леска ", ("свободна", "риск", "нет данных")),
        ("esc_blocked", "Блокировка ESC ", ()), ("command_result", "Код команды ", ())
    ):
        if old.get(key) != new.get(key):
            parts.append(name + (label(table, new[key]) if table else str(new[key])))
    return " · ".join(parts) or "Изменение состояния"


def number(row, field):
    raw = row.get(field)
    if not raw:
        return None
    value = float(raw)
    return value if math.isfinite(value) else None


def load(folder):
    def read(name):
        return json.loads((folder / name).read_text(encoding="utf-8"))

    report, meta = read("report.json"), read("metadata.json")
    start = int(report["start_ms"] or 0)
    duration = int(report["end_ms"] or start) - start
    if report["format"] != meta["format"] or not 0 <= duration < 2**53:
        raise ValueError("несогласованный экспорт")

    def time(item, previous):
        t = int(item["mono_ms"]) - start
        if not previous <= t <= duration:
            raise ValueError("нарушен порядок времени в экспорте")
        return t

    events = []
    for event in read("events.json"):
        t = time(event, events[-1][0] if events else 0)
        events.append([t, event_label(event)])

    rows, origin = [], None
    scale = 6371000 * math.radians(1e-7)

    def project(lat, lon):
        if origin is None or abs(lat) > 850000000 or abs(lon) > 1800000000:
            return None
        delta = (lon - origin[1] + 1800000000) % 3600000000 - 1800000000
        return [round(delta * scale * math.cos(math.radians(origin[0] * 1e-7)), 3),
                round((lat - origin[0]) * scale, 3)]

    with (folder / "telemetry.csv").open(newline="", encoding="utf-8") as stream:
        for r in csv.DictReader(stream):
            t = time(r, rows[-1][0] if rows else 0)
            lat, lon = int(r["latitude_e7"]), int(r["longitude_e7"])
            x = y = speed = None
            if r["gps_ok"] == "1" and abs(lat) <= 850000000 and abs(lon) <= 1800000000:
                if origin is None:
                    origin = lat, lon
                x, y = project(lat, lon)
                speed = number(r, "speed_mps")
            heading = number(r, "imu_heading_deg") if r["orientation_ok"] == "1" else None
            pwm = [number(r, prefix + channel + "_us") for channel in ("motor", "rudder", "hopper")
                   for prefix in ("", "output_")]
            flags = int(r.get("flags") or 0)
            home = project(int(r["home_lat_e7"]), int(r["home_lon_e7"])) if flags & 2 else None
            active = flags & 1 and int(r["trip_type"]) != 0
            target = project(int(r["target_lat_e7"]), int(r["target_lon_e7"])) if active else None
            rows.append([t, x, y, speed, heading, number(r, "voltage_v"), int(r["mode"]),
                         int(r["mission_state"]), int(r["rc_ok"]), int(r["failsafe_flags"]), pwm,
                         number(r, "current_a"), home, target,
                         number(r, "distance_m") if active and x is not None else None])
    if len(rows) != report["traces"]:
        raise ValueError("число замеров в CSV и отчёте различается")
    return dict(rows=rows, events=events, duration=duration, modes=MODES, states=MISSIONS,
                kind=label(TRIPS, meta.get("trip_kind")), trip=meta.get("trip_no"),
                board=meta.get("board"), build=meta.get("build"), format=meta["format"],
                inputs=report.get("controller_inputs"), status=report["status"], error=report.get("error"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, metavar="DIR")
    folder = parser.parse_args().directory
    path = folder / "view.html"
    try:
        template = Path(__file__).with_suffix(".html").read_text(encoding="utf-8")
        # Inert JSON inside a script element. No literal tag opener, including
        # in build IDs and parser error messages. JS uses only textContent.
        data = json.dumps(load(folder), separators=(",", ":"), allow_nan=False)
        data = data.replace("<", r"\u003c").replace(">", r"\u003e").replace("&", r"\u0026")
        with path.open("x", encoding="utf-8") as output:
            output.write(template.replace("@@TRIP@@", data))
    except (OSError, ValueError, TypeError, KeyError, AttributeError, csv.Error) as exc:
        parser.error(str(exc))
    print(path)


if __name__ == "__main__":
    main()
