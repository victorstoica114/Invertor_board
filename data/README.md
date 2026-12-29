# GIANT four-day field telemetry

This directory contains sample-level telemetry from the GIANT field run of 2–6 August 2026. `giant_field_2026_public.sqlite3` is a standalone SQLite database with 34,620 BMS samples and 22,803 inverter samples, exact UTC timestamps, numeric telemetry, and public protocol and device labels. The database includes a `dataset_info` table describing the sampling and analysis rules.

The export was rebuilt from selected columns. It excludes network identifiers, device configuration, raw protocol payloads, logs, backups, and records outside the field run. The inverter telemetry protocol label describes data collection, not the inverter's battery communication profile. The 48-V bridge route was Seplos Growatt-compatible RS-485 to Anenji Pylon RS-485.

To reproduce the agreement and sensitivity statistics in the GIANT manuscript, use Python 3 (no third-party packages):

```sh
python3 reproduce_field_statistics.py giant_field_2026_public.sqlite3
```

The database contains received telemetry only. It does not contain inverter-port message captures, a camera recording, or saved inverter data-logger readings from the field run.
